"""Causal public telemetry for the Stage 2 sense–estimate boundary."""

from collections import deque
from dataclasses import dataclass, replace
from time import perf_counter_ns

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import SensorPacket
from v6_mujoco.adaptive_capture.physical_interface import transport_covariance
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.feasible_capture.estimator_adapter import TimedEstimator
from v6_mujoco.symmetric_dual.sensing import Packet, Prediction


@dataclass(frozen=True)
class PublicPacket(Packet):
    force_id: int
    force_stamp_s: float
    force_arrival_s: float
    force_fresh: bool
    force_normal_uncertainty_N: float
    force_wrench_uncertainty_si: np.ndarray

    def record(self):
        pose = self.telemetry.poses
        return dict(super().record(), force_id=self.force_id, force_stamp_s=self.force_stamp_s,
                    force_arrival_s=self.force_arrival_s, force_fresh=self.force_fresh,
                    force_normal_uncertainty_N=self.force_normal_uncertainty_N,
                    force_wrench_uncertainty_si=self.force_wrench_uncertainty_si,
                    pose_arrival_s=self.telemetry.time if pose else np.nan)

    @classmethod
    def from_record(cls, trace, index, public):
        old = Packet.from_record(trace, index, public)
        fields_old = vars(old).copy()
        fields_old["telemetry"] = replace(old.telemetry, contact=bool(np.any(old.contact | old.latched)))
        fields = (
            "force_id", "force_stamp_s", "force_arrival_s", "force_fresh",
            "force_normal_uncertainty_N", "force_wrench_uncertainty_si",
        )
        return cls(**fields_old, **{name: trace[name][index] for name in fields})


class Stage2Frontend:
    """Simulate a port-equivalent wrench at the target site in sampled tool axes."""

    def __init__(self, config, *, public):
        if not public:
            raise ValueError("Stage 2 uses only public measurements")
        self.sensor = SensorFrontend(config)
        self.cfg = config
        self.queue = deque()
        self.last = None
        self.latest_pose = None
        self.calibration_count = 0
        self.calibration_sum = np.zeros((2, 6))
        self.sigma = np.repeat([config["force_sigma_n"], config["moment_sigma_nm"]], 3)
        self.bias_limits = np.repeat([config["force_bias_n"], config["moment_bias_nm"]], 3)
        self.resolution = np.repeat([config["force_resolution_n"], config["moment_resolution_nm"]], 3)
        rng = np.random.default_rng(np.random.SeedSequence([config["seed"], 32]))
        self.bias = rng.uniform(-1., 1., (2, 6)) * self.bias_limits

    def measure_wrench(self, plant, load, index, time):
        data = plant.data
        axes = data.site_xmat[plant.tool].reshape(2, 3, 3)
        wrench = load["wrench_W"]
        local = np.column_stack((np.einsum("nij,ni->nj", axes, wrench[:, :3]),
                                 np.einsum("nij,ni->nj", axes, wrench[:, 3:])))
        if np.any(self.sigma):
            local += self.bias + self.sigma * self.sensor.noise(index, 3, (2, 6))
            local = self.resolution * np.rint(local / self.resolution)
        # A pose observation plus robot kinematics establishes an open gap for
        # zero calibration. Contact flags and true target pose are never used here.
        if self.latest_pose is not None and time < .20 and np.any(self.sigma):
            pose = self.latest_pose
            goals = pose.position + plant.model.site_pos[plant.goal] @ pose.rotation.T
            if np.all(np.linalg.norm(goals - data.site_xpos[plant.tool], axis=1) > .025):
                self.calibration_sum += local
                self.calibration_count += 1
        calibrated = self.calibration_count >= 20
        bias_bound = self.bias_limits
        if calibrated:
            local -= self.calibration_sum / self.calibration_count
            bias_bound = 3. * self.sigma / np.sqrt(self.calibration_count) + .5 * self.resolution
        uncertainty = 3. * self.sigma + bias_bound + .5 * self.resolution
        world = np.column_stack((np.einsum("nij,nj->ni", axes, local[:, :3]),
                                 np.einsum("nij,nj->ni", axes, local[:, 3:])))
        return local[:, 2].copy(), world, uncertainty

    def sample(self, plant, measured_load):
        data = plant.data
        time = float(data.time)
        index = round(time / plant.model.opt.timestep)
        poses = self.sensor.pose_measurements(data, plant.target)
        if poses:
            self.latest_pose = poses[-1]
        measured = self.measure_wrench(plant, measured_load, index, time)
        self.queue.append((index, time, measured))
        fresh = False
        while self.queue and self.queue[0][1] + self.cfg["force_delay_s"] <= time + 1e-10:
            force_id, stamp, measured = self.queue.popleft()
            self.last = (force_id, stamp, time, measured)
            fresh = True
        locked = data.eq_active[plant.welds].astype(bool)
        if self.last is None:
            force_id, stamp, arrival = -1, np.nan, np.nan
            normal, world, uncertainty = np.zeros(2), np.zeros((2, 6)), np.zeros(6)
        else:
            force_id, stamp, arrival, (normal, world, uncertainty) = self.last
        contact = fresh & ~locked & (normal > max(1e-9, 2. * self.sigma[2] + .5 * self.resolution[2]))
        telemetry = SensorPacket(time, data.qpos[plant.bq].copy(), data.qvel[plant.bv].copy(),
                                 data.qpos[plant.qj].copy(), data.qvel[plant.vj].copy(),
                                 data.actuator_force.copy(), world.sum(axis=0), bool(np.any(contact | locked)), poses)
        return PublicPacket(telemetry, contact, normal, world, locked, None, None,
                            force_id, stamp, arrival, fresh, float(uncertainty[2]), uncertainty)


class LoadAidedEstimator(TimedEstimator):
    """Use arrived wrench samples as finite-duration inputs in measurement-time propagation."""

    def __init__(self, config, offsets):
        super().__init__(config)
        self.offsets = offsets
        self.forces = deque()
        self.assist = True

    def add_force(self, observation):
        if observation.force_fresh:
            used = observation.contact | observation.latched
            current = observation.wrench_W * used[:, None]
            self.forces.append((observation.force_stamp_s, current))
        while self.forces and self.forces[0][0] < observation.telemetry.time - .10:
            self.forces.popleft()
        self.assist = not np.all(observation.latched)

    def between(self, p, R, v, w, P, start, end):
        if not self.assist or end <= start:
            return super().between(p, R, v, w, P, start, end)
        cursor = start
        load = np.zeros((2, 6))
        for stamp, current in self.forces:
            if stamp <= start:
                if start - stamp <= .012:
                    load = current
                continue
            if stamp >= end:
                break
            p, R, v, w, P = self.loaded_step(p, R, v, w, P, cursor, stamp, load)
            cursor, load = stamp, current
        return self.loaded_step(p, R, v, w, P, cursor, end, load)

    def loaded_step(self, p, R, v, w, P, start, end, load):
        dt = end - start
        self.contact = np.linalg.norm(load[:, :3]) > .008
        force = load[:, :3]
        moment = load[:, 3:] + np.cross(self.offsets @ R.T, force)
        # Unit-scale nominal inertia is a prediction input. Innovation and the
        # process covariance still account for mismatches and unobserved loads.
        acceleration = force.sum(axis=0) / 20.
        angular = moment.sum(axis=0) / .3
        p, R, v, w, P = self.propagate(p, R, v, w, P, dt)
        return (p + .5 * dt**2 * acceleration, Rotation.from_rotvec(.5 * dt**2 * angular).as_matrix() @ R,
                v + dt * acceleration, w + dt * angular, P)


class Stage2Prediction(Prediction):
    CONTACT_STATES = ("OPEN", "POSSIBLE_CONTACT", "CONFIRMED_CONTACT", "CONTACT_UNCERTAIN", "CONTACT_LOST", "LATCHED")

    def __init__(self, plant, config, *, robust_capture, robust_post):
        super().__init__(plant, config, public=True)
        self.robust_capture = robust_capture
        self.robust_post = robust_post
        if robust_capture:
            self.estimator = LoadAidedEstimator(config, plant.model.site_pos[plant.goal].copy())
        self.packet = None
        self.load_age = np.nan
        self.force_bound = np.zeros(2)
        self.state = np.zeros(2, dtype=int)
        self.open_times = deque(maxlen=11)
        self.basic_contact = np.zeros(2, dtype=bool)
        self.constraint_data = None
        self.feedback_since = None
        self.constraint_weight = 0.
        self.elapsed_ns = 0

    def estimate(self, observation):
        estimate = super().estimate(observation)
        if not self.robust_post or not estimate.valid or not np.all(observation.latched):
            return estimate
        plant = self.plant
        packet = observation.telemetry
        if self.constraint_data is None:
            self.constraint_data = mujoco.MjData(plant.model)
            self.feedback_since = packet.time
        data = self.constraint_data
        data.qpos[plant.bq], data.qvel[plant.bv] = packet.base_pose, packet.base_velocity
        data.qpos[plant.qj], data.qvel[plant.vj] = packet.joint_position, packet.joint_velocity
        mujoco.mj_kinematics(plant.model, data)
        mujoco.mj_comPos(plant.model, data)
        positions, orientations, jacobians = map(np.array, zip(*(plant.site(data, site) for site in plant.tool)))
        goal_offsets = plant.model.site_pos[plant.goal]
        goal_axes = Rotation.from_quat(np.roll(plant.model.site_quat[plant.goal], -1, axis=1)).as_matrix()
        target_axes = orientations @ goal_axes.swapaxes(1, 2)
        arms = (target_axes @ goal_offsets[..., None])[..., 0]
        target_p = positions - arms
        twists = jacobians @ data.qvel
        target_v = twists[:, :3] - np.cross(twists[:, 3:], arms)
        discrepancy = np.linalg.norm(target_p[0] - target_p[1])
        angle_spread = Rotation.from_matrix(target_axes[0] @ target_axes[1].T).magnitude()
        agreement = min(1., .00005 / max(discrepancy, 1e-12), .001 / max(angle_spread, 1e-12))
        age = max(0., packet.time - self.feedback_since)
        self.constraint_weight = weight = .93 * min(1., (age + .002) / .012) * agreement
        d_rotation = Rotation.from_matrix(target_axes @ estimate.R.T).as_rotvec().mean(axis=0)
        # The encoders provide a closure observation. Retain the pose EKF
        # covariance and limit corrections because the physical weld is soft.
        return replace(estimate, p=estimate.p + weight * np.clip(target_p.mean(axis=0) - estimate.p, -.00015, .00015),
                       R=Rotation.from_rotvec(weight * np.clip(d_rotation, -.002, .002)).as_matrix() @ estimate.R,
                       v=estimate.v + weight * np.clip(target_v.mean(axis=0) - estimate.v, -.015, .015),
                       w=estimate.w + weight * np.clip(twists[:, 3:].mean(axis=0) - estimate.w, -.08, .08))

    def plausible_contact_geometry(self, data):
        """Pad and plate contacts in the private estimated scene."""
        pairs = [{int(pad), int(plate)} for pad, plate in zip(self.plant.pads, self.plant.plates)]
        candidates = [{int(contact.geom1), int(contact.geom2)}
                      for contact in data.contact if contact.efc_address >= 0]
        return np.array([pair in candidates for pair in pairs])

    def update(self, observation):
        started = perf_counter_ns()
        try:
            return self.prepare(observation)
        finally:
            self.elapsed_ns = perf_counter_ns() - started

    def prepare(self, observation):
        self.packet = observation
        self.load_age = observation.telemetry.time - observation.force_stamp_s
        if self.robust_capture:
            self.estimator.add_force(observation)
        control = super().update(observation)
        if control is None:
            return control
        data, ports, loads, mass = control
        if np.all(observation.latched):
            self.state.fill(5)
            self.basic_contact.fill(False)
            return control
        geometry = self.plausible_contact_geometry(data)
        gaps = np.array([port.target_R[:, 2] @ port.p_error for port in ports])
        speeds = np.array([port.target_R[:, 2] @ port.relative_twist[:3] for port in ports])
        self.basic_contact = ~observation.latched & (geometry | (observation.contact & (abs(gaps) <= .000035)))
        loads["contacts"] = self.basic_contact
        if not self.robust_capture:
            return control
        normal = loads["normal_N"]
        if observation.force_fresh:
            self.open_times.append(normal.copy())
        recent = np.array(self.open_times)
        rate = np.max(np.abs(np.diff(recent, axis=0)), axis=0) / self.plant.model.opt.timestep if len(recent) > 1 else 0.
        age_margin = np.maximum(3., rate) * max(0., self.load_age) if np.isfinite(self.load_age) else np.inf
        self.force_bound = np.full(2, observation.force_normal_uncertainty_N) + age_margin
        good_sample = observation.force_fresh and self.load_age <= .012 + 1e-9
        for i, port in enumerate(ports):
            gap, speed = gaps[i], speeds[i]
            recent_contact = self.state[i] in (1, 2, 3)
            plausible = geometry[i] or (abs(gap) <= .000020 and (recent_contact or observation.contact[i]))
            possible = good_sample and plausible and abs(speed) <= .003
            positive = normal[i] > self.force_bound[i]
            if observation.latched[i]:
                self.state[i] = 5
            elif possible and positive:
                self.state[i] = 2
            elif possible:
                self.state[i] = 1 if not recent_contact else 3
            else:
                self.state[i] = 4 if recent_contact else 0
        loads["contacts"] = np.isin(self.state, (1, 2, 3))
        loads["confirmed"] = self.state == 2
        loads["force_bound_N"] = self.force_bound
        return data, ports, loads, mass

    def bounds(self, ports):
        if not self.robust_capture or np.all(self.packet.latched):
            return super().bounds(ports)
        e = self.latest
        margins = []
        for port in ports:
            covariance = transport_covariance(e.covariance, port.target_p - e.p, e.w)
            margins.append([3. * np.sqrt(max(0., np.linalg.eigvalsh(covariance[i:i+3, i:i+3])[-1]))
                            for i in (0, 3, 6, 9)])
        return np.array(margins)

    def estimate_record(self):
        return dict(super().estimate_record(), stage2_force_age_s=self.load_age,
                    stage2_force_bound_N=self.force_bound, stage2_contact_state=self.state,
                    stage2_basic_contact=self.basic_contact, stage2_constraint_weight=self.constraint_weight,
                    stage2_estimate_ns=self.elapsed_ns)
