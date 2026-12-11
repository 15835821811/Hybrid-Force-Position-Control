"""Common approach and force–position–shape control on the public state estimate."""

from dataclasses import dataclass
from math import isfinite

from .adapter import Step2Adapter, TWIST_SCALE
from .plan import quintic, wrap_angle

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.control import damped_inverse
from v6_mujoco.dual_chain.dynamics import free_base_joint_map, single_weld_joint_map
from v6_mujoco.symmetric_dual.policy import HomeApproachController, Phase


@dataclass(frozen=True)
class FusionSettings:
    alignment_s: float = 2.
    approach_s: float = 1.7
    base_weight: float = .10
    single_lock_energy_weight: float = 0.

    def __post_init__(self):
        if (self.alignment_s != 2. or not isfinite(self.approach_s)
                or not 0. < self.approach_s <= 4.):
            raise ValueError("Invalid common alignment or approach duration")
        if not isfinite(self.base_weight) or not 0. <= self.base_weight <= 1.:
            raise ValueError("Invalid dimensionless base rate weight")
        if not isfinite(self.single_lock_energy_weight) or not 0. <= self.single_lock_energy_weight <= 1.:
            raise ValueError("Invalid single-lock kinetic-energy weight")


class FusionApproach(HomeApproachController):
    def __init__(self, plant, config, settings):
        super().__init__(plant, config["gap_m"], shape_coordinate="geometric",
                         approach_start_s=settings.alignment_s, approach_seconds=settings.approach_s,
                         first_port=None, port_stagger_s=0., initial_joints=plant.data.qpos[plant.qj])
        self.settings = settings
        self.relief = config["relief"] if config["enable_second_latch_preload_relief"] else None
        self.home_base_R = plant.data.xmat[plant.base].reshape(3, 3).copy()
        self.open_ports = np.arange(2)
        self.single_since = None
        self.relief_start = [None, None]
        self.normal_references = {}
        self.diagnostics = {}

    def task_velocity_map(self, data, ports, M):
        plant = self.plant
        self.open_ports = np.flatnonzero(~data.eq_active[plant.welds].astype(bool))
        self.weld = np.empty((0, plant.model.nv))
        if len(self.open_ports) == 2:
            Q = free_base_joint_map(plant, M)
        elif len(self.open_ports) == 1:
            Q, self.weld = single_weld_joint_map(plant, data, M)
            if self.single_since is None:
                self.single_since = data.time
        else:
            raise RuntimeError("Approach velocity requested after double lock")
        J = np.vstack([ports[i].relative_J for i in self.open_ports])
        # At the measured joint speed this affine map reproduces the current
        # twist, including momentum exchange and any measured soft-weld drift.
        velocity_offset = data.qvel - Q @ data.qvel[plant.vj]
        self.Q, self.velocity_offset = Q, velocity_offset
        self.mass = M
        return J @ Q, J @ velocity_offset

    def desired_velocity(self, data, ports, loads, M):
        self.normal_references = {}
        active = data.eq_active[self.plant.welds].astype(bool)
        contacts = loads["contacts"]
        # Both preloaded interfaces can react when the first weld engages.
        # Relieve each during confirmation, then keep only the open one compliant.
        if self.relief is not None and (np.all(contacts) or np.any(active)):
            for i in np.flatnonzero(contacts & ~active):
                if self.relief_start[i] is None:
                    self.relief_start[i] = self.confirmation[i].start
                since = self.relief_start[i]
                if since is not None:
                    self.normal_references[i] = self.preload_relief(
                        data.time, since, ports[i], loads["normal_N"][i])
        for i in np.flatnonzero(~contacts | active):
            self.relief_start[i] = None
        return super().desired_velocity(data, ports, loads, M)

    def preload_relief(self, time, since, port, force):
        """The Step 2 preload-relief law for one unlatched interface."""
        settings = self.relief
        normal = port.target_R[:, 2]
        gap = float(normal @ port.p_error)
        speed = float(normal @ port.relative_twist[:3])
        authority = quintic(float(np.clip((time - since) / settings["ramp_s"], 0., 1.)))
        guard = settings["low_force_guard_N"]
        ratio = (force - guard) / (settings["full_authority_force_N"] - guard)
        authority *= quintic(float(np.clip(ratio, 0., 1.)))
        velocity = settings["normal_position_gain_per_s"] * (gap - settings["normal_gap_reference_m"])
        velocity -= settings["normal_velocity_damping"] * speed
        limit = settings["normal_speed_limit_m_s"]
        return normal, authority, float(np.clip(velocity, -limit, limit))

    def joint_velocity(self, data, G, drift, desired):
        desired = desired.reshape(2, 6).copy()
        for i, (normal, authority, velocity) in self.normal_references.items():
            linear = desired[i, :3]
            linear += authority * (velocity - normal @ linear) * normal
        desired = desired[self.open_ports].ravel()

        self.twist_scale = np.tile(TWIST_SCALE, len(self.open_ports))
        task = self.twist_scale[:, None] * G
        self.task = task
        self.requested_twist = self.twist_scale * (desired - drift)
        authority = 1.
        anchor = np.zeros(14)
        if self.single_since is not None:
            # The newly unconstrained velocity components may already be
            # moving. Start from the measured joint velocity to avoid an
            # impulsive braking request on the arm bearing the new weld.
            authority = quintic(float(np.clip((data.time - self.single_since) / .24, 0., 1.)))
            anchor = (1. - authority) * data.qvel[self.plant.vj]
        primary = anchor + damped_inverse(G, .001) @ (desired - drift - G @ anchor)
        speed = self.plant.speed
        bounded_primary = np.clip(primary, -speed, speed)
        _, singular, right = np.linalg.svd(task, full_matrices=True)
        rank = np.count_nonzero(singular > max(task.shape) * np.finfo(float).eps * singular[0])
        self.last_rank = int(rank)
        Z = right[rank:].T

        angles, shape_J = self.arm_angles.kinematics(data)
        shape_reference, feedforward = self.shape_reference(data.time)
        shape_error = wrap_angle(shape_reference - angles)
        shape_rate = feedforward + 2. * shape_error
        base_rows = self.plant.bv[3:]
        base_R = data.xmat[self.plant.base].reshape(3, 3)
        desired_base_rate = Rotation.from_matrix(base_R.T @ self.home_base_R).as_rotvec()
        Jb, base_drift = self.Q[base_rows], self.velocity_offset[base_rows]
        # Normalize the base and geometric-arm rates by 0.02 and 0.1 rad/s.
        base_scale = np.sqrt(self.settings.base_weight) / .02
        shape_scale = 1. / .1
        objective = np.vstack((base_scale * (Jb @ Z), shape_scale * (shape_J @ Z),
                               .2 * np.eye(Z.shape[1])))
        targets = np.r_[base_scale * (desired_base_rate - base_drift - Jb @ bounded_primary),
                        shape_scale * (shape_rate - shape_J @ bounded_primary), np.zeros(Z.shape[1])]
        if self.single_since is not None and self.settings.single_lock_energy_weight > 0.:
            # At constant total momentum the rigid component is fixed. The
            # kinetic metric therefore penalizes internal motion in this tangent.
            energy_scale = np.sqrt(self.settings.single_lock_energy_weight / (2. * .01))
            mass_factor = energy_scale * np.linalg.cholesky(self.mass).T
            objective = np.vstack((objective, mass_factor @ self.Q @ Z))
            targets = np.r_[targets, -mass_factor @ (self.velocity_offset + self.Q @ bounded_primary)]
        delta = authority * (Z @ np.linalg.lstsq(objective, targets, rcond=None)[0])
        bound = np.where(delta > 0., speed - bounded_primary, speed + bounded_primary)
        usable = np.abs(delta) > 1e-14
        scale = min(1., .25 / max(np.max(abs(delta)), 1e-14))
        if np.any(usable):
            scale = min(scale, float(np.min(bound[usable] / abs(delta[usable]))))
        delta *= scale
        spectrum = np.full(12, np.nan)
        spectrum[:len(singular)] = singular
        self.diagnostics.update(
            shape_rank=int(rank), shape_singular_values=spectrum, shape_scale=scale,
            shape_task_residual_m_s=float(np.linalg.norm(task @ delta)),
            shape_primary_residual_m_s=float(np.linalg.norm(task @ (bounded_primary - primary))),
            shape_weld_residual_si=float(np.linalg.norm(self.weld @ self.Q @ delta)),
            shape_ref_rate_rad_s=shape_rate, shape_tracking_error_rad=shape_error,
        )
        return bounded_primary + delta

    def shape_reference(self, time):
        return self.arm_angles.geometry_reference, 0.

    def command(self, data, ports, loads, M, response, relative, both_since):
        self.diagnostics = {}
        command = super().command(data, ports, loads, M, response, relative, both_since)
        if command is not None and both_since is None:
            # Local response at the torque actually returned by the safety projection.
            next_velocity = data.qvel + self.plant.model.opt.timestep * (
                data.qacc + response @ (command - data.ctrl))
            self.diagnostics.update(
                projected_task_residual_m_s=float(np.linalg.norm(
                    self.task @ next_velocity[self.plant.vj] - self.requested_twist)),
                projected_weld_twist_si=float(np.linalg.norm(self.weld @ next_velocity)),
            )
        return command


class FusionAdapter(Step2Adapter):
    approach_type = FusionApproach

    def __init__(self, plan, config, settings):
        super().__init__(plan, config)
        self.settings = settings

    def create_approach(self, plant, config):
        return self.approach_type(plant, config, self.settings)

    def policy_factory(self, xml, home, ignored):
        settings = self.settings
        create_approach = self.create_approach

        class FusionPolicy(self.policy_type):
            def __init__(self, content, joints, config):
                super().__init__(content, joints, config)
                self.app = create_approach(self.plant, config)

            def latch_candidates(self, data, ports, loads):
                ready = self.app.weld_readiness(data, ports, loads, self.capture_margins, positive_force=True)
                return tuple(i for i, eligible in enumerate(ready) if eligible)

            def phase(self, observation, observed):
                locked = np.count_nonzero(observation.latched)
                if locked == 2:
                    return Phase.RELATIVE_HOLD if self.app.q_hold is not None else Phase.LOAD_BALANCE
                if locked == 1:
                    return Phase.SECOND_CONTACT if np.any(observation.contact & ~observation.latched) else Phase.FIRST_LATCH
                if np.any(observation.contact):
                    return Phase.FIRST_CONTACT
                return (Phase.APPROACH if observation.telemetry.time < settings.alignment_s + .8 * settings.approach_s
                        else Phase.DUAL_SYNC)

        return self.timed_policy(FusionPolicy, xml, home)

    def extra_record(self, policy, plant, loads_left, decided):
        record = super().extra_record(policy, plant, loads_left, decided)
        record.update(projected_task_residual_m_s=np.nan, projected_weld_twist_si=np.nan)
        if decided and policy.both_since is None and policy.prediction.latest.valid:
            record.update(policy.app.diagnostics)
        return record
