"""Moving-interface references and progressive contact on the joint fusion map."""

from dataclasses import dataclass
from math import expm1, isfinite

import numpy as np

from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.physics import transport_velocity

from .detumbling import ClosedChainBraking, detumble_record
from .fusion import FusionAdapter, FusionApproach, FusionSettings
from .plan import quintic


def smooth_reference(time, duration):
    s = float(np.clip(time / duration, 0., 1.))
    return quintic(s), 30. * s**2 * (1. - s)**2 / duration


@dataclass(frozen=True)
class OptimalSettings(FusionSettings):
    single_lock_energy_weight: float = 1.
    shape_offsets_rad: tuple = (0., 0.)
    preload_N: float = .24
    preload_ramp_s: float = .12
    normal_mass_kg: float = 5.
    normal_damping_Ns_m: float = 1000.
    normal_stiffness_N_m: float = 1200.
    normal_speed_m_s: float = .0009
    compliance_m: float = .000075
    waiting_gap_m: float = .00008
    seek_depth_m: float = .000055
    seek_s: float = .24
    detumble: bool = False
    detumble_ramp_s: float = .4
    linear_damping_Ns_m: float = 24.
    angular_damping_Nms: float = .7
    torque_slew_Nm_s: float = 8.

    def __post_init__(self):
        super().__post_init__()
        offsets = tuple(self.shape_offsets_rad)
        if len(offsets) != 2 or any(not isfinite(x) or abs(x) > self.shape_coefficient_limit for x in offsets):
            raise ValueError("Expected two terminal shape offsets within ±0.15 rad")
        object.__setattr__(self, "shape_offsets_rad", offsets)
        positive = (self.preload_N, self.preload_ramp_s, self.normal_mass_kg, self.normal_damping_Ns_m,
                    self.normal_speed_m_s, self.compliance_m, self.waiting_gap_m, self.seek_depth_m, self.seek_s,
                    self.detumble_ramp_s, self.torque_slew_Nm_s)
        nonnegative = (self.normal_stiffness_N_m, self.linear_damping_Ns_m, self.angular_damping_Nms)
        if any(not isfinite(x) or x <= 0. for x in positive) or any(
            not isfinite(x) or x < 0. for x in nonnegative
        ) or (self.preload_N > .5 or self.waiting_gap_m >= CAPTURE_LIMITS[0]
              or type(self.detumble) is not bool):
            raise ValueError("Invalid preload or detumbling settings")

    shape_coefficient_limit = .15

    def validate_timing(self):
        super().validate_timing()
        if not 3.5 <= self.terminal_s <= 4.:
            raise ValueError("Common reference endpoint outside [3.5, 4.0] s")

    def port_terminal_s(self, port):
        return self.terminal_s

    def port_approach_s(self, port):
        return self.approach_s

    def shape_motion(self, time):
        scale, rate = smooth_reference(time, self.terminal_s)
        offsets = np.asarray(self.shape_offsets_rad)
        return scale * offsets, rate * offsets

    @property
    def terminal_s(self):
        return self.alignment_s + self.approach_s


def offset_motion(position, rotation, twist, gap, gap_rate):
    """Tool standoff and its world twist, expressed at the tool reference point."""
    normal = rotation[:, 2]
    offset = -gap * normal
    velocity = transport_velocity(twist[:3], twist[3:], offset) - gap_rate * normal
    return position + offset, np.r_[velocity, twist[3:]]


class NormalCompliance:
    """One scalar position-type admittance with bounded stroke and speed."""

    def __init__(self, settings, terminal_s=None):
        self.settings = settings
        self.terminal_s = settings.terminal_s if terminal_s is None else terminal_s
        self.seek_since = self.contact_since = self.release_since = None
        self.gap = self.speed = self.displacement = self.velocity = 0.
        self.release_gap = self.release_speed = self.release_displacement = 0.

    def update(self, time, dt, approach_gap, approach_speed, port, contact, force, relief, sync_ready):
        cfg = self.settings
        normal = port.target_R[:, 2]
        measured_gap = float(normal @ port.p_error)
        measured_speed = float(normal @ port.relative_twist[:3])
        if contact:
            if self.contact_since is None:
                self.contact_since = time
                self.release_since = None
                self.initial_gap = measured_gap
                self.velocity = float(np.clip(measured_speed, -cfg.normal_speed_m_s, cfg.normal_speed_m_s))
                self.displacement = 0.
            ramp, _ = smooth_reference(time - self.contact_since, cfg.preload_ramp_s)
            force_reference = ramp * cfg.preload_N
            equilibrium = ((force_reference - force - cfg.normal_stiffness_N_m * self.displacement)
                           / cfg.normal_damping_Ns_m)
            gain = -expm1(-dt * cfg.normal_damping_Ns_m / cfg.normal_mass_kg)
            limit = cfg.normal_speed_m_s
            self.velocity = float(np.clip(self.velocity + gain * (equilibrium - self.velocity), -limit, limit))
            lower = max(-cfg.compliance_m, self.initial_gap - cfg.compliance_m)
            upper = min(cfg.compliance_m, self.initial_gap + cfg.compliance_m)
            # A valid contact can arise on a tilted edge before the TCP crosses its plane.
            # Limit movement about the contact datum, including that case.
            lower, upper = min(lower, 0.), max(upper, 0.)
            previous = self.displacement
            self.displacement = float(np.clip(previous + dt * self.velocity, lower, upper))
            self.velocity = (self.displacement - previous) / dt
            self.gap = self.initial_gap - self.displacement
            admittance_speed = np.clip(self.velocity + 22. * (measured_gap - self.gap), -limit, limit)
            # High measured loads use the inherited unloading direction with smoothly
            # increasing authority. The finite preload uses the same normal channel.
            if relief is not None:
                relief_weight, _ = smooth_reference(force - .8, .7)
                admittance_speed = (1. - relief_weight) * admittance_speed + relief_weight * relief
            authority, _ = smooth_reference(time - self.contact_since, .012)
            self.speed = float((1. - authority) * np.clip(approach_speed, -limit, limit)
                               + authority * admittance_speed)
            return self.gap, self.speed, self.velocity, force_reference

        if self.contact_since is not None:
            self.contact_since = None
            self.release_since = time
            self.release_gap, self.release_speed = self.gap, self.speed
            self.release_displacement = self.displacement
        if time >= self.terminal_s and self.seek_since is None and sync_ready:
            self.seek_since = time
        if self.seek_since is not None:
            seek, rate = smooth_reference(time - self.seek_since, cfg.seek_s)
            preload, preload_rate = smooth_reference(time - self.seek_since - cfg.seek_s, cfg.seek_s)
            approach_gap -= cfg.waiting_gap_m * seek + cfg.seek_depth_m * preload
            approach_speed += cfg.waiting_gap_m * rate + cfg.seek_depth_m * preload_rate
        tracking_speed = 22. * (measured_gap - approach_gap) + approach_speed
        if time >= self.terminal_s:
            tracking_speed = float(np.clip(tracking_speed, -cfg.normal_speed_m_s, cfg.normal_speed_m_s))
        gap, speed = approach_gap, tracking_speed
        reference_speed = approach_speed
        if self.release_since is not None:
            blend, rate = smooth_reference(time - self.release_since, cfg.preload_ramp_s / 2.)
            gap = (1. - blend) * self.release_gap + blend * approach_gap
            speed = (1. - blend) * self.release_speed + blend * tracking_speed
            reference_speed = blend * approach_speed + rate * (self.release_gap - approach_gap)
            self.displacement = (1. - blend) * self.release_displacement
            if blend == 1.:
                self.release_since = None
        self.gap, self.speed = gap, float(speed)
        return gap, self.speed, reference_speed, 0.


class SynchronizedApproach(FusionApproach):
    def __init__(self, plant, config, settings):
        super().__init__(plant, config, settings)
        self.compliance = [NormalCompliance(settings, settings.port_terminal_s(i)) for i in range(len(plant.tool))]
        self.braking = ClosedChainBraking(settings)

    def command(self, data, ports, loads, M, response, relative, both_since):
        common = super().command(data, ports, loads, M, response, relative, both_since)
        if both_since is None or common is None:
            return common
        return self.braking.command(self.plant, data, ports, loads, M, common, self.q_hold is not None)

    def shape_reference(self, time):
        offset, rate = self.settings.shape_motion(time)
        return self.arm_angles.geometry_reference + offset, rate

    def desired_velocity(self, data, ports, loads, M):
        if data.time < self.approach_start_s:
            return super().desired_velocity(data, ports, loads, M)

        travel = self.gap - self.settings.waiting_gap_m
        dt = self.plant.model.opt.timestep
        G, drift = self.task_velocity_map(data, ports, M)
        desired = np.zeros((2, 6))
        recorded = reference_record()
        for i in self.open_ports:
            progress, rate = smooth_reference(data.time - self.approach_start_s, self.settings.port_approach_s(i))
            gap0, speed0 = self.gap - travel * progress, travel * rate
            port = ports[i]
            twist = port.target_J @ data.qvel
            n = port.target_R[:, 2]
            measured_gap = float(n @ port.p_error)
            approach_speed = 22. * (measured_gap - gap0) + speed0
            relief = None
            if self.relief is not None and loads["contacts"][i]:
                _, _, relief = self.preload_relief(data.time, data.time, port, loads["normal_N"][i])
            gap, normal_speed, closure_rate, force = self.compliance[i].update(
                data.time, dt, gap0, speed0 if not loads["contacts"][i] else approach_speed,
                port, loads["contacts"][i], loads["normal_N"][i], relief,
                bool(np.all(port.values() <= CAPTURE_LIMITS)),
            )
            position, ref_twist = offset_motion(port.target_p, port.target_R, twist, gap, -closure_rate)
            transport = ref_twist[:3] - twist[:3] - closure_rate * n
            linear = 22. * (port.p_error - measured_gap * n) + normal_speed * n + transport
            desired[i] = np.r_[linear, 18. * port.r_error]
            recorded["sync_reference_position_W"][i] = position
            recorded["sync_reference_rotation_W"][i] = port.target_R
            recorded["sync_reference_twist_W"][i] = ref_twist
            recorded["sync_requested_twist_rel_W"][i] = desired[i]
            recorded["sync_normal_reference_N"][i] = force
            recorded["sync_normal_gap_reference_m"][i] = gap
            recorded["sync_admittance_displacement_m"][i] = self.compliance[i].displacement
        self.diagnostics.update(recorded)
        return self.joint_velocity(data, G, drift, desired.ravel())

    def alignment_motion(self, data, ports):
        position, attitude, velocity, omega, twist = super().alignment_motion(data, ports)
        reference = reference_record()
        reference.update(sync_reference_position_W=position, sync_reference_rotation_W=attitude,
                         sync_reference_twist_W=np.column_stack((velocity, omega)))
        self.diagnostics.update(reference)
        return position, attitude, velocity, omega, twist


def reference_record():
    return dict(sync_reference_position_W=np.full((2, 3), np.nan),
                sync_reference_rotation_W=np.full((2, 3, 3), np.nan),
                sync_reference_twist_W=np.full((2, 6), np.nan),
                sync_requested_twist_rel_W=np.full((2, 6), np.nan),
                sync_normal_reference_N=np.full(2, np.nan),
                sync_normal_gap_reference_m=np.full(2, np.nan),
                sync_admittance_displacement_m=np.full(2, np.nan))


class OptimalAdapter(FusionAdapter):
    approach_type = SynchronizedApproach

    def extra_record(self, policy, plant, loads_left, decided):
        record = reference_record()
        record.update(super().extra_record(policy, plant, loads_left, decided))
        if decided and policy.both_since is None and policy.prediction.latest.valid:
            record["arm_shape_reference_rad"] = policy.app.shape_reference(plant.data.time)[0]
        if decided and policy.both_since is not None and policy.prediction.latest.valid:
            record.update(policy.app.braking.diagnostics)
        else:
            record.update(detumble_record())
        for label, sites in (("tip", plant.tool), ("goal", plant.goal)):
            position, rotation, jacobian = map(np.array, zip(*(plant.site(plant.data, site) for site in sites)))
            record.update({f"{label}_position_W": position, f"{label}_rotation_W": rotation,
                           f"{label}_twist_W": jacobian @ plant.data.qvel})
        record["target_com_W"] = plant.data.xipos[plant.target]
        return record
