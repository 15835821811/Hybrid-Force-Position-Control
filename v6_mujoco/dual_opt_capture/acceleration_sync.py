"""Acceleration-level bilateral tracking with nominal soft-constraint response."""

import mujoco
import numpy as np
from scipy.optimize import LinearConstraint, minimize
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.dual_opt_capture.adapter import TWIST_SCALE
from v6_mujoco.mission_audit.physics import constraint_jacobian
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS, PREDICTED_LOAD

from .detumbling import load_utilization
from .motion_state import alignment_motion, left_jacobian, point_motion, quintic_state, transported_motion
from .plan import wrap_angle
from .synchronized import SynchronizedApproach, reference_record


def constraint_response(plant, data, mass, ports):
    """Local acceleration and bilateral load response with the nominal active set."""
    model = plant.model
    equality = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    quadratic = data.efc_state == mujoco.mjtConstraintState.mjCNSTRSTATE_QUADRATIC
    active = equality | quadratic
    # The registered model uses a pyramidal friction cone. Its local derivative
    # is the regularized linear response of its quadratic constraint rows.
    if np.any(data.efc_state == mujoco.mjtConstraintState.mjCNSTRSTATE_CONE):
        raise ValueError("Unsupported elliptic contact in the registered model")
    J = constraint_jacobian(model, data)[active]
    drive = np.eye(model.nv)[:, plant.vdrive]
    free, inverse_J = np.split(np.linalg.solve(mass, np.column_stack((drive, J.T))), [model.nu], axis=1)
    if not len(J):
        return free, np.zeros((12, model.nu))
    force = -np.linalg.solve(J @ inverse_J + np.diag(data.efc_R[active]), J @ free)
    response = free + inverse_J @ force

    ids = data.efc_id[active]
    weld_rows = equality[active]
    contact_rows = data.efc_type[active] >= int(mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS)
    port_responses = []
    for i, port in enumerate(ports):
        mask = weld_rows & (ids == plant.welds[i])
        for contact_id, contact in enumerate(data.contact):
            if {contact.geom1, contact.geom2} == {plant.pads[i], plant.plates[i]}:
                mask |= contact_rows & (ids == contact_id)
        ga = J[mask, :].T @ force[mask, :]
        port_responses.append(np.linalg.solve(port.target_J[:, plant.tv].T, ga[plant.tv]))
    return response, np.vstack(port_responses)


def joint_bounds(plant, data):
    """Acceleration bounds with one-step velocity and range braking margins."""
    dt = plant.model.opt.timestep
    q, dq = data.qpos[plant.qj], data.qvel[plant.vj]
    cap = 3.65
    lower_speed = -np.minimum(plant.speed, np.sqrt(2. * cap * np.maximum(0., q - plant.range[:, 0])))
    upper_speed = np.minimum(plant.speed, np.sqrt(2. * cap * np.maximum(0., plant.range[:, 1] - q)))
    return np.maximum(-cap, (lower_speed - dq) / dt), np.minimum(cap, (upper_speed - dq) / dt)


def constrained_increment(candidate, task, rhs, changes, acceleration, bounds, wrench_map, wrench, torque_bounds,
                          *, allow_retreat=False, extra_margin=None):
    """Reproject the primary acceleration objective when a local bound is active."""
    lower, upper = bounds
    lo, hi = torque_bounds

    def load_margin(delta):
        return PREDICTED_LOAD - load_utilization(wrench + wrench_map @ delta)

    def feasible(delta):
        acc = acceleration + changes @ delta
        return (np.all(np.isfinite(delta)) and np.all(delta >= lo - 1e-9) and np.all(delta <= hi + 1e-9)
                and np.all(acc >= lower - 1e-8) and np.all(acc <= upper + 1e-8)
                and np.all(load_margin(delta) >= -1e-9)
                and (extra_margin is None or np.all(extra_margin(delta) >= -1e-9)))

    if feasible(candidate):
        return candidate
    if np.any(lo > hi) or np.any(lower > upper):
        return None

    def objective(delta):
        residual = task @ delta - rhs
        change = delta - candidate
        return (.5 * (residual @ residual + 1e-5 * (change @ change)),
                task.T @ residual + 1e-5 * change)

    limits = [LinearConstraint(changes, lower - acceleration, upper - acceleration),
              dict(type="ineq", fun=load_margin)]
    if extra_margin is not None:
        limits.append(dict(type="ineq", fun=extra_margin))
    optimized = minimize(objective, np.clip(candidate, lo, hi), jac=True, method="SLSQP",
                         bounds=list(zip(lo, hi)),
                         constraints=limits,
                         options=dict(ftol=1e-11, maxiter=60))
    if optimized.success and feasible(optimized.x):
        return optimized.x
    if allow_retreat:
        for retreat in (np.clip(candidate, lo, hi), np.zeros_like(candidate)):
            if feasible(retreat):
                return retreat
    return None


def tracking_rows(tip, tip_J, reference, ref_J, gains):
    """Map a torque-induced acceleration change to TCP tracking in W."""
    ep = reference.position - tip.position
    ev = reference.twist[:3] - tip.twist[:3]
    Re = reference.rotation @ tip.rotation.T
    er = Rotation.from_matrix(Re).as_rotvec()
    tip_rate = Re @ tip.twist[3:]
    relative_rate = reference.twist[3:] - tip_rate
    J, _ = left_jacobian(er, np.zeros(3))
    rate = np.linalg.solve(J, relative_rate)
    _, Jdot = left_jacobian(er, rate)
    kp, kv, kr, kw = gains
    linear = reference.acceleration[:3] - tip.acceleration[:3] + kp * ep + kv * ev
    angular = (reference.acceleration[3:] - Re @ tip.acceleration[3:] + J @ (kr * er + kw * rate)
               - Jdot @ rate - np.cross(relative_rate, tip_rate))
    rows = np.vstack((tip_J[:3] - ref_J[:3], Re @ tip_J[3:] - ref_J[3:]))
    return rows, np.r_[linear, angular]


class AccelerationApproach(SynchronizedApproach):
    def __init__(self, plant, config, settings, motion_sync):
        super().__init__(plant, config, settings)
        self.motion_sync = motion_sync
        self.target_state = None
        self.gap_rate = np.zeros(2)
        self.shape_sample = None
        self.sync_clock = ConfirmationWindow(plant.model.opt.timestep, motion_sync.simultaneous_window_s)
        self.sync_admitted = False
        self.handoff_torque = None
        self.handoff_time = None
        self.last_safe_open_torque = None
        self.closed = None
        if motion_sync.method == "D":
            from .closed_chain_fps import UnifiedClosedChain
            self.closed = UnifiedClosedChain(self, motion_sync)

    @property
    def transition_enabled(self):
        return self.motion_sync.method != "B"

    def weld_readiness(self, data, ports, loads, margins=None, *, positive_force=False):
        ready = super().weld_readiness(data, ports, loads, margins, positive_force=positive_force)
        if self.transition_enabled and not self.sync_admitted:
            return [False] * len(ports)
        return ready

    def hold_transfer(self, data, ports, loads, M, response, relative, both_since):
        previous = data.ctrl.copy()
        if self.handoff_torque is None:
            self.handoff_torque = previous.copy()
            self.handoff_time = data.time
        nominal = super().command(data, ports, loads, M, response, relative, both_since)
        if nominal is None:
            return None
        weight, _, _ = quintic_state(data.time - self.handoff_time, self.motion_sync.transfer_s)
        target = (1. - weight) * self.handoff_torque + weight * nominal
        slope, wrench = constraint_response(self.plant, data, M, ports)
        plant = self.plant
        requested = target - previous
        slew = self.motion_sync.contact_slew_Nm_s * plant.model.opt.timestep
        increments = np.maximum(-slew, -plant.torque - previous), np.minimum(slew, plant.torque - previous)
        result = constrained_increment(np.clip(requested, *increments), np.eye(14), requested,
                                       slope[plant.vj], data.qacc[plant.vj], joint_bounds(plant, data),
                                       wrench, loads["wrench_W"].ravel(), increments, allow_retreat=True)
        return None if result is None else previous + result

    def port_motion(self, port, local_gap, local_rate, local_acceleration):
        center = self.target_state.center
        inverse = center.rotation.T
        goal = transported_motion(center, inverse @ (port.target_p - center.position), inverse @ port.target_R)
        offset = np.array([0., 0., -local_gap])
        reference = transported_motion(goal, offset, local_velocity=np.array([0., 0., -local_rate]),
                                       local_acceleration=np.array([0., 0., -local_acceleration]))
        J = port.target_J.copy()
        J[:3] -= skew(reference.position - goal.position) @ J[3:]
        return reference, J

    def reference(self, data, port, loads, i):
        cfg = self.settings
        if data.time < cfg.alignment_s:
            moving, J = self.port_motion(port, self.gap, 0., 0.)
            ref, ref_J = alignment_motion(self.home_position[i], self.home_rotation[i], moving, J,
                                          quintic_state(data.time, cfg.alignment_s))
            return ref, ref_J, self.gap, 0.

        dt = self.plant.model.opt.timestep
        s, ds, dds = quintic_state(data.time - cfg.alignment_s, cfg.approach_s)
        travel = self.gap - cfg.waiting_gap_m
        gap0, speed0, acceleration = self.gap - travel * s, travel * ds, -travel * dds
        contact = loads["contacts"][i]
        force = loads["normal_N"][i]
        relief = self.preload_relief(data.time, data.time, port, force)[2] if self.relief and contact else None
        normal = port.target_R[:, 2]
        compliance = self.compliance[i]
        normal_speed = speed0 + 22. * (normal @ port.p_error - gap0)
        gap, _, closure_rate, force_ref = compliance.update(
            data.time, dt, gap0, speed0 if not contact else normal_speed, port, contact, force, relief,
            bool(np.all(port.values() <= CAPTURE_LIMITS)))
        gap_rate = -closure_rate
        if contact or compliance.release_since is not None:
            # Sample the causal rate of the commanded admittance state.
            acceleration = np.clip((gap_rate - self.gap_rate[i]) / dt, -.0125, .0125)
        elif compliance.seek_since is not None:
            elapsed = data.time - compliance.seek_since
            acceleration -= cfg.waiting_gap_m * quintic_state(elapsed, cfg.seek_s)[2]
            acceleration -= cfg.seek_depth_m * quintic_state(elapsed - cfg.seek_s, cfg.seek_s)[2]
        self.gap_rate[i] = gap_rate
        ref, J = self.port_motion(port, gap, gap_rate, acceleration)
        return ref, J, gap, force_ref

    def secondary(self, data, response, primary, null, hard_rank, singular):
        plant = self.plant
        angles, J = self.arm_angles.kinematics(data)
        qdot = data.qvel[plant.vj]
        jdot_qdot = np.zeros(2) if self.shape_sample is None else (
            (J - self.shape_sample) @ qdot / plant.model.opt.timestep)
        self.shape_sample = J.copy()
        s, ds, dds = quintic_state(data.time, self.settings.terminal_s)
        offsets = np.asarray(self.settings.shape_offsets_rad)
        target, speed, accel = self.arm_angles.geometry_reference + s * offsets, ds * offsets, dds * offsets
        error = wrap_angle(target - angles)
        current = data.qacc + response @ primary
        A = J @ response[plant.vj] @ null
        desired = accel + 36. * error + 12. * (speed - J @ qdot) - jdot_qdot - J @ current[plant.vj]
        base = plant.bv[3:]
        base_rotation = data.xmat[plant.base].reshape(3, 3)
        base_angle = Rotation.from_matrix(base_rotation.T @ self.home_base_R).as_rotvec()
        base_weight = np.sqrt(self.settings.base_weight)
        B = base_weight * response[base] @ null
        b = base_weight * (2. * base_angle - 3. * data.qvel[base] - current[base])
        spectrum = np.full(12, np.nan)
        spectrum[:len(singular)] = singular
        self.diagnostics.update(shape_rank=hard_rank, shape_singular_values=spectrum,
                                shape_ref_rate_rad_s=speed, shape_tracking_error_rad=error,
                                sync_shape_authority_rank=int(np.linalg.matrix_rank(A, tol=1e-6)) if A.size else 0,
                                sync_shape_jdot_qdot_rad_s2=jdot_qdot)
        return null @ np.linalg.lstsq(np.vstack((A, B, .03 * np.eye(null.shape[1]))),
                                     np.r_[desired, b, np.zeros(null.shape[1])], rcond=None)[0]

    def command(self, data, ports, loads, M, response, relative, both_since):
        if both_since is not None:
            if self.closed is not None:
                return self.closed.command(data, ports, loads, M, relative)
            if self.transition_enabled:
                return self.hold_transfer(data, ports, loads, M, response, relative, both_since)
            return super().command(data, ports, loads, M, response, relative, both_since)
        plant = self.plant
        self.diagnostics = reference_record()
        self.diagnostics["sync_reference_acceleration_W"] = np.full((2, 6), np.nan)
        response, wrench = constraint_response(plant, data, M, ports)
        jacobians, rhs = [], []
        synchronized = True
        for i, port in enumerate(ports):
            p, R, J = plant.site(data, plant.tool[i])
            body = plant.model.site_bodyid[plant.tool[i]]
            tip = point_motion(plant.model, data, body, p, R, J)
            goal, _ = self.port_motion(port, 0., 0., 0.)
            acceleration_error = np.linalg.norm((tip.acceleration - goal.acceleration).reshape(2, 3), axis=1)
            synchronized &= (np.all(port.values() <= CAPTURE_LIMITS)
                             and np.linalg.norm(port.p_error) <= self.motion_sync.interface_distance_m
                             and acceleration_error[0] <= self.motion_sync.linear_acceleration_limit_m_s2
                             and acceleration_error[1] <= self.motion_sync.angular_acceleration_limit_rad_s2)
            open_port = not data.eq_active[plant.welds[i]]
            if open_port:
                ref, reference_J, gap, force_ref = self.reference(data, port, loads, i)
            else:
                ref, reference_J = self.port_motion(port, 0., 0., 0.)
                gap = force_ref = 0.
            rows, target = tracking_rows(tip, J, ref, reference_J, self.motion_sync.gains)
            jacobians.append(TWIST_SCALE[:, None] * rows)
            rhs.append(TWIST_SCALE * target)
            d = self.diagnostics
            d["sync_reference_position_W"][i], d["sync_reference_rotation_W"][i] = ref.position, ref.rotation
            d["sync_reference_twist_W"][i], d["sync_reference_acceleration_W"][i] = ref.twist, ref.acceleration
            d["sync_normal_reference_N"][i], d["sync_normal_gap_reference_m"][i] = force_ref, gap
        if not np.any(data.eq_active[plant.welds]):
            self.sync_admitted |= self.sync_clock.update(data.time, synchronized)
        task = np.vstack(jacobians) @ response
        rhs = np.concatenate(rhs)
        U, singular, V = np.linalg.svd(task, full_matrices=True)
        rank = int(np.count_nonzero(singular > self.motion_sync.rank_tolerance))
        loaded = np.any(loads["contacts"]) or np.any(data.eq_active[plant.welds])
        damping = self.motion_sync.contact_damping if loaded else self.motion_sync.damping
        primary = V[:len(singular)].T @ ((singular / (singular**2 + damping**2)) * (U.T @ rhs))
        delta = self.secondary(data, response, primary, V[rank:].T, rank, singular)
        cap = .25
        if loaded:
            cap = .5 * self.motion_sync.contact_slew_Nm_s * plant.model.opt.timestep
        delta *= min(1., cap / max(1e-12, np.max(abs(delta))))
        candidate = primary + delta
        bounds = joint_bounds(plant, data)
        torque_bounds = -plant.torque - data.ctrl, plant.torque - data.ctrl
        if loaded:
            step = self.motion_sync.contact_slew_Nm_s * plant.model.opt.timestep
            torque_bounds = np.maximum(-step, torque_bounds[0]), np.minimum(step, torque_bounds[1])
        increment = constrained_increment(candidate, task, rhs, response[plant.vj], data.qacc[plant.vj], bounds,
                                          wrench, loads["wrench_W"].ravel(), torque_bounds,
                                          allow_retreat=self.transition_enabled)
        self.diagnostics["sync_acceleration_residual"] = np.full(12, np.nan) if increment is None else task @ increment - rhs
        self.last_safe_open_torque = None if increment is None else data.ctrl + increment
        return self.last_safe_open_torque
