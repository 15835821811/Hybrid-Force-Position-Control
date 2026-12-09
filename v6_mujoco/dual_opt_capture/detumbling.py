"""Momentum-compatible supplemental braking via the two active soft welds."""

import mujoco
import numpy as np
from scipy.optimize import LinearConstraint, minimize

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.dual_chain.allocation import wrench_response
from v6_mujoco.dual_chain.dynamics import closed_response, grasp_block
from v6_mujoco.mission_audit.physics import point_jacobian, transport_velocity
from v6_mujoco.symmetric_dual.contract import LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT, PREDICTED_LOAD

from .plan import quintic


WRENCH_SCALE = np.repeat([1. / 50., 1. / 2.], 3)


def locked_motion(plant, data, mass):
    """Project estimated generalized velocity onto the rigid velocity field at the COM."""
    center = data.subtree_com[0]
    rigid = np.zeros((plant.model.nv, 6))
    for body, indices in ((plant.base, plant.bv), (plant.target, plant.tv)):
        rigid[indices[:3], :3] = np.eye(3)
        rigid[indices[:3], 3:] = -skew(data.xpos[body] - center)
        rigid[indices[3:], 3:] = data.xmat[body].reshape(3, 3).T
    projection = mass @ rigid
    momentum = projection.T @ data.qvel
    locked_inertia = rigid[:, 3:].T @ projection[:, 3:]
    omega = np.linalg.solve(locked_inertia, momentum[3:])
    v_center = momentum[:3] / np.sum(plant.model.body_mass)
    target = data.xipos[plant.target]
    v = transport_velocity(v_center, omega, target - center)
    target_twist = point_jacobian(plant.model, data, plant.target, target) @ data.qvel
    return np.r_[v, omega], target_twist - np.r_[v, omega]


def load_utilization(wrenches):
    wrenches = np.asarray(wrenches).reshape(2, 6)
    return np.linalg.norm(wrenches[:, :3], axis=1) / 50. + np.linalg.norm(wrenches[:, 3:], axis=1) / 2.


def nominal_weld_response(plant, data, mass, ports):
    """Local torque derivative and zero-increment wrench on the target at each interface."""
    if data.nefc != 12 or np.any(data.efc_type != int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)):
        raise ValueError("A response is supported for the two active soft welds")
    acceleration, derivative, jacobian, ids = closed_response(plant, data, mass)
    if not np.array_equal(np.sort(ids), np.repeat(np.sort(plant.welds), 6)):
        raise ValueError("The twelve equality rows must belong to the two interface welds")
    inertia = jacobian @ np.linalg.solve(mass, jacobian.T) + np.diag(data.efc_R)
    if not np.all(np.isfinite(inertia)) or np.linalg.cond(inertia) > 1.e8:
        raise ValueError("Ill-conditioned soft-weld load response")
    # Equality rows of the regularized constraint solve. The nominal model
    # ran forward at the packet's actuator command before the measurement update.
    force = np.linalg.solve(inertia, data.efc_aref - jacobian @ data.qacc_smooth)
    lifted = wrench_response(plant, ports, np.column_stack((derivative, force)), jacobian, ids)
    return acceleration, lifted[:, :-1], lifted[:, -1]


def detumble_record():
    return dict(detumble_beta=0., detumble_status=0, detumble_common_torque_Nm=np.full(14, np.nan),
                detumble_torque_increment_Nm=np.zeros(14), detumble_power_increment_W=0.,
                detumble_desired_wrench_W=np.zeros(6), detumble_predicted_increment_W=np.zeros(6),
                detumble_wrench_residual_W=np.full(6, np.nan),
                detumble_port_wrench_base_W=np.full((2, 6), np.nan),
                detumble_port_wrench_predicted_W=np.full((2, 6), np.nan),
                detumble_port_wrench_feedback_W=np.full((2, 6), np.nan),
                detumble_predicted_rho=np.full(2, np.nan), detumble_corotation_twist_W=np.full(6, np.nan),
                detumble_target_error_W=np.full(6, np.nan))


class ClosedChainBraking:
    def __init__(self, settings):
        self.settings = settings
        self.level = 0.
        self.previous = np.zeros(14)
        self.diagnostics = detumble_record()

    def command(self, plant, data, ports, loads, mass, common, holding):
        cfg = self.settings
        dt = plant.model.opt.timestep
        diagnostics = self.diagnostics = detumble_record()
        diagnostics["detumble_common_torque_Nm"] = common.copy()
        if not cfg.detumble or (holding and self.level == 0. and not np.any(self.previous)):
            return common

        step = cfg.torque_slew_Nm_s * dt
        posture_ok = all(np.linalg.norm(port.p_error) <= LOAD_POSITION_LIMIT and
                         np.linalg.norm(port.r_error) <= LOAD_ROTATION_LIMIT for port in ports)
        try:
            acceleration, wrench, nominal = nominal_weld_response(plant, data, mass, ports)
            corotation, error = locked_motion(plant, data, mass)
            candidate = self.allocate(plant, data, ports, loads, common, acceleration, wrench, nominal,
                                      corotation, error, step, holding, posture_ok)
        except (np.linalg.LinAlgError, ValueError):
            candidate = None
            diagnostics["detumble_status"] = 3

        valid = candidate is not None and diagnostics["detumble_status"] != 4
        advance = valid and not holding
        self.level = float(np.clip(self.level + (1. if advance else -1.) * dt / cfg.detumble_ramp_s, 0., 1.))
        if candidate is None:
            # A verified base command has priority if the estimated model or
            # measurements cannot certify an additive torque this tick.
            candidate = np.zeros_like(common)
        self.previous = candidate
        diagnostics["detumble_torque_increment_Nm"] = candidate.copy()
        diagnostics["detumble_power_increment_W"] = float(candidate @ data.qvel[plant.vj])
        return common + candidate

    def allocate(self, plant, data, ports, loads, common, acceleration, wrench, nominal,
                 corotation, error, step, holding, posture_ok):
        cfg = self.settings
        diagnostics = self.diagnostics
        dt = plant.model.opt.timestep
        beta = quintic(self.level)
        desired = -beta * np.repeat([cfg.linear_damping_Ns_m, cfg.angular_damping_Nms], 3) * error
        grasp = np.hstack([grasp_block(port.target_p - data.xipos[plant.target]) for port in ports])
        net = grasp @ wrench
        # Observe the existing force sensor datum. Limit its innovation before
        # feeding it back into the nominal incremental tracking problem.
        observed = loads["wrench_W"].ravel()
        innovation_cap = np.tile(np.repeat([.12, .008], 3), 2)
        feedback = np.clip(.12 * (observed - nominal), -innovation_cap, innovation_cap)
        shifted = common - data.ctrl
        model_base = nominal + wrench @ shifted
        sensor_base = observed + wrench @ shifted
        baseline = model_base + feedback
        diagnostics.update(detumble_beta=beta, detumble_desired_wrench_W=desired,
                           detumble_corotation_twist_W=corotation, detumble_target_error_W=error,
                           detumble_port_wrench_base_W=baseline.reshape(2, 6),
                           detumble_port_wrench_feedback_W=feedback.reshape(2, 6))
        vj = plant.vj
        q, dq = data.qpos[plant.qj], data.qvel[vj]
        rows = acceleration[vj]
        base_acceleration = data.qacc + acceleration @ shifted
        lower_speed = -np.minimum(plant.speed, np.sqrt(2. * 3.65 * np.maximum(0., q - plant.range[:, 0])))
        upper_speed = np.minimum(plant.speed, np.sqrt(2. * 3.65 * np.maximum(0., plant.range[:, 1] - q)))
        lower = np.maximum(-3.65, (lower_speed - dq) / dt) - base_acceleration[vj]
        upper = np.minimum(3.65, (upper_speed - dq) / dt) - base_acceleration[vj]
        lo = np.maximum(-plant.torque - common, self.previous - step)
        hi = np.minimum(plant.torque - common, self.previous + step)

        def load_margin(delta):
            change = wrench @ delta
            return PREDICTED_LOAD - np.r_[load_utilization(baseline + change),
                                          load_utilization(sensor_base + change)]

        def pose_margin(delta):
            # First-order soft-weld drift plus the local actuator acceleration
            # response over the 2 ms step. The plant checks its full trajectory.
            change = base_acceleration + acceleration @ delta
            scale = np.repeat([LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT], 3)
            scaled = [(np.r_[port.p_error, port.r_error] - dt * (
                port.relative_twist + .5 * dt * (port.relative_J @ change))) / scale for port in ports]
            return (1. - np.linalg.norm(np.reshape(scaled, (4, 3)), axis=1))

        def verified(delta):
            a = rows @ delta
            return (np.all(np.isfinite(delta)) and np.all(delta >= lo - 1.e-9)
                    and np.all(delta <= hi + 1.e-9) and np.all(a >= lower - 1.e-8)
                    and np.all(a <= upper + 1.e-8) and np.all(load_margin(delta) >= -1.e-9)
                    and np.all(pose_margin(delta) >= -1.e-9))

        decay = self.previous - np.clip(self.previous, -step, step)
        feasible = posture_ok and np.all(load_utilization(observed) <= PREDICTED_LOAD)
        if not feasible or np.any(lo > hi) or np.any(lower > upper):
            solution = None
        elif beta == 0.:
            solution = decay if verified(decay) else None
        else:
            # Scaling is shared across candidates. The bilateral penalty
            # discourages large canceling loads. A one-sided soft cost prefers
            # dissipative supplemental motor power.
            task = np.vstack((net * WRENCH_SCALE[:, None],
                              .28 * wrench * np.tile(WRENCH_SCALE, 2)[:, None],
                              .24 * np.diag(1. / plant.torque)))
            target = np.r_[WRENCH_SCALE * (desired - beta * (grasp @ feedback)), np.zeros(26)]
            solution = np.linalg.lstsq(task, target, rcond=None)[0]
            power_row = .15 * dq
            if power_row @ solution > 0.:
                task = np.vstack((task, power_row))
                target = np.r_[target, 0.]
                solution = np.linalg.lstsq(task, target, rcond=None)[0]

            if not verified(solution):
                def objective(delta):
                    residual = 100. * (task @ delta - target)
                    return .5 * (residual @ residual), 100. * task.T @ residual

                projected = minimize(objective, np.clip(solution, lo, hi), jac=True, method="SLSQP",
                                     bounds=list(zip(lo, hi)),
                                     constraints=[LinearConstraint(rows, lower, upper),
                                                  dict(type="ineq", fun=load_margin),
                                                  dict(type="ineq", fun=pose_margin)],
                                     options=dict(ftol=1.e-10, maxiter=35))
                solution = projected.x if projected.success and verified(projected.x) else None

        diagnostics["detumble_status"] = 2 if holding else 1
        if solution is None:
            diagnostics["detumble_status"] = 4
            solution = decay if feasible and verified(decay) else None
        applied = np.zeros_like(common) if solution is None else solution
        predicted = baseline + wrench @ applied
        diagnostics.update(detumble_predicted_increment_W=net @ applied,
                           detumble_wrench_residual_W=net @ applied - desired,
                           detumble_port_wrench_predicted_W=predicted.reshape(2, 6),
                           detumble_predicted_rho=np.maximum(load_utilization(predicted),
                                                             load_utilization(sensor_base + wrench @ applied)))
        return solution
