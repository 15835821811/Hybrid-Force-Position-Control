"""Finite inertial-model allocation for the dual-lock interval."""

from collections import deque
from copy import copy
from time import perf_counter_ns

import mujoco
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import grasp_block, mass_matrix
from v6_mujoco.dual_opt_capture.detumbling import (
    WRENCH_SCALE, detumble_record, load_utilization, locked_motion, nominal_weld_response,
)
from v6_mujoco.dual_opt_capture.plan import quintic
from v6_mujoco.symmetric_dual.contract import LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT, PREDICTED_LOAD

from .inertial import InertiaEstimator, blank_inertia_record, target_parameters


def robust_record():
    return dict(stage2_rho_envelope=np.full(2, np.nan), stage2_rho_margin=np.full(2, np.nan),
                stage2_acceleration_envelope=np.full(14, np.nan), stage2_models_evaluated=0,
                stage2_fallback=0, stage2_identification_ns=0, stage2_model_update_ns=0,
                stage2_model_response_ns=0, stage2_allocation_ns=0, **blank_inertia_record())


class InertiaModels:
    """Center plus independently generated mass, inertia and COM representatives."""

    def __init__(self, plant):
        self.plants = [copy(plant) for _ in range(9)]
        for model_plant in self.plants:
            model_plant.model = copy(plant.model)
            model_plant.data = mujoco.MjData(model_plant.model)

    def update(self, theta, sigma):
        mass, center, tensor = target_parameters(theta)
        second_moment = .5 * np.trace(tensor) * np.eye(3) - tensor
        values, axes = np.linalg.eigh(second_moment)
        mass_radius = min(6., max(2., 1.5 * sigma[0]))
        inertia_radius = min(.045, max(.02, .6 * max(sigma[4:7])))
        models = [(mass, center, tensor),
                  (max(14., mass - mass_radius), center, tensor),
                  (min(26., mass + mass_radius), center, tensor)]
        for sign in (-1., 1.):
            support = np.clip(values + sign * inertia_radius, .105, .195)
            models.append((mass, center, support.sum() * np.eye(3) - (axes * support) @ axes.T))
        for direction in (np.array([1., 1., 1.]), np.array([1., -1., 1.])):
            for sign in (-1., 1.):
                candidate = center + sign * .020 * direction / np.linalg.norm(direction)
                candidate *= min(1., .020 / max(1e-12, np.linalg.norm(candidate)))
                models.append((mass, candidate, tensor))
        for plant, (m_value, c_value, I_value) in zip(self.plants, models):
            inertia, axes = np.linalg.eigh(I_value)
            if np.linalg.det(axes) < 0.:
                axes[:, -1] *= -1.
            m, d, index = plant.model, plant.data, plant.target
            m.body_mass[index] = m_value
            m.body_ipos[index] = c_value
            m.body_inertia[index] = inertia
            m.body_iquat[index] = np.roll(Rotation.from_matrix(axes).as_quat(), 1)
            mujoco.mj_setConst(m, d)

    def responses(self, data, ports):
        rows = []
        for plant in self.plants:
            m, d = plant.model, plant.data
            d.qpos[:], d.qvel[:] = data.qpos, data.qvel
            d.time, d.ctrl[:], d.eq_active[:] = data.time, data.ctrl, data.eq_active
            d.qacc_warmstart.fill(0.)
            mujoco.mj_forward(m, d)
            mass = mass_matrix(m, d)
            accel, lift, nominal = nominal_weld_response(plant, d, mass, ports)
            reference, error = locked_motion(plant, d, mass)
            grasp = np.hstack([grasp_block(port.target_p - d.xipos[plant.target]) for port in ports])
            rows.append((d.qacc.copy(), accel, lift, nominal, reference, error, grasp))
        return tuple(np.asarray(column) for column in zip(*rows))


def utilization(wrenches):
    shape = wrenches.shape[:-1] + (2, 6)
    weights = wrenches.reshape(shape)
    return np.linalg.norm(weights[..., :3], axis=-1) / 50. + np.linalg.norm(weights[..., 3:], axis=-1) / 2.


class RobustBraking:
    """Allocate one slew-limited command against all nine sampled models."""

    def __init__(self, settings, prediction):
        self.settings = settings
        self.prediction = prediction
        self.models = None
        self.inertial = None
        self.level = 0.
        self.previous = np.zeros(14)
        self.reference = None
        self.wrench_history = deque(maxlen=24)
        self.innovation = np.zeros(12)
        self.innovation_abs = np.zeros(12)
        self.diagnostics = detumble_record()
        self.robust_diagnostics = robust_record()

    def command(self, plant, data, ports, loads, mass, common, holding):
        self.diagnostics = detumble_record()
        self.diagnostics["detumble_common_torque_Nm"] = common.copy()
        diagnostics = self.robust_diagnostics = robust_record()
        started = perf_counter_ns()
        if self.models is None:
            self.models = InertiaModels(plant)
            self.inertial = InertiaEstimator(plant.model.site_pos[plant.goal].copy())
            self.models.update(self.inertial.theta, self.inertial.sigma)
            diagnostics["stage2_model_update_ns"] = perf_counter_ns() - started
        packet = self.prediction.packet
        started = perf_counter_ns()
        changed = self.inertial.observe(self.prediction.latest, packet)
        diagnostics["stage2_identification_ns"] = perf_counter_ns() - started
        if changed:
            started = perf_counter_ns()
            self.models.update(self.inertial.theta, self.inertial.sigma)
            diagnostics["stage2_model_update_ns"] += perf_counter_ns() - started
        diagnostics.update(self.inertial.record())
        dt = plant.model.opt.timestep
        try:
            started = perf_counter_ns()
            responses = self.models.responses(data, ports)
            diagnostics["stage2_model_response_ns"] = perf_counter_ns() - started
            diagnostics["stage2_models_evaluated"] = len(self.models.plants)
            self.observe_residual(packet, responses[3][0])
            started = perf_counter_ns()
            candidate = self.allocate(plant, data, ports, common, responses, packet, holding)
            diagnostics["stage2_allocation_ns"] = perf_counter_ns() - started
        except (np.linalg.LinAlgError, ValueError):
            candidate = None
            self.diagnostics["detumble_status"] = 3
        if candidate is None:
            diagnostics["stage2_fallback"] = 3
            return None
        advance = not holding and diagnostics["stage2_fallback"] == 0
        self.level = float(np.clip(self.level + (1. if advance else -1.) * dt / self.settings.detumble_ramp_s, 0., 1.))
        self.previous = candidate
        self.diagnostics["detumble_torque_increment_Nm"] = candidate.copy()
        self.diagnostics["detumble_power_increment_W"] = float(candidate @ data.qvel[plant.vj])
        return common + candidate

    def observe_residual(self, packet, prediction):
        self.wrench_history.append((packet.telemetry.time, prediction.copy()))
        if not packet.force_fresh:
            return
        matches = (w for time, w in reversed(self.wrench_history) if abs(time - packet.force_stamp_s) < 1e-9)
        stored = next(matches, None)
        if stored is None:
            return
        limits = np.tile(np.repeat([.25, .025], 3), 2)
        residual = np.clip(packet.wrench_W.ravel() - stored, -limits, limits)
        self.innovation += .12 * (residual - self.innovation)
        self.innovation_abs += .12 * (abs(residual) - self.innovation_abs)

    def allocate(self, plant, data, ports, common, responses, packet, holding):
        a_current, acceleration, wrench, nominal, corotation, error, grasp = responses
        cfg = self.settings
        dt = plant.model.opt.timestep
        step = dt * cfg.torque_slew_Nm_s
        beta = quintic(self.level)
        vj = plant.vj
        q, dq = data.qpos[plant.qj], data.qvel[vj]
        lo = np.maximum(-plant.torque - common, self.previous - step)
        hi = np.minimum(plant.torque - common, self.previous + step)
        if np.any(lo > hi):
            return None
        velocity_change = np.repeat([.0002, .001], 3)
        if self.reference is None:
            self.reference = corotation.copy()
        self.reference += np.clip(.2 * (corotation - self.reference), -velocity_change, velocity_change)
        error += corotation - self.reference
        desired = -beta * np.repeat([cfg.linear_damping_Ns_m, cfg.angular_damping_Nms], 3) * error
        shifted = common - data.ctrl
        base_a = a_current + acceleration @ shifted
        base_w = nominal + wrench @ shifted + .12 * self.innovation
        load_noise = np.tile(packet.force_wrench_uncertainty_si, 2)
        stale = (not packet.force_fresh or packet.telemetry.time - packet.force_stamp_s > .012 + 1e-9)
        load_margin = .015 + utilization(load_noise + .20 * self.innovation_abs) + (.035 if stale else 0.)
        lower_v = -np.minimum(plant.speed, np.sqrt(2. * 3.65 * np.maximum(0., q - plant.range[:, 0])))
        upper_v = np.minimum(plant.speed, np.sqrt(2. * 3.65 * np.maximum(0., plant.range[:, 1] - q)))
        lower_a = np.maximum(-3.61, (lower_v - dq) / dt)
        upper_a = np.minimum(3.61, (upper_v - dq) / dt)
        pose_error = np.array([np.r_[port.p_error, port.r_error] - dt * port.relative_twist for port in ports])
        jacobian = np.array([port.relative_J for port in ports])
        pose_limits = np.array([LOAD_POSITION_LIMIT - .00001, LOAD_ROTATION_LIMIT - np.deg2rad(.002)])

        def margins(delta):
            a = base_a + acceleration @ delta
            w = base_w + wrench @ delta
            pose = pose_error - .5 * dt**2 * np.einsum("ijk,mk->mij", jacobian, a)
            pose_norm = np.linalg.norm(pose.reshape(len(a), 2, 2, 3), axis=-1)
            return np.r_[(a[:, vj] - lower_a).ravel(), (upper_a - a[:, vj]).ravel(),
                         (PREDICTED_LOAD - load_margin - utilization(w)).ravel(),
                         (1. - pose_norm / pose_limits).ravel()]

        def feasible(delta):
            return np.all(delta >= lo - 1e-9) and np.all(delta <= hi + 1e-9) and np.min(margins(delta)) >= -1e-9

        net = grasp @ wrench
        weights = np.tile(WRENCH_SCALE, 2)
        task = np.vstack(((net * WRENCH_SCALE[None, :, None]).reshape(-1, 14),
                          (.28 * wrench * weights[None, :, None]).reshape(-1, 14),
                          .24 * np.sqrt(len(net)) * np.diag(1. / plant.torque)))
        target = np.r_[(desired * WRENCH_SCALE).ravel(), np.zeros(len(net) * 12 + 14)]
        if holding or stale:
            target.fill(0.)
        solution = np.linalg.lstsq(task, target, rcond=None)[0]
        if dq @ solution > 0.:
            task = np.vstack((task, .15 * np.sqrt(len(net)) * dq))
            target = np.r_[target, 0.]
            solution = np.linalg.lstsq(task, target, rcond=None)[0]
        candidate = np.clip(solution, lo, hi)
        fallback = 0
        if not feasible(candidate):
            fallback = 1
            decay = np.clip(self.previous - np.clip(self.previous, -step, step), lo, hi)
            candidate = next((trial for fraction in (.5, .25, 0.)
                              if feasible(trial := decay + fraction * (candidate - decay))), None)
        if candidate is None:
            fallback = 2

            def objective(delta):
                residual = 100. * (task @ delta - target)
                return .5 * (residual @ residual), 100. * task.T @ residual

            projected = minimize(objective, np.clip(solution, lo, hi), jac=True, bounds=list(zip(lo, hi)),
                                 constraints=[dict(type="ineq", fun=margins)], method="SLSQP",
                                 options=dict(ftol=1e-9, maxiter=24))
            candidate = projected.x if projected.success and feasible(projected.x) else None
        if candidate is None:
            self.diagnostics["detumble_status"] = 4
            return None
        envelope = utilization(base_w + wrench @ candidate).max(axis=0)
        self.robust_diagnostics.update(stage2_rho_envelope=envelope, stage2_rho_margin=load_margin,
                                       stage2_acceleration_envelope=np.max(abs((base_a + acceleration @ candidate)[:, vj]), axis=0),
                                       stage2_fallback=fallback)
        predicted = base_w[0] + wrench[0] @ candidate
        self.diagnostics.update(detumble_beta=beta, detumble_status=2 if holding else 1,
                                detumble_desired_wrench_W=desired[0], detumble_predicted_increment_W=net[0] @ candidate,
                                detumble_wrench_residual_W=net[0] @ candidate - desired[0],
                                detumble_port_wrench_base_W=base_w[0].reshape(2, 6),
                                detumble_port_wrench_predicted_W=predicted.reshape(2, 6),
                                detumble_port_wrench_feedback_W=(.12 * self.innovation).reshape(2, 6),
                                detumble_predicted_rho=envelope + load_margin, detumble_corotation_twist_W=self.reference[0].copy(),
                                detumble_target_error_W=error[0])
        return candidate
