"""Coupled closed-chain wrench, relative pose, and geometric arm-shape control."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import grasp_block
from v6_mujoco.mission_audit.common import G5
from v6_mujoco.mission_audit.physics import point_jacobian
from v6_mujoco.symmetric_dual.contract import LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT

from .acceleration_sync import constrained_increment, joint_bounds
from .detumbling import WRENCH_SCALE, load_utilization, locked_motion, nominal_weld_response
from .motion_state import point_derivative, quintic_state
from .plan import wrap_angle


PORT_SCALE = np.tile(WRENCH_SCALE, 2)


def grasp_maps(offsets):
    grasp = np.hstack([grasp_block(offset) for offset in offsets])
    inverse_scale = 1. / PORT_SCALE
    generalized_inverse = inverse_scale[:, None] * np.linalg.pinv(grasp * inverse_scale)
    return grasp, generalized_inverse, np.eye(12) - generalized_inverse @ grasp


def spectrum(mapping, tolerance):
    _, singular, right = np.linalg.svd(mapping, full_matrices=True)
    rank = int(np.count_nonzero(singular > tolerance))
    return rank, singular, right[rank:].T


def closed_record():
    return dict(closed_active=False, closed_blend=0., closed_retreat=False,
                closed_net_reference_W=np.full(6, np.nan), closed_net_measured_W=np.full(6, np.nan),
                closed_internal_reference_W=np.full(12, np.nan), closed_internal_measured_W=np.full(12, np.nan),
                closed_port_reference_W=np.full((2, 6), np.nan), closed_port_predicted_W=np.full((2, 6), np.nan),
                closed_measured_rho=np.full(2, np.nan), closed_predicted_rho=np.full(2, np.nan),
                closed_net_spectrum=np.full(6, np.nan), closed_internal_spectrum=np.full(12, np.nan),
                closed_net_rank=0, closed_internal_rank=0, closed_shape_rank=0,
                closed_shape_reference_rad=np.full(2, np.nan), closed_shape_error_rad=np.full(2, np.nan),
                closed_pose_error_B=np.full(6, np.nan), closed_target_twist_reference_W=np.full(6, np.nan),
                closed_collision_margin_m=np.nan, closed_shape_rate_rad_s=np.full(2, np.nan),
                closed_hold_weight=0.)


class UnifiedClosedChain:
    def __init__(self, approach, settings):
        self.approach = approach
        self.plant = approach.plant
        self.settings = settings
        self.diagnostics = closed_record()
        self.prelock_wrenches_local = None
        self.entry_torque = None
        self.since = None
        self.relative_reference = None
        self.shape_reference = None
        self.shape_jacobian_previous = None
        self.settled_since = None
        self.hold_config = None

    def register_prelock(self, target_rotations, wrench):
        self.prelock_wrenches_local = np.stack([np.r_[R.T @ W[:3], R.T @ W[3:]]
                                               for R, W in zip(target_rotations, wrench)])

    def references(self, data, ports, measured, relative, mass):
        plant, cfg = self.plant, self.settings
        corotation, error = locked_motion(plant, data, mass)
        target_com, system_com = data.xipos[plant.target], data.subtree_com[0]
        inertia_frame = data.ximat[plant.target].reshape(3, 3)
        I = inertia_frame @ np.diag(plant.model.body_inertia[plant.target]) @ inertia_frame.T
        target_mass = plant.model.body_mass[plant.target]
        omega = corotation[3:]
        rel = relative["T_BT"]
        base_R = data.xmat[plant.base].reshape(3, 3)
        distance_B = self.relative_reference[:3, 3] - rel[:3, 3]
        angle_B = Rotation.from_matrix(self.relative_reference[:3, :3] @ rel[:3, :3].T).as_rotvec()
        pose_delta = np.r_[distance_B, angle_B]
        position_accel = cfg.closed_position_gain * base_R @ distance_B
        angle_accel = cfg.closed_attitude_gain * base_R @ angle_B
        centripetal = np.cross(omega, np.cross(omega, target_com - system_com))
        feedforward = np.r_[target_mass * (centripetal + position_accel),
                            np.cross(omega, I @ omega) + I @ angle_accel]
        damp = np.repeat([cfg.closed_linear_damping, cfg.closed_angular_damping], 3)
        net_target = feedforward - damp * error
        offsets = np.array([port.target_p - target_com for port in ports])
        grasp, inverse, internal = grasp_maps(offsets)
        direction = offsets[1] - offsets[0]
        direction /= np.linalg.norm(direction)
        preload = cfg.closed_internal_force * np.r_[direction, np.zeros(3), -direction, np.zeros(3)]
        elapsed = data.time - self.since
        blend, _, _ = quintic_state(elapsed, cfg.transfer_s)
        latch_wrench = np.concatenate([np.r_[p.target_R @ W[:3], p.target_R @ W[3:]]
                                       for p, W in zip(ports, self.prelock_wrenches_local)])
        net = (1. - blend) * (grasp @ latch_wrench) + blend * net_target
        internal_target = internal @ ((1. - blend) * latch_wrench + blend * preload)
        port_target = inverse @ net + internal_target
        self.diagnostics.update(closed_blend=blend, closed_net_reference_W=net, closed_net_measured_W=grasp @ measured,
                                closed_internal_reference_W=internal_target, closed_internal_measured_W=internal @ measured,
                                closed_port_reference_W=port_target.reshape(2, 6), closed_pose_error_B=pose_delta,
                                closed_target_twist_reference_W=corotation)
        return grasp, internal, net, internal_target, blend

    def shape_objective(self, data, angles, J, response, previous_step, null):
        cfg, plant = self.settings, self.plant
        dq = data.qvel[plant.vj]
        sample, rate, acceleration = quintic_state(data.time - self.since, cfg.closed_shape_duration)
        offsets = np.asarray(cfg.closed_shape_offsets_rad)
        error = wrap_angle(self.shape_reference + sample * offsets - angles)
        jdot_qdot = np.zeros(2) if self.shape_jacobian_previous is None else (
            (J - self.shape_jacobian_previous) @ dq / plant.model.opt.timestep)
        self.shape_jacobian_previous = J.copy()
        jacobian = J @ response[plant.vj]
        current = data.qacc[plant.vj] + response[plant.vj] @ previous_step
        desired = acceleration * offsets + 20. * error + 9. * (rate * offsets - J @ dq) - jdot_qdot - J @ current
        effect = jacobian @ null
        count, _, _ = spectrum(effect, cfg.rank_tolerance)
        self.diagnostics.update(closed_shape_rank=count, closed_shape_reference_rad=self.shape_reference + sample * offsets,
                                closed_shape_error_rad=error, closed_shape_rate_rad_s=J @ dq)
        return effect, desired

    def feasible_motion(self, data, ports, response):
        plant, dt = self.plant, self.plant.model.opt.timestep
        m = plant.model
        J = np.vstack([port.relative_J for port in ports])
        dJ = []
        for tool, goal in zip(plant.tool, plant.goal):
            tool_derivative = point_derivative(m, data, m.site_bodyid[tool], data.site_xpos[tool])
            goal_derivative = point_derivative(m, data, m.site_bodyid[goal], data.site_xpos[goal])
            dJ.append(tool_derivative - goal_derivative)
        acceleration = J @ data.qacc + np.vstack(dJ) @ data.qvel
        error = np.concatenate([np.r_[port.p_error, port.r_error] for port in ports])
        kinematic_bias = error - dt * (J @ data.qvel + .5 * dt * acceleration)
        pose_map = -.5 * dt**2 * J @ response
        scale = np.tile(np.repeat([LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT], 3), 2)
        current_margin = plant.clearance(data) - np.array([.001 if p.category == "target" else .04
                                                          for p in plant.collision_pairs])
        self.diagnostics["closed_collision_margin_m"] = float(np.min(current_margin))
        close = np.flatnonzero(current_margin < .003)
        collision_bias, collision_map = [], []
        for i in close:
            pair = plant.collision_pairs[i]
            witness = np.empty(6)
            mujoco.mj_geomDistance(m, data, pair.geom_a, pair.geom_b, 2., witness)
            displacement = witness[3:] - witness[:3]
            normal = displacement / max(np.linalg.norm(displacement), 1e-12)
            Ja = point_jacobian(m, data, m.geom_bodyid[pair.geom_a], witness[:3])[:3]
            Jb = point_jacobian(m, data, m.geom_bodyid[pair.geom_b], witness[3:])[:3]
            along = normal @ (Jb - Ja)
            collision_bias.append(current_margin[i] + dt * (along @ (data.qvel + .5 * dt * data.qacc)))
            collision_map.append(.5 * dt**2 * along @ response)
        collision_map = np.asarray(collision_map).reshape(-1, 14)

        def margin(increment):
            pose = (kinematic_bias + pose_map @ increment) / scale
            return np.r_[1. - np.linalg.norm(pose.reshape(4, 3), axis=1),
                         collision_bias + collision_map @ increment]

        return margin

    def command(self, data, ports, loads, mass, relative):
        plant, cfg = self.plant, self.settings
        previous = data.ctrl.copy()
        measured = loads["wrench_W"].ravel()
        angles, shape_J = self.approach.arm_angles.kinematics(data)
        self.diagnostics = closed_record()
        if self.since is None:
            self.since = float(data.time)
            self.entry_torque = previous
            self.relative_reference = relative["T_BT"].copy()
            self.shape_reference = angles.copy()
            if self.prelock_wrenches_local is None:
                self.register_prelock([port.target_R for port in ports], loads["wrench_W"])
        try:
            response, wrench_map, _ = nominal_weld_response(plant, data, mass, ports)
        except (ValueError, np.linalg.LinAlgError):
            return None
        G, projector, wrench_target, internal_target, blend = self.references(data, ports, measured, relative, mass)
        net_map = WRENCH_SCALE[:, None] * (G @ wrench_map)
        net_rhs = WRENCH_SCALE * (wrench_target - G @ measured)
        load_map = PORT_SCALE[:, None] * (projector @ wrench_map)
        load_rhs = PORT_SCALE * (internal_target - projector @ measured)
        rank_net, sv_net, net_null = spectrum(net_map, cfg.rank_tolerance)
        rank_load, sv_load, _ = spectrum(load_map, cfg.rank_tolerance)
        self.diagnostics.update(closed_active=True, closed_net_rank=rank_net, closed_internal_rank=rank_load,
                                closed_net_spectrum=sv_net, closed_internal_spectrum=sv_load,
                                closed_measured_rho=load_utilization(measured))
        first = np.linalg.lstsq(np.vstack((net_map, .018 * np.eye(14))), np.r_[net_rhs, np.zeros(14)], rcond=None)[0]
        second = first
        remaining = net_null
        if cfg.closed_internal_feedback:
            projected = load_map @ net_null
            second = first + net_null @ np.linalg.lstsq(
                np.vstack((projected, .006 * np.eye(net_null.shape[1]))),
                np.r_[load_rhs - load_map @ first, np.zeros(net_null.shape[1])], rcond=None)[0]
            _, _, remaining_local = spectrum(projected, cfg.rank_tolerance)
            remaining = net_null @ remaining_local
        shape, shape_rhs = self.shape_objective(data, angles, shape_J, response, second, remaining)
        damping_map = response[plant.vj] @ remaining
        damping_rhs = -4. * data.qvel[plant.vj] - data.qacc[plant.vj] - response[plant.vj] @ second
        map_shape, rhs_shape = (shape, shape_rhs) if cfg.closed_shape_control else (shape * 0., shape_rhs * 0.)
        shape_weight = cfg.closed_shape_weight
        lower = remaining @ np.linalg.lstsq(
            np.vstack((shape_weight * map_shape, damping_map, .05 * np.eye(remaining.shape[1]))),
            np.r_[shape_weight * rhs_shape, damping_rhs, np.zeros(remaining.shape[1])], rcond=None)[0]
        coordination = second + lower
        if cfg.closed_capture_shape_s and data.time - self.since >= cfg.closed_capture_shape_s:
            coordination = self.maintain_configuration(data, response, coordination, net_map, net_rhs, load_map, load_rhs)
        candidate = (1. - blend) * (self.entry_torque - previous) + blend * coordination
        slew = cfg.contact_slew_Nm_s * plant.model.opt.timestep
        limits = np.maximum(-slew, -plant.torque - previous), np.minimum(slew, plant.torque - previous)
        objective = (np.vstack((net_map, .45 * load_map)) if cfg.closed_internal_feedback else net_map)
        rhs = objective @ candidate
        feasible = self.feasible_motion(data, ports, response)
        change = constrained_increment(candidate, objective, rhs, response[plant.vj], data.qacc[plant.vj],
                                       joint_bounds(plant, data), wrench_map, measured, limits,
                                       allow_retreat=True, extra_margin=feasible)
        if change is None:
            return None
        predicted = measured + wrench_map @ change
        self.diagnostics.update(closed_port_predicted_W=predicted.reshape(2, 6),
                                closed_predicted_rho=load_utilization(predicted),
                                closed_retreat=bool(np.max(abs(change - candidate)) > 1.e-8))
        self.mark_hold(data, relative)
        return previous + change

    def maintain_configuration(self, data, response, coordination, net_map, net_rhs, load_map, load_rhs):
        cfg, plant = self.settings, self.plant
        q, dq = data.qpos[plant.qj], data.qvel[plant.vj]
        if self.hold_config is None:
            self.hold_config = q.copy()
        weight, _, _ = quintic_state(data.time - self.since - cfg.closed_capture_shape_s, 1.)
        holding = 6. * (self.hold_config - q) - 9. * dq - data.qacc[plant.vj]
        gain = .15
        matrices = [net_map, gain * response[plant.vj], .018 * np.eye(14)]
        targets = [net_rhs, gain * holding, np.zeros(14)]
        if cfg.closed_internal_feedback:
            matrices.append(.45 * load_map)
            targets.append(.45 * load_rhs)
        nominal = np.linalg.lstsq(np.vstack(matrices), np.concatenate(targets), rcond=None)[0]
        self.diagnostics["closed_hold_weight"] = weight
        return (1. - weight) * coordination + weight * nominal

    def mark_hold(self, data, relative):
        offset = self.settings.closed_capture_shape_s
        ready_time = offset + 1. if offset else self.settings.closed_shape_duration
        eligible = (data.time - self.since >= ready_time
                    and np.linalg.norm(relative["v_rel_B"]) <= G5["relative_linear_m_s"]
                    and np.linalg.norm(relative["w_rel_B"]) <= G5["relative_angular_rad_s"]
                    and np.max(abs(data.qvel[self.plant.vj])) <= G5["joint_speed_rad_s"])
        if not eligible:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = data.time
        elif self.approach.q_hold is None and data.time - self.settled_since >= .10:
            # The original referee uses this datum to measure final joint drift.
            self.approach.q_hold = data.qpos[self.plant.qj].copy()
