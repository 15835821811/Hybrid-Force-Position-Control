"""Windowed evidence from complete physical traces, outside the controller."""

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.mission_audit.metrics import window_indices
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS, LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT

from .evaluate import DT, segment_energy


def norm(values):
    return np.linalg.norm(values, axis=-1)


def load_trial(directory, result):
    from tools.dual_capture_fusion_report import load_trial as verified_trial

    return verified_trial(directory / "runs" / result["id"] / "result.json")


def world_loads(trace):
    rotation = trace["goal_rotation_W"]
    load = trace["load_local"]
    return np.concatenate([np.einsum("...ij,...j->...i", rotation, load[..., part])
                           for part in (slice(3), slice(3, 6))], axis=-1)


def capture_sample(trace, tick, port):
    actual = trace["capture_si"][tick, port]
    record = dict(time_s=trace["time_s"][tick], actual_error_si=actual,
                  tip_position_W=trace["tip_position_W"][tick, port],
                  goal_position_W=trace["goal_position_W"][tick, port],
                  tip_rotation_W=trace["tip_rotation_W"][tick, port],
                  goal_rotation_W=trace["goal_rotation_W"][tick, port],
                  tip_twist_W=trace["tip_twist_W"][tick, port],
                  goal_twist_W=trace["goal_twist_W"][tick, port],
                  normal_N=trace["contact_normal_N"][tick, port],
                  arm_shape_rad=trace["arm_shape_angle_actual_rad"][tick, port])
    ref_p = trace["sync_reference_position_W"][tick, port]
    if np.all(np.isfinite(ref_p)):
        ref_R = trace["sync_reference_rotation_W"][tick, port]
        ref_twist = trace["sync_reference_twist_W"][tick, port]
        goal_R = record["goal_rotation_W"]
        ref_delta = ref_twist - record["goal_twist_W"]
        record.update(reference_position_W=ref_p, reference_rotation_W=ref_R, reference_twist_W=ref_twist,
                      reference_error_si=[norm(ref_p - record["goal_position_W"]),
                                          Rotation.from_matrix(ref_R @ goal_R.T).magnitude(),
                                          norm(ref_delta[:3]), norm(ref_delta[3:])])
    closing = (record["tip_twist_W"] - record["goal_twist_W"])[:3]
    return dict(record, signed_closing_speed_m_s=float(record["goal_rotation_W"][:, 2] @ closing),
                actual_within_sync=bool(np.all(actual <= CAPTURE_LIMITS)))


def summarize_run(directory, result):
    summary = {k: result.get(k) for k in ("id", "case", "plan", "status", "stop_status", "steps",
                                           "physical_pass", "metrics", "diagnostics", "events",
                                           "refusals", "safety", "decision_timing")}
    if result.get("qualification"):
        summary["qualification"] = result["qualification"]
    if not result.get("raw_index_sha256"):
        summary["error"] = result.get("error")
        return summary
    _, _, cfg, trace = load_trial(directory, result)
    t = trace["time_s"]
    terminal = cfg["alignment_s"] + cfg["approach_s"]
    tick = int(round(terminal / DT))
    summary["sync"] = []
    for i, event in enumerate(result["events"]):
        entry = event["first_contact_s"]
        first = None if entry is None else int(round(entry / DT))
        latch = event["actual_latch_s"]
        peak_ref = trace["sync_normal_reference_N"][:, i]
        summary["sync"].append(dict(port=i, reference_terminal_s=terminal,
                                    at_reference_terminal=capture_sample(trace, tick, i) if tick < len(t) else None,
                                    last_before_contact=capture_sample(trace, max(0, first - 1), i)
                                    if first is not None else None,
                                    first_contact=capture_sample(trace, first, i) if first is not None else None,
                                    at_latch=capture_sample(trace, int(round(latch / DT)), i)
                                    if latch is not None else None,
                                    peak_normal_reference_N=np.max(peak_ref[np.isfinite(peak_ref)])
                                    if np.any(np.isfinite(peak_ref)) else None))
    latches = result["qualification"]["latches"]
    if len(latches) < 2:
        summary["active"] = dict(acted=False, status="DUAL_LOCK_UNAVAILABLE")
        return summary

    second = latches[-1]["time_s"]
    index = int(round(second / DT))
    post, complete = window_indices(t, second, second + 20.)
    post = post if complete else np.arange(index, len(t))
    front, front_complete = window_indices(t, second, second + 2.)
    axis_rate = norm(trace["twist_T_W"][:, 3:])
    torque = trace["detumble_torque_increment_Nm"]
    status = trace["detumble_status"]
    active = np.flatnonzero((norm(torque) > 1.e-7) & trace["command_executed"])
    applied = torque[active]
    wrenches = world_loads(trace)
    net = np.einsum("nij,nj->ni", trace["grasp"], wrenches.reshape(-1, 12))
    desired = trace["detumble_desired_wrench_W"]
    predicted = trace["detumble_predicted_increment_W"]
    certified = (status == 1) | (status == 2)
    stable = result["diagnostics"]["stable_after_latch_s"] if result.get("diagnostics") else None
    state = trace["capture_si"][:, :, :2]
    closed = trace["eq_active"].astype(bool)
    closed_margin = np.where(closed[:, :, None], [LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT] - state, np.inf)
    summary["post_lock"] = dict(second_lock_s=second, full_window=complete, K_relative_at_lock_J=trace["K_relative_J"][index],
                                stable_from_task_s=None if stable is None else second + stable,
                                rho_hold_by_port=np.maximum(trace["rho_left"][post], trace["rho_ports"][post]).max(axis=0),
                                closed_pose_margin_si=np.min(closed_margin, axis=0),
                                true_target_rate_initial_rad_s=axis_rate[0],
                                true_target_rate_at_lock_rad_s=axis_rate[index],
                                true_target_rate_peak_0_2_rad_s=np.max(axis_rate[front]) if front_complete else None,
                                relative_target_rate_peak_0_2_rad_s=np.max(norm(trace["corotation_T_residual_W"][front]))
                                if front_complete else None,
                                relative_energy_integral_hold_Js=np.trapz(trace["K_relative_J"][post], t[post]),
                                momentum_at_lock={key: trace[key][index] for key in
                                                  ("H_C_W", "H_group_C_W", "H_group_spin_W", "H_group_orbital_C_W")},
                                final_corotation_error_rad_s=norm(trace["corotation_T_residual_W"][-1]))
    summary["active"] = dict(acted=bool(len(active)), enabled=cfg["fusion"]["detumble"],
                             status_ticks=dict(allocated=int(np.count_nonzero(status == 1)),
                                               releasing=int(np.count_nonzero(status == 2)),
                                               invalid_model=int(np.count_nonzero(status == 3)),
                                               infeasible=int(np.count_nonzero(status == 4))),
                             force_request_peak_N=float(np.max(norm(desired[:, :3]))),
                             moment_request_peak_Nm=float(np.max(norm(desired[:, 3:]))),
                             motor_increment_peak_Nm=float(np.max(abs(torque))),
                             force_increment_peak_N=float(np.max(norm(predicted[:, :3]))),
                             moment_increment_peak_Nm=float(np.max(norm(predicted[:, 3:]))),
                             predicted_rho_peak_by_port=np.max(trace["detumble_predicted_rho"][certified], axis=0)
                             if np.any(certified) else None)
    if len(active):
        pred_ports = trace["detumble_port_wrench_predicted_W"][active]
        residual = (net[active] - np.einsum("nij,nj->ni", trace["grasp"][active],
                                           trace["detumble_port_wrench_base_W"][active].reshape(-1, 12))
                    - desired[active])
        expected_error = trace["detumble_wrench_residual_W"][active]
        v_prev, v_next = trace["joint_dq_rad_s"][active], trace["joint_dq_rad_s"][active + 1]
        power = np.column_stack((np.sum(applied * v_prev, axis=1), np.sum(applied * v_next, axis=1)))
        dt = t[active + 1] - t[active]
        summary["active"].update(
            interval_s=[t[active[0]], t[active[-1]]], nonzero_commands=len(active),
            motor_increment_rate_peak_Nm_s=np.max(abs(np.diff(torque, axis=0))) / DT,
            true_port_force_peak_N=np.max(norm(wrenches[active, :, :3]), axis=0),
            true_port_moment_peak_Nm=np.max(norm(wrenches[active, :, 3:]), axis=0),
            port_prediction_force_rms_N=np.sqrt(np.nanmean(norm(wrenches[active, :, :3]-pred_ports[..., :3])**2, axis=0)),
            port_prediction_moment_rms_Nm=np.sqrt(np.nanmean(norm(wrenches[active, :, 3:]-pred_ports[..., 3:])**2, axis=0)),
            force_residual_rms_N=np.sqrt(np.nanmean(norm(residual[:, :3])**2)),
            moment_residual_rms_Nm=np.sqrt(np.nanmean(norm(residual[:, 3:])**2)),
            predicted_force_residual_rms_N=np.sqrt(np.nanmean(norm(expected_error[:, :3])**2)),
            predicted_moment_residual_rms_Nm=np.sqrt(np.nanmean(norm(expected_error[:, 3:])**2)),
            motor_increment_positive_work_J=dt @ np.maximum(power, 0.).mean(axis=1),
            motor_increment_negative_work_J=dt @ np.minimum(power, 0.).mean(axis=1),
            segment_energy=segment_energy(trace, active[0], active[-1] + 1),
        )
    return summary


def compare_runs(directory, shared, braked):
    _, _, shared_cfg, control = load_trial(directory, shared)
    _, _, braked_cfg, active = load_trial(directory, braked)
    keys = shared_cfg.keys() | braked_cfg.keys()
    differences = {key for key in keys if shared_cfg.get(key) != braked_cfg.get(key)}
    if differences - {"fusion", "source_git"}:
        raise ValueError(f"Matched experiments changed the frozen physical conditions: {differences}")
    second = shared["qualification"]["latches"][-1]["time_s"]
    index = int(round(second / DT))
    if shared["qualification"]["latches"] != braked["qualification"]["latches"]:
        raise ValueError("Matched experiments changed latch timing or precheck evidence")
    for key in ("time_s", "qpos", "qvel", "eq_active", "ctrl_nm", "load_local", "sensor_wrench_W"):
        np.testing.assert_array_equal(control[key][:index + 1], active[key][:index + 1], err_msg=key)
    left, right = world_loads(control)[index:], world_loads(active)[index:]
    difference = right - left
    net_control = np.einsum("nij,nj->ni", control["grasp"][index:], left.reshape(-1, 12))
    net_active = np.einsum("nij,nj->ni", active["grasp"][index:], right.reshape(-1, 12))
    actual_rate_delta = norm(active["twist_T_W"][index:, 3:]) - norm(control["twist_T_W"][index:, 3:])
    requested = active["detumble_torque_increment_Nm"][index:]
    actual_increment = active["actuator_torque_nm"][index:] - active["detumble_common_torque_Nm"][index:]
    executing = active["command_executed"][index:] & np.all(np.isfinite(actual_increment), axis=1)
    np.testing.assert_allclose(actual_increment[executing], requested[executing], atol=1.e-12, rtol=0.)
    return dict(common=shared["id"], coordinated=braked["id"], matching_prefix_steps=index,
                confirmed_actual_increment_peak_Nm=float(np.max(abs(actual_increment[executing]))),
                actual_port_force_difference_peak_N=np.max(norm(difference[..., :3]), axis=0),
                actual_port_moment_difference_peak_Nm=np.max(norm(difference[..., 3:]), axis=0),
                actual_net_moment_difference_peak_Nm=float(np.max(norm(net_active[:, 3:] - net_control[:, 3:]))),
                target_rate_difference_peak_rad_s=float(np.max(abs(actual_rate_delta))),
                relative_energy_integral_0_2_change_Js=braked["metrics"]["S_integral_Js"]-shared["metrics"]["S_integral_Js"],
                stable_time_change_s=braked["diagnostics"]["stable_after_latch_s"]-
                shared["diagnostics"]["stable_after_latch_s"])
