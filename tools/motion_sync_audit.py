"""Evaluate signed, unsmoothed motion and load evidence from recorded trials."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.motion_sync_media import pose_components
from v6_mujoco.dual_opt_capture.evaluate import load_json, sha, write_atomic
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS


def intervals(t, mask):
    selected = np.flatnonzero(mask)
    if not len(selected):
        return []
    groups = np.split(selected, np.flatnonzero(np.diff(selected) > 1) + 1)
    return [dict(start_s=t[g[0]], end_s=t[g[-1]], duration_s=t[g[-1]] - t[g[0]], samples=len(g)) for g in groups]


def norms(values):
    return np.linalg.norm(values, axis=-1)


def summary(values, selected):
    sampled = values[selected]
    if not len(sampled):
        return None
    return dict(samples=len(sampled), peak=np.max(abs(sampled), axis=0), rms=np.sqrt(np.mean(sampled**2, axis=0)))


def measure(path):
    result, folder, cfg, trace = load_trial(path)
    time = trace["time_s"]
    limits = cfg["motion_sync"]
    e = trace["capture_si"]
    open_topology = ~np.any(trace["eq_active"], axis=1)
    v = (trace["tip_twist_W"] - trace["goal_twist_W"]).reshape(-1, 2, 2, 3)
    a = (trace["tip_acceleration_out_W"] - trace["goal_acceleration_out_W"]).reshape(-1, 2, 2, 3)
    acceleration_caps = [limits["linear_acceleration_limit_m_s2"], limits["angular_acceleration_limit_rad_s2"]]
    all_caps = (e <= CAPTURE_LIMITS).all(axis=(1, 2)) & (norms(a) <= acceleration_caps).all(axis=(1, 2))
    # The additional true port proximity criterion excludes the waiting offset.
    all_caps &= (e[:, :, 0] <= limits.get("interface_distance_m", .00002)).all(axis=1)
    window_candidates = intervals(time, all_caps & open_topology)
    both_contacts = trace["precontact"].all(axis=1) & (trace["contact_normal_N"] > 0.).all(axis=1)
    contact_candidates = intervals(time, all_caps & open_topology & both_contacts)
    longest = max(window_candidates, key=lambda i: i["duration_s"], default=None)
    contact_longest = max(contact_candidates, key=lambda i: i["duration_s"], default=None)
    xyz, angles, world = pose_components(trace)
    selected = np.ones(len(time), dtype=bool)
    tip_rotation = trace["tip_rotation_W"]
    commanded_rotation = trace["sync_reference_rotation_W"]
    reference_valid = np.isfinite(commanded_rotation).all(axis=(-1, -2))
    ref_angular = np.full_like(e[:, :, 0], np.nan)
    ref_angular[reference_valid] = Rotation.from_matrix(
        commanded_rotation[reference_valid] @ tip_rotation[reference_valid].swapaxes(-1, -2)).magnitude()
    ref_error = np.stack((norms(trace["tip_position_W"] - trace["sync_reference_position_W"]),
                          ref_angular, *np.moveaxis(
                              norms((trace["tip_twist_W"] - trace["sync_reference_twist_W"]).reshape(-1, 2, 2, 3)),
                              -1, 0)), axis=-1)
    latched = []
    for event in result["qualification"]["latches"]:
        index = int(np.argmin(abs(time - event["time_s"])))
        np.testing.assert_allclose(time[index], event["time_s"], atol=1e-9, rtol=0.)
        before, after = trace["load_left_local"][index], trace["load_local"][index]
        latched.append(dict(port=event["port"], t_s=time[index], tcp_error_xyz_mm=xyz[index],
                            tcp_error_roll_pitch_yaw_deg=angles[index], relative_accel_after=norms(a[index]),
                            true_load_before_local=before, true_load_after_local=after,
                            true_load_jump_local=after - before,
                            motor_torque_before_nm=trace["sensor_torque"][index],
                            motor_torque_after_nm=trace["actuator_torque_nm"][index],
                            motor_torque_jump_nm=trace["actuator_torque_nm"][index] - trace["sensor_torque"][index],
                            target_acceleration_before_W=trace["target_acceleration_in_W"][index],
                            target_acceleration_after_W=trace["target_acceleration_out_W"][index]))
    np.testing.assert_allclose(trace["target_sample_time_s"], time, atol=0., rtol=0.)
    delta = trace["goal_position_W"] - trace["target_com_position_in_W"][:, None, :]
    w = trace["target_twist_in_W"][:, None, 3:]
    alpha = trace["target_acceleration_out_W"][:, None, 3:]
    transport = trace["target_acceleration_out_W"][:, None, :3] + np.cross(alpha, delta) + np.cross(w, np.cross(w, delta))
    np.testing.assert_allclose(trace["goal_acceleration_out_W"][:, :, :3], transport, atol=1e-9, rtol=0.)
    true_shape = trace["arm_shape_angle_actual_rad"]
    answer = dict(run_id=result["id"], source_sha256=sha(path), raw_index_sha256=result["raw_index_sha256"],
                  physical_model_sha256=cfg["model_id"], input_sha256=result["input_sha256"], end_s=time[-1],
                  method=limits["method"], status=result["status"], stop_status=result["stop_status"],
                  physical_pass=result["physical_pass"], samples=len(time), dt_s=cfg["dt_s"],
                  open_chain_simultaneous=longest, both_touching_simultaneous=contact_longest,
                  position_threshold_m=limits.get("interface_distance_m", .00002),
                  position_attitude_speed_limits=CAPTURE_LIMITS, acceleration_thresholds=acceleration_caps,
                  simultaneous_threshold_s=limits["simultaneous_window_s"],
                  all_run_world_xyz_mm=summary(world, selected), all_run_grasp_xyz_mm=summary(xyz, selected),
                  all_run_rpy_deg=summary(angles, selected), all_run_task_metrics_si=summary(e, selected),
                  all_run_relative_twist_si=summary(norms(v), selected),
                  all_run_relative_acceleration_out_si=summary(norms(a), selected),
                  open_relative_acceleration_out_si=summary(norms(a), open_topology),
                  commanded_reference_metrics_by_arm=[summary(ref_error[:, i], reference_valid[:, i]) for i in range(2)],
                  capture_transport_max_abs_m_s2=np.max(abs(trace["goal_acceleration_out_W"][:, :, :3] - transport)),
                  weld_activation=latched, decision_timing=result["decision_timing"], qualification=result["qualification"],
                  selected_metrics=result["metrics"], stop_detail=load_json(folder / "stop.json")["detail"])
    if "closed_active" in trace and trace["closed_active"].any():
        both = trace["closed_active"]
        saved_hold = trace.get("closed_hold_weight", np.zeros(len(time)))
        shape_window = both & (saved_hold == 0.)
        shape_error = trace["closed_shape_error_rad"]
        closed_port_ref = trace["closed_port_reference_W"]
        closed = dict(net_rank=np.unique(trace["closed_net_rank"][both]),
                      internal_rank=np.unique(trace["closed_internal_rank"][both]),
                      shape_rank=np.unique(trace["closed_shape_rank"][both]),
                      net_singular_value_min=np.min(trace["closed_net_spectrum"][both], axis=0),
                      internal_singular_value_min=np.min(trace["closed_internal_spectrum"][both], axis=0),
                      net_wrench_error=summary(trace["closed_net_measured_W"] - trace["closed_net_reference_W"], both),
                      inner_wrench_error=summary(trace["closed_internal_measured_W"] - trace["closed_internal_reference_W"], both),
                      port_wrench_error=summary(trace["sensor_wrench_W"] - closed_port_ref, both),
                      shape_delta_rad=true_shape[shape_window][-1] - true_shape[shape_window][0],
                      shape_max_abs_motion_rad=np.max(abs(true_shape[shape_window] - true_shape[shape_window][0]), axis=0),
                      shape_tracking_error_rad=summary(shape_error, shape_window),
                      closed_motion_pose_error=summary(trace["closed_pose_error_B"], both),
                      limited_command_ticks=np.count_nonzero(trace["closed_retreat"][both]))
        answer["closed_chain"] = closed
    return answer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, action="append", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    trials = [measure(path) for path in args.result]
    write_atomic(args.output, dict(trials=trials))
    for trial in trials:
        print(trial["run_id"], trial["status"], trial["open_chain_simultaneous"])


if __name__ == "__main__":
    main()
