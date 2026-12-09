"""Summarize the registered trajectories using actual, independently logged states."""

import argparse
import csv
import os

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[key] = "1"

import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_closed_chain_control import benchmark as study
from v6_mujoco.dual_closed_chain_control.controller import REASON_CODES, STATUS_CODES
from v6_mujoco.dual_closed_chain_control.grasp_matrix import PORT_SCALE, WRENCH_SCALE


ROOT = study.physical.PROJECT_ROOT
SUITE = ROOT / "configs/dual_closed_chain_control/formal_suite.json"
RESULTS = ROOT / "research/dual_closed_chain_control/evidence"


def norm(x):
    return np.linalg.norm(x, axis=-1)


def report_wrenches(trace):
    rotation = trace["goal_rotation_W"]
    local = trace["load_local"]
    w = np.concatenate(((rotation @ local[..., :3, None])[..., 0],
                        (rotation @ local[..., 3:, None])[..., 0]), axis=2).reshape(-1, 12)
    g = trace["grasp"] * PORT_SCALE / WRENCH_SCALE[:, None]
    scaled = w / PORT_SCALE
    net = (g @ scaled[..., None])
    complement = g.transpose(0, 2, 1)
    motion = (complement @ np.linalg.solve(g @ complement, net))[..., 0]
    return w.reshape(-1, 2, 6), net[..., 0] * WRENCH_SCALE, (scaled - motion) * PORT_SCALE


def timing(duration_ns, period_ms=2.):
    milliseconds = np.asarray(duration_ns) * 1.e-6
    if not len(milliseconds):
        return None
    p50, p95, p99 = np.percentile(milliseconds, [50, 95, 99])
    over = np.count_nonzero(milliseconds > period_ms)
    return dict(samples=len(milliseconds), p50_ms=p50, p95_ms=p95, p99_ms=p99,
                max_ms=np.max(milliseconds), period_ms=period_ms, beyond_period=int(over),
                deadline_miss_rate=over/len(milliseconds))


def energy_account(a, i0, i1):
    t = a["time_s"]
    delta_t = np.diff(t[i0:i1 + 1])
    mean_power = .5 * (a["power_right_W"][i0:i1] + a["power_left_W"][i0 + 1:i1 + 1])
    powers = delta_t[:, None] * mean_power
    dq = a["joint_dq_rad_s"]
    # The motor on an integration interval is held constant. Split signed
    # work over the endpoints for each motor before summing over axes.
    motor = a["ctrl_nm"][i0:i1]
    motor_start = motor * dq[i0:i1]
    motor_end = motor * dq[i0 + 1:i1 + 1]
    positive = np.sum(delta_t[:, None] * .5 * (np.maximum(motor_start, 0) + np.maximum(motor_end, 0)))
    negative = np.sum(delta_t[:, None] * .5 * (np.minimum(motor_start, 0) + np.minimum(motor_end, 0)))
    total = np.sum(powers, axis=0)
    relative = a["K_relative_J"]
    kinetic = a["K_total_J"]
    kc = a["K_locked_J"] + a["K_translation_J"]
    delta_rel = relative[i1] - relative[i0]
    delta_kc = kc[i1] - kc[i0]
    return dict(start_s=t[i0], finish_s=t[i1], motor=total[0], motor_positive=positive,
                motor_negative=negative, passive=total[1], weld=total[2], other_contact=total[3],
                delta_rigid_J=delta_kc, delta_relative_J=delta_rel,
                total_residual_J=kinetic[i1]-kinetic[i0]-total.sum(),
                relative_residual_J=delta_rel+delta_kc-total.sum())


def measure_postlock(result, folder, a, first, second, method):
    t = a["time_s"]
    end2 = np.searchsorted(t, t[second] + 2. - 1.e-9)
    if end2 >= len(t):
        return None
    post = slice(second, None)
    active = slice(second + 1, None)
    t_rel = t[post] - t[second]
    alpha = result["diagnostics"]
    stable = alpha["stable_after_latch_s"]
    trans = min(len(t)-1, second + 25)
    stable_row = len(t)-1 if stable is None else int(np.searchsorted(t, t[second] + stable - 1.e-9))
    stable_row = max(trans, stable_row)
    energy = a["K_relative_J"]
    wrench, net, internal = report_wrenches(a)
    inner = norm(internal / PORT_SCALE)
    ref_int = a["cc_int_reference_W"]
    reference_error = norm((internal - ref_int) / PORT_SCALE)
    inertia_rate = norm(a["twist_T_W"][:, 3:])
    co_rate = norm(a["corotation_T_residual_W"])
    pos = a["target_com_W"] - a["center_W"]
    expected_v = a["P_W"]/a["mass_kg"][:, None] + np.cross(a["omega_locked_W"], pos)
    co_translation = norm(a["twist_T_W"][:, :3]-expected_v)
    base_rate = norm(a["twist_B_W"][:, 3:])
    base_rot = Rotation.from_quat(a["qpos"][:, [4, 5, 6, 3]])
    hold_pose = a["T_BT"][stable_row]
    base_post_disp = norm(a["qpos"][post, :3] - a["qpos"][second, :3])
    rho = a["rho_ports"]
    gates = a["capture_si"][post]
    optimization = a["cc_active"]
    solve_calls = a["cc_solve_requested"]
    statuses = a["cc_status"]
    positive_excess = a["cc_energy_slack_W"]
    excess = positive_excess[np.isfinite(positive_excess)]
    policy_ticks = np.flatnonzero(a["control_decided"])
    durations_ns = np.load(folder/"decision_times_ns.npy", allow_pickle=False)
    if len(policy_ticks) != len(durations_ns):
        raise ValueError("Policy timing and decision rows did not align")
    policy_time = timing(durations_ns[policy_ticks > second])
    moments = a["H_group_C_W"][post]
    h = a["H_C_W"][second]
    direction = h / np.linalg.norm(h)
    rate_difference = np.diff(a["ctrl_nm"][post], axis=0)[:-1] / np.diff(t[post])[:-1, None]
    energy_rise = np.diff(energy[post]) / np.diff(t[post])
    episodes = {"lock_transient": (first, trans), "braking": (trans, stable_row),
                "post_0_2": (second, end2), "post_2_to_end": (end2, len(t)-1)}
    if stable is not None:
        episodes["after_first_stable"] = (stable_row, len(t)-1)
    return dict(
        first_stable_s=stable, subsequent_exit_s=alpha["subsequent_exit_s"], energy_initial_J=energy[second],
        energy_integral_0_2_Js=np.trapz(energy[second:end2+1], t[second:end2+1]),
        energy_integral_full_Js=np.trapz(energy[post], t_rel),
        energy_at_2_s_J=energy[end2], energy_final_J=energy[-1],
        energy_increasing_steps=int(np.count_nonzero(energy_rise > 1.e-9)),
        peak_observed_positive_relative_power_W=np.max(energy_rise, initial=0.),
        energy_slack=dict(positive_ticks=int(np.count_nonzero(excess > 1.e-8)),
                          max_W=np.max(excess, initial=0.),
                          integral_J=np.sum(excess)*study.physical.DT),
        energy={stage: energy_account(a, *bounds) for stage, bounds in episodes.items()},
        rho_peak_including_lock=np.max(rho[post], axis=0),
        rho_peak_after_takeover=np.max(rho[active], axis=0),
        rho_peak_first_2s_after_takeover=np.max(rho[second+1:end2+1], axis=0),
        rho_peak_handover_first_50ms=np.max(rho[second+1:trans+1], axis=0),
        rho_peak_50ms_to_2s=np.max(rho[trans+1:end2+1], axis=0),
        peak_actual_force_N=np.max(norm(wrench[active, :, :3]), axis=0),
        peak_actual_moment_Nm=np.max(norm(wrench[active, :, 3:]), axis=0),
        peak_component_force_N=np.max(abs(wrench[active, :, :3]), axis=0),
        peak_component_moment_Nm=np.max(abs(wrench[active, :, 3:]), axis=0),
        peak_net_force_N=np.max(norm(net[active, :3])),
        peak_net_moment_Nm=np.max(norm(net[active, 3:])),
        rms_port_utilization_imbalance=np.sqrt(np.mean(np.diff(rho[active], axis=1)**2)),
        peak_internal_norm=np.max(inner[active]),
        rms_internal_0_2_norm=np.sqrt(np.mean(inner[second+1:end2+1]**2)),
        rms_internal_full_norm=np.sqrt(np.mean(inner[active]**2)),
        internal_integral_s=np.trapz(inner[post], t_rel),
        internal_component_peak=np.max(abs(internal[active]), axis=0),
        internal_reference_rms=np.sqrt(np.mean(reference_error[optimization]**2)) if np.any(optimization) else None,
        target_world_rate_at_2_rad_s=inertia_rate[end2],
        target_world_rate_final_rad_s=inertia_rate[-1], target_corotation_rate_final_rad_s=co_rate[-1],
        target_corotation_rate_at_2_rad_s=co_rate[end2], target_corotation_velocity_peak_m_s=np.max(co_translation[post]),
        target_relative_to_base_rate_at_2_rad_s=norm(a["w_rel_B"][end2]),
        target_relative_to_base_velocity_at_2_m_s=norm(a["v_rel_B"][end2]),
        object_rel_pos_error_post_stable_peak_m=(np.max(norm(a["T_BT"][stable_row:, :3, 3] - hold_pose[:3, 3]))
                                                 if stable is not None else None),
        object_rel_rot_error_post_stable_peak_rad=(np.max(Rotation.from_matrix(
            hold_pose[:3, :3].T @ a["T_BT"][stable_row:, :3, :3]).magnitude())
                                                   if stable is not None else None),
        base_postlock_rate_rms_rad_s=np.sqrt(np.trapz(base_rate[post]**2,t_rel)/t_rel[-1]),
        base_postlock_corotation_error_rms_rad_s=np.sqrt(np.mean(norm(a["corotation_B_residual_W"][post])**2)),
        base_postlock_peak_displacement_m=np.max(base_post_disp),
        base_postlock_peak_attitude_rad=np.max((base_rot[second].inv()*base_rot[post]).magnitude()),
        max_torque_rate_Nm_s=np.max(abs(rate_difference)),
        peak_joint_speed_rad_s=np.max(abs(a["joint_dq_rad_s"][active])),
        peak_joint_accel_rad_s2=np.max(abs(a["joint_ddq_rad_s2"][active])),
        peak_torque_Nm=np.max(abs(a["actuator_torque_nm"][active])),
        closure_peak_position_m=np.max(gates[:, :, 0], axis=0),
        closure_peak_attitude_rad=np.max(gates[:, :, 1], axis=0),
        momentum_direction=direction, momentum_at_lock=moments[0] @ direction,
        momentum_final=moments[-1] @ direction, momentum_total_initial=norm(h),
        momentum_drift=result["safety"]["momentum_drift"],
        min_collision_margin_m=min(result["safety"]["min_margin_m_by_pair"].values()),
        predicted_peak_rho=np.nanmax(a["cc_peak_rho"]) if np.any(np.isfinite(a["cc_peak_rho"])) else None,
        status_counts={name: int(np.count_nonzero(statuses[optimization] == code)) for name, code in STATUS_CODES.items()},
        nonzero_reasons={name: int(np.count_nonzero(a["cc_reason"] == code))
                         for name, code in REASON_CODES.items() if code},
        emergency_rate_waivers=int(np.count_nonzero(a["cc_rate_waived"])),
        solve_failure_rate=float(np.mean(statuses[solve_calls] != STATUS_CODES["OPTIMAL"])) if np.any(solve_calls) else None,
        qp_timing=timing(a["cc_solve_ns"][solve_calls], 4. if method=="D5_4ms" else 2.),
        supervisor_timing=timing(a["cc_controller_ns"][optimization]),
        policy_timing=policy_time)


def summarize(trial_id, method, case):
    root = study.trial_directory(study.OUTPUT, trial_id)
    saved = study.physical.load_json(root / "result.json")["result"]
    if saved.get("error"):
        return dict(id=trial_id, method=method, case=case, status=saved["status"],
                    error=saved["error"], steps=saved["steps"], capture=False, both_locked=False,
                    postqualified=False, fullqualified=False)
    result, folder, _config, trace = load_trial(root/"result.json")
    reg = study.physical.load_json(root/"registration.json")
    latches = np.flatnonzero(trace["latch_applied"] >= 0)
    candidate = result["qualification"]
    n = len(latches)
    metrics = measure_postlock(result, folder, trace, *latches, method) if n == 2 else None
    replays = [study.physical.load_json(path) for path in sorted(root.glob("independent_replay*.json"))]
    prefix_path = root/"paired_prefix.json"
    return dict(id=trial_id, method=method, case=case, status=result["status"], stop_status=result["stop_status"],
                steps=result["steps"], commit=reg["git_commit"], raw_sha256=result["raw_index_sha256"],
                both_locked=n==2, capture=bool(candidate["qualified_capture"] and n==2),
                postqualified=bool(result["physical_pass"] and candidate["qualified_relative"] and n==2),
                fullqualified=bool(result["physical_pass"] and candidate["qualified_relative"] and candidate["qualified_capture"]),
                latch_times=trace["time_s"][latches], latch_ports=trace["latch_applied"][latches],
                peak_raw_actual_utilization=candidate["max_rho"], safety=result["safety"],
                qualification=candidate["relative"], metrics=metrics,
                replays=replays,
                prefix=study.physical.load_json(prefix_path) if prefix_path.exists() else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--allow-pending", action="store_true")
    args = parser.parse_args()
    manifest = study.physical.load_json(SUITE)
    results = []
    for entry in manifest["trials"]:
        trial_id = entry["id"]
        if not (study.OUTPUT/"trials"/trial_id/"result.json").is_file():
            if not args.allow_pending:
                raise FileNotFoundError(trial_id)
            continue
        results.append(summarize(trial_id, entry["method"], entry["case"]))
    RESULTS.mkdir(parents=True, exist_ok=True)
    study.physical.write_atomic(RESULTS/"formal_results.json",
                                dict(trials=results, horizon=manifest["horizon"], timestep_s=manifest["physical_step_s"]))
    fields = ("id", "method", "case", "status", "steps", "both_locked", "capture", "postqualified", "fullqualified",
              "first_stable_s", "energy_integral_0_2_Js", "energy_at_2_s_J", "peak_internal_norm",
              "rms_internal_0_2_norm", "rho_left_after_takeover", "rho_right_after_takeover",
              "base_postlock_rate_rms_rad_s", "qp_p95_ms", "policy_p95_ms")
    with (RESULTS/"formal_results.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for result in results:
            metrics = result.get("metrics") or {}
            row = {field: result.get(field, metrics.get(field)) for field in fields}
            if metrics:
                row["rho_left_after_takeover"], row["rho_right_after_takeover"] = metrics["rho_peak_after_takeover"]
                for phase in ("qp", "policy"):
                    row[f"{phase}_p95_ms"] = (metrics[f"{phase}_timing"] or {}).get("p95_ms")
            writer.writerow(row)
    print(f"Analyzed {len(results)} registered trials")


if __name__ == "__main__":
    main()
