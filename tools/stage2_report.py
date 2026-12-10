"""Summarize the frozen campaign and choose trace evidence without changing trials."""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import binomtest

from tools.stage2_replay import ACTUAL_STOPS
from v6_mujoco.dual_robust_capture.inertial import target_parameters
from v6_mujoco.dual_robust_capture.run import result_receipt
from v6_mujoco.dual_robust_capture.scenes import baseline, blind_scenarios, formal_scenarios, precision_scene


FORMAL_METHODS = ("R0", "R1", "R2", "R3")
BLIND_METHODS = ("R0", "R3")
TIMINGS = ("stage2_estimate_ns", "stage2_capture_command_ns", "stage2_identification_ns",
           "stage2_model_update_ns", "stage2_model_response_ns", "stage2_allocation_ns")
SUMMARY_FIELDS = set("""
time_s qpos qvel precontact contact_normal_N actual_confirmation_ready target_orientation_W
estimate_valid estimate_position_W estimate_orientation_W estimate_velocity_W estimate_omega_W estimate_measurement_time_s
sensor_ideal_pose sensor_ideal_velocity stage2_basic_contact stage2_contact_state stage2_id_rank
stage2_id_residual stage2_id_updates stage2_id_applied stage2_models_evaluated stage2_fallback stage2_theta
stage2_theta_sigma actuator_torque_nm sync_normal_reference_N rho_ports rho_left K_relative_J
""".split()) | set(TIMINGS)


def trace_folder(path):
    return Path(path).parent / "runs/capture"


def read_fields(path, expected_sha, fields, *, stop=None):
    if baseline.sha(path) != expected_sha:
        raise ValueError(f"Mismatched raw trace: {path}")
    index = baseline.load_json(path)
    arrays = {key: [] for key in fields}
    for block in index["blocks"]:
        if stop is not None and block["first"] >= stop:
            break
        source = path.parent / block["file"]
        if baseline.sha(source) != block["sha256"]:
            raise ValueError(f"Invalid trace chunk: {source}")
        keep = slice(None) if stop is None else slice(0, stop - block["first"])
        with np.load(source, allow_pickle=False) as archive:
            for key, values in arrays.items():
                values.append(archive[key][keep])
    return {key: np.concatenate(values) for key, values in arrays.items()}


def timing(samples):
    values = samples[samples > 0.] * 1e-6
    if not len(values):
        return None
    return dict(samples=len(values), mean_ms=values.mean(), p95_ms=np.percentile(values, 95),
                p99_ms=np.percentile(values, 99), max_ms=values.max(),
                beyond_2ms=np.count_nonzero(values > 2.), fraction_beyond_2ms=np.mean(values > 2.))


def rms_norm(values):
    return float(np.sqrt(np.mean(np.sum(values**2, axis=-1))))


def estimation_stats(trace, target_q, target_v, second):
    time = trace["time_s"]
    valid = trace["estimate_valid"] & (time <= second)
    if not np.any(valid):
        return None
    true = trace["target_orientation_W"][valid]
    angular = Rotation.from_matrix(trace["estimate_orientation_W"][valid] @ true.swapaxes(1, 2)).magnitude()
    w = (true @ trace["qvel"][valid, target_v + 3:target_v + 6, None])[..., 0]
    return dict(prelock_samples=int(valid.sum()),
                position_RMS_mm=1e3 * rms_norm(trace["estimate_position_W"][valid] - trace["qpos"][valid, target_q:target_q + 3]),
                orientation_RMS_deg=np.rad2deg(np.sqrt(np.mean(angular**2))),
                velocity_RMS_mm_s=1e3 * rms_norm(trace["estimate_velocity_W"][valid] - trace["qvel"][valid, target_v:target_v + 3]),
                omega_RMS_deg_s=np.rad2deg(rms_norm(trace["estimate_omega_W"][valid] - w)),
                maximum_pose_age_ms=1e3 * np.max(time[valid] - trace["estimate_measurement_time_s"][valid]))


def contact_stats(trace, result, method):
    t = trace["time_s"]
    true, force = trace["precontact"], trace["contact_normal_N"]
    estimates = np.isin(trace["stage2_contact_state"], (1, 2, 3)) if method in ("R1", "R3") else trace["stage2_basic_contact"]
    summaries = []
    for i, event in enumerate(result["events"]):
        latch = event["actual_latch_s"]
        keep = t <= (t[-1] if latch is None else latch + 1e-9)
        ref = trace["sync_normal_reference_N"][keep, i]
        positives = true[keep, i] & (force[keep, i] > 0.)
        summaries.append(dict(
            port=i, first_contact_s=event["first_contact_s"], actual_latch_s=latch,
            actual_confirmed=np.any(trace["actual_confirmation_ready"][keep, i]),
            contact_false_positive_ticks=np.count_nonzero(estimates[keep, i] & ~true[keep, i]),
            contact_false_negative_ticks=np.count_nonzero(positives & ~estimates[keep, i]),
            contact_losses=event["pre_latch_detachments"], normal_impulse_Ns=np.trapz(force[keep, i], t[keep]),
            peak_normal_N=force[keep, i].max(), peak_reference_N=np.nanmax(ref) if np.any(np.isfinite(ref)) else None,
        ))
    return summaries


def inertial_stats(trace, cfg):
    finite = np.flatnonzero(np.all(np.isfinite(trace["stage2_theta"]), axis=1))
    if not len(finite):
        return dict(status="NOT_APPLICABLE")
    end = finite[-1]
    mass, com, inertia = target_parameters(trace["stage2_theta"][end])
    residual = trace["stage2_id_residual"][finite]
    updated = np.r_[False, np.diff(trace["stage2_id_updates"]) > 0] & np.isfinite(trace["stage2_id_residual"][:, 0])
    applied = int(trace["stage2_id_applied"][end])
    peak_rank = int(trace["stage2_id_rank"].max())
    status = "PARTIALLY_IDENTIFIED" if applied else "UNOBSERVABLE"
    return dict(status=status, maximum_rank=peak_rank, final_rank=int(trace["stage2_id_rank"][end]),
                window_updates=int(trace["stage2_id_updates"][end]), accepted_updates=applied,
                final_time_s=trace["time_s"][end], mass_kg=mass, truth_mass_kg=20. * cfg["truth_mass_factor"],
                com_mm=1e3 * com, truth_com_mm=1e3 * np.array(cfg["truth_com_offset_m"]),
                inertia_diag_kg_m2=np.diag(inertia), truth_inertia_diag_kg_m2=.3 * np.array(cfg["truth_inertia_factor"]),
                theta_sigma=trace["stage2_theta_sigma"][end], last_normalized_residual=residual[-1],
                mean_normalized_residual_before_after=np.mean(trace["stage2_id_residual"][updated], axis=0)
                if updated.any() else None)


def summarize(path, case, method, target_q, target_v):
    if not path.exists():
        return dict(case=case, method=method, execution_status="NOT_RUN", full_pass=False, captured=False)
    result = result_receipt(path)
    lock = result.get("qualification", {}).get("latches", ())
    basic = dict(case=case, method=method, id=result["id"], result=str(path), full_pass=result["physical_pass"],
                 captured=len(lock) == 2, steps=result["steps"], stop_status=result.get("stop_status"),
                 inherited_status=result["status"])
    if result.get("error"):
        return dict(basic, execution_status="INFRA_INTERRUPTED", error=result["error"])
    folder = trace_folder(path)
    config = baseline.load_json(folder / "config.json")
    trace = read_fields(folder / "raw/index.json", result["raw_index_sha256"], SUMMARY_FIELDS)
    if not (np.isnan(trace["sensor_ideal_pose"]).all() and np.isnan(trace["sensor_ideal_velocity"]).all()):
        raise ValueError(f"Private target state appeared in public packets: {path}")
    time = trace["time_s"]
    second = lock[1]["time_s"] if len(lock) == 2 else np.inf
    stop = result["stop_status"]
    actual = stop in ACTUAL_STOPS or stop.startswith("UNINTENDED_CLEARANCE:")
    status = ("PASS" if result["physical_pass"] else "ACTUAL_SAFETY_LIMIT" if actual
              else "CONTROL_SAFETY_STOP" if stop in ("PREDICTED_ACCELERATION_OR_LOAD_INFEASIBLE", "ESTIMATE_UNRELIABLE")
              else result["status"])
    full_times = np.load(folder / "decision_times_ns.npy", allow_pickle=False)
    timings = {field.removeprefix("stage2_").removesuffix("_ns"): timing(trace[field][:len(full_times)])
               for field in TIMINGS}
    timings["full_controller"] = timing(full_times)
    post = {}
    if len(lock) == 2:
        mask = time >= second - 1e-9
        k = trace["K_relative_J"][mask]
        post = dict(relative_energy_initial_J=k[0], relative_energy_end_J=k[-1], elapsed_s=time[-1] - second,
                    integrated_relative_energy_Js=np.trapz(k, time[mask]))
    return dict(basic, execution_status="EXECUTED", physical_status=status, duration_s=time[-1],
                latch_time_s=[event["time_s"] for event in lock], contacts=contact_stats(trace, result, method),
                refusals=result["refusals"], identification=inertial_stats(trace, config), timings=timings,
                source_commit=config["source_git"], estimator=estimation_stats(trace, target_q, target_v, second),
                planned_pose_delay_ms=1e3 * config["sensors"]["delay_s"], planned_force_delay_ms=1e3 * config["sensors"]["force_delay_s"],
                peak_rho=np.maximum(trace["rho_ports"], trace["rho_left"]).max(axis=0),
                peak_motor_torque_Nm=np.max(abs(trace["actuator_torque_nm"])),
                max_joint_acceleration_rad_s2=result["safety"]["max_joint_acceleration_rad_s2"],
                model_forwards=trace["stage2_models_evaluated"].sum(), fallback_ticks=np.count_nonzero(trace["stage2_fallback"]),
                metrics=result["metrics"], trajectory_diagnostics=result["diagnostics"], safety=result["safety"],
                postlock=post)


def prefix_equality(first, second):
    if any(row["execution_status"] != "EXECUTED" for row in (first, second)):
        return dict(status="NOT_AUDITED")
    if first["latch_time_s"] != second["latch_time_s"]:
        return dict(status="FAIL", why="lock events differ")
    if first["captured"]:
        stop = int(round(first["latch_time_s"][-1] / .002)) + 1
    else:
        if first["steps"] != second["steps"] or first["stop_status"] != second["stop_status"]:
            return dict(status="FAIL", why="prelock terminal state differs")
        stop = first["steps"] + 1
    fields = ("time_s", "qpos", "qvel", "proposed_ctrl_nm", "eq_active", "latch_applied",
              "latch_requested", "latch_approved", "sensor_contact", "force_fresh",
              "force_stamp_s", "force_arrival_s")
    traces = []
    for row in (first, second):
        result = result_receipt(row["result"])
        traces.append(read_fields(trace_folder(row["result"]) / "raw/index.json",
                                  result["raw_index_sha256"], fields, stop=stop))
    maxima = {}
    for name in fields:
        old, new = (trace[name] for trace in traces)
        finite = np.isfinite(old) & np.isfinite(new)
        if not np.array_equal(np.isnan(old), np.isnan(new)):
            return dict(status="FAIL", why=f"{name} missingness differs")
        maxima[name] = float(np.max(abs(old[finite].astype(float) - new[finite].astype(float)))) if finite.any() else 0.
    return dict(status="PASS" if max(maxima.values()) <= 1e-10 else "FAIL",
                samples=stop, maximum_absolute_difference=maxima)


def rates(rows, methods):
    output = {}
    for method in methods:
        trials = [row for row in rows if row["method"] == method]
        passed, total = sum(row["full_pass"] for row in trials), len(trials)
        interval = binomtest(passed, total).proportion_ci(method="wilson")
        output[method] = dict(total=total, captured=sum(row["captured"] for row in trials), completed=passed,
                              success_95_Wilson=list(interval), run_count=sum(row["execution_status"] == "EXECUTED" for row in trials))
    return output


def select_evidence(formal, blind, prefix):
    pairs = {(row["case"], row["method"]): row for row in formal}
    inertia_case = next((case for case in ("T11", "T08", "T07", "T10", "T09")
                         if prefix[f"{case}_R1_R3"]["status"] == "PASS"
                         and all(pairs[case, m]["captured"] for m in ("R1", "R3"))), "T11")
    visual = [("nominal", pairs["T00", "R3"])]
    visual += [("delay_20_ms", pairs["T03", method]) for method in ("R0", "R3")]
    visual += [("inertia_pair", pairs[inertia_case, method]) for method in ("R1", "R3")]
    excluded = {row.get("id") for _, row in visual}
    passed = [row for row in formal + blind if row["method"] == "R3" and row["full_pass"] and row["id"] not in excluded]
    if passed:
        worst = max(passed, key=lambda row: (max(row["peak_rho"].max(), row["max_joint_acceleration_rad_s2"] / 4.), row["id"]))
        visual.append(("worst_passing", worst))
    replays = [pairs["T00", "R0"], pairs["T02", "R0"], pairs["T02", "R3"], *[row for _, row in visual]]
    failure = next((row for row in formal if row["case"] in ("T05", "T06", "T12", "T13")
                    and row.get("physical_status") in ("ACTUAL_SAFETY_LIMIT", "CONTROL_SAFETY_STOP")), None)
    if failure:
        replays.append(failure)
    return dict(visualizations=[dict(role=role, source=row["result"], id=row["id"], complete_mission=row["full_pass"],
                                    duration_s=row["duration_s"])
                                for role, row in visual if row["execution_status"] == "EXECUTED"],
                replay_sources=list(dict.fromkeys(row["result"] for row in replays if row["execution_status"] == "EXECUTED"))[:10],
                inertia_case=inertia_case,
                worst_rule="Maximum of peak true interface utilization and peak joint acceleration divided by 4 rad/s².")


def summarize_all(root, require_complete=False):
    baseline.legacy()
    from v6_mujoco.symmetric_dual.model import compile_description

    model = compile_description(precision_scene(baseline.SCENE.read_text(encoding="utf-8")))
    target = model.joint("target_free_joint").id
    address = int(model.jnt_qposadr[target]), int(model.jnt_dofadr[target])
    studies = (("formal", formal_scenarios(), FORMAL_METHODS), ("blind", blind_scenarios(), BLIND_METHODS))
    jobs = [[(root / group / f"{case.label}_{method}" / "result.json", case.label, method)
             for case in cases for method in methods] for group, cases, methods in studies]
    missing = [path for batch in jobs for path, _, _ in batch if not path.exists()]
    if require_complete and missing:
        raise ValueError(f"Awaiting {len(missing)} receipts, starting with {missing[0]}")
    formal, blind = ([summarize(*job, *address) for job in batch] for batch in jobs)
    prefix = {f"{rows[0]['case']}_{rows[i]['method']}_{rows[i+2]['method']}": prefix_equality(rows[i], rows[i+2])
              for rows in (formal[start:start+4] for start in range(0, len(formal), 4)) for i in (0, 1)}
    comparison = dict(rates=rates(formal, FORMAL_METHODS), rows=formal, lock_prefix_checks=prefix)
    paired = Counter(f"R0_{'pass' if a['full_pass'] else 'fail'}__R3_{'pass' if b['full_pass'] else 'fail'}"
                     for a, b in zip(blind[::2], blind[1::2]))
    gains, losses = paired["R0_fail__R3_pass"], paired["R0_pass__R3_fail"]
    blind_result = dict(rates=rates(blind, BLIND_METHODS), paired=dict(paired), rows=blind,
                        exact_paired_sign_p=binomtest(gains, gains + losses).pvalue if gains + losses else None)
    baseline.write_atomic(root / "comparison_r0_r3.json", comparison)
    baseline.write_atomic(root / "blind_test_results.json", blind_result)
    baseline.write_atomic(root / "evidence_selection.json", select_evidence(formal, blind, prefix))
    baseline.write_atomic(root / "identification_summary.json",
                          dict(rows=[dict(id=row["id"], **row["identification"]) for row in formal + blind
                                     if row["execution_status"] == "EXECUTED" and row["method"] in ("R2", "R3")],
                               synthetic=baseline.load_json(root / "preflight.json")["synthetic_identification"]))
    print(comparison["rates"], blind_result["rates"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args()
    summarize_all(args.output.resolve(), args.require_complete)


if __name__ == "__main__":
    main()
