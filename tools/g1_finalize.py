"""Assemble the G1 report and acceptance snapshots from completed evidence."""

import math
import time
from pathlib import Path

import numpy as np

from tools.g1_candidate_acceptance import MASTER_ATTACHMENT, MASTER_HASH, render
from tools.g1_candidate_common import CASES, G0, LIMITS, M0, M1, OUT, ROOT, load, sha, write
from tools.g1_candidate_run import S02_CASE, run_folder, verify
from tools.g1_physics_audit import force_window, phase_acceleration


AXES = ("mm", "deg", "mm/s", "deg/s")
SCALE = np.array([1000., 180. / math.pi, 1000., 180. / math.pi])


def path_from_out(p):
    return p.relative_to(OUT).as_posix()


def peaks(value):
    return np.asarray(value["max_40ms_si"]) * SCALE if "max_40ms_si" in value else None


def listed(array, digits=6):
    if array is None:
        return "待评估"
    return " / ".join(f"{x:.{digits}g}" for x in array)


def prior_metrics(name):
    folder = G0 / "runs" / name
    old = load(folder / "metrics.json")
    latch = old["capture"]["latch_time_s"]
    with np.load(folder / "audit_trace.npz", allow_pickle=False) as trace:
        data = {k: trace[k] for k in ("time_s", "wrench_G", "interval_end_wrench_G", "rho_load",
                "interval_end_rho_load", "joint_ddq_rad_s2", "interval_end_joint_ddq_rad_s2",
                "joint_dq_rad_s", "contact_count")}
    contact = np.flatnonzero(data["contact_count"] > 0)
    first = float(data["time_s"][contact[0]]) if len(contact) else None
    old["latch_wrench_20ms"] = force_window(data, latch - .01, latch + .01)
    if first is not None:
        old["first_contact_20ms"] = force_window(data, first, first + .020)
    old["first_contact_s"] = first
    old["acceleration"] = phase_acceleration(data, latch, first)
    return old


def get_replays(name):
    engine = run_folder(name)
    audit = OUT / "audited_runs" / name
    actuator = audit / "actuator_replay.json"
    decision = engine / ("decision_replay.json" if name == S02_CASE else "validation_g1.json")
    decision_record = load(decision)
    if name == S02_CASE:
        decision_pass = bool(decision_record["passed"])
        public_match = (decision_record.get("proposals_and_snapshots_match") is True
                        and decision_record["max_intermediate_error"] < 1e-10)
    else:
        decision_pass = bool(decision_record["decision_replay_passed"])
        public_match = decision_pass
    return {"actuator": load(actuator)["status"], "decision": "PASS" if decision_pass else "FAIL",
            "actuator_file": path_from_out(actuator), "decision_file": path_from_out(decision),
            "archived_decision_stop_match": decision_record.get("stop_reason_match"),
            "public_packet_outputs_match": public_match,
            "public_terminal_decision": decision_record.get("terminal_decision"),
            "original_runner_stop_reason": decision_record.get("recorded_stop_reason"),
            "direct_actuator_qpos_qvel_time": load(actuator)["qpos_qvel_time_max_errors"]}


def evaluate_runs(runs, history):
    result = {}
    for name, data in runs.items():
        capture = data["capture"]
        sync = capture.get("physical_pad_face", {}).get("status", "NOT_EVALUATED")
        post = data["post20"]["status"]
        post_strict = data["post20"].get("strict_linear_0_1mm_s_passed", False)
        latch = data["latch_transition"]["status"]
        safe = data["safety"]["checked_safety_subset"] == "PASS" and not data["legacy_online_safety_events"]
        all_executed = data["runner_status"] == "COMPLETED"
        replay = get_replays(name)
        reasons = []
        if data["prelatch_pair"]["status"] != "PASS":
            reasons.append("PRELATCH_ARCHIVE_PAIR_DIVERGENCE")
        if sync != "PASS":
            reasons.append("PHYSICAL_40MS_SYNC_FAILED" if sync == "FAIL" else "NO_QUALIFIED_40MS_WINDOW")
        if not all_executed:
            reasons.append(data["runner_status"])
        if latch != "PASS":
            reasons.append("LATCH_WINDOW_OR_CONTINUITY")
        if not safe:
            reasons.append("SAFETY_GATE_FAILURE")
        if post != "PASS" or not post_strict:
            reasons.append("POST20_SCOPE_OR_GATES")
        if replay["actuator"] != "PASS" or replay["decision"] != "PASS":
            reasons.append("INDEPENDENT_REPLAY_FAILURE")
        new_peak = peaks(capture.get("physical_pad_face", {}))
        baseline_peak = peaks(history[name]["capture"]["physical_pad_face"])
        gate = "FAIL" if reasons else "PASS"
        result[name] = {"paired_regression_gate": gate, "failure_codes": reasons,
            "runner_status": data["runner_status"], "runner_failure_reason": data["runner_failure_reason"],
            "model_interface_40ms": capture.get("model_interface", {"status": "NOT_EVALUATED"}),
            "physical_face_40ms": capture.get("physical_pad_face", {"status": "NOT_EVALUATED"}),
            "new_latch_site_40ms": capture["new_latch_site"], "post20": data["post20"]["status"],
            "latch": latch, "safety_subset": data["safety"]["checked_safety_subset"],
            "actual_acceleration_diagnostic": data["safety"]["counts"]["acceleration_4rad_s2"],
            "legacy_actual_stop_events": data["legacy_online_safety_events"],
            "prelatch_pair": data["prelatch_pair"], "replay": replay,
            "baseline_physical_40ms_peaks_mm_deg_mm_s_deg_s": baseline_peak,
            "candidate_physical_40ms_peaks_mm_deg_mm_s_deg_s": new_peak,
            "peak_change_mm_deg_mm_s_deg_s": new_peak - baseline_peak if new_peak is not None else None,
            "post20_candidate_relative_motion": data["post20"],
            "peak_load_fraction": data["safety"]["max_load_fraction"],
            "elapsed_after_latch_s": (data["trace_coverage_s"][-1] - capture["latch_time_s"]
                                      if "latch_time_s" in capture else None),
            "full_window_physically_executed": all_executed,
            "controlled_60s": "NOT_EVALUATED"}
    return result


def update(snapshot, key, status, values, evidence, missing, dependency, next_action):
    snapshot[key] = {"status": status, "observed": values, "evidence_files": evidence,
                     "run_ids": list(CASES), "missing": missing, "dependency": dependency,
                     "next_action": next_action, "evidence_level": "新闭环、原始物理数据及独立复算"}


def capture_failure_diagnostics(runs):
    cases = {}
    for name, trial in runs.items():
        with np.load(OUT / "audited_runs" / name / "audit_trace.npz", allow_pickle=False) as trace:
            cap = trial["capture"]
            time = trace["time_s"]
            index = np.flatnonzero((time >= cap["window_s"][0] - 1e-10) &
                                   (time <= cap["window_s"][1] + 1e-10))
            assert len(index) == 21
            physical = trace["face_ep_W"][index]
            legacy = trace["capture_ep_W"][index]
            tool_shift = trace["T_Wface"][index, :3, 3] - trace["T_WE"][index, :3, 3]
            np.testing.assert_allclose(physical, legacy + tool_shift, atol=1e-14, rtol=0)
            i = int(np.argmax(np.linalg.norm(physical, axis=1)))
            cases[name] = {
                "physical_face_status": cap["physical_pad_face"]["status"],
                "model_interface_status": cap["model_interface"]["status"],
                "at_peak_physical_position_time_s": time[index[i]], "e_old_control_W_m": legacy[i],
                "geometric_offset_W_m": tool_shift[i], "e_physical_W_m": physical[i],
                "online_stored_gate_at_latch_si": cap["stored_online_gate_at_latch_si"],
                "online_estimator_margins_at_latch_si": cap["stored_online_gate_margins_si"],
                "target_interface_estimation_error_norms_at_latch_si": cap["actual_interface_estimation_error_norms_at_latch_si"],
                "pre_latch_state_and_input_equivalence": trial["prelatch_pair"],
                "component_status": cap["physical_pad_face"]["passed_components"],
                "source_trace": f"audited_runs/{name}/audit_trace.npz",
            }
    return {"status": "PASS", "cases": cases, "scope": "measured kinematic decomposition and recorded gate",
            "inference": "Rebinding site1 changes the constraint after activation. In these pairs it neither moves the online reference nor improves the pre-latch physical tracking errors."}


def checklist_updates(runs, results):
    updates = {}
    update(updates, "02", "PARTIAL", {"candidate_alignment": "PASS", "unlatch_equivalence": "PASS"},
           ["interface_alignment_tests.json", "unlatch_equivalence.json", "frame_contract.md"],
           ["总纲和完整 G1 在线同步契约的正式冻结"], "G1 实体面同步", "以候选坐标关系建立后续门控修正")
    for col, key in enumerate(("04", "05", "06", "07")):
        observed = {}
        for name, view in results.items():
            cap = view["physical_face_40ms"]
            covered = "passed_components" in cap and runs[name]["capture"]["coverage_complete"]
            status = ("PASS" if cap["passed_components"][col] else "FAIL") if covered else "NOT_EVALUATED"
            observed[name] = {"status": status, "max": cap["max_40ms_si"][col] * SCALE[col] if covered else None,
                              "unit": AXES[col]}
        count = sum(x["status"] == "PASS" for x in observed.values())
        status = "PARTIAL" if count else "FAIL" if any(x["status"] == "FAIL" for x in observed.values()) else "NOT_EVALUATED"
        update(updates, key, status, observed, ["capture_truth_metrics.json", "capture_failure_diagnostics.json"],
               ["合格的 G1 全场景联合资格"], "当前捕获接口闭环准入", "沿用同一 40 ms 联合窗复核")
    update(updates, "11", "PARTIAL",
           {name: r["latch_transition"].get("latch_wrench_20ms") for name, r in runs.items()},
           ["latch_transition_audit.json"], ["G3 冲量与变化率验收门限及正式试验"], "G3", "保留已测峰值与覆盖")
    for key, field in (("12", "latch_transition"), ("13", "post20"), ("14", "post20"), ("15", "post20"),
                       ("16", "post20"), ("17", "momentum")):
        all_data = {name: r[field] for name, r in runs.items()}
        if key in ("13", "14", "15", "16"):
            keys = {"13": ["relative_angular_rad_s"], "14": ["relative_linear_m_s"],
                    "15": ["position_drift_m", "rotation_drift_rad"],
                    "16": ["joint_speed_rad_s", "joint_drift_from_window_start_rad"]}[key]
            all_data = {name: {**{k: r.get("maxima", {}).get(k) for k in keys}, "status": r["status"]}
                        for name, r in all_data.items()}
        update(updates, key, "PARTIAL", all_data, ["latch_transition_audit.json" if key == "12" else "momentum_energy_audit.json"],
               ["对应 G3 或 G4/G5 科学阶段资格"], "正式阶段准入", "从实际覆盖窗口复核")
    update(updates, "23", "PARTIAL", {n: v["replay"] for n, v in results.items()}, ["qualification.json"],
           ["G2–G7 全部核心结论"], "后续科学阶段", "继续逐阶段保存哈希与重放")
    return updates


def book():
    rows = [load(p) for p in sorted((OUT / "operations").glob("*/result.json"))]
    assert all((p / "result.json").exists() for p in (OUT / "operations").iterdir())
    steps = {}
    for row in rows:
        for k, v in row["steps"].items():
            steps[k] = steps.get(k, 0) + v
    all_steps = sum(steps.values())
    cpu = sum(row["cpu_s"] for row in rows)
    elapsed = time.time() - load(OUT / "registration.json")["started_epoch"]
    attempts = sum(row["kind"] == "formal" for row in rows)
    diagnostics = sum(row["static_local"] for row in rows)
    assert all_steps < LIMITS["physics_steps"] and cpu < LIMITS["cpu_s"] and elapsed < LIMITS["wall_s"]
    return {"operation_records": rows, "operations_recorded": len(rows), "steps": steps, "total_physics_steps": all_steps,
            "registered_limits": LIMITS, "formal_attempts": attempts, "static_local_operations": diagnostics,
            "science_candidates": 1, "formal_implementation_versions": 2, "additional_formal_retries": 0,
            "operation_process_cpu_s": cpu,
            "timing_scope": "Process CPU for registered physical, replay and diagnostic operations; orchestration and export are included in elapsed wall time.",
            "elapsed_wall_s_through_closeout": elapsed,
            "remaining": {"physics_steps": LIMITS["physics_steps"] - all_steps,
                          "formal_attempts": LIMITS["formal_attempts"] - attempts,
                          "static_local_diagnostics": LIMITS["static_local_diagnostics"] - diagnostics,
                          "cpu_s": LIMITS["cpu_s"] - cpu, "wall_s": LIMITS["wall_s"] - elapsed},
            "campaign_invocation": ".\\tools\\run_s03r0.ps1 -m tools.g1_candidate_run campaign",
            "campaign_v1_process_exit_code": 1,
            "campaign_v1_stop_location": "H1 output directory reservation before plant construction",
            "campaign_v1_stop_receipt": "h1_deferred_v1/deferred_before_dynamics.json",
            "H1_implementation_v2_invocation": ".\\tools\\run_s03r0.ps1 -m tools.g1_index_compatibility run-h1"}


def text(path, content):
    with path.open("x", encoding="utf-8", newline="\n") as f:
        f.write(content)


def report(runs, history, results, qualification, ledger):
    geo = load(OUT / "geometry_counterexample.json")
    tests = load(OUT / "interface_alignment_tests.json")["tests"]
    peak = np.max([x["max_site_residual_m_rad"] for x in tests], axis=0)
    lines = ["# G1 实体面锁紧接口配对报告", "",
       f"软件审计 `{qualification['software_audit']}`，G1 科学资格 `{qualification['status']}`，G2 准入 `NOT_ADMITTED`。"
       f"实际执行 {len(runs)} 条配对，从各自原始 home 和释放初态积分。",
       "", "## 静态接口与锁紧前", "",
       f"M0 在实体面精确配合时相差 {geo['translation_norm_m']*1000:.9f} mm、{np.rad2deg(geo['rotation_norm_rad']):.9f}°。"
       f"M1 使用几何推导的新站点，三种整体变换和合法构型的残差上界为 {peak[0]:.3g} m、{peak[1]:.3g} rad。",
       "三个原控制配置中，未锁紧等价性逐步比较了状态、执行器、旧命名站点、几何和公开传感数据。",
       "短诊断停止前缀与支撑平面反例保留，实际闭环采用原安全门。[模型差异](model_diff.json) · [短诊断](kinematics_validation.json)",
       "", "## 锁紧前 40 ms 四项峰值", "",
       "四列量纲顺序为 mm、°、mm/s、°/s。全部取同一 21 样本窗口，端点由实际激活事件核验。", "",
       "| 场景 | M0 实体面 | M1 旧控制接口 | M1 新锁紧站点 | M1 独立实体面 | M1 实体同步 | 配对回归 |",
       "| --- | --- | --- | --- | --- | --- | --- |"]
    for name, run in results.items():
        cap = runs[name]["capture"]
        lines.append(f"| {name} | {listed(run['baseline_physical_40ms_peaks_mm_deg_mm_s_deg_s'])} | "
                     f"{listed(peaks(cap.get('model_interface', {})))} | {listed(peaks(cap['new_latch_site']))} | "
                     f"{listed(run['candidate_physical_40ms_peaks_mm_deg_mm_s_deg_s'])} | "
                     f"{run['physical_face_40ms']['status']} | {run['paired_regression_gate']} |")
    lines += ["", "## 锁紧过渡、动量与重放", "",
       "| 场景 | M0 / M1 锁紧 ±10 ms 峰值力 N | M0 / M1 峰值力矩 N·m | M1 力冲量 N·s | M1 全时峰值 rho | M1 最大 ΔP kg·m/s | M1 最大 ΔH_C kg·m²/s | 20 s | 执行器 / 决策 |",
       "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for name, run in results.items():
        old, new = history[name]["latch_wrench_20ms"], runs[name]["latch_transition"].get("latch_wrench_20ms", {})
        forces = listed([old["peak_interface_force_N"], new["peak_interface_force_N"]]) if "peak_interface_force_N" in new else "待评估"
        moments = listed([old["peak_interface_moment_Nm"], new["peak_interface_moment_Nm"]]) if "peak_interface_moment_Nm" in new else "待评估"
        impulse = f"{new['force_impulse_Ns']:.6g}" if new.get("coverage_complete") else "窗口未覆盖"
        p, h = [runs[name]["momentum"][k]["maximum_drift"] for k in ("P_W", "H_C_W")]
        lines.append(f"| {name} | {forces} | {moments} | {impulse} | {run['peak_load_fraction']:.6g} | "
                     f"{p:.6g} | {h:.6g} | {run['post20']} | {run['replay']['actuator']} / {run['replay']['decision']} |")
    r01_terminal = runs["N209_R01"]["latch_transition"]["terminal_gate_observation"]
    lines += ["", "冲量与力变化率保留实际覆盖、积分值及原阈值适用性。G3 的低冲击联合资格仍待验证。",
       "上表 M1 峰值按各自实际覆盖前缀计算。三条试验的锁紧后正侧均不足 10 ms。"
       f"R01 终止样点的原载荷比为 {r01_terminal['legacy_recorded_load_fraction']:.6g}，"
       f"以末次已完成时段的输入复核为 {r01_terminal['independently_replayed_load_at_last_applied_input']:.6g}。",
       "抓后记录末端—目标接口保持，及扣除运输项后的目标—基座相对六维保持。20 s 检查使用锁紧后的固定末 2 s。",
       "[捕获真值](capture_truth_metrics.json) · [事件与载荷](latch_transition_audit.json) · [相对运动及动量](momentum_energy_audit.json)",
       "", "## 三场景资格", ""]
    for name, view in results.items():
        codes = "、".join(f"`{x}`" for x in view["failure_codes"]) or "本轮配对各门满足"
        lines.append(f"- {name} 原流程 `{view['runner_status']}`。{codes}。")
    brake = load(OUT / "brake_diagnostics.json")
    p0 = listed([r["peak_rho"] for r in brake["M0_record"]["predictions"]])
    p1 = listed([r["peak_rho"] for r in brake["M1_record"]["predictions"]])
    ms = round(1000 * results["N209_R04"]["elapsed_after_latch_s"])
    lines += ["", f"H1 在冻结配对门限下的状态为 `{qualification['H1_regression']}`。"
              f"原 H1 完成 20 s 抓后任务，候选在锁紧 {ms} ms 后的制动预测没有可接受候选。"
              f"原运行同一时刻的预测峰值载荷比为 {p0}，候选为 {p1}。"
              f"独立重放该样点的实际载荷比为 {brake['candidate_actual_terminal_rho_last_completed_input']:.6g}。",
              "三个有效科学配置逐字段核对一致。名义轨迹仅有实体位置分量超门，末次确认窗内的状态和已施加输入与历史逐步一致。候选站点更正从锁紧激活时开始影响植物。",
              "加速度超门按实际样点、关节和锁紧阶段记录。相同未锁紧动力学允许检验偏置作用时段，后续因果结论仍需相应干预测试。",
              "[资格](qualification.json) · [实体位置误差分解](capture_failure_diagnostics.json) · [H1 制动诊断](brake_diagnostics.json) · [关节加速度](acceleration_diagnostics.json) · [40 ms 对比图](figures/capture_40ms.svg)",
              "", "## 范围与交接", "",
              f"累计 {ledger['total_physics_steps']:,} 个新积分步，正式闭环 {ledger['formal_attempts']} 次。各引擎日志、决策和执行器重放各自有独立收据。",
              "60 s 闭环保持仍待评估。总纲保持候选状态。当前最终项目验收为 `NOT_ADMITTED`。",
              "[运行账本](run_ledger.json) · [执行后原表](acceptance/after/master_acceptance_review.md) · [交接](handoff.json)", ""]
    if not results[S02_CASE]["replay"]["archived_decision_stop_match"]:
        decision = results[S02_CASE]["replay"]
        lines += ["## S02 决策重放口径", "",
                  f"公开包重放的提案和在线状态一致性为 `{decision['public_packet_outputs_match']}`。"
                  f"公共控制决策为 `{decision['public_terminal_decision']}`，原外置真值停止为 `{decision['original_runner_stop_reason']}`。"
                  "原组合验证器的终止标签对照保留失败状态，独立执行器重放和停止证据另有记录。",
                  "[S02 决策重放](engines/S02/runs/S02_E0_C2/decision_replay.json)", ""]
    text(OUT / "report.md", "\n".join(lines))


def finalize():
    identity = verify()
    runs = {name: load(OUT / "audited_runs" / name / "metrics.json") for name in CASES}
    history = {name: prior_metrics(name) for name in CASES}
    results = evaluate_runs(runs, history)
    ledger = book()
    assert ledger["formal_attempts"] == len(CASES)
    write(OUT / "run_ledger.json", ledger)
    write(OUT / "capture_truth_metrics.json", {"limits_si": [1e-4, math.radians(.05), 1e-3, math.radians(.2)],
          "original_model_id": identity["models"]["M0"], "candidate_model_id": identity["models"]["M1"],
          "cases": {n: {"M0": history[n]["capture"], "M1": r["capture"], "prelatch_pair": r["prelatch_pair"]}
                    for n, r in runs.items()}})
    write(OUT / "capture_failure_diagnostics.json", capture_failure_diagnostics(runs))
    write(OUT / "latch_transition_audit.json", {"cases": {n: {"M0": history[n]["weld"],
          "M0_latch_wrench_20ms": history[n]["latch_wrench_20ms"], "M1": r["latch_transition"]}
          for n, r in runs.items()}, "contact_window_s": .020, "latch_neighbourhood_s": [-.010, .010],
          "low_impact_impulse_gate": "NOT_EVALUATED"})
    write(OUT / "momentum_energy_audit.json", {"cases": {n: {
        "M0_momentum": history[n]["momentum"], "M1_momentum": r["momentum"], "M1_energy": r["energy"],
        "M0_post20": history[n]["relative"]["post20"], "M1_post20": r["post20"], "M1_safety": r["safety"]} for n, r in runs.items()},
        "controlled_60s": "NOT_EVALUATED"})
    write(OUT / "acceleration_diagnostics.json", {"scope": "4 rad/s^2 right and left interval limits by stage",
          "cases": {n: {"M0": history[n]["acceleration"], "M1": r["acceleration"]} for n, r in runs.items()},
          "causal_scope": "Site1 comparison can separate pre-latch and post-latch effects. No independent control or contact model intervention."})
    old_brake = CASES["N209_R04"] / "governor.json"
    new_brake = run_folder("N209_R04") / "governor.json"
    failed = [r for r in load(new_brake) if r["chosen"] is None]
    assert len(failed) == 1
    brake_time = failed[0]["time"]
    old_at_time, = [r for r in load(old_brake) if abs(r["time"] - brake_time) < 1e-10]
    write(OUT / "brake_diagnostics.json", {
        "run": "N209_R04", "G1_candidate_regressed": True, "decision_time_s": brake_time,
        "M0_record": old_at_time, "M1_record": failed[0],
        "M0_source": old_brake.as_posix(), "M0_sha256": sha(old_brake),
        "M1_source": path_from_out(new_brake), "M1_sha256": sha(new_brake),
        "candidate_actual_terminal_rho_last_completed_input": runs["N209_R04"]["latch_transition"]["terminal_gate_observation"]["independently_replayed_load_at_last_applied_input"],
        "interpretation": "logged prior-model predictions and independently evaluated actual terminal load",
    })
    passed = sum(r["paired_regression_gate"] == "PASS" for r in results.values())
    all_actuator = all(r["replay"]["actuator"] == "PASS" for r in results.values())
    all_decision = all(r["replay"]["decision"] == "PASS" for r in results.values())
    software = "PASS" if all_actuator and all_decision and all(r["prelatch_pair"]["status"] == "PASS" for r in results.values()) else "PARTIAL"
    if any(r["physical_face_40ms"]["status"] == "FAIL" for r in results.values()):
        blocker = "PHYSICAL_40MS_SYNC_FAILED"
        next_action = "待授权后，单独修订在线控制接口与捕获门的实体面映射，再按原四项门限验证两条名义轨迹及 H1"
    else:
        blocker = "FULL_G1_ADMISSION_GAPS"
        next_action = "核定首个未通过的 G1 门限，独立追踪锁紧后载荷与安全证据"
    qualification = {"phase": "G1", "status": "PARTIAL" if passed else "FAIL", "software_audit": software,
          "candidate_implementation": "PASS", "unit_checks": "PASS", "actuator_replay": "PASS" if all_actuator else "FAIL",
          "decision_replay": "PASS" if all_decision else "FAIL", "paired_regression_passes": passed,
          "G2_admission": "NOT_ADMITTED", "final_project_acceptance": "NOT_ADMITTED",
          "first_unclosed_gate": blocker, "H1_regression": results["N209_R04"]["paired_regression_gate"],
          "H1_config_diff": load(run_folder("N209_R04") / "g1_run_identity.json")["science_config_diff"],
          "model_ids": identity["models"], "results": results, "controlled_60s": "NOT_EVALUATED",
          "checklist_updates": checklist_updates(runs, results), "next_action": next_action}
    write(OUT / "qualification.json", qualification)
    render("after")
    report(runs, history, results, qualification, ledger)
    write(OUT / "handoff.json", {
        "phase": "G1", "status": qualification["status"], "software_audit": software, "G2_admission": "NOT_ADMITTED",
        "completion_scope": "bounded authorized weld-only candidate, actual paired regression and independent evaluation",
        "M0": {"id": identity["models"]["M0"], "scene": M0.relative_to(ROOT).as_posix(), "sha256": sha(M0)},
        "M1": {"id": identity["models"]["M1"], "scene": M1.relative_to(ROOT).as_posix(), "sha256": sha(M1)},
        "completed": ["before and after 27-item traceable acceptance", "static and compiled checks", "three identified closed-loop attempts",
                      "actuator and decision replay", "independent truth analysis"],
        "pending": ["full G1 qualification", "60 s closed-loop hold", "G2 through G7", "master plan ratification"],
        "evidence_gaps": [{"case": n, "codes": r["failure_codes"]} for n, r in results.items() if r["failure_codes"]],
        "remaining_budget": ledger["remaining"], "first_unclosed_gate": blocker,
        "only_next_phase": "G1 follow-up pending scoped owner decision", "next_action": next_action,
        "scope_for_current_round": "read-only evidence handling and preserve M0/M1 data",
        "permissions_still_required": ["online physical control task, reference and gate changes", "solver or safety gate changes"],
        "report": "report.md", "qualification": "qualification.json", "reproduction": "REPRODUCE.md",
        "resume": "Verify operation result receipts and actual process state; keep any stopped prefix and its original attempt count."})
    text(OUT / "NEXT_CODEX_PROMPT.md", "# 下一轮 G1 指令草案\n\n"
         "先读取本轮报告、资格、交接和响应的已登记 500 Hz 原始轨迹。核对两份总纲原表验收与模型、配置和源码 SHA-256。\n\n"
         f"当前首个未闭合条件为 `{blocker}`。{next_action}。权限以项目负责人的明确范围为准。\n\n"
         "在同一物理模型、原 40 ms 四项门限和原安全规则下，用两条名义与 H1 实证前后变化。保留 20 s 固定末窗、独立双重放及失败前缀。\n")
    text(OUT / "EXPERIMENT_TRACKER.md", "# G1 实验追踪\n\n"
         "| 环节 | 证据 |\n| --- | --- |\n"
         "| 原表与预注册 | [执行前验收](acceptance/before/master_acceptance_review.md) · [冻结计划](EXPERIMENT_PLAN.md) |\n"
         "| 几何校准与三配置编译 | [旧模型反例](geometry_counterexample.json) · [模型差异](model_diff.json) |\n"
         "| 未锁紧对照及模块诊断 | [等价性](unlatch_equivalence.json) · [G1.5](kinematics_validation.json) |\n"
         "| 三场景与独立重放 | [运行账本](run_ledger.json) · [科学资格](qualification.json) |\n"
         "| 可追踪的阶段结论 | [报告](report.md) · [执行后验收](acceptance/after/master_acceptance_review.md) · [交接](handoff.json) |\n")
    print(qualification["status"], software, "first unclosed gate", blocker)


if __name__ == "__main__":
    finalize()
