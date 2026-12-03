"""Generate the unchanged master checklist against versioned evidence."""

import argparse
import hashlib
import json
import math
import os
import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output/g1_weld_candidate"
MASTER_ATTACHMENT = ROOT.parent.parent / "Downloads/master_execution_plan_md.md"
MASTER_HASH = "faff486e10f5d07f949717cd9c19b02b20ab6e7ba14de8fe883acfdbab631880"
G0 = ROOT.parent / "s03r0/output/fpmfc/system_capture/S03R0"
G1 = ROOT / "output/g1_interface_sync"
S02 = ROOT / "output/fpmfc/system_capture/S02"
S03 = ROOT / "output/fpmfc/system_capture/S03"
N209 = ROOT / "output/fpmfc/n209_paper_system"
CASES = {
    "S02_E0_C2": S02 / "runs/E0_C2",
    "N209_R01": N209 / "runs/R01_V2_nominal",
    "N209_R04": N209 / "runs/R04_V2_H1",
}


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for part in iter(lambda: f.read(2 ** 20), b""):
            h.update(part)
    return h.hexdigest()


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def save(path, value):
    with Path(path).open("x", encoding="utf-8", newline="\n") as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def detailed_rows(g0, cap, post, force):
    """Explicit interpretation of each criterion; checklist wording is parsed below."""
    old_weld = G1 / "latch_consistency.json"
    g0_qual = G0 / "qualification.json"
    g0_cap = G0 / "capture_truth_metrics.json"
    g0_post = G0 / "baseline_relative_motion_audit.json"
    g0_momentum = G0 / "momentum_energy_audit.json"
    s03_qual = S03 / "qualification.json"
    s02_qual = S02 / "qualification.json"
    n209_qual = N209 / "qualification_matrix.json"
    scenario_ids = list(CASES)
    thresholds = g0["capture_limits_si"]
    labels = ["m", "rad", "m/s", "rad/s"]
    rows = {
        "01": ("PASS", "G0 存档物理边界与三条轨迹",
               {"base_kg": 500, "free_joints": ["base_free_joint", "target_free_joint"], "actuators": 7,
                "external_force_violations": {n: v["counts"]["external_force_samples"] for n, v in force.items()}},
               [G0 / "frame_contract.json", g0_qual, G0 / "completion_audit.json"], scenario_ids, [], None, "随候选编译与重放复核"),
        "02": ("PARTIAL", "G0 坐标契约与 G1 实体配合",
               {"coordinates_recorded": True, "old_weld_translation_m": load(old_weld)["conflicting_translation_m"]},
               [G0 / "frame_contract.md", G1 / "frame_contract.json", old_weld], scenario_ids,
               ["项目负责人对总纲及配合契约的正式冻结"], "G1 接口一致性", "核验候选锁紧站点与实体几何"),
        "03": ("PARTIAL", "G0 四组 20/60 s 数值标定及保持候选门限",
               g0["numerical_threshold_values"], [G0 / "mission_contract.json", G0 / "numerical_thresholds.json"],
               ["nominal_free", "H1_free", "nominal_welded", "H1_welded"],
               ["G5 契约正式冻结及闭环用途确认"], "G5 阶段准入", "保留门限与校准的适用域"),
        "08": ("FAIL", "S03 H2 理想域已执行前缀",
               {"B01": "NO_VERIFIED_CONTROL at 5.900 s", "P02": "PREDICTION_REJECTED at 6.440 s",
                "P03": "PREDICTION_REJECTED at 6.440 s"},
               [S03 / "report.md", s03_qual], ["B01", "P02", "P03"], ["S03R1 的 H2 合格捕获"],
               "G1 科学准入", "按总纲送交 S03R1"),
        "09": ("PARTIAL", "S03 B1/B2 配对及规划变量权限",
               {"planning_authority": "PASS", "paired_full_capture_passes": 0, "paired_trials": 4},
               [S03 / "report.md", s03_qual], ["P00", "P01", "P02", "P03"], ["完整任务公平配对的臂形增量收益"],
               "G2 名义及 H2 全流程准入", "保留共同前缀证据"),
        "10": ("NOT_EVALUATED", "G3 正交柔顺接触专项", None,
               [G0 / "handoff.json", s03_qual], [], ["目标接口下互补子空间控制专项验收"], "G1–G2 准入",
               "待 G3 专项"),
        "11": ("PARTIAL", "G0 已执行载荷与 G3 固定窗验收",
               {"peak_rho": {n: v["max_load_fraction"] for n, v in force.items()}},
               [g0_qual, g0_momentum], scenario_ids, ["G3 有资格的变化率与固定窗口冲量验收"],
               "G3 实验与门限", "保留峰值并测量过渡冲量"),
        "12": ("PARTIAL", "三条历史模拟锁紧事件及 G3 资格",
               {"same_time_qpos_qvel_jump": {n: [[e["qpos_jump"], e["qvel_jump"]]
                for e in r["weld"]["event_checks"]] for n, r in load(g0_momentum)["runs"].items()}},
               [g0_momentum, g0_qual, old_weld], scenario_ids, ["G3 全部物理门限的正式锁紧资格"],
               "G1 及 G3 准入", "比较实体配合、约束功与事件连续性"),
        "15": ("PARTIAL", "锁紧后 [18,20] s 固定窗相对位姿诊断",
               {n: {key: r["post20"]["maxima"][key] for key in ("position_drift_m", "rotation_drift_rad")}
                for n, r in post.items()}, [g0_post, g0_qual], scenario_ids, ["G5 控制器与契约资格"], "G5",
               "沿用固定窗口起点复核"),
        "16": ("PARTIAL", "原轨迹关节速度与相对窗口起点的漂移",
               {n: {key: r["post20"]["maxima"][key] for key in ("joint_speed_rad_s", "joint_drift_from_window_start_rad")}
                for n, r in post.items()}, [g0_post, g0_qual], scenario_ids, ["一次性锁存 q* 的原始事件"], "G5",
               "区分窗口起点诊断与控制器锁存"),
        "17": ("PARTIAL", "历史全任务总动量与共同旋转残差",
               {"fixed_gates": load(g0_qual)["fixed_momentum_gates"],
                "residuals_rad_s": {n: [r["post20"]["maxima"][k] for k in
                  ("corotation_base_rad_s", "corotation_target_rad_s")] for n, r in post.items()}},
               [g0_momentum, g0_post, g0_qual], scenario_ids, ["已冻结的共旋残差成功门限与 G4/G5 正式资格"],
               "G5 契约", "量化候选残差并等待正式门限"),
        "18": ("NOT_EVALUATED", "独立锁紧后 60 s 闭环",
               {"zero_control_calibrations": 4, "historical_complete_60s_windows": 0},
               [G0 / "numerical_thresholds.json", g0_qual], [], ["合格的 60 s 控制轨迹与独立重放"],
               "G5 准入", "按阶段安排 60 s 保持"),
        "19": ("FAIL", "S02 的噪声加时延联合已见条件",
               {n: load(S02 / "runs" / n / "completion.json")["status"] for n in ("E1", "E2")},
               [S02 / "report.md", s02_qual, S02 / "runs/E1/config.json", S02 / "runs/E2/config.json"],
               ["E1", "E2"], ["S02R 独立联合扰动成功"], "G6 准入", "保留两条前缀及捕获门失败"),
        "20": ("PARTIAL", "已见未知惯量场景拟议鲁棒域",
               {"R04_V2_H1": "COMPLETED", "R02_V2_H2": load(N209 / "runs/R02_V2_H2/metrics.json")["status"]},
               [N209 / "runs/R04_V2_H1/config.json", N209 / "runs/R02_V2_H2/metrics.json", n209_qual],
               ["R04_V2_H1", "R02_V2_H2"], ["全鲁棒域有资格的覆盖"], "G6 准入", "保留 H1 成功与 H2 失败"),
        "21": ("NOT_EVALUATED", "G6 Blind-Val 一次性独立验收",
               {"N209_new_holdouts": load(n209_qual)["new_holdouts"]}, [n209_qual, G0 / "handoff.json"],
               [], ["有隔离证明的冻结盲测集、全任务轨迹与重放"], "G6 事前划分", "待非理想域开发完成"),
        "22": ("NOT_EVALUATED", "G7 五组控制器与抓后消融", None, [s03_qual, N209 / "ablation_summary.json"],
               [], ["同一契约下五组全流程与抓后配对证据"], "G7 准入", "执行总纲规定的配对先决条件"),
        "23": ("PARTIAL", "已有阶段可溯源证据以及全项目范围",
               {"G0_independent_replay_receipts": 7, "G0_unique_tasks": 3, "S03_dual_replay": load(s03_qual)["dual_replay"]},
               [G0 / "completion_audit.json", G0 / "experiment_manifest.json", S03 / "experiment_manifest.json"],
               scenario_ids, ["G1–G7 全部核心结论的闭环证据"], "后续科学阶段", "随各阶段补齐对应证据"),
        "P1": ("PARTIAL", "约化能量与纯阻尼有限时域证据",
               {"theory": load(g0_qual)["theoretical_C3_universal_drift"], "controlled_60s": load(g0_qual)["controlled_60s_holding"]},
               [G0 / "THEORY_REVIEW.md", g0_momentum, g0_qual], scenario_ids,
               ["非零角动量条件下预登记 60 s 数值配对"], "G4–G5", "以条件性命题检验离心漂移"),
        "P2": ("PARTIAL", "G0 与 S03 已归档图表",
               {"G0_png_count": len(list((G0 / "figures").glob("*.png")))},
               [G0 / "REPRODUCE.md", S03 / "REPRODUCE.md"], [], ["Fig. 1–6 与 Table I–IV 全部可一键生成"],
               "G2–G7 数据", "保留已可重建的图表与脚本"),
        "P3": ("PARTIAL", "存档负结果与论文讨论",
               {"S03_and_noise_prefixes_archived": True, "G5_60s_controlled": "NOT_EVALUATED"},
               [S03 / "report.md", S02 / "report.md", G0 / "THEORY_REVIEW.md"], ["P00", "P01", "P02", "P03", "E1", "E2"],
               ["长时漂移对照及完整论文论证"], "G5及论文整合", "保留真实失败与其适用范围"),
        "P4": ("PARTIAL", "名义系统运行计时与复现范围",
               {"certified": load(s03_qual)["real_time"], "S02_latency": load(S02 / "runs/E0_C2/timing.json")["realtime"]},
               [S02 / "runs/E0_C2/timing.json", S03 / "compute_profile.json", S03 / "REPRODUCE.md"],
               ["E0_C2"], ["全仓库端到端抽检与两个频率的实时期限证据"], "完整系统与 G7", "沿用分层计时口径"),
    }
    for col, row_id in enumerate(("04", "05", "06", "07")):
        values = {name: {"value": x["physical_pad_face"]["max_40ms_si"][col], "unit": labels[col],
                         "status": "PASS" if x["physical_pad_face"]["passed_components"][col] else "FAIL"}
                  for name, x in cap.items()}
        rows[row_id] = ("PARTIAL", "三条历史轨迹实体面 40 ms 的单项结果",
                        {"limit": thresholds[col], "unit": labels[col], "scenarios": values},
                        [g0_cap, g0_qual, old_weld], scenario_ids,
                        ["原 G1 完整任务资格"], "实体面四项联合达标及 G1 完整资格", "用同窗独立复算候选轨迹")
    for key, row_id in (("relative_angular_rad_s", "13"), ("relative_linear_m_s", "14")):
        rows[row_id] = ("PARTIAL", "三条历史轨迹锁紧后 [18,20] s",
                        {name: r["post20"]["maxima"][key] for name, r in post.items()},
                        [g0_post, g0_qual], scenario_ids, ["G4/G5 科学资格与契约冻结"], "G4/G5", "保持原窗口与运输项复算")
    return rows


def render(stage):
    assert sha(MASTER_ATTACHMENT) == sha(ROOT / "MASTER_EXECUTION_PLAN.md") == MASTER_HASH
    rows_out = OUT / "acceptance" / stage
    rows_out.mkdir(parents=True, exist_ok=False)
    g0_qual = load(G0 / "qualification.json")
    g0 = load(G0 / "mission_contract.json")
    capture = load(G0 / "capture_truth_metrics.json")
    sources = detailed_rows(g0, capture, load(G0 / "baseline_relative_motion_audit.json")["runs"], g0_qual["physics_safety"])
    outcome = load(OUT / "qualification.json") if stage == "after" else None
    model_sha = sha(ROOT / "models/flexiv_rizon4s_n206_tool_scene.xml")
    master = (ROOT / "MASTER_EXECUTION_PLAN.md").read_text(encoding="utf-8")
    table_begin = False
    items = []
    for line_number, line in enumerate(master.splitlines(), 1):
        if line.startswith("## 7. "):
            table_begin = True
        match = re.fullmatch(r"- \[ \] \*\*((?:\d{2}|P[1-4]))\.\*\* (.*)", line)
        if not table_begin or not match:
            continue
        item_id, original_text = match.groups()
        status, scope, observed, paths, ids, missing, dependency, action = sources[item_id]
        level = "已读取存档独立复算与资格" if any(p.is_relative_to(G0) for p in paths) else "已读取历史资格与记录"
        if outcome and item_id in outcome["checklist_updates"]:
            change = outcome["checklist_updates"][item_id]
            status, observed = change["status"], {"historical": observed, "candidate": change["observed"]}
            scope += "及本轮独立候选"
            paths = paths + [OUT / p for p in change["evidence_files"]]
            ids = ids + change["run_ids"]
            missing, dependency, action = change["missing"], change["dependency"], change["next_action"]
            level = change["evidence_level"]
        evidence = []
        for path in paths:
            evidence.append({"path": path.as_posix(), "sha256": sha(path)})
        items.append(dict(
            item_id=item_id, original_text=original_text, source_plan_path=MASTER_ATTACHMENT.as_posix(),
            source_lines=[line_number, line_number], criterion=original_text, scope=scope, status=status,
            observed_value=observed, evidence_path=[p.as_posix() for p in paths], run_id=ids,
            model_id=["M0"] + (["M1"] if outcome and item_id in outcome["checklist_updates"] else []),
            source_sha256=MASTER_HASH, model_xml_sha256=model_sha, evidence=evidence, evidence_level=level,
            missing_evidence=missing, blocking_dependency=dependency, next_action=action,
            reason_code="MISSING_OR_UNQUALIFIED_EVIDENCE" if missing else None,
            master_checkmark_supported=status == "PASS",
        ))
    assert len(items) == 27 and {x["item_id"] for x in items} == set(sources)
    categories = {
        "实体接口四项同步": ["04", "05", "06", "07"],
        "低冲击可靠锁紧": ["10", "11", "12"],
        "目标—基座六维相对静止": ["13", "14", "15", "18"],
        "机械臂稳定构型": ["16", "18"],
        "动量与安全": ["01", "11", "17"],
        "组合体共同运动一致性": ["17"],
        "非理想域独立验证": ["19", "20", "21"],
        "力位形增量贡献": ["09", "10", "22"],
        "完整证据链": ["23", "P2", "P3", "P4"],
    }
    result = {"snapshot": stage, "plan_status": "FROZEN_CANDIDATE_V1", "plan_sha256": MASTER_HASH,
              "source_plan_path": MASTER_ATTACHMENT.as_posix(), "items": items, "coverage_check": categories}
    save(rows_out / "master_acceptance_matrix.json", result)
    doc = ["# 总纲原表逐项验收", "",
           f"{'执行前' if stage == 'before' else '执行后'}快照。原总纲为 `FROZEN_CANDIDATE_V1`。",
           f"源文档为 `{MASTER_ATTACHMENT.as_posix()}`，SHA-256 为 `{MASTER_HASH}`。",
           "[机器验收矩阵](master_acceptance_matrix.json)", "",
           "| 编号 | 原条目 | 状态 | 当前证据 | 缺口 |",
           "| --- | --- | --- | --- | --- |"]
    for row in items:
        links = " · ".join(f"[{Path(p).name}]({Path(os.path.relpath(p, rows_out)).as_posix()})" for p in row["evidence_path"])
        doc.append(f"| {row['item_id']} | {row['original_text']} | {row['status']} | {links} | {'，'.join(row['missing_evidence']) or '本项证据齐备'} |")
    doc += ["", "## 九类目标覆盖", ""]
    doc += [f"- {name}对应 " + "、".join(ids) + "。" for name, ids in categories.items()]
    doc += ["", "共旋残差在第 17 项保留量化值，成功门限仍待正式冻结。动量和安全的分量门限还见总纲第 1.1、3.3 和 G5 小节。",
            "既有 20 s 固定窗测量、历史重放与科学阶段资格都按证据原有时域记录。", ""]
    (rows_out / "master_acceptance_review.md").write_text("\n".join(doc), encoding="utf-8", newline="\n")
    print(rows_out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("snapshot", choices=["before", "after"])
    render(parser.parse_args().snapshot)
