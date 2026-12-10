"""Publish the experiment contracts, local evidence index and final Stage 2 report."""

import argparse
from collections import Counter
from pathlib import Path
from subprocess import check_output
from sys import executable

from v6_mujoco.dual_robust_capture.run import compile_ledger, result_receipt
from v6_mujoco.dual_robust_capture.scenes import SENSOR_LEVELS, baseline


FIXED_BASE = "7654797f5dd051eaade6d20aebb86966914d801e"
METHODS = ("R0", "R1", "R2", "R3")
SCIENCE_FILES = (
    ("感知时延下的捕获", "fig1_delay_robust_capture"),
    ("微小力测量与自适应柔顺", "fig2_uncertainty_aware_compliance"),
    ("惯性辨识与可辨识性", "fig3_inertial_estimation_and_observability"),
    ("同初态闭链消旋配对", "fig4_robust_closed_chain_detumbling"),
    ("正式与冻结随机矩阵", "fig5_robustness_benchmark"),
)
MEDIA_FILES = (
    ("四视角视频", "full_mission_four_views.mp4"), ("八帧矩阵 PDF", "eight_frame_matrix.pdf"),
    ("八帧矩阵 PNG", "eight_frame_matrix.png"), ("全阶段末端误差", "end_effector_pose_error.pdf"),
    ("基座偏移", "base_displacement.pdf"), ("关节位置与速度", "joint_position_and_velocity.pdf"),
    ("关节角加速度与电机力矩", "joint_acceleration_and_motor_torque.pdf"),
    ("逐拍末端位姿分量", "end_effector_pose_components.csv"),
)


def write_md(path, lines):
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_contracts(root, frozen, proof):
    baseline.write_atomic(root / "sensor_contract.json", dict(
        version=1, physical_dt_s=.002, pose_period_s=.004, force_period_s=.002,
        clock="Physical sample time, first feasible arrival tick, and controller use time",
        wrench="Port-equivalent action on the target at the capture site. Rotation uses sample-time tool axes.",
        normal="Tool-local +Z component of the same measured wrench. Post-lock it includes the weld reaction.",
        calibration="First 0.20 s using an open-gap check greater than 25 mm on measured geometry.",
        levels=[dict(level=f"F{i}", force_sigma_N=s[0], force_bias_bound_N=s[1], torque_sigma_Nm=s[2],
                     torque_bias_bound_Nm=s[3], translation_sigma_m=s[4], orientation_sigma_deg=s[5],
                     force_resolution_N=.005 if i else 0., torque_resolution_Nm=.0001 if i else 0.)
                for i, s in enumerate(SENSOR_LEVELS)],
        true_safety_confirmation="40 ms and 21 consecutive positive actual contact samples",
        isolation=proof["isolation"],
    ))
    baseline.write_atomic(root / "inertial_uncertainty.json", dict(
        mass_kg=[14., 26.], prior_mass_kg=20., com_norm_max_m=.020, principal_second_moments_kg_m2=[.105, .195],
        prior_inertia_kg_m2=[.3, .3, .3], physical_model_samples=9, regression_window_s=.16, update_period_s=.04,
        physical_projection="Positive COM-centered mass second moments, positive mass and bounded COM offset",
        formal_and_blind=frozen["registered"],
    ))
    controller = frozen["controller"]
    write_md(root / "EXPERIMENT_PLAN.md", [
        "# Stage 2 冻结实验协议",
        "",
        f"固定基线 {FIXED_BASE}。正式运行源码指纹为 {frozen['code_sha256']}。"
        "全部实验使用当前工作树的原始自由漂浮物理模型，采用 2 ms RK4 和 Newton 1e-12 停止容差。",
        "",
        f"对准 {controller['alignment_s']:.1f} s，接近终点 {controller['alignment_s'] + controller['approach_s']:.1f} s。"
        "双口错峰和臂形偏移为零。名义预压目标 0.24 N，鲁棒参考上限 0.42 N。"
        "真实锁紧资格要求 40 ms 正力连续采样，原载荷、位姿、运动及截止时间门限继续生效。",
        "",
        "| 方法 | 鲁棒捕获 | 鲁棒抓后 |",
        "|---|---|---|",
        "| R0 | — | — |",
        "| R1 | ✓ | — |",
        "| R2 | — | ✓ |",
        "| R3 | ✓ | ✓ |",
        "",
        "正式矩阵在 T00–T13 上执行全部四个方法。冻结随机集在全单位球面抽取初始轴，"
        "独立采样转速、目标质量、质心偏移和物理一致惯量，独立设置两通道时延及 F0–F2 测量等级。"
        "随机采样使用固定种子，所有 32 组均进入 R0/R3 分母。完整任务要求实际双锁、全部安全约束、"
        "双锁后运行 20 s 及最终保持资格。配对使用相同外生扰动并检查 R0/R2 与 R1/R3 的第二锁前轨迹。",
        "",
        "总预算 250 万积分步与 4 h 墙钟。正式输出、随机设置和独立重放的证据均保存在此目录。",
        "",
        "[冻结协议](frozen_protocol.json) · [传感契约](sensor_contract.json) · [惯性参数集合](inertial_uncertainty.json) · "
        "[随机清单](blind_test_manifest.json)",
    ])


def write_report(root, comp, blind, selection, verdict, regressions, audit):
    lookup = {(row["case"], row["method"]): row for row in comp["rows"]}
    formal, random = comp["rates"], blind["rates"]
    nominal = lookup["T00", "R3"]
    f3 = formal["R3"]
    b3 = random["R3"]
    rows = [
        "# Stage 2 自由漂浮双臂鲁棒捕获与协同消旋",
        "",
        f"完整任务通过数为正式矩阵 R3 {f3['completed']}/{f3['total']}，冻结随机集 R3 {b3['completed']}/{b3['total']}。"
        f"独立重放通过 {verdict['replay_passes']}/{verdict['replay_count']} 条，第二锁前配对检查通过 "
        f"{verdict['prefix_pair_passes']}/28 组。",
        "",
        "## 系统与方法",
        "",
        "保留 500 kg 自由漂浮基座、双 7 自由度机械臂、原始双捕获接口和 20 kg 名义目标。"
        "针对感知时延，复用测量时刻更新的 SO(3) EKF。R1/R3 结合到达的载荷推进短时状态，"
        "由公开几何和测量力推断接触，并根据力裕量有界调整预压参考。统计力裕量与真值裁判的连续确认均有记录。",
        "",
        "R2/R3 在第二锁后用公开编码器提供有限权重的闭链几何修正，依靠双接口载荷和公开估计速度执行冲量回归。"
        "对 0.16 s 时间窗按信息矩阵奇异值筛选更新方向，并检查投影后惯性参数的物理一致性。"
        "九个私有模型共享同一公开状态，各自更新软焊响应和动量相容共旋参考，联合约束总电机力矩、加速度、载荷和闭链误差。",
        "",
        "## 数值回归与感知时延",
        "",
    ]
    for label, result in regressions.items():
        times = "、".join(f"{event['time_s']:.3f} s" for event in result["qualification"]["latches"]) or "未锁紧"
        rows.append(f"- {label} 为 {result['status']}。锁紧时刻 {times}，物理积分 {result['steps']:,} 步。")
    rows += ["", "| 工况 | R0 | R1 | R2 | R3 |", "|---|---|---|---|---|"]
    for case in ("T00", "T01", "T02", "T03", "T04", "T05", "T06"):
        values = [lookup[case, method] for method in METHODS]
        rows.append(f"| {case} | " + " | ".join(f"{'双锁' if r['captured'] else '未双锁'} · {r['physical_status']}" for r in values) + " |")
    rows += [
        "",
        "T01/T02/T03 对应 5/10/20 ms 位姿时延，T04 位姿与载荷时延均为 10 ms。T05/T06 对应 F1/F2。"
        "5 ms 配置在 2 ms 物理栅格上于 6 ms 到达。R0 经过共同公开传感链，也完成了正式 T02。",
        "",
        "## 冻结实验矩阵与随机验证",
        "",
        "| 方法 | 正式双锁 | 正式全任务 | 随机全任务 | 随机全任务 95% Wilson 区间 |",
        "|---|---:|---:|---:|---|",
    ]
    for method in METHODS:
        f, b = formal[method], random.get(method)
        sample = f"{b['completed']}/{b['total']}" if b else "—"
        interval = "–".join(f"{100*x:.1f}%" for x in b["success_95_Wilson"]) if b else "—"
        rows.append(f"| {method} | {f['captured']}/{f['total']} | {f['completed']}/{f['total']} | {sample} | {interval} |")
    paired = blind["paired"]
    p = blind["exact_paired_sign_p"]
    significance = f"配对精确检验 p = {p:.4f}。" if p is not None else ""
    rows += [
        "",
        f"随机配对中，R0 失败而 R3 成功 {paired.get('R0_fail__R3_pass', 0)} 组，"
        f"R0 成功而 R3 失败 {paired.get('R0_pass__R3_fail', 0)} 组。{significance}工程目标为 28/32。",
        "",
        "## 抓后消旋、参数辨识和物理证据",
        "",
    ]
    case = selection["inertia_case"]
    for method in ("R1", "R3"):
        r = lookup[case, method]
        metrics = r.get("metrics")
        diag = r.get("trajectory_diagnostics") or {}
        if metrics:
            stable = diag.get("stable_after_latch_s")
            stable_text = f"{stable:.3f} s" if stable is not None else "未达到"
            rows.append(f"- {case} {method} 抓后首 2 s 相对动能积分 {metrics['S_integral_Js']:.5g} J·s，"
                        f"持续稳定时间 {stable_text}，全阶段峰值接口利用率 {max(r['peak_rho']):.4f}。")
    id_row = lookup[case, "R3"]["identification"]
    if "mass_kg" in id_row:
        com_norm = sum((c - t) ** 2 for c, t in zip(id_row["com_mm"], id_row["truth_com_mm"])) ** .5
        rows.append(f"- {case} R3 有效秩峰值 {id_row['maximum_rank']}/10，接受 {id_row['accepted_updates']} 次在线更新。"
                    f"末态估计质量 {id_row['mass_kg']:.3f} kg，离线真值 {id_row['truth_mass_kg']:.3f} kg。"
                    f"质心偏移估计误差模长 {com_norm:.2f} mm。质心、惯量及不确定性曲线见图 3。")
    for replay in audit["cases"]:
        proof = replay["dynamics"]
        if "maximum_generalized_force_residual" in proof:
            rows.append(f"- {replay['id']} 重放 {replay['status']}，最大综合受力残差 "
                        f"{proof['maximum_generalized_force_residual']:.2e}，"
                        f"最大软焊方程残差 {proof['maximum_regularized_weld_residual']:.2e}。")
        else:
            error = replay["fixed"].get("error", replay["public"].get("error", "见独立重放记录"))
            rows.append(f"- {replay['id']} 重放 {replay['status']}。{error}。")
    rows += ["", "## 实时性和失败模式", ""]
    timing = nominal["timings"]["full_controller"]
    rows += [
        f"T00 R3 仿真控制调用平均 {timing['mean_ms']:.2f} ms，p95 {timing['p95_ms']:.2f} ms，"
        f"p99 {timing['p99_ms']:.2f} ms，峰值 {timing['max_ms']:.2f} ms。"
        f"超过 2 ms 的采样占 {timing['fraction_beyond_2ms']:.1%}，当前实现的 500 Hz 硬实时资格未达到。",
        "",
        "冻结随机集中 R3 的主要失败状态为 " + "、".join(f"{stop}（{count} 条）" for stop, count in verdict["blind_r3_failures"].items()) + "。",
        f"总计 {verdict['physical_steps']:,} 个实际物理积分步，其中包含开发回归及独立重放。"
        f"墙钟 {verdict['wall_s']/60:.1f} min，正式和随机运行合计调用 {verdict['sample_model_forwards']:,} 次采样模型正向求解。",
        "",
        "## 对研究问题的回答",
        "",
        f"- 感知不确定性下，正式 R1 的真实双锁为 {formal['R1']['captured']}/14，R0 为 {formal['R0']['captured']}/14。"
        "力测量压力工况的贡献以真实双锁和接触连续性为依据，配合两侧冲量与预测误差评价。",
        f"- 同初态下，抓后组合机制的对照以 {case} 配对为例。时间对齐后的状态修正、辨识和多模型安全分配共同参与。"
        "本轮没有单独辨识模块消融，分项贡献仍待验证。",
        f"- 冻结随机验证的结果为 {verdict['scientific_status']}。统计证据覆盖该次 32 组场景。"
        "9 模型响应约束给出采样模型的安全证据。",
        "",
        "## 局部输出",
        "",
        "[任务视频和全阶段图册](visualizations/index.md) · [正式比较](comparison_r0_r3.json) · "
        "[随机证据](blind_test_results.json) · [辨识记录](identification_summary.json) · [独立重放](replay_audit.json) · "
        "[运行账本](run_ledger.json) · [代码与接口](handoff.json) · [媒体验证](artifact_validation.json)",
        "",
    ]
    for description, filename in SCIENCE_FILES:
        rows.append(f"- {description} [PDF](figures/{filename}.pdf) · [PNG](figures/{filename}.png)")
    rows += [
        "",
        "图 1 的时域曲线使用 T03，预测 RMS 汇总 T00–T03。连续合格采样采用独立真实裁判的位置、姿态、速度、"
        "实际载荷与正法向力条件。",
        "",
        "图 2 的竖线标记 R1 首触及锁紧。力区间只显示接口尚未锁紧时的数据，柱图使用左右两口实测冲量和峰值载荷。",
        "",
        "图 4 的 0.8 线表示预测利用率门限，1.0 线表示真实利用率上限。回退码 0、1、2、3 分别表示直接分配、"
        "有界降阶、总指令重投影和安全停止。",
    ]
    write_md(root / "report.md", rows)


def publish(root):
    data = [baseline.load_json(root / f"{name}.json") for name in (
        "comparison_r0_r3", "blind_test_results", "evidence_selection", "replay_audit", "frozen_protocol", "preflight")]
    comp, blind, selection, audit, frozen, proof = data
    ledger = compile_ledger(root)
    regressions = {path.parent.name: result_receipt(path) for path in sorted((root / "regression").glob("*/result.json"))}
    runs = comp["rows"] + blind["rows"]
    if len(runs) != 120 or any(row["execution_status"] != "EXECUTED" for row in runs):
        raise RuntimeError("The 56 formal and 64 random method-case records must all be settled")
    validated = {row["id"]: row["status"] for row in audit["cases"]}
    paired = blind["paired"]
    difference = paired.get("R0_fail__R3_pass", 0) - paired.get("R0_pass__R3_fail", 0)
    p = blind["exact_paired_sign_p"]
    science = "NO_GAIN" if difference <= 0 else "ROBUSTNESS_GAIN" if p is not None and p < .05 else "INCONCLUSIVE"
    verdict = dict(
        execution_status="COMPLETE", scientific_status=science, observed_random_pass_gain=difference,
        capture_robustness_status="ROBUSTNESS_GAIN" if comp["rates"]["R1"]["captured"] > comp["rates"]["R0"]["captured"] else "NO_GAIN",
        detumbling_robustness_status="ROBUSTNESS_GAIN" if comp["rates"]["R3"]["completed"] > comp["rates"]["R1"]["completed"] else "NO_GAIN",
        formal=comp["rates"], blind=blind["rates"], blind_pairs=paired,
        replay_count=len(validated), replay_passes=sum(s == "PASS" for s in validated.values()),
        prefix_pair_passes=sum(row["status"] == "PASS" for row in comp["lock_prefix_checks"].values()),
        physical_steps=ledger["steps"], wall_s=ledger["wall_s"], sample_model_forwards=sum(row["model_forwards"] for row in runs),
        blind_r3_failures=dict(Counter(row["stop_status"] for row in blind["rows"] if row["method"] == "R3" and not row["full_pass"])),
        cases={row["id"]: dict(physical_status=row["physical_status"], capture_status="DUAL_LOCK" if row["captured"] else "INCOMPLETE",
                               identification_status=row["identification"]["status"], replay_status=validated.get(row["id"], "NOT_AUDITED"),
                               real_time_status="OVER_2_MS" if (row["timings"]["full_controller"] or {}).get("beyond_2ms") else "WITHIN_2_MS")
               for row in runs},
    )
    source_sha = check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    branch = check_output(["git", "branch", "--show-current"], text=True).strip()
    baseline.write_atomic(root / "qualification.json", verdict)
    baseline.write_atomic(root / "run_ledger.json", ledger)
    baseline.write_atomic(root / "handoff.json", dict(
        branch=branch, baseline_commit=FIXED_BASE, formal_source_commit=runs[0]["source_commit"],
        final_source_commit=source_sha, implementation_sha256=frozen["code_sha256"], environment=frozen["environment"],
        python_executable=executable,
        output=str(root), execution=[
            "python -m v6_mujoco.dual_robust_capture.run formal --output <output> --workers 12",
            "python -m v6_mujoco.dual_robust_capture.run blind --output <output> --workers 12",
            "python -m tools.stage2_report <output> --require-complete",
            "python -m tools.stage2_replay <output> <paths from evidence_selection.json>",
            "python -m tools.stage2_science_figures <output>",
            "python -m tools.stage2_media <source result.json> --output <output>/visualizations/<id>",
            "python -m tools.stage2_publish <output>",
        ], interface="Stage2Adapter assembles a private prediction plant from the baseline model and a public packet policy.",
        final_stop="Independent worktree awaiting manual review", media=selection["visualizations"],
    ))
    write_contracts(root, frozen, proof)
    write_report(root, comp, blind, selection, verdict, regressions, audit)
    index = ["# Stage 2 全阶段可视化", "",
             "XYZ 是两套随目标运动的捕获坐标系内，工具中心相对捕获位点的带符号位移。"
             "姿态以相同参考系的外禀 XYZ 欧拉角表示。PDF 同时提供锁紧局部放大及两套起点的世界坐标曲线。", ""]
    for media in selection["visualizations"]:
        identifier = media["id"]
        index.extend([f"## {identifier}", "", f"轨迹时长 {media['duration_s']:.3f} s。"
                      f"{'通过完整任务资格。' if media['complete_mission'] else '完整任务资格未通过。'}", ""])
        for label, file in MEDIA_FILES:
            path = root / "visualizations" / identifier / file
            if not path.is_file() or not path.stat().st_size:
                raise RuntimeError(f"Missing required mission artifact: {path}")
            index.append(f"- [{label}]({identifier}/{file})")
        index.append("")
    write_md(root / "visualizations/index.md", index)
    print(root / "report.md", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    publish(parser.parse_args().output.resolve())


if __name__ == "__main__":
    main()
