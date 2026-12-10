"""Validate and index Stage 1 evidence after the formal search and replays."""

import argparse
import subprocess
import sys
from time import time

import numpy as np
from PIL import Image

from tools.stage1_media import MISSION_FILES
from tools.stage1_science_figures import STEMS
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.run import receipt
from v6_mujoco.dual_opt_capture.stage1 import FULL, METHODS, SCENES, SHORT, SKIPPED
from v6_mujoco.dual_opt_capture.stage1_plan import BASELINE, LABELS, NOMINAL_RUN, OUTPUT


FIGURE_TITLES = (
    "六维敏感性与冻结规划域", "三场景消融及性能前沿", "臂形、基座与接口动力学", "抓后消旋与目标函数消融",
)
MEDIA_LINKS = dict(
    video=("四视角 MP4", "full_mission_four_views.mp4"),
    matrix_pdf=("八帧 PDF", "eight_frame_matrix.pdf"),
    matrix_png=("八帧 PNG", "eight_frame_matrix.png"),
    pose=("全阶段末端位姿 PDF", "end_effector_pose_error.pdf"),
    pose_png=("末端误差 PNG", "end_effector_pose_error.png"),
    base=("基座偏移", "base_displacement.pdf"),
    joint=("关节位置和速度", "joint_position_and_velocity.pdf"),
    dynamics=("关节角加速度和电机力矩", "joint_acceleration_and_motor_torque.pdf"),
)


def write_text(relative, lines):
    (OUTPUT / relative).write_text("\n".join(lines) + "\n", encoding="utf-8")


def verify_media(run, path):
    media_folder = OUTPUT / "visualizations" / run["id"]
    manifest = physical.load_json(media_folder / "media.json")
    result = receipt(path)
    end = result["end_s"]
    if manifest["inputs"]["raw_index_sha256"] != result["raw_index_sha256"]:
        raise ValueError(f"Media source differs from the selected physical record: {path}")
    frames = manifest["keyframes"]
    if (len(frames) != 8 or len({row["sample"] for row in frames}) != 8 or frames[0]["sample"] != 0
            or abs(frames[-1]["time_s"] - end) > 1e-9):
        raise ValueError(f"Keyframes do not cover the recorded mission: {media_folder}")
    for filename in MISSION_FILES:
        resource = media_folder / filename
        if physical.sha(resource) != manifest["figures"][filename]:
            raise ValueError(f"Missing or changed figure: {resource}")
        if filename.endswith(".png"):
            with Image.open(resource) as image:
                image.verify()
        else:
            info = subprocess.check_output(["pdfinfo", str(resource)], text=True, encoding="utf-8", errors="replace")
            pages = next(int(line.split()[-1]) for line in info.splitlines() if line.startswith("Pages:"))
            if pages != (3 if filename == "end_effector_pose_error.pdf" else 1):
                raise ValueError(f"Unexpected page count in {resource}: {pages}")
    movie = manifest["movie"]
    stream = movie["ffprobe"]
    full = media_folder / MEDIA_LINKS["video"][1]
    if (physical.sha(full) != movie["video_sha256"] or movie["status"] != "PASS"
            or movie["simulation_interval_s"] != [0., end] or stream["codec_name"] != "h264"
            or len(movie["fixed_inertial_cameras"]) != 4 or int(stream["nb_frames"]) != movie["frames"]):
        raise ValueError(f"Video metadata does not match the recorded full run: {full}")
    if manifest["pose_components"]["sample_count"] != result["steps"] + 1:
        raise ValueError(f"Pose plots do not include the complete time grid: {path}")
    return dict(media_manifest=(media_folder / "media.json").relative_to(OUTPUT).as_posix(),
                source_steps=result["steps"], final_time_s=end, frames=movie["frames"])


def format_value(value, decimals=3):
    return "—" if value is None else f"{value:.{decimals}f}"


def gain_pct(reference, candidate, key, digits=1):
    if not reference or not candidate:
        return "—"
    a = reference["objective"][key]
    return "—" if abs(a) < 1e-6 else f"{100. * (a - candidate['objective'][key]) / abs(a):+.{digits}f}%"


def source_record(row):
    return receipt(OUTPUT / row["result"])


def angular_impulse_check(row, target_mass):
    """Compare the sampled impulse with the target's measured momentum change."""
    folder = (OUTPUT / row["result"]).parent / "runs/capture/raw"
    if physical.sha(folder / "index.json") != row["raw_index_sha256"]:
        raise ValueError(f"Angular-impulse source differs from the registered raw record: {folder}")
    trace = physical.read(folder)
    metrics = row["stage1_metrics"]
    first = int(round(min(metrics["first_contact_s"]) / physical.DT))
    second = int(round(max(metrics["lock_s"]) / physical.DT))
    bound = [first, second]
    momentum = trace["H_group_spin_W"][bound, 3] + np.cross(
        trace["target_com_W"][bound], target_mass * trace["twist_T_W"][bound, :3])
    measured = momentum[1] - momentum[0]
    quadrature = np.asarray(metrics["angular_impulse"]["net_Nms"])
    error = quadrature - measured
    return dict(sampled_port_sum_Nms=quadrature, measured_target_momentum_change_Nms=measured,
                difference_Nms=error, difference_norm_Nms=float(np.linalg.norm(error)))


def qualification(results, replays, ledger, balance_diagnostics):
    contract = physical.load_json(OUTPUT / "contract.json")
    target_mass = contract["numerical_scene"]["target_mass_kg"]
    assessed, impulses = {}, {}
    for scene, result in results.items():
        methods = {}
        for method, row in result["methods"].items():
            if row is None:
                source = result["p0_attempt"] if method == "P0" else {}
                methods[method] = dict(physical_status=source.get("status", "NO_FULL_FEASIBLE_CANDIDATE"),
                                       stop_reason=source.get("physical_reason"), replay_status="NOT_AUDITED")
                continue
            record = source_record(row)
            if row["id"] not in impulses:
                impulses[row["id"]] = angular_impulse_check(row, target_mass)
            replay = replays.get(row["id"], {})
            methods[method] = dict(physical_status=FULL, run=row["id"], result=row["result"],
                                   qualified_capture=record["qualification"]["qualified_capture"],
                                   qualified_relative=record["qualification"]["qualified_relative"],
                                   replay_status=replay.get("status", "NOT_AUDITED"),
                                   public_packet_replay_status=replay.get("public_packet", {}).get("status", "NOT_AUDITED"),
                                   force_balance_status=("FAIL" if row["id"] in balance_diagnostics else
                                                         replay.get("dynamics", {}).get("status", "NOT_AUDITED")),
                                   safety=dict(max_rho=row["safety"]["max_rho"],
                                               max_joint_acceleration_rad_s2=row["safety"]["max_joint_acceleration_rad_s2"],
                                               minimum_collision_margin_m=min(row["safety"]["min_margin_m_by_pair"].values()),
                                               momentum_drift=row["safety"]["momentum_drift"]))
        failed_replay = any(row["replay_status"] == "FAIL" for row in methods.values())
        failed_post_pair = any(methods[method]["replay_status"] == "FAIL" for method in ("P3", "P3_no_post"))
        assessed[scene] = dict(
            physical_status=methods,
            scientific_status="INCONCLUSIVE" if failed_replay else result["science"]["scientific_status"],
            detumbling_linkage_status="INCONCLUSIVE" if failed_post_pair else result["science"]["detumbling_linkage_status"],
        )
    omitted = [r for r in ledger["entries"] if r["status"] == SKIPPED]
    stopped = any("budget" in (r.get("reason") or "").lower() or "Wall-clock" in (r.get("reason") or "")
                  for r in omitted)
    status = "COMPLETED" if ledger["phase"] == "complete" and len(results) == len(SCENES) else "INTERRUPTED"
    if stopped:
        status = "BUDGET_STOP"
    elif omitted and status == "COMPLETED":
        status = "COMPLETED_WITH_INTERRUPTED_EVALUATIONS"
    launch_failures = [r for r in ledger["entries"] if r["horizon"] == "replay" and r["status"] == "FAIL"
                       and r["steps"] == 0 and r["id"] not in {a.get("id") for a in replays.values()}]
    return dict(execution_status=status, scenarios=assessed, previous_replay_launch_failures=launch_failures,
                baseline_consistency=ledger["baseline_consistency"], angular_impulse_crosscheck=impulses,
                balance_diagnostic="balance_diagnostic.json" if balance_diagnostics else None,
                skipped_evaluations=[r["id"] for r in omitted],
                physical_step_count=ledger["used_steps"], physical_step_limit=ledger["total_cap_steps"],
                execution_wall_s=ledger["elapsed_wall_s"], wall_limit_s=ledger["wall_cap_s"])


def media_index(results, states):
    lines = [
        "# Stage 1 全任务可视化", "",
        "每份视频从 t = 0 播放到该轨迹第二次锁紧后 20 s，使用固定惯性斜视、正视、俯视和侧视四个同步视角。",
        "末端误差采用左右接口各自的随动捕获坐标系。XYZ 为末端坐标系原点减捕获坐标系原点，单位 mm。"
        "姿态为相对旋转的 Roll、Pitch、Yaw，单位度，旋转矩阵写作 Rz(yaw) Ry(pitch) Rx(roll)。",
        "位姿 PDF 同时提供全任务有符号曲线、双锁后首 2 s 的线性坐标细节和世界系 XYZ 原始对照。"
        "基座及关节图覆盖实际全任务，各组若选中同一条轨迹则共用图表。", "",
    ]
    verified = {}
    for scene, result in results.items():
        lines += [f"## {scene}", "",
                  "| 方法 | 仿真区间（s） | 视频与八帧矩阵 | 位姿、基座和关节 |",
                  "|---|---:|---|---|"]
        for method, row in result["methods"].items():
            if row is None:
                status = states["scenarios"][scene]["physical_status"][method]["physical_status"]
                lines.append(f"| {method} | — | {status} | — |")
                continue
            run_id = row["id"]
            path = OUTPUT / row["result"]
            if run_id not in verified:
                verified[run_id] = verify_media(row, path)
            stop = verified[run_id]["final_time_s"]
            media = {key: f"[{title}]({run_id}/{filename})" for key, (title, filename) in MEDIA_LINKS.items()}
            videos = " · ".join(media[key] for key in ("video", "matrix_pdf", "matrix_png"))
            figures = " · ".join(media[key] for key in ("pose", "pose_png", "base", "joint", "dynamics"))
            lines.append(f"| {method} | 0–{stop:.3f} | {videos} | {figures} |")
        lines.append("")
    write_text("visualizations/index.md", lines)
    return verified


def science_report(results, states, probe, ledger, replays, balance_diagnostics, code_commit):
    scenes = states["scenarios"]
    status = states["execution_status"]
    baseline = states["baseline_consistency"]
    methods_by_scene = [result["methods"] for result in results.values()]
    joint_wins = sum(
        all(methods[name] and methods[name]["status"] == FULL for name in ("P0", "P1", "P2", "P3"))
        and all(methods["P3"]["objective"]["J_co"] < methods[name]["objective"]["J_co"]
                for name in ("P0", "P1", "P2"))
        for methods in methods_by_scene
    )
    full_tasks = sum(row is not None and row["status"] == FULL for ms in methods_by_scene for row in ms.values())
    task_count = sum(len(ms) for ms in methods_by_scene)
    solver_path = OUTPUT / "p0_solver_consistency.json"
    solver_check = physical.load_json(solver_path) if solver_path.is_file() else None
    lines = [
        "# 自由漂浮双臂空间机器人的 Stage 1 联合规划实验", "",
        f"执行状态为 **{status}**。P3 在 **{joint_wins}/{len(results)} 个工况**中取得最低实测综合代价，"
        f"**{full_tasks}/{task_count} 组**通过全任务安全与 20 s 保持资格。",
        "以下结果来自固定控制律下的 MuJoCo 闭环轨迹。阶段结论限定于登记的初态、规划域及有限候选池。",
        "全部全任务轨迹的四视角 MP4、八帧矩阵和末端、基座、关节曲线见 [全任务可视化](visualizations/index.md)。",
        "", "## 1. 研究问题", "",
        "本阶段测量捕获时机、双臂几何臂形和左右接口接近时差如何改变锁紧事件、闭链初始状态及消旋表现。",
        "第二锁之后的协同消旋控制律沿用冻结配置，实验改变量为捕获参考及规划目标。",
        "", "## 2. 动力学与评价窗口", "",
        "以实际接触和锁紧事件划分捕获与消旋。B 和 L 截至第二锁，其中 L 保留两个锁紧事件的入侧与出侧工况。"
        "C 积分到各自的实际锁紧时刻，包含失触后的重接触。E 使用第二锁至其后 2 s 的守恒相容相对动能。",
        "净角冲量从首触积分至第二锁，以世界系原点为矩心，先将目标侧各口力旋量转到世界系，"
        "按瞬时力臂平移，再以出侧到下一拍入侧的梯形求积。该量描述机器人与目标间的角动量传递。",
        "", "## 3. 参数化与冻结契约", "",
        "六维变量顺序为 T_ref、delta_t、a_L、b_L、a_R、b_R。"
        "时域为 [2.6, 5.0] s，参考错峰为 ±0.10 s，独立臂形系数和实际参考幅值为 ±0.25 rad。",
        "左右终端和中途臂形由五次、六次平滑基函数叠加并提供解析速度前馈。"
        "对准时间由 T_ref 缩放，触碰、确认和锁紧仍由实际状态触发。完整参数和尺度见 [冻结实验契约](EXPERIMENT_PLAN.md)。",
        "", "## 4. 候选筛选及完整验证", "",
        "确定性 Sobol 采样与两种目标驱动的等量局部加密组成共同联合池。"
        "解析筛选覆盖臂形幅值、速度和加速度。物理资格由固定模型与控制器从各场景 t = 0 实际积分。",
        "P1 与 P2 各自在低维域内用 J_co 选优。P3 与 P3_no_post 从同一组已通过完整资格的候选按各自目标选出。",
        "", "## 5. 场景与正式组别", "",
        "S1 使用名义 0.08 rad/s 翻滚，S2 固定模长并改用 [1,1,1] 方向，S3 沿 S1 轴提高到 0.12 rad/s。",
        "P0 固定原规划，P1 优化独立臂形，P2 优化平均时刻及参考错峰，P3 联合优化，P3_no_post 使用 J_pre。",
        f"固定代码起点为 {BASELINE}，历史名义资产为 {NOMINAL_RUN}。"
        f"正式搜索源码快照为 {ledger.get('formal_search_commit', code_commit)}，最终代码提交为 {code_commit}。",
        f"原路径零偏移与 Stage 1 P0 的数值继承判定为 **{baseline['status']}**。"
        "两条轨迹均按统一的协同控制器运行，逐拍对照见 [实验账本](run_ledger.json)。",
        "", "## 6. 局部敏感性与实际采样", "",
    ]
    tested = [r for r in probe["probes"] if r["status"] == SHORT]
    lines.append(f"六维共做 {len(probe['probes'])} 次单变量短评，其中 {len(tested)} 条通过。"
                 "这些局部结果用于解释变量作用和确定探索边界。")
    lines += ["", "| 变量 | 负向 J_co | 正向 J_co | 实际锁序时差 L−R 范围（ms） |",
              "|---|---:|---:|---:|"]
    for name in LABELS:
        pair = [r for r in probe["probes"] if r["variable"] == name]
        costs = [r["objective"]["J_co"] if r["objective"] else None for r in pair]
        delays = [1e3 * r["stage1_metrics"]["lock_delay_left_minus_right_s"] for r in pair
                  if r.get("stage1_metrics")]
        delay = "—" if not delays else f"{min(delays):+.0f} 到 {max(delays):+.0f}"
        lines.append(f"| {name} | {format_value(costs[0])} | {format_value(costs[1])} | {delay} |")
    init = next(batch for batch in ledger["batches"] if batch["role"] == "sensitivity")
    p0 = probe["baseline"]
    short_steps = [r["steps"] for r in tested]
    short_wall = [r["wall_s"] for r in tested]
    lines += ["", f"前置短评使用 {init['workers']} 个单线程进程，合计 {init['wall_s']:.2f} s，"
              f"吞吐量 {init['settled_trials_per_minute']:.2f} 条每分钟。单条短评 {min(short_steps):,} 至 "
              f"{max(short_steps):,} 步，耗时中位数 {np.median(short_wall):.2f} s。"
              f"S1 P0 完整仿真为 {p0['steps']:,} 步和 {p0['wall_s']:.2f} s。"]
    delta = next(r for r in tested if r["variable"] == "delta_t" and r["direction"] < 0)
    lines += [f"以负向时差探测为例，动能项为 P0 的 "
              f"{delta['objective']['E_norm'] / p0['objective']['E_norm']:.3f} 倍，"
              f"冲量项为 P0 的 {delta['objective']['C_norm'] / p0['objective']['C_norm']:.2f} 倍。"
              "臂形终端和中途系数的影响可由同图的 B、L、C、E 对照核对。",
              "", "## 7. 完整任务结果", "",
              "| 场景 | 方法 | J_co | J_pre | 左锁（s） | 右锁（s） | E（mJ s） | 锁后稳定（s） | 起点至稳定（s） |",
              "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for scene, result in results.items():
        for method, row in result["methods"].items():
            if row is None:
                cause = scenes[scene]["physical_status"][method]["physical_status"]
                lines.append(f"| {scene[:2]} | {method} | {cause} | — | — | — | — | — | — |")
                continue
            stat, score = row["stage1_metrics"], row["objective"]
            lines.append(f"| {scene[:2]} | {method} | {score['J_co']:.4f} | {score['J_pre']:.4f} | "
                         f"{stat['lock_s'][0]:.3f} | {stat['lock_s'][1]:.3f} | "
                         f"{1e3 * stat['raw']['E_integral_Js']:.5f} | {format_value(stat['stable_after_lock2_s'])} | "
                         f"{format_value(stat['stable_from_start_s'])} |")
    lines += ["", "下表按全任务可行解的成对 J_co 降幅评价实测收益。",
              "", "| 场景 | P1 相对 P0 | P2 相对 P0 | P3 相对 P0 | P3 相对 P1 | P3 相对 P2 | P3 相对最佳单项 |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for scene, methods in zip(results, methods_by_scene):
        p0, p1, p2, p3, _ = [methods[m] for m in METHODS]
        singles = [row for row in (p1, p2) if row is not None]
        best_single = min(singles, key=lambda row: row["objective"]["J_co"]) if len(singles) == 2 else None
        pairs = [(p0, p1), (p0, p2), (p0, p3), (p1, p3), (p2, p3), (best_single, p3)]
        gains = [gain_pct(a, b, "J_co", 2) for a, b in pairs]
        lines.append(f"| {scene[:2]} | {' | '.join(gains)} |")
    lines += ["", "P3 的低维继承候选及实际追加积分成本记在 [正式对照](comparison_p0_p3.json) 与账本。",
              "", "## 8. 规划目标消融", "",
              "| 场景 | 轨迹相同 | P3 代价改善 | P3 动能积分改善 | P3 锁后稳定提前（s） | P3 全程稳定提前（s） | 联动状态 |",
              "|---|---|---:|---:|---:|---:|---|"]
    for scene, result in results.items():
        p3, no_post = [result["methods"][m] for m in ("P3", "P3_no_post")]
        pair = result["science"]["post_capture_comparisons"]["P3_no_post"]
        state = scenes[scene]["detumbling_linkage_status"]
        if pair is None:
            lines.append(f"| {scene[:2]} | — | — | — | — | — | {state} |")
            continue
        shared = "是" if p3["id"] == no_post["id"] else "否"
        gain = gain_pct(no_post, p3, "J_co")
        energy = 100. * pair["energy_integral_gain"]
        stable = pair["improvement_absolute"]
        lines.append(f"| {scene[:2]} | {shared} | {gain} | {energy:+.1f}% | "
                     f"{format_value(stable['stable_after_lock2_s'])} | "
                     f"{format_value(stable['stable_from_start_s'])} | {state} |")
    lines += ["", "第二锁瞬间与锁后 2 s 残余动能、基座运动、法向冲量和载荷变化均保存在正式对照数据。"]

    lines += ["", "## 9. 安全、保持、动量与重放", "",
              "| 场景 | 方法 | 最大接口利用率 | 最大关节角加速度（rad/s²） | 最小碰撞裕量（mm） |"
              " 线动量漂移（N s） | 质心角动量漂移（N m s） | 独立重放 |",
              "|---|---|---:|---:|---:|---:|---:|---|"]
    for scene, scene_state in scenes.items():
        for method, row in scene_state["physical_status"].items():
            if row["physical_status"] != FULL:
                continue
            safety = row["safety"]
            lines.append(f"| {scene[:2]} | {method} | {max(safety['max_rho']):.4f} | "
                         f"{safety['max_joint_acceleration_rad_s2']:.4f} | {safety['minimum_collision_margin_m'] * 1e3:.4f} | "
                         f"{safety['momentum_drift']['P_W']:.3e} | {safety['momentum_drift']['H_C_W']:.3e} | "
                         f"{row['replay_status']} |")
    pass_count = sum(r["status"] == "PASS" for r in replays.values())
    launch_failures = states["previous_replay_launch_failures"]
    if launch_failures:
        lines += ["", f"首次有 {len(launch_failures)} 条固定输入重放因工厂参数签名不匹配在积分前停止。"
                  "已修复重放入口并保留原记录，正式候选及其搜索判据继续沿用冻结快照。"]
    lines += ["", f"计划中的关键结果共 {len(replays)} 条不同轨迹，{pass_count} 条独立固定输入、公开观测和动力学核验均通过。"
              "重合方案共用独立重放，未执行重放的组保留 NOT_AUDITED 标记。"]
    if balance_diagnostics:
        lines += ["", "| 轨迹 | 超差采样点数 | 峰值时刻（s） | 峰值广义受力残差 | 原门限 |",
                  "|---|---:|---:|---:|---:|"]
        for identifier, diagnostic in balance_diagnostics.items():
            peak = diagnostic["peak_sample"]
            if peak:
                lines.append(f"| {identifier} | {len(diagnostic['exceeding_samples'])} | {peak['time_s']:.3f} | "
                             f"{peak['generalized_force_residual']:.3e} | {diagnostic['strict_threshold']:.1e} |")
        lines += ["", "每条 P0 仅有一个采样点超差，当时存在两处接触且两口均未锁紧。"
                  "重构广义约束力与 MuJoCo 原生结果一致，原生约束方程复现了同一残差。",
                  "广义受力超差导致两条 P0 未取得完整独立资格。公开观测重放通过。"
                  "残差门限沿用原裁判。完整信息见 [超差采样点证据](balance_diagnostic.json)。"]
    if solver_check:
        lines += ["", "### 两条 P0 的定点求解器核查", "",
                  f"每次核查仅重放两条固定输入前缀，共 {solver_check['integrated_prefix_steps']:,} 步。"
                  "复原原生热启动状态后，两处超差及归档关节加速度、接口力旋量均精确复现。",
                  "两条记录的 Newton 求解停止时，代价改善量均小于登记容差 1e-10，梯度统计量均高于该容差。"
                  "在相同的时刻、状态、控制和热启动下，把单次求解的停止容差收紧至 1e-12，"
                  "两处各多迭代一次，受力残差降至浮点舍入量级。"
                  "停止判据见 [MuJoCo 3.3.2 求解器文档](https://mujoco.readthedocs.io/en/3.3.2/XMLreference.html#option-tolerance)。",
                  "", "| 轨迹 | 时刻（s） | 冻结求解残差 | 停止时的代价改善量 | 定点收紧后的残差 |",
                  "|---|---:|---:|---:|---:|"]
        for identifier, case in solver_check["cases"].items():
            original, tighter = [case[key] for key in ("registered_warm_start", "tighter_warm_start")]
            lines.append(f"| {identifier} | {case['time_s']:.3f} | "
                         f"{original['max_generalized_force_residual']:.3e} | {original['last_solver_improvement']:.3e} | "
                         f"{tighter['max_generalized_force_residual']:.3e} |")
        lines += ["", "收紧容差也改变了关节加速度和接口力旋量。定点结果用于定位超差机制，"
                  "两条 P0 的正式独立重放仍按冻结判据保留 FAIL。"
                  "单次求解及归档差值见 [P0 定点数值证据](p0_solver_consistency.json)。"]
    lines += [
              "净角冲量采用 2 ms 逐拍载荷的梯形积分。资格文件同时记录该估计与目标绕世界原点的实测角动量变化之差。",
              "完整资格使用第二锁后 18–20 s 窗口。实际约束、约束残差及重放哈希见 "
              "[资格结果](qualification.json) 和 [独立重放](replay_audit.json)。", "",
              "## 10. 联合规划的实测收益与适用范围", "",
              "在约束与目标一致且固定规划可行时，理论决策域满足 "
              "$\\mathcal F_0\\subseteq\\mathcal F_1\\subseteq\\mathcal F_3$ 和 "
              "$\\mathcal F_0\\subseteq\\mathcal F_2\\subseteq\\mathcal F_3$。"
              "这给出全局最优值的非严格排序 "
              "$J_{P3}^\\star\\leq\\min(J_{P1}^\\star,J_{P2}^\\star)\\leq J_{P0}$。"
              "下述降幅均来自有限候选搜索中的实测全任务可行解。", ""]
    engineering_threshold = physical.load_json(OUTPUT / "contract.json")["improvement_threshold"]
    for scene, result in results.items():
        by_method, science = result["methods"], result["science"]
        temp = scene[:2]
        p0, p1, p2, p3, no_post = [by_method[m] for m in METHODS]
        shape, timing = [gain_pct(p0, m, "J_co") for m in (p1, p2)]
        lines += [f"### {scene}", "",
                  f"**Q1 · 单独作用。** {temp} 的 P1 和 P2 相对 P0 的综合改善分别为 {shape} 和 {timing}。"]
        for method, chosen in (("P1", p1), ("P2", p2)):
            if chosen and p0:
                original, candidate = (r["stage1_metrics"]["raw"] for r in (p0, chosen))
                omega = (candidate["B_omega_rad_s"] - original["B_omega_rad_s"]) * 1e3
                load = max(candidate["L_left"], candidate["L_right"]) - max(original["L_left"], original["L_right"])
                impulse = 1e3 * sum(candidate[k] - original[k] for k in ("C_left_Ns", "C_right_Ns"))
                lines.append(f"{method} 相对 P0 的基座角速度 RMS 变化为 {omega:+.3f} mrad/s，"
                             f"最大单口载荷利用率变化 {load:+.4f}，两口冲量总和变化 {impulse:+.4f} mN s。")
        if p3 and p1 and p2:
            best_single = min((p1, p2), key=lambda row: row["objective"]["J_co"])
            p1_gain, p2_gain, best_gain = [gain_pct(row, p3, "J_co", 2) for row in (p1, p2, best_single)]
            lines += [f"**Q2 · 联合收益。** P3 相对 P1 与 P2 的实测降幅分别为 {p1_gain} 和 {p2_gain}，"
                      f"相对最佳单项的降幅为 {best_gain}。"]
            observed_gain = 1. - p3["objective"]["J_co"] / best_single["objective"]["J_co"]
            if 0. < observed_gain < engineering_threshold:
                lines.append(f"该降幅低于冻结的 {engineering_threshold:.0%} 工程改善阈值。")
        else:
            lines += [f"**Q2 · 联合收益。** {temp} 的部分单项或联合方法没有完整可行结果。"]
        if p3 and p0:
            a, b = (r["stage1_metrics"] for r in (p0, p3))
            da, db = [max(r["lock_s"]) for r in (a, b)]
            ea, eb = [r["raw"]["E_integral_Js"] for r in (a, b)]
            lines.append(f"P3 的第二锁时刻由 {da:.3f} s 变为 {db:.3f} s，单锁持续时间由 "
                         f"{a['single_lock_duration_s'] * 1e3:.0f} ms 变为 {b['single_lock_duration_s'] * 1e3:.0f} ms，"
                         f"锁后动能积分由 {ea * 1e3:.4f} 变为 {eb * 1e3:.4f} mJ s。")
        if science["feasibility_improvement"]:
            lines.append(f"P0 停止于 {result['p0_attempt']['physical_reason']}，P3 通过完整资格，"
                         f"因此在 {temp} 初态观测到任务可行性改善。")
        if p3 and no_post and p3["id"] == no_post["id"]:
            lines.append("**Q3 · 抓后目标。** 两种排序在共同完整可行池中选中同一规划，"
                         "该场景未观察到抓后目标的独立收益。")
        elif p3 and no_post:
            pair = science["post_capture_comparisons"]["P3_no_post"]
            e = pair["energy_integral_gain"] * 100.
            stable = pair["improvement_absolute"]["stable_after_lock2_s"]
            total = pair["improvement_absolute"]["stable_from_start_s"]
            lines.append(f"**Q3 · 抓后目标。** P3 的 E 项实测积分改善为 {e:+.1f}%，"
                         f"锁后稳定提前 {format_value(stable)} s，全任务稳定提前 {format_value(total)} s。")
        else:
            lines.append("**Q3 · 抓后目标。** 完整目标消融证据不足。")
        losses = science["major_degradations"]
        if losses:
            names = {"B_omega_rad_s": "基座角速度 RMS", "B_R_rad": "基座偏角", "L_left": "左口载荷",
                     "L_right": "右口载荷", "C_left_Ns": "左口冲量", "C_right_Ns": "右口冲量",
                     "stable_from_start_s": "全程稳定时间"}
            comparison = "，".join(f"相对 {m} 的{'、'.join(names[k] for k in metrics)}" for m, metrics in losses.items())
            lines.append(f"工程权衡涉及{comparison}。")
        lines += [f"冻结的综合证据标签为 **{scenes[scene]['scientific_status']}**，"
                  f"抓后耦合判定为 **{scenes[scene]['detumbling_linkage_status']}**。", ""]
    lines += ["这些数据支持对三个代表性工况的机制比较。候选覆盖、工程阈值与独立核验范围限定了结论边界。",
              "锁紧后的共同惯性转动和相对于闭链共旋状态的消旋分别记录，动量漂移按原守恒判据验收。",
              "", "## 补充分析 · 超加性", "",
              "交互收益 $I=J_{P1}+J_{P2}-J_{P0}-J_{P3}$ 描述联合收益能否超过两项单独收益之和。"
              "联合优化的实际价值按完整可行解的成对综合代价降幅评价。由于综合代价下界为零，"
              "$I$ 的上界为 $J_{P1}+J_{P2}-J_{P0}$。",
              "", "| 场景 | 归档交互收益 | J_P3 为零时的交互收益上界 |",
              "|---|---:|---:|"]
    for scene, result in results.items():
        p0, p1, p2 = [result["methods"][name] for name in ("P0", "P1", "P2")]
        bound = None
        if p0 and p1 and p2:
            j0, j1, j2 = (row["objective"]["J_co"] for row in (p0, p1, p2))
            bound = j1 + j2 - j0
        interaction = result["science"]["interaction_gain"]
        lines.append(f"| {scene[:2]} | {format_value(interaction, 5)} | {format_value(bound, 5)} |")
    lines += ["", "S2 两项单独降幅合计约 165%，超过非负代价可取得的最大降幅 100%。"
              "完整交互收益原值见 [正式对照](comparison_p0_p3.json)。",
              "", "## 交付索引", ""]
    for stem, label in zip(STEMS, FIGURE_TITLES):
        if (OUTPUT / "figures" / (stem + ".png")).exists():
            lines.append(f"- {label} · [PNG](figures/{stem}.png) · [PDF](figures/{stem}.pdf)")
    lines += [
        "- [全部正式对照及候选](comparison_p0_p3.json) · [预探测](sensitivity_probe.json) · [交接](handoff.json)",
        "- [全任务视频和曲线](visualizations/index.md)",
        "",
        f"总物理积分 {ledger['used_steps']:,} 步，冻结上限 {ledger['total_cap_steps']:,} 步。"
        f"物理实验墙钟记录 {ledger['elapsed_wall_s'] / 60.:.2f} 分钟，冻结上限 4 小时。",
    ]
    write_text("report.md", lines)


def git(*args):
    return subprocess.check_output(["git", *args], cwd=physical.PROJECT_ROOT, text=True).strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args()
    results = physical.load_json(OUTPUT / "comparison_p0_p3.json")
    probe = physical.load_json(OUTPUT / "sensitivity_probe.json")
    replays = physical.load_json(OUTPUT / "replay_audit.json")
    ledger = physical.load_json(OUTPUT / "run_ledger.json")
    balance_file = OUTPUT / "balance_diagnostic.json"
    balance_diagnostics = physical.load_json(balance_file) if balance_file.exists() else {}
    states = qualification(results, replays, ledger, balance_diagnostics)
    if args.require_complete and states["execution_status"] != "COMPLETED":
        raise ValueError(f"Execution is incomplete: {states['execution_status']}")
    branch, commit = git("branch", "--show-current"), git("rev-parse", "HEAD")
    verified = media_index(results, states)
    physical.write_atomic(OUTPUT / "qualification.json", states)
    handoff = dict(
        base_commit=BASELINE, branch=branch, final_code_commit=commit,
        formal_search_commit=ledger.get("formal_search_commit", commit),
        original_nominal_run=NOMINAL_RUN, experiment_contract="EXPERIMENT_PLAN.md",
        physical_implementation_sha256=ledger["code_sha256"],
        execution=[
            "python -m unittest discover -s tests/dual_opt_capture -q",
            "python -m v6_mujoco.dual_opt_capture.stage1 --workers 8",
            "python -m v6_mujoco.dual_opt_capture.stage1 --workers 7 --replay-only",
            "python -m tools.stage1_balance_diagnostics",
            "python -m tools.stage1_media",
            "python -m tools.stage1_science_figures",
            "python -m tools.stage1_report --require-complete",
        ],
        environment=ledger["environment"], python_executable=sys.executable, numpy_source=np.__file__,
        evidence="Local artifacts under output/dual_opt_capture_stage1_codesign",
        report="report.md", media_index="visualizations/index.md", staged_artifacts=verified,
        wall_s_through_artifact_validation=time() - ledger["started_unix_s"],
        unqualified_methods={scene: [method for method, row in r["methods"].items() if row is None]
                             for scene, r in results.items()},
        not_audited=[dict(scene=scene, method=method) for scene, state in states["scenarios"].items()
                     for method, row in state["physical_status"].items() if row["replay_status"] == "NOT_AUDITED"],
        uncompleted_search=states["skipped_evaluations"],
        replay_balance_failures=[key for key, audit in replays.items() if audit["status"] == "FAIL"],
        final_stop="Stage 1 complete, awaiting human review",
    )
    physical.write_atomic(OUTPUT / "handoff.json", handoff)
    science_report(results, states, probe, ledger, replays, balance_diagnostics, commit)
    print(f"{states['execution_status']}: {len(results)} cases, {len(verified)} unique full media sets")


if __name__ == "__main__":
    main()
