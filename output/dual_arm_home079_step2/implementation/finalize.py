"""Seal and independently verify the Step 2 deliverables and gate receipts."""
from collections import Counter
import argparse
import hashlib
import subprocess
import time

from PIL import Image

from common import (
    OUT, ROOT, STEP1, BRANCH, MAX_STEPS, PHASE_LIMITS, archive_check, frozen, git, load,
    np, payload_sha, save_new, sha,
)
import observer_retry
observer_retry.apply()
from evidence import supporting_evidence
from cases import (A_CASES, BLIND, L01, L02, L_CASES, LONG, PRESSURE, configuration)
from execute import inspect as inspect_trial, phase_for, profile
from v6_mujoco.mission_audit.common import plain
from v6_mujoco.symmetric_dual.book import current
from v6_mujoco.symmetric_dual.contract import H_DRIFT, P_DRIFT

FIGURES = ("second_latch_load_relief.png","ablation_comparison.png","robustness_envelope.png",
           "blind_test_summary.png","worst_nonideal_60s.png")
PRODUCTS = ("EXPERIMENT_PLAN.md","blind_test_manifest.json","run_ledger.json","qualification.json",
            "ablation_table.json","robustness_envelope.json","timing_profile.json","report.md","handoff.json",
            "REPRODUCE.md","registration.json")

def checked_replay(folder, verdict, successful):
    path=folder/"replay/replay_qualification.json"
    r=load(path)
    status="PASS" if successful else "PASS_PREFIX"
    assert r["status"]==status and r["raw_index_sha256"]==verdict["raw_index_sha256"]
    assert set(r["receipt_sha256"])=={"closed_dynamics","replay_actuator","replay_control_time"}
    for k,value in r["receipt_sha256"].items():
        sub=path.with_name(k+".json")
        assert sha(sub)==value and load(sub)["raw_index_sha256"]==r["raw_index_sha256"]
    d=load(path.with_name("closed_dynamics.json"))
    a=load(path.with_name("replay_actuator.json"))
    c=load(path.with_name("replay_control_time.json"))
    if successful:
        assert (a["integration_steps"]==c["decisions"]==verdict["integration_steps"]
                and d["samples"]==verdict["integration_steps"]+1)
        assert d["double_closed_samples"]>0 and all(v==0. for v in a["maximum_error"].values())
        assert d["momentum_max_drift_P_H"][0]<=P_DRIFT and d["momentum_max_drift_P_H"][1]<=H_DRIFT
    else:
        assert a["integration_steps"]==verdict["integration_steps"] and all(
            v==0. for v in a["maximum_state_and_acceleration_error"])
    assert c["maximum_command_difference_nm"]==c["maximum_estimate_element_difference"]==0.
    return r

def check():
    reg=load(OUT/"registration.json")
    led=load(OUT/"run_ledger.json")
    assert led==current(OUT)
    assert archive_check()==reg["archives"] and frozen()==reg["frozen"]
    assert sha(OUT/"EXPERIMENT_PLAN.md")==reg["plan_sha256"]
    assert sha(OUT/"blind_test_manifest.json")==reg["blind_manifest_sha256"]
    assert git("branch","--show-current")==BRANCH and git("merge-base","HEAD",STEP1)==STEP1
    changed=git("diff","--name-only",STEP1,"HEAD").splitlines()
    assert all(k.startswith("output/dual_arm_home079_step2/") for k in changed)
    phases={n:load(OUT/n/"gate.json") if (OUT/n/"gate.json").exists() else
            dict(status="NOT_RUN_HARD_GATE") for n in ("phase2a","phase2b","phase2c")}
    if phases["phase2a"]["status"]!="PASS":
        assert phases["phase2b"]["status"]==phases["phase2c"]["status"]=="NOT_RUN_HARD_GATE"
    if phases["phase2b"]["status"]!="PASS":
        assert phases["phase2c"]["status"]=="NOT_RUN_HARD_GATE"
    blind=load(OUT/"blind_test_manifest.json")
    assert blind["order"]==list(BLIND) and len(blind["cases"])==len(blind["reachability"])==10
    assert payload_sha(blind["cases"])==blind["ordered_cases_sha256"]
    assert all(x["status"]=="PASS_STATIC_BOTH_PORT_REACH" for x in blind["reachability"].values())
    ops={r["name"]:r for r in led["operations"]}
    source_commits=set()
    attempts=Counter()
    replays=Counter()
    cases=[]
    for name,row in ops.items():
        op_registration=load(OUT/"operations"/name/"registration.json")
        source_commits.add(op_registration["source_commit"])
        stage=phase_for(name)
        if row["kind"]=="replay":
            replays[stage]+=1
            assert row["error"] is None and name.startswith("replay_") and name[7:] in ops
            assert row["steps"]==ops[name[7:]]["steps"]
            continue
        assert row["kind"]=="formal"
        attempts[stage]+=1
        path=OUT/"runs"/name
        if row["error"] is not None:
            assert name=="A03_no_shape_opt" and observer_retry.matches_zero_step_failure()
            continue
        entry=load(path/"case_result.json")
        assert entry==plain(inspect_trial(name)),name
        assert entry["integration_steps"]==row["steps"]
        cfg_saved=load(path/"effective_config.json")["effective"]
        case=entry["case"]
        version=entry["implementation_version"]
        assert cfg_saved==configuration(case,version,blind,cfg_saved.get("long_source"))
        if stage!="phase2a":
            assert phases["phase2a"]["version"]==version
        if stage=="phase2c":
            assert cfg_saved["controller_variant"]=="full" and cfg_saved["enable_second_latch_preload_relief"]
        has_replay=(path/"replay/replay_qualification.json").is_file()
        if entry["status"]=="PASS" or stage=="phase2b":
            assert has_replay and "replay_"+name in ops
        if has_replay:
            checked_replay(path,entry,entry["status"]=="PASS")
        cases.append(entry)
    for committed in source_commits:
        for item,expected in (("blind_test_manifest.json",reg["blind_manifest_sha256"]),("EXPERIMENT_PLAN.md",reg["plan_sha256"])):
            p=(OUT/item).relative_to(ROOT).as_posix()
            b=subprocess.check_output(["git","show",f"{committed}:{p}"],cwd=ROOT)
            assert hashlib.sha256(b).hexdigest()==expected
    assert led["used"]["integration_steps"]<=MAX_STEPS
    assert all(attempts[k]<=PHASE_LIMITS[k] for k in PHASE_LIMITS)
    a=phases["phase2a"]
    if a["status"]=="PASS":
        assert [row["case"] for row in a["rows"]]==list(L_CASES)
        for row in a["rows"]:
            assert row["phase2a_local_gates_pass"] and row["implementation_version"]==a["version"]
            assert row["second_latch"]["predicted"]<=.68 and row["second_latch"]["actual"]<=.72
            assert all(e["positive_contact"]==21 for e in row["latches"])
    if phases["phase2b"]["status"]=="PASS":
        b=load(OUT/"ablation_table.json")
        assert sha(OUT/"ablation_table.json")==phases["phase2b"]["table_sha256"]
        b_rows=b["rows"]
        assert b["identical_initial_qpos_and_qvel"] and b["denominator"]==5
        assert [r["label"] for r in b_rows]==["A01_full",*A_CASES]
        assert b_rows[0]["aliased_existing"] and b_rows[0]["case"]==L01 and not any("A01" in key for key in ops)
        assert b["success_count"]==sum(r["full_task_pass"] for r in b_rows)
    if phases["phase2c"]["status"]!="NOT_RUN_HARD_GATE":
        c=load(OUT/"robustness_envelope.json")
        assert sha(OUT/"robustness_envelope.json")==phases["phase2c"]["envelope_sha256"]
        assert [r["case"] for r in c["pressure"]]==list(PRESSURE)
        assert [r["case"] for r in c["blind"]["rows"]]==list(BLIND)
        assert all(sum(x["case"]==k for x in cases)==1 for k in PRESSURE+BLIND)
        successes=sum(r["status"]=="PASS" for r in c["blind"]["rows"])
        assert c["blind"]["n"]==10 and c["blind"]["success_over_10"]==f"{successes}/10"
        if phases["phase2c"]["status"]=="PASS":
            long=c["long_corotation"]
            assert c["long_extension"]["case"]==LONG and long["post_latch_samples"]==30001
            assert abs(long["post_latch_elapsed_s"]-60.)<1e-8
            assert sha(OUT/long["witness_path"])==long["witness_sha256"]
            assert np.all(np.isfinite(long["corotation_peak_B_T_residual_rad_s"]))
    return reg,led,phases,cases,attempts,replays

def timing_profile(cases):
    grouped={}
    detailed={}
    arrays=[]
    for row in cases:
        name=row["run_name"]
        folder=OUT/"runs"/name
        with np.load(folder/"control_timing.npz",allow_pickle=False) as raw:
            elapsed=raw["elapsed_ns"]
        counts=profile(elapsed)
        assert counts==row["timing"]
        detailed[name]=counts
        grouped.setdefault(row["phase"],[]).append(elapsed)
        arrays.append(elapsed)
    pooled=profile(np.concatenate(arrays)) if arrays else dict(status="NO_DECISIONS",samples=0)
    phase_statistics={k:profile(np.concatenate(parts)) for k,parts in grouped.items()}
    return dict(status="MEASURED",nominal_frequency_Hz=500,nominal_period_ms=2.,
                instrumentation="perf_counter_ns around each formal Policy.decide call",
                unit="ms",run_profiles=detailed,phase_pooled=phase_statistics,pooled_all=pooled,
                technical_zero_sample_attempt_excluded=True,
                replaces_step1_value="NOT_LOGGED")

def write_report(gates,table,envelope,timing,attempts,replays,ledger,support):
    a,b,c=(gates[k] for k in ("phase2a","phase2b","phase2c"))
    lines=[
        "# 0.79 m 双臂捕获 Step 2 实验报告","",
        f"2A **{a['status']}**，2B **{b['status']}**，2C **{c['status']}**。"
        f"累计积分 {ledger['used']['integration_steps']:,} / 1,200,000 步。"
        "独立工作树从 Step 1 的 `119f2d2` 切出。历史轨迹和重放已通过原件 SHA-256 核验。"
        " [资格表](qualification.json) · [账本](run_ledger.json) · [完成审计](completion_audit.json)","",
        "## 2A 第二次锁紧降载与回归门","",
        "| 工况 | 锁紧顺序 | 第二次 s | 预测／实际 ρ | 次臂正接触帧 | 窗内最小法向力 N | 最大加速度 rad/s² |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in a.get("rows",[]):
        ev=row["second_latch"]
        order=" → ".join("左" if e["port"]==0 else "右" for e in row["latches"])
        formatted = ("— | — | — | —" if ev is None else
                     f"{ev['time_s']:.3f} | {ev['predicted']:.5f} / {ev['actual']:.5f} | "
                     f"{ev['positive_contact']}/21 | {ev['minimum_normal_in_confirmation_N']:.5g}")
        lines.append(f"| {row['case']} | {order} | {formatted} | {row['joint_acceleration_peak_rad_s2']:.5g} |")
    lines.extend(("",f"2A 共 {attempts['phase2a']} 次闭环和 {replays['phase2a']} 次重放。"
                 "通过工况的执行器状态、原控制指令和估计值逐值读回，守恒与碰撞判据通过。"))
    if a["status"]=="PASS":
        r=next(row["second_latch"] for row in a["rows"] if row["case"]==L02)
        reduction=100*(.7933966195160501-r['predicted'])/.7933966195160501
        lines.append(f"D01 归档的 2 ms 预测峰值为 0.79340。L02 降为 {r['predicted']:.5f}，"
                     f"降幅 {reduction:.1f}%，实际峰值为 {r['actual']:.5f}。"
                     " [第二次锁紧对照](figures/second_latch_load_relief.png)")
    elif a.get("failure"):
        f=a["failure"]
        lines.append(f"首个未通过样本位于 {f['time_s']:.3f} s，主因 `{f['failure_code']}`。")
    lines.extend(("","## 2B 20 s 公平消融",""))
    if b["status"]=="PASS":
        lines += [
           f"完整任务成功 {table['success_count']}/{table['denominator']}。共同执行前缀为 "
           f"0–{table['common_prefix_s'][1]:.3f} s。A01 复用 L01。卸荷生效前，A01 和 A02 的 "
           f"{table['pre_relief_identical_states']:,} 帧状态逐值一致。"
           " [Table II 数据](ablation_table.json) · [消融图](figures/ablation_comparison.png)","",
           "| 组 | 状态 | 第二次 s | 预测／实际 ρ | 法向力峰值 N／冲量 N·s | 前缀基座峰值 rad/s | 前缀关节／碰撞裕量 rad／m | 末 2 s 相对线速 m/s／角速 rad/s |",
           "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
        for row in table["rows"]:
            f=row["common_prefix"]
            e=row["second_latch"]
            capture="— | —" if e is None else f"{e['time_s']:.3f} | {e['predicted']:.5f} / {e['actual']:.5f}"
            force=max(r["peak_normal_N"] for r in row["contact"])
            impulse=max(r["pre_weld_normal_impulse_Ns"] for r in row["contact"])
            if row["status"]!="PASS":
                force=max(f["normal_peak_N_by_port"])
                impulse=max(f["normal_impulse_Ns_by_port"])
            relative=row["final_2s_relative"]
            p="—"
            if relative and relative["status"]=="PASS":
                p=(f"{relative['maxima']['relative_linear_m_s']:.3e} / "
                   f"{relative['maxima']['relative_angular_rad_s']:.3e}")
            flag="通过" if row["full_task_pass"] else f"失败 `{row['failure_code']}`"
            lines.append(f"| {row['label']} | {flag} | {capture} | {force:.4g} / {impulse:.4g} | "
                         f"{f['base_peak_omega_W_rad_s']:.5g} | {f['joint_hard_margin_rad']:.5g} / "
                         f"{f['collision_margin_m']:.5g} | {p} |")
        d=table["relief_paired_delta_after_minus_before"]
        if d:
            lines.extend(("",f"卸荷使配对预测利用率改变 {d['predicted']:+.5f}，实际利用率改变 {d['actual']:+.5f}。"))
            first,second=table["rows"][:2]
            normals=[row["contact"][row["second_latch"]["port"]]["peak_normal_N"] for row in (first,second)]
            lines.append(f"次臂锁前法向力峰值由 {normals[1]:.3f} N 增至 {normals[0]:.3f} N，"
                         "两组的最后 40 ms 均满足正接触与 2 N 确认门。")
        lines.append("A05 关闭原接触力反馈，继续使用次臂卸荷参考和原物理保护。")
        lines.append("A04 在捕获期限到达时保持单接口捕获，失败前缀已通过三项读回复核。")
        approach=support["approach_and_load_share"]
        a01,a03,a04=(approach["cases"][k] for k in ("A01_full","A03_no_shape_opt","A04_no_symmetric_or_single_arm"))
        lines.append(f"在共同的首次接触前区间 0–{approach['approach_common_window_s'][1]:.3f} s，"
                     f"完整组、关闭臂形组与单臂组的基座角速峰值分别为 "
                     f"{a01['pre_contact_base_peak_rad_s']:.4g}、{a03['pre_contact_base_peak_rad_s']:.4g} 和 "
                     f"{a04['pre_contact_base_peak_rad_s']:.4g} rad/s。"
                     " [接近期与载荷分担读回](diagnostics/supporting_evidence.json)")
        if (OUT/"phase2b/observer_retry.json").exists():
            lines.append("A03 的首次尝试在第 0 步触发记录器故障，已计入尝试数。"
                         "修复独立臂形记录后重试，优化项继续关闭。 [技术重试回执](phase2b/observer_retry.json)")
    else:
        lines.append("本阶段受前置硬门约束，状态见资格表。")
    lines.extend(("","## 2C 非理想包络与独立盲测",""))
    if c["status"]!="NOT_RUN_HARD_GATE":
        lines.extend((
            "| 工况 | 延迟 ms | 结果 | 第二次预测／实际峰值 ρ | 终点 s |",
            "| --- | ---: | --- | ---: | ---: |",
        ))
        for row in [envelope["reference_2ms"],*envelope["pressure"]]:
            e=row["second_latch"]
            v=f"{e['predicted']:.5f} / {e['actual']:.5f}" if e else "—"
            desc="通过" if row["status"]=="PASS" else f"`{row['failure_code']}`"
            lines.append(f"| {row['case']} | {1e3*row['latency_s']:.0f} | {desc} | {v} | {row['end_s']:.3f} |")
        failure_evidence=support["pressure_and_blind_terminal_failures"]
        if "R02_delay_20ms" in failure_evidence and "R03_delay_50ms" in failure_evidence:
            r20,r50=(failure_evidence[k] for k in ("R02_delay_20ms","R03_delay_50ms"))
            if r20["latest_pose_age_s"] is not None and r50["latest_pose_age_s"] is None:
                lines.extend(("", f"20 ms 工况停止时的最新位姿数据年龄为 {r20['latest_pose_age_s']*1e3:.2f} ms，"
                              "触发原估计有效性门。50 ms 工况在停止时尚未收到首个数据包。"
                              " [终止样本](diagnostics/supporting_evidence.json)"))
        blind=envelope["blind"]
        failstr="、".join(f"`{k}` {v} 例" for k,v in blind["failed_by_primary_code"].items())
        lines.extend(("",f"独立盲测成功 **{blind['success_over_10']}**。"
                     + (f"失败主因为 {failstr}。" if failstr else "")
                     + "十个冻结工况逐例只运行一次。"
                     " [包络和失败前缀](robustness_envelope.json) · [冻结清单](blind_test_manifest.json) · "
                     "[鲁棒性包络图](figures/robustness_envelope.png) · [盲测图](figures/blind_test_summary.png)"))
        long=envelope["long_corotation"]
        if long:
            u=long["corotation_peak_B_T_residual_rad_s"]
            lines.extend(("",f"长时抽检选择 **{long['pressure_source']}**，从 t=0 积分至第二次锁紧后 60 s，"
                         f"前 {long['same_twenty_second_prefix_state_samples']:,} 帧与原工况逐值一致。"
                         f"锁紧后 20–60 s 的相对线速度和角速度峰值分别为 {long['relative_linear_peak_m_s']:.3e} m/s、"
                         f"{long['relative_angular_peak_rad_s']:.3e} rad/s。"
                         f"基座和目标对理论共旋曲线的残差峰值分别为 {u[0]:.3e}、{u[1]:.3e} rad/s。"
                         "抽检的三重重放通过。 [长时曲线](figures/worst_nonideal_60s.png)"))
        else:
            failure=(envelope.get("long_extension") or {}).get("failure_code") or "NO_SUCCESSFUL_NONIDEAL_CASE"
            lines.append(f"长时抽检结果为 `{failure}`。")
    else:
        lines.append("受前置硬门约束，本阶段尚未启动。")
    lines.extend(("","## 500 Hz 实测耗时","",
                  "| 样本组 | 样本数 | Mean ms | P95 ms | P99 ms | Max ms | 超过 2 ms |",
                  "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"))
    for tag,s in dict(**timing["phase_pooled"],all=timing["pooled_all"]).items():
        lines.append(f"| {tag} | {s['samples']:,} | {s['mean']:.4g} | {s['p95']:.4g} | {s['p99']:.4g} | "
                     f"{s['max']:.4g} | {s['deadline_overruns']:,} |")
    lines.extend(("", "计时覆盖 500 Hz 的单拍决策函数。传感生成和物理积分单独运行。"
                  " [Table III 时序数据](timing_profile.json)","", "## 停止门","",
                  "当前结果已到人工确认关口。 [交接记录](handoff.json) · [复现说明](REPRODUCE.md)",""))
    return "\n".join(lines)


def ensure_json(path,doc):
    if path.is_file():
        assert load(path)==plain(doc),path
    else:
        save_new(path,doc)

def final_docs(verify=False):
    reg,ledger,gates,cases,attempts,replays=check()
    done=all(x["status"]=="PASS" for x in gates.values())
    result_status="PASS" if done else "STOPPED_AT_REGISTERED_GATE"
    for step,file in (("phase2b","ablation_table.json"),("phase2c","robustness_envelope.json")):
        if gates[step]["status"]=="NOT_RUN_HARD_GATE" and not verify:
            ensure_json(OUT/file,dict(status="NOT_RUN_HARD_GATE",
                        phase2a=gates["phase2a"]["status"],phase2b=gates["phase2b"]["status"]))
    table,envelope=(load(OUT/name) for name in ("ablation_table.json","robustness_envelope.json"))
    timing=timing_profile(cases)
    support=supporting_evidence(table,envelope,verify=verify)
    doc=dict(status=result_status,phases={k:v["status"] for k,v in gates.items()},
             baseline_commit=STEP1,branch=BRANCH,phase2a_version=gates["phase2a"].get("version"),
             completed_case_names=[r["run_name"] for r in cases],phase_formal_attempt_counts=dict(attempts),
             phase_replay_counts=dict(replays),trajectory_integration_steps=ledger["steps_by_kind"].get("formal",0),
             replay_integration_steps=ledger["steps_by_kind"].get("replay",0),
             integration_steps=ledger["used"]["integration_steps"],
             nominal_scene_sha256=sha(ROOT/"models/flexiv_rizon4s_symmetric_cubes_single_arm_home.xml"),
             confirmed_archives=reg["archives"],blinded_manifest_sha256=reg["blind_manifest_sha256"],
             independent_replay_successful=sum(r["status"]=="PASS" for r in cases),
             blind_success_over_10=envelope["blind"]["success_over_10"] if "blind" in envelope else None)
    handoff=dict(status="STOPPED_AWAITING_HUMAN_REVIEW",study_status=result_status,
                 independent_branch=BRANCH,baseline_commit=STEP1,phase_status=doc["phases"],
                 artifacts=dict(report="report.md",qualification="qualification.json",completion="completion_audit.json",
                     ablation="ablation_table.json",robustness="robustness_envelope.json",timing="timing_profile.json"),
                 next_stage_requires_human_approval=True,phase2a_frozen_version=doc["phase2a_version"])
    md=write_report(gates,table,envelope,timing,attempts,replays,ledger,support)
    if verify:
        assert (OUT/"report.md").read_text(encoding="utf-8")==md
        assert load(OUT/"qualification.json")==plain(doc) and load(OUT/"handoff.json")==handoff
        assert load(OUT/"timing_profile.json")==timing
    else:
        ensure_json(OUT/"timing_profile.json",timing)
        ensure_json(OUT/"qualification.json",doc)
        ensure_json(OUT/"handoff.json",handoff)
        target=OUT/"report.md"
        if not target.exists():
            with target.open("x",encoding="utf-8",newline="\n") as f:
                f.write(md)
        assert target.read_text(encoding="utf-8")==md
    assert all((OUT/f).stat().st_size>0 for f in PRODUCTS)
    import re
    for name in ("report.md","REPRODUCE.md"):
        for target in re.findall(r"\]\(([^)\n]+)\)",(OUT/name).read_text(encoding="utf-8")):
            if target!="completion_audit.json" or verify:
                assert (OUT/target).is_file(),target
    figures={}
    for name in FIGURES:
        path=OUT/"figures"/name
        if not path.is_file() and not done:
            continue
        with Image.open(path) as image:
            assert image.format=="PNG" and min(image.size)>=1200
            figures[name]=dict(pixel_size=list(image.size),sha256=sha(path))
            image.verify()
    inventory={p.relative_to(OUT).as_posix():sha(p) for p in sorted(OUT.rglob("*"))
               if p.is_file() and p.name!="completion_audit.json"}
    assert not any(name.endswith((".pending",".tmp",".pyc")) for name in inventory)
    if verify:
        record=load(OUT/"completion_audit.json")
        assert record["status"]==result_status and record["artifact_sha256"]==inventory and record["figures"]==figures
        assert record["elapsed_seconds"]<=reg["wall_limit_s"]
    else:
        elapsed=time.time()-reg["started_epoch"]
        assert elapsed<=reg["wall_limit_s"]
        save_new(OUT/"completion_audit.json",dict(status=result_status,phase_status=doc["phases"],
            elapsed_seconds=elapsed,wall_limit_seconds=reg["wall_limit_s"],integration_steps=doc["integration_steps"],
            max_steps=MAX_STEPS,archived_content_sha256_verified=reg["archives"],frozen_implementation=reg["frozen"],
            formal_attempts_by_phase=dict(attempts),replays_by_phase=dict(replays),
            recorded_observer_retry=load(OUT/"phase2b/observer_retry.json") if (OUT/"phase2b/observer_retry.json").exists() else None,
            blind_manifest_committed_before_every_operation=True,candidate_version_frozen_through_2c=True,
            artifact_count_without_self=len(inventory),artifact_sha256=inventory,figures=figures))
    print(result_status,"archive, campaign, and artifact audit:",len(inventory),"files",flush=True)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify",action="store_true")
    final_docs(parser.parse_args().verify)
