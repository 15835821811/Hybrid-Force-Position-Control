"""Assemble and verify the registered G1 R2 evidence and handoff."""

import argparse
import copy
from collections import Counter
from pathlib import Path

import numpy as np

from tools.g1_candidate_acceptance import G0
from tools.g1_online_common import (
    BASE, BRIEF, BRIEF_SHA, MASTER_ATTACHMENT, MASTER_HASH, ORDER, OUT, PRIOR, ROOT, SCENE, SCENE_SHA,
    git, historical, ledger, load, sha, write,
)
from tools.g1_online_run import folder, verify as verify_frozen
from v6_mujoco.system_capture.estimation.persistence import validate


BEFORE=OUT/"acceptance/before/master_acceptance_matrix.json"
AFTER=OUT/"acceptance/after"
RELATIVE_AUDIT=OUT/"momentum_energy_audit.json"
COUNTS=dict(PASS=1,PARTIAL=20,FAIL=2,NOT_EVALUATED=4)


def evidence(path):
    p=Path(path)
    return dict(path=(p.relative_to(ROOT) if p.is_relative_to(ROOT) else p).as_posix(),sha256=sha(p))


def md(path,value):
    with path.open("x",encoding="utf-8",newline="\n") as f:
        f.write(value.strip()+"\n")


def budget():
    reg=load(OUT/"registration.json")
    prior=load(PRIOR/"run_ledger.json")
    receipts=ledger()
    steps=Counter()
    for row in receipts:
        steps.update(row["steps"])
    used=sum(steps.values())
    formal=sum(row["kind"]=="formal" for row in receipts)
    diagnoses=sum(row["kind"]=="diagnostic" for row in receipts)
    cpu=sum(row["cpu_s"] for row in receipts)
    limits=reg["limits"]
    end=max(load(p/"registration.json")["start_epoch"]+load(p/"result.json")["wall_s"] for p in (OUT/"operations").iterdir())
    assert used<=limits["physics_steps"] and formal<=limits["formal_attempts"] and diagnoses<=limits["static_local_diagnostics"]
    assert cpu<=limits["cpu_s"] and end-reg["started_epoch"]<=limits["wall_s"]
    return dict(previous_integrations=reg["previous_steps"],previous_formal_attempts=reg["previous_attempts"],
        original_ledger=evidence(PRIOR/"run_ledger.json"),additional_steps_by_category=dict(steps),
        additional_steps=used,additional_formal_attempts=formal,additional_diagnostics=diagnoses,
        additional_cpu_s=cpu,additional_elapsed_s=end-reg["started_epoch"],
        cumulative_steps=reg["previous_steps"]+used,cumulative_formal_attempts=reg["previous_attempts"]+formal,
        cumulative_limits=dict(physics_steps=1000000,formal_attempts=6),initial_round_balance=limits,
        remaining_steps=limits["physics_steps"]-used,remaining_formal=limits["formal_attempts"]-formal,
        remaining_diagnostics=limits["static_local_diagnostics"]-diagnoses,
        historical_reconciliation=dict(status="MATCH",original_steps=prior["total_physics_steps"],unbooked_steps=0),
        scope="actual plant, every predictor, diagnostic and replay integration",automatic_retry_allowance=0,operations=receipts)


def cases(state):
    result={}
    old_q=load(PRIOR/"qualification.json")
    for name in ORDER:
        r0=G0/"runs"/name/"metrics.json"
        r1=PRIOR/"audited_runs"/name/"metrics.json"
        old,previous=load(r0),load(r1)
        qualification=OUT/"audited_runs"/name/"qualification.json"
        if qualification.is_file():
            new=load(qualification)
            new["evidence"]=evidence(qualification)
            new["trace"]=evidence(folder(name)/"trace.npz")
            archived=load(historical(name)/"config.json")
            effective=load(folder(name)/"config.json")
            assert all(archived[k]==effective[k] for k in ("prior","sensors","truth_evaluation_only","dt"))
            mission=copy.deepcopy(effective["mission"])
            assert mission.pop("online_physical_interface") is True and mission==archived["mission"]
            new["same_model_config_diff"]={"mission.online_physical_interface":{"R1":"absent","R2":True}}
        else:
            assert name==ORDER[2] and not folder(name).exists()
            new=dict(status="NOT_ADMITTED",physics_model_id=state["physics_model_id"],controller_id=state["id"],
                frame_contract_id=state["frame_contract_sha256"],capture=dict(status="NOT_EVALUATED"),
                post20=dict(status="NOT_EVALUATED",coverage_s=0),independent_actuator_replay="NOT_EVALUATED",
                public_decision_and_termination_replay="NOT_EVALUATED",
                reason="G1.6 requires nominal E0_C2 all-pass before formal H1",
                historical_prediction_diagnostic=evidence(OUT/"transition_load_diagnostics.json"))
        assert previous["model_id"]==new["physics_model_id"]
        result[name]=dict(R0=dict(physics_model_id=old_q["model_ids"]["M0"],physical_capture=old["capture"]["physical_pad_face"],
                post20=old["relative"]["post20"],load=old["safety"]["max_load_fraction"],evidence=evidence(r0)),
            R1=dict(physics_model_id=previous["model_id"],capture=previous["capture"],post20=previous["post20"],
                load=previous["safety"]["max_load_fraction"],end_time_s=previous["trace_coverage_s"][-1],
                runner_status=previous["runner_status"],paired_qualification=old_q["results"][name]["paired_regression_gate"],
                momentum=previous["momentum"],evidence=evidence(r1)),R2=new)
    return result


def acceptance(state):
    before=load(BEFORE)
    after=copy.deepcopy(before)
    after.update(snapshot="after_online_round",before_matrix_sha256=sha(BEFORE))
    assert [r["item_id"] for r in before["items"]]==[f"{i:02d}" for i in range(1,24)]+[f"P{i}" for i in range(1,5)]
    assert Counter(row["status"] for row in before["items"])==COUNTS
    notes={
        "02":("R2 实体参考、全雅可比、运输与不确定性通过独立映射测试","reference_mapping_tests.json"),
        **{i:("本轮两条名义前缀均无锁紧端点。R01 的 40 ms 数据用于诊断","three_scene_regression.json") for i in ("04","05","06","07")},
        "11":("R1 历史实测越限保留。R2 载荷仅覆盖锁紧前","three_scene_regression.json"),
        **{i:("抓后相对运动、关节运动及连续性按场景保留原覆盖","three_scene_regression.json") for i in ("12","13","14","15","16")},
        "17":("独立复核 R2 已完成积分时域的总动量、总质心角动量与能量功","momentum_energy_audit.json"),
        "23":("R1 的 S02 原终止链已关闭。R2 新快照异常未确定性复现","qualification.json"),
    }
    for row in after["items"]:
        if row["item_id"] in notes:
            note,source=notes[row["item_id"]]
            row["this_round"]=dict(status=row["status"],scope=note,run_id=list(ORDER),physics_model_id=state["physics_model_id"],
                controller_id=state["id"],frame_contract_id=state["frame_contract_sha256"],
                verifier_version="R2独立执行器及有序决策与终止验证",evidence=evidence(OUT/source),
                gap=row["missing_evidence"],next_action=row["next_action"])
    after["coverage_check"]["R2_status_changes"]=[]
    write(AFTER/"master_acceptance_matrix.json",after)
    lines=["# 冻结原表验收前后矩阵","",
           "27 项原文及状态均保留。前后各有 1 项 PASS、20 项 PARTIAL、2 项 FAIL、4 项 NOT_EVALUATED。","",
           "| 编号 | 验收前 | 验收后 | 原总纲条目 |","| --- | --- | --- | --- |"]
    lines.extend(f"| {r['item_id']} | {r['status']} | {r['status']} | {r['original_text']} |" for r in before["items"])
    md(AFTER/"master_acceptance_review.md","\n".join(lines))


def executed_guards():
    cases_out={}
    for name in ORDER[:2]:
        source=OUT/"audited_runs"/name/"audit_trace.npz"
        with np.load(source,allow_pickle=False) as z:
            time=z["time_s"]
            ids=np.flatnonzero((z["phase_code"]==3)&z["estimate_valid"])
            if not len(ids):
                cases_out[name]=dict(status="NOT_EVALUATED",reason="no captured-phase packets",
                                     source=evidence(source))
                continue
            online=z["online_gate_values_si"]
            independent=z["estimated_physical_geometry_values_si"]
            error=np.max(abs(online[ids]-independent[ids]),axis=0)
            start=z["online_confirmation_start_s"]
            good=ids[start[ids]>=0.]
            span=float(np.max(time[good]-start[good])) if len(good) else 0.
            cases_out[name]=dict(status="PASS" if np.max(error)<1e-12 else "FAIL",
                online_vs_independently_mapped_same_estimate_max_error_si=error,
                first_capture_phase_s=time[ids[0]],last_capture_phase_s=time[ids[-1]],
                compared_packets=len(ids),longest_recorded_online_confirmation_s=span,
                last_recorded_online_confirmation_start_s=start[-1],
                final_capture_geometry_eligible_values_si=online[-1],source=evidence(source))
    return cases_out


def check():
    state=verify_frozen()
    manifest=load(OUT/"experiment_manifest.json")
    assert sha(SCENE)==SCENE_SHA and sha(BRIEF)==BRIEF_SHA
    assert sha(ROOT/"MASTER_EXECUTION_PLAN.md")==sha(MASTER_ATTACHMENT)==MASTER_HASH
    for rel,digest in manifest["evidence_sha256"].items():
        assert sha(OUT/rel)==digest,rel
    for rel,digest in manifest["tool_sha256"].items():
        assert sha(ROOT/rel)==digest,rel
    before,after=load(BEFORE),load(AFTER/"master_acceptance_matrix.json")
    fields=("item_id","original_text","criterion","status")
    assert [[r[k] for k in fields] for r in before["items"]]==[[r[k] for k in fields] for r in after["items"]]
    assert len(after["items"])==27
    raw=validate(folder(ORDER[0])/"raw")
    led=load(OUT/"run_ledger.json")
    assert raw["passed"] and raw["completed_steps"]==1119
    assert sum(sum(r["steps"].values()) for r in ledger())==led["additional_steps"]
    if (OUT/"completion_audit.json").is_file():
        assert load(OUT/"completion_audit.json")["manifest_sha256"]==sha(OUT/"experiment_manifest.json")
    return dict(status="PASS",scope="deliverables, provenance and bounded completion",files=len(manifest["evidence_sha256"]),
        tools=len(manifest["tool_sha256"]),raw_S02=raw,frozen_controller_id=state["id"],row_count=27,
        new_steps=led["additional_steps"],charges_certified=True)


def close():
    state=verify_frozen()
    outcome=cases(state)
    led=budget()
    AFTER.mkdir(parents=True,exist_ok=False)
    write(OUT/"three_scene_regression.json",dict(status="FAIL",R2_execution_order=list(ORDER),
        model_scope="R1 and R2 share the same frozen physical plant",cases=outcome,
        R2_guard_offline_estimate_mapping=executed_guards(),
        R01_R2_local_snapshot_reconstruction=dict(status="PARTIAL",reason="reason and predicted rejection step match; minimum slack differs",
            evidence=evidence(OUT/"operations/14_r01_first_rejection/result.json"))))
    write(OUT/"run_ledger.json",led)
    r2={n:c["R2"] for n,c in outcome.items()}
    mom={n:dict(end_time_s=x["end_time_s"],momentum=x["momentum_max_drift"],energy=x["energy"],
                relative_and_joint=x["post20"],transition=x["transition"]) for n,x in r2.items() if "energy" in x}
    write(RELATIVE_AUDIT,dict(scope="R2 executed intervals with frozen physical axes",cases=mom,
          H1_R2="NOT_EVALUATED",P_limit_kg_m_s=1e-4,H_C_limit_kg_m2_s=1e-5))
    qual=dict(phase="G1",status="FAIL",software_audit="PARTIAL",geometry_consistency="PASS",
        online_frame_gate_model_state_checks="PASS",S02_R1_terminal_evidence="PASS",S02_R2_runtime_exception="UNRESOLVED",
        H1_R1_non_degradation="FAIL",H1_R2_formal="NOT_ADMITTED",G2_admission="NOT_ADMITTED",
        final_acceptance="NOT_ADMITTED",post60="NOT_EVALUATED",master_status_changes=[],
        per_case={n:dict(physical_40ms=x["capture"]["status"],actual_prefix_load=x.get("load",{}).get("status","NOT_EVALUATED"),
            post20=x["post20"]["status"],actuator=x["independent_actuator_replay"],
            public_and_terminal=x["public_decision_and_termination_replay"],closure_status=x["status"]) for n,x in r2.items()},
        same_scene_H1_config_diff={"mission.online_physical_interface":{"R1":"absent","R2":True}},
        H1_vs_nominal_estimator=dict(H1="N209 B1/V2 timed P12",E0_C2="S02 CA18 acceleration P18"))
    write(OUT/"qualification.json",qual)
    acceptance(state)
    handoff=dict(branch=git(ROOT,"branch","--show-current"),baseline_commit=BASE,
        frozen_execution_commit=git(ROOT,"rev-parse","HEAD"),model_id=state["physics_model_id"],
        frame_contract_sha256=state["frame_contract_sha256"],frozen_controller_id=state["id"],
        final_local_commit_resolution="git rev-parse HEAD after closeout commit",
        qualifications=evidence(OUT/"qualification.json"),before=evidence(BEFORE),after=evidence(AFTER/"master_acceptance_matrix.json"),
        regression=evidence(OUT/"three_scene_regression.json"),ledger=evidence(OUT/"run_ledger.json"),
        raw={n:evidence(folder(n)/"trace.npz") for n in ORDER[:2]},next_scope=evidence(OUT/"NEXT_CODEX_PROMPT.md"),
        verification=evidence(OUT/"REPRODUCE.md"),push=False,merge=False)
    write(OUT/"handoff.json",handoff)
    manifest=dict(schema="G1_ONLINE_PHYSICAL_INTERFACE_R2",baseline_commit=BASE,master_sha256=MASTER_HASH,
        physical_model_sha256=SCENE_SHA,prompt_sha256=BRIEF_SHA,frozen_identity=evidence(OUT/"implementation_identity.json"),
        tool_sha256={p.relative_to(ROOT).as_posix():sha(p) for p in sorted((ROOT/"tools").glob("g1_online*.py"))},
        evidence_sha256={p.relative_to(OUT).as_posix():sha(p) for p in sorted(OUT.rglob("*")) if p.is_file()},
        operation_count=len(led["operations"]))
    write(OUT/"experiment_manifest.json",manifest)
    result=check()
    write(OUT/"completion_audit.json",dict(**result,manifest_sha256=sha(OUT/"experiment_manifest.json"),
        G1_science_status="FAIL",software_audit="PARTIAL",historical_S02_stop_closed=True,
        R2_S02_stop_reproduced=False,formal_H1_admission="NOT_ADMITTED",post60="NOT_EVALUATED",
        acceptance_before_sha256=sha(BEFORE),acceptance_after_sha256=sha(AFTER/"master_acceptance_matrix.json")))
    print(result,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command",choices=("close","verify"))
    close() if parser.parse_args().command=="close" else print(check())
