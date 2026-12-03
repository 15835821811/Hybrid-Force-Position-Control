"""Close G1/R2 engineering diagnostics without elevating the nominal qualification."""

import argparse
import copy
from collections import Counter

from tools.g1_e1_common import (
    BASE, BASE_ROOT, BRIEF, BRIEF_SHA, MASTER_ATTACHMENT, MASTER_HASH, OUT, R2, ROOT, S02, SCENE,
    SCENE_SHA, evidence, git, load, operation, receipts, sha, write,
)
from v6_mujoco.system_capture.estimation.persistence import validate


BEFORE=OUT/"acceptance/before/master_acceptance_matrix.json"
AFTER=OUT/"acceptance/after/master_acceptance_matrix.json"
COUNTS=dict(PASS=1,PARTIAL=20,FAIL=2,NOT_EVALUATED=4)
PROTECTED=("MASTER_EXECUTION_PLAN.md","v6_mujoco","models","configs","assets")


def budget():
    reg=load(OUT/"registration.json")
    runs=receipts()
    totals=Counter()
    for run in runs:
        totals.update(run["steps"])
    total=sum(totals.values())
    official=sum(run["kind"]=="formal" for run in runs)
    cpu=sum(run["cpu_s"] for run in runs)
    elapsed=max(load(p/"registration.json")["start_epoch"]+load(p/"result.json")["wall_s"]
                for p in (OUT/"operations").iterdir())-reg["starts_epoch"]
    assert official==0 and total<=reg["remaining_steps"]-reg["conditionally_reserved_steps"]
    assert cpu<=reg["cumulative_cpu_allowance_s"] and elapsed<=reg["cumulative_elapsed_allowance_s"]
    return dict(preceding_ledger=reg["carried_ledger"],formal_attempts_added=official,
        actual_integrations_added=total,steps_by_category=totals,initial_carried_formal_attempts=reg["previous_formal"],
        initial_carried_integration_steps=reg["previous_steps"],cumulative_formal_attempts=reg["previous_formal"]+official,
        cumulative_integration_steps=reg["previous_steps"]+total,remaining_formal=reg["remaining_formal"]-official,
        remaining_integrations=reg["remaining_steps"]-total,nominal_plus_dual_replay_reserved=reg["conditionally_reserved_steps"],
        reserved_steps_spent=0,formal_and_physics_limits=dict(formal=6,integrations=1000000),
        added_elapsed_s=elapsed,added_cpu_s=cpu,
        operations=[dict(**run,registration=evidence(OUT/"operations"/run["name"]/"registration.json")) for run in runs])


def independent_checks():
    assert sha(ROOT/"MASTER_EXECUTION_PLAN.md")==sha(MASTER_ATTACHMENT)==MASTER_HASH
    assert sha(SCENE)==SCENE_SHA and sha(BRIEF)==BRIEF_SHA
    assert not git(ROOT,"diff",BASE,"--name-only","--",*PROTECTED)
    assert not git(ROOT,"ls-files","--others","--exclude-standard","--",*PROTECTED)
    assert git(BASE_ROOT,"rev-parse","HEAD")==BASE and not git(BASE_ROOT,"status","--porcelain")
    frozen=load(R2/"implementation_identity.json")
    for rel,expected in frozen["files_sha256"].items():
        assert sha(ROOT/rel)==expected,rel
    return len(frozen["files_sha256"])


def application_evidence():
    localization=load(OUT/"s02_boundary_reconstruction.json")
    check=load(OUT/"s02_codec_stress_readback.json")
    tape=load(OUT/"s02_fixed_input_boundary_replay.json")
    ref=load(R2/"replay_termination_audit.json")
    assert ref["status"]=="PASS"
    assert localization["unchanged_source_prefix_matches"]==tape["original_plant_inputs_executed"]==1119
    assert check["natural_exception"] is None and localization["reproduced_exception"] is None
    assert tape["old_source_boundary_outcome"]["status"]=="NOT_REPRODUCED"
    return dict(physical_and_control_identity=dict(status="PASS",files_hash_verified=independent_checks(),
        sole_changes="new offline diagnostics and evidence",original_snapshot_codec_changed=False),
        actual_original_R1_terminal_chain="PASS",
        original_R2_failure_localized_to="snapshot object conversion in S02 ControllerAdapter",
        original_R2_exact_trigger="UNRESOLVED",traceable_failure_payload_obtained=False,
        targeted_patch=dict(status="NONE",reason="Archived terminal payload was not saved and the original exception did not recur"),
        reconstructed_payload_roundtrip=localization["exact_bit_roundtrip_typed_inputs"],
        original_estimate_reference_payload_arrays_same_bytes=True,archived_controller_prefix_packets=1119,
        full_boundary_fixed_original_plant_inputs=1119,
        original_exception_reproducible_on_terminal_packet=False,
        failure_path_injection_scope="error-propagation test only",fault_injection_results=check["injected_failure"],
        actual_safety_or_control_policy_changed=False,journal_layout_changed=False,
        S02_nominal_admission="NOT_ADMITTED",formal_blocker="S02 original fault lacks a traceable natural reproducer and a validated targeted repair",
        original_terminal_audit=evidence(R2/"replay_termination_audit.json"),
        prior_last_packet=evidence(OUT/"s02_boundary_reconstruction.json"),fixed_input_replay=evidence(OUT/"s02_fixed_input_boundary_replay.json"))


def acceptance():
    before=load(BEFORE)
    after=copy.deepcopy(before)
    after.update(snapshot="after_R2_engineering_closure",before_matrix_sha256=sha(BEFORE))
    assert len(before["items"])==27 and Counter(r["status"] for r in before["items"])==COUNTS
    notes={
        **{f"{i:02d}":("R01 历史四项及在线含接触窗独立复算，正式 40 ms 捕获资格仍缺锁紧证据",
                       "r01_capture_transition_diagnosis.json") for i in (4,5,6,7)},
        "11":("H1 请求时固定焊锁反力已分解，原 R01 实际越限继续保留","h1_weld_fixed_state_partition.json"),
        "23":("S02 旧前缀双路径核对完成，原异常触发根因及工程修复仍开放","patch_semantics_audit.json"),
    }
    for row in after["items"]:
        if row["item_id"] in notes:
            text,path=notes[row["item_id"]]
            row["R2_engineering_closure"]=dict(current_status=row["status"],evidence_scope=text,
                evidence=evidence(OUT/path),model_and_control_base=BASE)
    after["coverage_check"]["R2_engineering_closure_changed_items"]=[]
    AFTER.parent.mkdir(parents=True,exist_ok=False)
    write(AFTER,after)


def verify():
    n=independent_checks()
    out=load(OUT/"experiment_manifest.json")
    for rel,digest in out["evidence_sha256"].items():
        assert sha(OUT/rel)==digest,rel
    for rel,digest in out["tool_sha256"].items():
        assert sha(ROOT/rel)==digest,rel
    raw=validate(S02/"raw")
    assert raw["passed"] and raw["completed_steps"]==1119
    keys=("item_id","original_text","criterion","status")
    before,after=(load(p)["items"] for p in (BEFORE,AFTER))
    assert [[r[k] for k in keys] for r in before]==[[r[k] for k in keys] for r in after]
    assert Counter(r["status"] for r in after)==COUNTS
    led=load(OUT/"run_ledger.json")
    assert budget()==led
    qual=load(OUT/"qualification.json")
    assert qual["S02_new_nominal"]=="NOT_ADMITTED" and qual["qualification_upgrades"]==[]
    if (OUT/"completion_audit.json").is_file():
        assert load(OUT/"completion_audit.json")["manifest_sha256"]==sha(OUT/"experiment_manifest.json")
    return dict(status="PASS",scope="evidence closure and preservation of the unconsumed formal allowance",
        frozen_files_verified=n,evidence_files_verified=len(out["evidence_sha256"]),historical_rows=27,
        original_validated_prefix=raw,new_steps=led["actual_integrations_added"],new_formal=0)


def close():
    with operation("11_evidence_and_admission_closeout","diagnostic",allowance=0):
        semantics=application_evidence()
        write(OUT/"patch_semantics_audit.json",semantics)
        trajectory=load(OUT/"r01_capture_transition_diagnosis.json")
        distance=load(OUT/"r01_single_row_cross_candidates.json")
        assert trajectory["comparison"]["exact_stop_recovered"]
        assert distance["passed_static_replacement_count"]==5
        qual=dict(overall_G1="FAIL",software_audit="PARTIAL",R1_S02_terminal_semantics="PASS",
            R2_S02_failure_site="LOCATED",R2_S02_root_cause="UNRESOLVED",R2_E1_repair="NOT_IMPLEMENTED",
            S02_same_original_applied_prefix="PASS",S02_original_terminal_exception_identity="NOT_REPRODUCED",
            S02_new_nominal="NOT_ADMITTED",S02_new_nominal_reason=semantics["formal_blocker"],
            R01_contact_confirmation="FAIL_TRUNCATED",R01_old_predictor_rejection="REPRODUCED",
            R01_local_snapshot_slack_difference="EXPLAINED",R01_control_candidate_applied=False,
            R01_historical_R1_overload="CONFIRMED",H1_request_load_prediction="REJECTED_ON_FROZEN_LIMIT",
            H1_new_closed_loop="NOT_ADMITTED",G2="NOT_ADMITTED",final_acceptance="NOT_ADMITTED",
            new_40ms_capture="NOT_EVALUATED",new_latch_actual_load="NOT_EVALUATED",
            post20="NOT_EVALUATED",post60="NOT_EVALUATED",qualification_upgrades=[])
        write(OUT/"qualification.json",qual)
        acceptance()
    led=budget()
    write(OUT/"run_ledger.json",led)
    write(OUT/"handoff.json",dict(baseline_commit=BASE,branch=git(ROOT,"branch","--show-current"),
        final_commit_resolution="git rev-parse HEAD after commit",formal_slot_preserved=True,
        first_open_gate="S02 serialization trigger and targeted repair",
        sole_control_candidate="local supporting-face derivative of the existing pad-to-target-shell row",
        candidate_and_new_budget_authorization="PENDING",
        next_scope=evidence(OUT/"NEXT_CODEX_PROMPT.md"),reproduction=evidence(OUT/"REPRODUCE.md"),
        before=evidence(BEFORE),after=evidence(AFTER),root_cause=evidence(OUT/"serialization_root_cause.md"),
        R01=evidence(OUT/"r01_capture_transition_diagnosis.json"),H1=evidence(OUT/"h1_latch_request_diagnosis.json"),
        qualification=evidence(OUT/"qualification.json"),run_ledger=evidence(OUT/"run_ledger.json")))
    write(OUT/"experiment_manifest.json",dict(schema="G1_R2_ENGINEERING_CLOSURE_1",base=BASE,
        evidence_sha256={p.relative_to(OUT).as_posix():sha(p) for p in sorted(OUT.rglob("*")) if p.is_file()},
        tool_sha256={p.relative_to(ROOT).as_posix():sha(p) for p in sorted((ROOT/"tools").glob("g1_e1_*.py"))}))
    result=verify()
    write(OUT/"completion_audit.json",dict(**result,manifest_sha256=sha(OUT/"experiment_manifest.json"),
        execution_extent="original early failure localized, prefix reverified, R01 and H1 diagnostic packages completed",
        S02_targeted_repair_test="NOT_EVALUATED_NO_PATCH",S02_nominal_formal="NOT_ADMITTED",
        G1="FAIL",final_acceptance="NOT_ADMITTED",push=False,merge=False))
    print(result,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",choices=("close","verify"))
    close() if parser.parse_args().action=="close" else print(verify())
