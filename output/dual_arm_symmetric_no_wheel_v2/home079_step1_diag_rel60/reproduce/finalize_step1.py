"""Seal and verify Step 1 evidence without integrating or replaying a trajectory."""
import argparse
import re
import time

from PIL import Image

from audit_common import (
    BASE_COMMIT, BASELINE_RECEIPT, FIXED_WINDOW, OUT, TRIALS, artifact, baseline_inventory,
    frames, git, load, np, save_new, sha, source_identity,
)
from v6_mujoco.symmetric_dual.book import current
from v6_mujoco.symmetric_dual.contract import ACTUAL_LOAD, H_DRIFT, JOINT_ACCELERATION_LIMIT, P_DRIFT, PREDICTED_LOAD

TRIAL = OUT/"runs"/TRIALS["E01"]
FIGURES = ("second_latch_load_breakdown.png", "inertial_hold60_margins.png", "dual_mode_60s_comparison.png")
DIAGNOSTICS = ("second_latch_load_audit.json","inertial_hold60_margin_audit.json","relative_hold60_audit.json")
SUMMARY_FILES = ("report.md","qualification.json","run_ledger.json","handoff.json","REPRODUCE.md","registration.json")
REPLAY = ("replay_actuator","replay_control_time","closed_dynamics")

def inspect_evidence():
    baseline = load(BASELINE_RECEIPT)
    assert baseline_inventory()==baseline["archive"]
    assert source_identity()==baseline["frozen_source"]
    assert git("merge-base","HEAD",BASE_COMMIT)==BASE_COMMIT
    assert git("branch","--show-current")==baseline["new_branch"]
    a1,a2,b = (load(OUT/"diagnostics"/name) for name in DIAGNOSTICS)
    assert a1["integration_steps"]==a2["integration_steps"]==0
    assert b["status"]=="PASS" and b["windows_fixed_s"]==list(FIXED_WINDOW)
    assert all(x==0. for x in b["archived_R01_prefix_maximum_difference"].values())
    assert b["raw_configuration_difference"]=={"window":["relative20","relative60"]}
    assert b["prefix_state_samples"]==12007 and b["prefix_command_samples"]==12006
    for case in ("C01","D01"):
        row = a1["runs"][case]
        assert row["samples"]==len(row["full_rate"]["time_s"])==501
        assert row["right_precontact40ms"]["samples"]==21
        assert row["preview_reconstruction_unavailable_count"]==0
        assert row["max_resolved_preview_rho_readback_error"]<1e-8
        assert max(row["latch2_predicted_rho"])<=PREDICTED_LOAD
        assert max(row["latch2_actual_rho"])<=ACTUAL_LOAD
        margins = a2["runs"][case]
        assert margins["windows"]["hold60"]["samples"]==30001
        assert len(margins["joint_order"])==14
        for timing in ("HQP_50_Hz","servo_500_Hz"):
            assert margins["calculation_time"][timing]["status"]=="NOT_LOGGED"
    a2data,bdata = (doc[key] for doc,key in ((a2,"exact_grid_time_series"),(b,"time_series")))
    for index in (a2data,bdata):
        assert sha(OUT/index["path"])==index["sha256"]
        with np.load(OUT/index["path"],allow_pickle=False) as raw:
            assert set(raw.files)==set(index["arrays"])
            assert all(list(raw[k].shape)==shape for k,shape in index["arrays"].items())
    assert b["windows"]["C01"]["archived_inertial_gate60"]["full_60s_window_pass"]
    assert b["windows"]["C01"]["archived_inertial_gate60"]["fixed_pose_pass"]
    assert len(b["windows"]["E01"]["joints"])==14
    assert b["windows"]["E01"]["diagnostic_G5_60_bounds"]["status"]=="PASS"
    assert np.all(np.isfinite(b["corotation"]["maximum_residual_B_T_rad_s"]))

    folder,q,cfg,trace = artifact("E01")  # Checks every raw block SHA-256, dtype and coverage.
    assert folder==TRIAL and q["qualified_capture"] and q["qualified_relative"]
    assert cfg["source_git"]==BASE_COMMIT
    assert q["status"]=="COMPLETED" and q["mode"]=="relative" and q["window_kind"]=="relative60"
    assert [round(e["time_s"],3) for e in q["latches"]]==[3.772,4.012]
    assert [e["port"] for e in q["latches"]]==[0,1]
    time_axis = trace["time_s"]
    use = frames(time_axis,*FIXED_WINDOW)
    assert len(time_axis)==42007 and q["physical_steps"]==42006
    assert time_axis[0]==0. and use.start==12006 and use.stop==len(time_axis)
    assert np.all(trace["eq_active"][use]) and np.all(trace["command_executed"][:-1])
    assert q["relative"]["samples"]==30001 and q["relative"]["joint_reference_pass"]
    assert max(q["max_rho"])<=ACTUAL_LOAD and q["max_acceleration_rad_s2"]<=JOINT_ACCELERATION_LIMIT+1e-8
    assert q["minimum_nonplanned_clearance_margin_m"]>=0.
    assert not np.any(trace["fixed_reference_active"])

    raw_id = q["raw_index_sha256"]
    replay = {}
    for k in REPLAY:
        path = folder/f"replay/{k}.json"
        receipt = load(path)
        assert receipt==b["replay"][k] and receipt["status"]=="PASS"
        assert receipt["trial"]==folder.name and receipt["model_id"]==cfg["model_id"]
        assert receipt["raw_index_sha256"]==raw_id
        assert b["runs"]["E01"][k+"_sha256"]==sha(path)
        replay[k] = receipt
    act,ctrl,dynamics = (replay[k] for k in REPLAY)
    expected = [dict(port=e["port"],time_s=e["time_s"]) for e in q["latches"]]
    assert act["activated_ports"]==expected and all(x==0. for x in act["maximum_error"].values())
    assert act["integration_steps"]==q["physical_steps"] and act["terminal_time_s"]==time_axis[-1]
    assert not act["terminal_command_applied"] and act["from_registered_t0"]
    assert ctrl["sensing"]=="ideal" and ctrl["integration_steps"]==0
    assert ctrl["latch_approvals"]==[[p["time_s"],p["port"]] for p in expected]
    assert ctrl["decisions"]==len(time_axis)-1 and not ctrl["terminal_policy_called"]
    assert ctrl["maximum_command_difference_nm"]==ctrl["maximum_estimate_element_difference"]==0.
    assert dynamics["samples"]==len(time_axis) and dynamics["double_closed_samples"]==40001
    assert dynamics["maximum_interface_wrench_difference"]==0.
    assert dynamics["maximum_generalized_force_residual"]<1e-7
    assert dynamics["maximum_regularized_weld_residual"]<1e-7
    assert dynamics["momentum_max_drift_P_H"][0]<=P_DRIFT and dynamics["momentum_max_drift_P_H"][1]<=H_DRIFT

    ledger = load(OUT/"run_ledger.json")
    assert ledger==current(OUT)
    reg = ledger["registration"]
    assert reg["baseline_commit"]==BASE_COMMIT and reg["branch"]==baseline["new_branch"]
    assert reg["baseline_inventory_sha256"]==sha(BASELINE_RECEIPT)
    assert reg["observer_fingerprint"]==baseline["frozen_source"]
    assert reg["limits"]==dict(formal_attempts=1,integration_steps=150000)
    assert reg["implementation_retry_reserved"]==reg["replay_operations_limit"]==1
    assert reg["wall_clock_limit_s"]==7200 and reg["deadline_epoch"]-reg["started_epoch"]==7200
    assert reg["preflight"]["integration_steps"]==0 and not reg["autostarted_tuning"]
    assert len(ledger["operations"])==2
    assert {r["name"] for r in ledger["operations"]}=={reg["trial"],reg["replay"]}
    assert all(row["error"] is None and row["steps"]==42006 for row in ledger["operations"])
    assert ledger["used"]==dict(formal_attempts=1,integration_steps=84012)
    assert ledger["remaining"]["integration_steps"]==65988
    figures = {}
    for name in FIGURES:
        with Image.open(OUT/"figures"/name) as image:
            assert min(image.size)>=2100 and image.format=="PNG"
            figures[name] = dict(pixel_size=list(image.size),sha256=sha(OUT/"figures"/name))
            image.verify()
    return baseline, a1, a2, b, q, cfg, ledger, figures

def inventory(*, sealing=False):
    required = [OUT/name for name in SUMMARY_FILES]
    required.extend(OUT/"diagnostics"/name for name in DIAGNOSTICS)
    required.extend(OUT/"figures"/name for name in FIGURES)
    required.extend(TRIAL/name for name in ("raw/index.json","config.json","qualification.json",
                                            "model.xml","stop.json","refused_latches.json"))
    required.extend(TRIAL/f"replay/{k}.json" for k in REPLAY)
    assert all(p.is_file() and p.stat().st_size>0 for p in required)
    for name in ("report.md","REPRODUCE.md"):
        content = (OUT/name).read_text(encoding="utf-8")
        for target in re.findall(r"\]\(([^)\n]+)\)",content):
            if sealing and target=="completion_audit.json":
                continue
            assert (OUT/target).is_file(),target
    files = {p.relative_to(OUT).as_posix():sha(p) for p in sorted(OUT.rglob("*"))
             if p.is_file() and p.name!="completion_audit.json"}
    assert all(not name.endswith(".pyc") and "pending" not in name and not name.endswith(".tmp") for name in files)
    return files

def finalize(verify):
    baseline,a1,a2,b,q,cfg,ledger,figures = inspect_evidence()
    model = cfg["model_id"]
    candidate = dict(method="Right port terminal pose reference only: smoothly release contact preload "
                            "and reduce the right weld datum pose residual within the original confirmation gate.",
                     predicted_rho_baseline=0.7933966195160501, target_rho_max=0.70,
                     minimum_pose_term_reduction_same_state=0.0933966195160501,
                     step_status="PROPOSED_FOR_SEPARATE_APPROVAL")
    details = dict(status="PASS", scope="home079 Step 1 only", baseline_commit=BASE_COMMIT,
                   model_id=model, new_branch=baseline["new_branch"],
                   A1=dict(status=a1["status"], integration_steps=0,
                           second_latch_rho={k:dict(predicted=v["latch2_predicted_rho"],
                                                     actual=v["latch2_actual_rho"]) for k,v in a1["runs"].items()}),
                   A2=dict(status=a2["status"], integration_steps=0, compute_times="NOT_LOGGED"),
                   B=dict(status="PASS",trial=TRIAL.name, window_s=list(FIXED_WINDOW), hold_samples=30001,
                          raw_index_sha256=q["raw_index_sha256"], complete_trajectory_states=42007,
                          established_relative_gates_passed=q["qualified_relative"],
                          replay={name:r["status"] for name,r in b["replay"].items()},
                          independent_momentum_max_drift_P_H=b["replay"]["closed_dynamics"]["momentum_max_drift_P_H"],
                          corotation_maximum_residual_B_T_rad_s=b["corotation"]["maximum_residual_B_T_rad_s"]),
                   C=dict(status="STOPPED_AWAITING_HUMAN_APPROVAL",candidate=candidate,
                          tuning_started=False, controller_model_and_threshold_source_sha_verified=True),
                   regression=dict(archived_R01_prefix_maximum_difference=b["archived_R01_prefix_maximum_difference"],
                                   historical_campaign_files_changed=0),
                   accounting=ledger["used"])
    handoff = dict(status="STOPPED_AWAITING_HUMAN_APPROVAL", baseline_commit=BASE_COMMIT, model_id=model,
                   branch=baseline["new_branch"], report="report.md", qualification="qualification.json",
                   ledger="run_ledger.json", reproducer="REPRODUCE.md", completion="completion_audit.json",
                   trial=f"runs/{TRIAL.name}", prerequisites_for_next_stage=[
                       "Human approval and independent experiment registration.",
                       "Keep the current capture, collision, load and joint acceleration safety thresholds.",
                       "Recheck the existing inertial and relative 60 s accuracies."],
                   proposed_candidate=candidate, implementation_retry_consumed=0, tuning_started=False)
    if verify:
        assert load(OUT/"qualification.json")==details
        assert load(OUT/"handoff.json")==handoff
        audit = load(OUT/"completion_audit.json")
        assert audit["status"]=="PASS" and audit["handoff_status"]==handoff["status"]
        assert audit["sha256"]==inventory() and audit["figures"]==figures
        assert audit["wall"]["elapsed_s"]<=audit["wall"]["budget_s"]==7200
        assert audit["archive_sha256_before_and_after"]==baseline["archive"]["composite_sha256"]
        assert audit["source_fingerprint"]==baseline["frozen_source"]
        print("PASS: Step 1 evidence, raw blocks, three replays, and archive integrity",flush=True)
        return
    now = time.time()
    assert now < baseline["deadline_epoch"], "Wall-clock cap exhausted before delivery."
    for name,record in (("qualification.json",details),("handoff.json",handoff)):
        destination = OUT/name
        if destination.is_file():
            assert load(destination)==record, destination
        else:
            save_new(destination,record)
    files = inventory(sealing=True)
    elapsed = time.time()-baseline["started_epoch"]
    assert elapsed <= 7200.
    save_new(OUT/"completion_audit.json",dict(
        status="PASS",handoff_status=handoff["status"],completion_scope="Step 1 A, B, and stop gate C",
        baseline_commit=BASE_COMMIT,branch=baseline["new_branch"],model_xml_sha256=model,
        verified_baseline_files=baseline["archive"]["file_count"],
        verified_baseline_LFS_object_ids=baseline["archive"]["verified_lfs_objects"],
        archive_sha256_before_and_after=baseline["archive"]["composite_sha256"],
        source_fingerprint=baseline["frozen_source"],
        accounting=dict(A_integration_steps=0,formal_attempts=1,replay_operations=1,
                        replay_control_integration_steps=0,closed_loop_steps=42006,replay_steps=42006,
                        cumulative_steps=84012,max_steps=150000,implementation_retries_used=0),
        wall=dict(started_epoch=baseline["started_epoch"],elapsed_s=elapsed,budget_s=7200,
                  registered_operation_elapsed_s={r["name"]:r["elapsed_wall_s"] for r in ledger["operations"]}),
        figures=figures, artifact_count_excluding_completion_audit=len(files),sha256=files))
    print(f"PASS: sealed {len(files)} artifacts, zero archive differences, {elapsed:.1f} s elapsed",flush=True)

if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--verify",action="store_true")
    finalize(cli.parse_args().verify)
