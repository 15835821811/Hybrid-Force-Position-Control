"""Read back the complete mirrored-home campaign and verify its evidence."""

import argparse
from collections import Counter

import numpy as np

from tools.dual_arm_home079_campaign import BASE, CAMPAIGN, LAYOUT, REPLAY, TIMING, TRIALS, registration, trial_artifacts
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.metrics import relative_window, window_indices
from v6_mujoco.symmetric_dual.book import HISTORICAL_MATRIX, OUT, ROOT, current, git, load, replace_result, sha
from v6_mujoco.symmetric_dual.contract import (ACTUAL_LOAD, CAPTURE_LIMITS, CONFIRMATION, H_DRIFT,
    JOINT_ACCELERATION_LIMIT, P_DRIFT, PREDICTED_LOAD, SETTLE_SECONDS, TIMESTEP, WINDOWS)
from v6_mujoco.symmetric_dual.evaluate import absolute_window
from v6_mujoco.symmetric_dual.home_layout import load_home_plant


def verify_latches(trace, events, first_port):
    applied = np.flatnonzero(trace["latch_applied"] >= 0)
    assert len(applied)==len(events)==2 and [event["port"] for event in events]==[first_port, 1-first_port]
    for tick, event in zip(applied, events):
        time, port = event["time_s"], event["port"]
        assert trace["time_s"][tick]==time and trace["latch_applied"][tick]==port
        assert trace["latch_requested"][tick]==trace["latch_approved"][tick]==port
        window, complete = window_indices(trace["time_s"], time-CONFIRMATION, time)
        assert complete and len(window)==21 and np.all(trace["precontact"][window, port])
        assert np.all(trace["capture_si"][window, port]<=CAPTURE_LIMITS)
        assert np.all(trace["contact_normal_N"][window, port]<=2.)
        assert trace["actual_confirmation_ready"][tick, port]
        assert max(event["predicted"]["rho"])<=PREDICTED_LOAD and max(event["actual"]["rho"])<=ACTUAL_LOAD
    return float(trace["time_s"][applied[-1]])


def verify_trial(job, name, plant, record):
    folder, cfg, verdict, _ = trial_artifacts(name)
    stop = load(folder/"stop.json")
    registered = load(CAMPAIGN/"operations"/name/"registration.json")
    assert cfg["job"]==job and cfg["source_git"]==registered["source_commit"]
    assert cfg["first_port"]==(1 if job=="swapped20" else 0)
    assert cfg["sensing"]==("public" if job=="public60" else "ideal")
    assert cfg["mode"]==("relative" if job=="relative20" else "absolute")
    assert cfg["home_layout_sha256"]==sha(LAYOUT) and cfg["dt_s"]==TIMESTEP
    assert stop["status"]==verdict["status"]=="COMPLETED" and stop["latches"]==verdict["latches"]
    assert record["kind"]=="formal" and record["error"] is None
    trace = read(folder/"raw")
    t = trace["time_s"]
    assert len(t)-1==record["steps"]==verdict["physical_steps"] and t[-1]==stop["time_s"]
    np.testing.assert_allclose(t, np.arange(len(t))*TIMESTEP, atol=5e-10, rtol=0.)
    np.testing.assert_array_equal(trace["qpos"][0], plant.data.qpos)
    np.testing.assert_array_equal(trace["qvel"][0], plant.data.qvel)
    assert np.all(trace["command_executed"][:-1]) and not trace["command_executed"][-1]
    second = verify_latches(trace, verdict["latches"], cfg["first_port"])
    window = [second+offset for offset in WINDOWS[cfg["window"]]]
    indices, complete = window_indices(t, *window)
    assert complete and np.all(trace["eq_active"][indices])
    if cfg["mode"]=="relative":
        assert not np.any(trace["fixed_reference_active"])
        assert relative_window(trace, *window)["status"]=="PASS"
    else:
        active = trace["fixed_reference_active"]
        reference = np.asarray(verdict["fixed_attitude_reference_W"])
        assert active[-1] and np.count_nonzero(np.diff(active))==1
        assert np.all(trace["fixed_reference_W"][active]==reference)
        assert np.isclose(t[np.argmax(active)], second+SETTLE_SECONDS, atol=1e-9, rtol=0.)
        assert absolute_window(trace, window, second, reference)==verdict["absolute"]
    assert np.max(trace["rho_ports"])<=ACTUAL_LOAD and np.max(trace["rho_left"])<=ACTUAL_LOAD
    assert np.min(trace["clearance_margin_m"])>=0.
    assert np.max(np.abs(trace["joint_ddq_rad_s2"]))<=JOINT_ACCELERATION_LIMIT+1e-8
    assert np.max(np.abs(trace["qacc_left_rad_s2"]))<=JOINT_ACCELERATION_LIMIT+1e-8
    assert np.max(np.abs(trace["joint_dq_rad_s"])/plant.speed)<=1.+1e-9
    assert np.max(np.abs(trace["actuator_torque_nm"])/plant.torque)<=1.+1e-9
    for key, limit in (("P_W", P_DRIFT), ("H_C_W", H_DRIFT)):
        drift = float(np.max(np.linalg.norm(trace[key]-trace[key][0], axis=1)))
        assert drift==verdict["momentum_drift"][key] and drift<=limit
    summary = dict(run=name, config_sha256=sha(folder/"config.json"), qualification_sha256=sha(folder/"qualification.json"),
        raw_index_sha256=verdict["raw_index_sha256"], raw_samples=len(t), window_s=window, window_samples=len(indices))
    if job.endswith("60"):
        assert len(indices)==30_001
        media = load(folder/"media.json")
        assert media["status"]=="PASS" and media["raw_index_sha256"]==summary["raw_index_sha256"]
        assert media["simulation_interval_s"]==[0., float(t[-1])]
        assert sha(folder/"full_fixed_world.mp4")==media["video_sha256"]
        assert sha(folder/"physical_curves.png")==media["curve_sha256"]
        assert sha(folder/"spatial_kinematics.png")==media["spatial_kinematics_sha256"]
        summary["video_sha256"] = media["video_sha256"]
    if cfg["sensing"]=="public":
        assert np.all(np.isnan(trace["sensor_ideal_pose"])) and np.all(np.isnan(trace["sensor_ideal_velocity"]))
    return summary, cfg


def archived_byte_check(path):
    relative = path.relative_to(ROOT).as_posix()
    assert git(ROOT, "hash-object", relative)==git(ROOT, "rev-parse", f"{BASE}:{relative}")


def audit():
    plant = load_home_plant()
    assert plant.model.nu==14
    layout = load(LAYOUT)
    workspace = layout["workspace_at_approach_end"]
    assert layout["nominal_approach"]["pass_all_gates"] and workspace["passed"]==workspace["cases"]==189
    ledger = current(CAMPAIGN)
    assert ledger==load(CAMPAIGN/"run_ledger.json") and ledger["registration"]==registration()
    assert all(value>=0 for value in ledger["remaining"].values())
    assert ledger["used"]["formal_attempts"]>=len(TRIALS)
    by_name = {row["name"]:row for row in ledger["operations"]}
    trials, controls = {}, {}
    for job, name in TRIALS.items():
        trials[job], cfg = verify_trial(job, name, plant, by_name[name])
        controls[job] = {key:cfg[key] for key in (*TIMING, "gap_m", "home_left_joints_rad", "config_sha256")}
        assert controls[job]==controls["nominal20"]
    replay = CAMPAIGN/"operations"/REPLAY
    public = trials["public60"]
    receipts = {}
    for component in ("replay_actuator", "replay_control_time", "closed_dynamics"):
        path = replay/f"{component}.json"
        proof = load(path)
        assert proof["status"]=="PASS" and proof["model_id"]==plant.model_id
        assert proof["trial"]==public["run"] and proof["raw_index_sha256"]==public["raw_index_sha256"]
        if component=="replay_actuator":
            assert proof["integration_steps"]==by_name[REPLAY]["steps"]==public["raw_samples"]-1
        elif component=="replay_control_time":
            assert proof["decisions"]==public["raw_samples"]-1 and proof["integration_steps"]==0
        else:
            assert proof["samples"]==public["raw_samples"]
        receipts[component] = dict(path=path.relative_to(CAMPAIGN).as_posix(), sha256=sha(path))
    for path in (LAYOUT, OUT/"run_ledger.json", OUT/"qualification.json", HISTORICAL_MATRIX):
        archived_byte_check(path)
    history = load(HISTORICAL_MATRIX)["items"]
    assert len(history)==27
    return dict(status="PASS", model_id=plant.model_id, target_com_B_m=layout["initial"]["target_com_B_m"],
        home_layout_sha256=sha(LAYOUT), baseline_commit=BASE, trials=trials, replay=receipts,
        historical_row_status_changes=0, historical_counts=dict(Counter(item["status"] for item in history)),
        budget=dict(used=ledger["used"], remaining=ledger["remaining"], limits=ledger["registration"]["limits"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only", action="store_true")
    args = parser.parse_args()
    result = audit()
    summary = CAMPAIGN/"qualification.json"
    if args.verify_only:
        assert result==load(summary)
    else:
        replace_result(summary, result)
    print("Mirrored-home campaign PASS", result["budget"]["used"], flush=True)


if __name__=="__main__":
    main()
