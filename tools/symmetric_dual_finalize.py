"""Check the accepted stages and assemble the symmetric cube qualification receipt."""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np

from tools.symmetric_dual_layout import verify_live_mirrored_dynamics
from v6_mujoco.full_chain.journal import read
from v6_mujoco.symmetric_dual.book import (CUBE_OUT,DUAL_BASE,HISTORICAL_MATRIX,LIMITS,OUT,ROOT,SINGLE_BASE,
                                           current,git,load,sha,write)
from v6_mujoco.symmetric_dual.contract import ABSOLUTE_RATE, ACTUAL_LOAD, H_DRIFT, P_DRIFT, TIMESTEP
from v6_mujoco.symmetric_dual.engine import load_frozen_scene
from v6_mujoco.symmetric_dual.model import SCENE, Plant


TRIALS = dict(nominal20="B02_spatial_nominal20",nominal60="C02_spatial_nominal60",public60="D02_spatial_public60",
              swapped20="E03_spatial_right_first",relative20="R02_spatial_relative20")
REPLAY = "F03_replay_spatial_public"
AXIAL_ARCHIVE = "185c3a6a3ccdcd0bef5151dc993a120efe2a38f7"


def report_trial(name,job,plant,ledger,initial,initial_sha):
    folder = CUBE_OUT/"runs"/name
    cfg,q,stop = [load(folder/p) for p in ("config.json","qualification.json","stop.json")]
    assert job==cfg["job"] and cfg["model_id"]==plant.model_id==sha(folder/"model.xml")
    assert cfg["motion_case"]=="spatial" and cfg["spatial_initial_state_sha256"]==initial_sha
    np.testing.assert_array_equal(cfg["target_linear_velocity_W_m_s"],initial["target_linear_velocity_W_m_s"])
    np.testing.assert_array_equal(cfg["target_omega_body_rad_s"],initial["target_omega_body_rad_s"])
    assert q["status"]==stop["status"]=="COMPLETED" and q["qualified_capture"]
    assert q["physical_steps"]==ledger[name]["steps"] and ledger[name]["error"] is None
    index = folder/"raw/index.json"
    assert sha(index)==q["raw_index_sha256"]
    trace = read(folder/"raw")
    time = trace["time_s"]
    np.testing.assert_allclose(time,np.arange(len(time))*TIMESTEP,atol=5e-10,rtol=0.)
    np.testing.assert_allclose(trace["twist_T_W"][0],initial["initial_target_twist_W"],atol=1e-13,rtol=0.)
    np.testing.assert_allclose(trace["twist_B_W"][0],initial["initial_base_twist_W"],atol=1e-13,rtol=0.)
    np.testing.assert_allclose(trace["P_W"][0],initial["initial_P_W_kg_m_s"],atol=1e-13,rtol=0.)
    np.testing.assert_allclose(trace["H_C_W"][0],initial["initial_H_C_W_kg_m2_s"],atol=1e-13,rtol=0.)
    assert np.all(trace["command_executed"][:-1]) and not trace["command_executed"][-1]
    assert int(trace["command_executed"].sum())==q["physical_steps"]
    assert len(q["capture"])==2 and all(x["qualified"] and x["samples"]==21 for x in q["capture"])
    assert q["max_acceleration_rad_s2"]<=4.+1e-8 and max(q["max_rho"])<=ACTUAL_LOAD
    assert q["momentum_drift"]["P_W"]<=P_DRIFT and q["momentum_drift"]["H_C_W"]<=H_DRIFT
    assert q["minimum_nonplanned_clearance_margin_m"]>=0.
    pair = cfg["clearance_pair_names"].index("bus__target")
    if job=="relative20":
        assert q["qualified_relative"] and q["relative"]["joint_reference_pass"]
        assert not np.any(trace["fixed_reference_active"])
    else:
        assert q["qualified_absolute"] and q["absolute"]["fixed_pose_pass"]
        issued = trace["fixed_reference_active"]
        assert np.count_nonzero(np.diff(issued))==1 and issued[-1]
        assert np.max(abs(trace["fixed_reference_W"][issued]-q["fixed_attitude_reference_W"]))==0.
    if job in ("nominal60","public60"):
        a = q["absolute"]
        assert a["full_60s_window_pass"] and a["max_target_speed_rad_s"]<=ABSOLUTE_RATE
        lo,hi = a["window_s"]
        mask = (time>=lo-1e-9)&(time<=hi+1e-9)
        assert hi-lo >= 60.-1e-9 and mask.sum()==30_001
        assert np.all(trace["eq_active"][mask])
        assert np.max(np.linalg.norm(trace["twist_T_W"][mask,3:],axis=1))<=ABSOLUTE_RATE
    order = [x["port"] for x in q["latches"]]
    assert order==([1,0] if job=="swapped20" else [0,1])
    media = load(folder/"media.json")
    assert media["status"]=="PASS" and media["raw_index_sha256"]==sha(index)
    assert sha(folder/"full_fixed_world.mp4")==media["video_sha256"]
    assert sha(folder/"physical_curves.png")==media["curve_sha256"]
    assert sha(folder/"spatial_kinematics.png")==media["spatial_kinematics_sha256"]
    assert np.allclose(media["simulation_interval_s"],[0.,time[-1]],atol=1e-10,rtol=0.)
    positions = {label:trace["qpos"][:,address[:3]] for label,address in (("base",plant.bq),("target",plant.tq))}
    approach = time <= q["latches"][-1]["time_s"]+1e-9
    relative_center = trace["T_BT"][approach,:3,3]
    offset = np.max(np.abs(relative_center-relative_center[0]),axis=0)
    workspace = load(CUBE_OUT/"workspace.json")
    available = np.max(np.abs(workspace["translation_grid_offset_m"]),axis=0)
    assert np.all(offset<available)
    path = folder.relative_to(OUT).as_posix()
    safety = dict(minimum_cube_to_cube_distance_m=float(np.min(trace["clearance_m"][:,pair])),
        minimum_joint_remaining_travel_rad=float(np.min(np.minimum(trace["joint_q_rad"]-plant.range[:,0],
                                                                 plant.range[:,1]-trace["joint_q_rad"]))),
        peak_joint_speed_limit_ratio=float(np.max(abs(trace["joint_dq_rad_s"])/plant.speed)),
        peak_motor_torque_limit_ratio=float(np.max(abs(trace["actuator_torque_nm"])/plant.torque)),
        maximum_pre_capture_displacement_B_axis_m=offset.tolist(),
        maximum_pre_capture_displacement_W_m=float(np.max(np.linalg.norm(
            positions["target"][approach]-positions["target"][0],axis=1))),
        W_root_position_ranges_m={k:[v.min(axis=0).tolist(),v.max(axis=0).tolist()] for k,v in positions.items()})
    assert safety["minimum_joint_remaining_travel_rad"]>=-1e-9
    assert max(safety["peak_joint_speed_limit_ratio"],safety["peak_motor_torque_limit_ratio"])<=1.+1e-9
    return dict(trial=name,source_commit=cfg["source_git"],model_sha256=cfg["model_id"],
        config_sha256=sha(folder/"config.json"),qualification_sha256=sha(folder/"qualification.json"),
        raw_index_sha256=sha(index),qualification_path=path+"/qualification.json",raw_index_path=path+"/raw/index.json",
        config_path=path+"/config.json",movie_path=path+"/full_fixed_world.mp4",curve_path=path+"/physical_curves.png",
        spatial_kinematics_path=path+"/spatial_kinematics.png",
        received_public_only=cfg["sensing"]=="public",status="PASS",**safety),cfg,q


def historical_status():
    history = load(HISTORICAL_MATRIX)
    assert len(history["items"])==27
    assert sha(HISTORICAL_MATRIX)==load(OUT/"registration.json")["original_27_items_sha256"]
    blob = HISTORICAL_MATRIX.relative_to(ROOT).as_posix()
    assert git(ROOT,"rev-parse",f"{DUAL_BASE}:{blob}")==git(ROOT,"hash-object",blob)
    scoped = {"01":"cube_side_midpoints/model_manifest.json", "02":"cube_side_midpoints/task_contract.json",
        "03":TRIALS["relative20"], "04":TRIALS["public60"], "05":TRIALS["public60"],
        "06":TRIALS["public60"], "07":TRIALS["public60"], "10":TRIALS["public60"],
        "11":TRIALS["public60"], "12":REPLAY, "13":TRIALS["relative20"], "14":TRIALS["relative20"],
        "15":TRIALS["relative20"], "16":TRIALS["relative20"], "17":REPLAY, "18":TRIALS["public60"],
        "19":TRIALS["public60"], "20":TRIALS["public60"], "23":REPLAY, "P3":"run_ledger.json"}
    return dict(matrix_path=blob,matrix_sha256=sha(HISTORICAL_MATRIX),row_status_changes=0,
        counts=dict(Counter(row["status"] for row in history["items"])),items=[dict(item_id=row["item_id"],
          historical_status=row["status"],related_v2_evidence=scoped.get(row["item_id"])) for row in history["items"]])


def audit():
    xml,manifest = load_frozen_scene()
    plant = Plant(xml,manifest["left_start_joints_rad"])
    verify_live_mirrored_dynamics(plant)
    ledger = current()
    assert ledger==load(OUT/"run_ledger.json")
    assert all(ledger["used"][key]<=limit for key,limit in LIMITS.items())
    by_name = {x["name"]:x for x in ledger["operations"]}
    path = CUBE_OUT/"spatial_initial_state.json"
    initial_sha = sha(path)
    initial = load(path)
    assert initial["model_id"]==plant.model_id and initial["screen"]["eligible"]
    assert all(abs(x)>0. for x in initial["initial_target_twist_W"])
    np.testing.assert_equal(initial["target_mass_kg"],plant.model.body_mass[plant.target])
    np.testing.assert_array_equal(initial["target_principal_inertia_kg_m2"],plant.model.body_inertia[plant.target])
    runs,configs,evidence = {},{},{}
    for job,name in TRIALS.items():
        runs[job],configs[job],evidence[job] = report_trial(name,job,plant,by_name,initial,initial_sha)
    for job,cfg in configs.items():
        for field in ("approach_s","stagger_s","capture_deadline_s","attitude_gain","gap_m","dt_s","home_left_joints_rad"):
            assert cfg[field]==configs["nominal20"][field]
    workspace = load(CUBE_OUT/"workspace.json")
    assert workspace["model_id"]==plant.model_id and workspace["nominal"]["passed"]
    assert workspace["around_nominal"]["passed"]==workspace["around_nominal"]["cases"]==189
    assert len(list((CUBE_OUT/"figures").glob("initial_*.png")))==3

    folder = OUT/"operations"/REPLAY
    receipts = [folder/x for x in ("replay_actuator.json","replay_control_time.json","closed_dynamics.json")]
    raw_sha = evidence["public60"]["raw_index_sha256"]
    replay = {p.stem:load(p) for p in receipts}
    assert all(x["status"]=="PASS" and x["raw_index_sha256"]==raw_sha and x["model_id"]==plant.model_id
               for x in replay.values())
    assert replay["replay_actuator"]["integration_steps"]==by_name[REPLAY]["steps"]==evidence["public60"]["physical_steps"]
    assert replay["replay_control_time"]["integration_steps"]==0
    requirements = dict(real_side_mirrors="PASS",front_cube_and_common_workspace="PASS",fourteen_joint_motors="PASS",
                        nonzero_three_axis_translation_and_spin="PASS",target_mass_and_inertia="PASS",
                        two_40ms_physical_latches="PASS",closed_chain_and_actual_load="PASS",nominal_20s="PASS",
                        nominal_60s="PASS",public_2ms_60s="PASS",right_first_20s="PASS",
                        relative_20s="PASS",momentum_transfer_and_energy="PASS",actuator_and_packet_time_replay="PASS")
    previous = OUT/"axial_trial_qualification/qualification.json"
    assert git(ROOT,"rev-parse",f"{AXIAL_ARCHIVE}:output/dual_arm_symmetric_no_wheel_v2/qualification.json")==git(
        ROOT,"hash-object",previous.relative_to(ROOT).as_posix())
    return dict(status="PASS",scope="Original cubes with three-axis translation and spin",model_id=manifest["model_id"],
        frozen_model_path=SCENE.relative_to(ROOT).as_posix(),checks=requirements,trials=runs,workspace_sha256=sha(CUBE_OUT/"workspace.json"),
        spatial_initial_state_sha256=initial_sha,previous_axial_and_oblique_archive_commit=AXIAL_ARCHIVE,
        previous_qualification_path=previous.relative_to(OUT).as_posix(),
        replay={p.stem:dict(path=p.relative_to(OUT).as_posix(),sha256=sha(p)) for p in receipts},historical=historical_status(),
        new_budget=dict(used=ledger["used"],remaining=ledger["remaining"],limits=LIMITS),
        delivery_controls_sha256={p.name:sha(p) for p in Path(__file__).parent.glob("symmetric_dual_*.py")})


def main(verify_only):
    qualification = audit()
    if verify_only:
        assert qualification==load(OUT/"qualification.json")
    else:
        write(OUT/"qualification.json",qualification)
        write(OUT/"handoff.json",dict(model_id=qualification["model_id"],
            qualification_sha256=sha(OUT/"qualification.json"),inherited_sources=dict(single=SINGLE_BASE,dual=DUAL_BASE),
            frozen_policy_commit=qualification["trials"]["public60"]["source_commit"],
            resume_from="qualified cube model and pure 14-joint controller",run_names=TRIALS,replay_receipt=REPLAY,
            main_report="report.md",run_budget="run_ledger.json",model_manifest="cube_side_midpoints/model_manifest.json",
            task_contract="cube_side_midpoints/task_contract.json",spatial_initial_state="cube_side_midpoints/spatial_initial_state.json",
            future_work="NEXT_CODEX_PROMPT.md"))
    print("A–F and relative closure verified",qualification["new_budget"],flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only",action="store_true")
    main(parser.parse_args().verify_only)
