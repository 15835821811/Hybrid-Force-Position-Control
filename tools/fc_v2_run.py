"""Validate the numeric boundary and launch a from-home experiment."""

import argparse
import json

import numpy as np

from tools.g1_candidate_common import plant
from tools.g1_e1_common import R2
from v6_mujoco.adaptive_capture.contracts import SensorPacket, PoseObservation
from v6_mujoco.full_chain.book import OUT, ROOT, git, load, operation, sha, write
from v6_mujoco.full_chain.engine import decode_packet, packet_fields, stop_event, trial
from v6_mujoco.full_chain.journal import Journal


ONLINE=ROOT/"output/g1_online_physical_interface/engines"
CASES={
    "R01":ONLINE/"N209/runs/N209_R01",
    "S02":ONLINE/"S02/runs/S02_E0_C2",
    "H1":ROOT/"output/g1_weld_candidate/engines/N209/runs/N209_R04",
}
VARIANTS=("continuous_sync_v1", "acceleration_governed_v1")


def check_boundary():
    src=R2/"audited_runs/S02_E0_C2/audit_trace.npz"
    cfg=load(CASES["S02"]/"config.json")
    with operation("003_numeric_boundary_and_fixed_input","diagnostic") as counter:
        real=plant(cfg)
        counter["model"]=real.model
        with np.load(src,allow_pickle=False) as z:
            times,qpos,qvel,ctrl=(z[k] for k in ("time_s","qpos","qvel","applied_ctrl_nm"))
        assert len(times)==1120
        for j,t in enumerate(times):
            assert real.data.time==t
            np.testing.assert_array_equal(real.data.qpos,qpos[j])
            np.testing.assert_array_equal(real.data.qvel,qvel[j])
            if j+1<len(times):
                real.step(ctrl[j])
        real.assert_frozen()
        fixture=Journal(OUT/"tests/physical_numeric_fixture",chunk_size=2)
        f=np.array([.01, -.02,.03,-.04,.05,-.06])
        zero=PoseObservation(0.,np.array([.7,0.,.1]),np.eye(3),np.diag([1e-6]*6))
        for i,t in enumerate((0.,.002,.004)):
            packet=SensorPacket(t,qpos[i][:7],qvel[i][:6],qpos[i][-7:],qvel[i][-7:],ctrl[i],f,i>0,(zero,) if i<1 else ())
            fixture.append(dict(time_s=t,qpos=qpos[i],qvel=qvel[i],command=ctrl[i],**packet_fields(packet)))
        a=fixture.close()
        np.testing.assert_array_equal(a["qpos"],qpos[:3])
        for j in range(3):
            p=decode_packet(a,j)
            np.testing.assert_array_equal(p.wrench_target_at_grasp_world,f)
            assert len(p.poses)==(1 if j==0 else 0)
        nan_fixture=Journal(OUT/"tests/nonfinite_preserved",chunk_size=1)
        nan_fixture.append(dict(time_s=0.,force=np.array([np.nan,-np.inf,np.inf])))
        assert np.isnan(nan_fixture.close()["force"][0,0])
        args=(True,"CONTROLLER_REJECTED",True,False,False,False)
        assert stop_event(("LOAD_STOP","limit"),*args)==("LOAD_STOP","limit")
        assert stop_event((None,None),*args)[0]=="CONTROLLER_REJECTED"
        assert stop_event((None,None),False,None,True,False,False,False)[0]=="FALSE_CAPTURE"
        assert stop_event((None,None),False,None,True,True,False,False)[0]=="RUNNING"
        assert stop_event((None,None),False,None,False,False,False,True)[0]=="COMPLETED"
        write(OUT/"numeric_boundary_checks.json",dict(status="PASS",fixed_input_steps=len(times)-1,
              state_difference_exactly_zero=True,source_sha256=sha(src),presence_bit_verified=True,
              explicit_numeric_readback=True,nonfinite_bits_preserved=True,stop_precedence_verified=True))
    print("Typed journal, original 1119-step fixed-input prefix and event precedence verified",flush=True)


def config(scene,seconds,variant):
    cfg=load(CASES[scene]/"config.json")
    mission=cfg["mission"]
    mission.update(online_physical_interface=True,pad_face_support=True,post_duration_s=float(seconds))
    mission["full_chain"]=dict(sync_progress_s=7.78,contact_force_N=.05,
        force_admittance_m_s_n=.001,max_latch_normal_force_n=2.,
        contact_speed_m_s=.00030,max_seek_compression_m=.00005,normal_velocity_tau_s=.025)
    if variant=="acceleration_governed_v1":
        mission["full_chain"]["joint_acceleration_design_rad_s2"]=3.7
    cfg["V2"]=dict(scene=scene,variant=variant,seconds_after_capture=seconds,
             sensors="existing public Frontend and estimator",from_home=True,
             model_sha256=sha(ROOT/"models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"),
             source_git=git(ROOT,"rev-parse","HEAD"))
    return cfg


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("check","run"))
    p.add_argument("--name")
    p.add_argument("--scene",choices=tuple(CASES),default="R01")
    p.add_argument("--post",choices=(20,60),type=int,default=20)
    p.add_argument("--variant",choices=VARIANTS,default="acceleration_governed_v1")
    a=p.parse_args()
    if a.action=="check":
        check_boundary()
        return
    assert load(OUT/"numeric_boundary_checks.json")["status"]=="PASS"
    assert load(OUT/"support_face_regression.json")["status"]=="PASS"
    assert a.name and a.name.replace("_","").isalnum()
    if a.scene!="R01" or a.post==60:
        passed=set()
        for path in (OUT/"runs").glob("*/qualification.json"):
            result=load(path)
            record=load(path.with_name("config.json"))["V2"]
            if (result["qualified"] and result["safety"]["status"]=="PASS" and
                    record["variant"]==a.variant and record["seconds_after_capture"]==20):
                passed.add(record["scene"])
        assert "R01" in passed,"qualified R01 with the same control variant required"
        if a.post==60:
            assert a.scene in passed,"same-scene 20 s capture, safety and momentum pass required"
    r=trial(a.name,config(a.scene,a.post,a.variant))
    print(json.dumps(dict(status=r["status"],time_s=r["end_time_s"],qualified=r["qualified"],
                         latch_time_s=r["latch_time_s"],peak_rho=r["load_fraction_peak"])),flush=True)


if __name__=="__main__":
    main()
