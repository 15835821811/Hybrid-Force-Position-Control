"""From-home captures on the frozen original cubes and side-midpoint ports."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.dynamics import interfaces, port_loads
from v6_mujoco.symmetric_dual.book import CUBE_OUT, load, sha
from v6_mujoco.symmetric_dual.contract import PURE_SOURCE, public_settings
from v6_mujoco.symmetric_dual.engine import load_frozen_scene, run
from v6_mujoco.symmetric_dual.model import TARGET_SPIN_BODY, Plant
from v6_mujoco.symmetric_dual.policy import Policy
from v6_mujoco.symmetric_dual.sensing import Frontend, Packet


JOBS = ("nominal20","nominal60","public60","swapped20","oblique20","relative20")
CONTROL_FIELDS = ("approach_s","stagger_s","capture_deadline_s","attitude_gain")


def configuration(job, seed=None, overrides=None, motion=None):
    prior = load(PURE_SOURCE)
    geometry = load(CUBE_OUT/"layout_screening.json")
    cfg = dict(approach_s=1.7,stagger_s=.16,capture_deadline_s=prior["capture_deadline_s"],attitude_gain=.8)
    if seed:
        folder = CUBE_OUT/"runs"/seed
        evidence = load(folder/"qualification.json")
        saved = load(folder/"config.json")
        assert evidence["qualified_absolute"] and saved["job"]=="nominal20" and saved["sensing"]=="ideal"
        manifest = load(CUBE_OUT/"model_manifest.json")
        assert saved["model_id"]==manifest["model_id"]
        cfg.update({key:saved[key] for key in CONTROL_FIELDS})
        saved_motion = saved.get("motion_case","axial")
        if motion is not None and motion!=saved_motion:
            raise ValueError("The qualification must use the successful from-home initial motion")
        motion = saved_motion
    if overrides:
        if job!="nominal20":
            raise ValueError("Carry the frozen successful control tuning into each qualification run")
        cfg.update(overrides)
    assert cfg["capture_deadline_s"] > cfg["approach_s"]+cfg["stagger_s"]+.04
    motion = "spatial" if motion is None else motion
    spin,linear = TARGET_SPIN_BODY,np.zeros(3)
    spatial_sha = None
    if motion=="spatial":
        path = CUBE_OUT/"spatial_initial_state.json"
        initial = load(path)
        manifest = load(CUBE_OUT/"model_manifest.json")
        assert initial["model_id"]==manifest["model_id"] and initial["screen"]["eligible"]
        spin,linear = initial["target_omega_body_rad_s"],initial["target_linear_velocity_W_m_s"]
        spatial_sha = sha(path)
        if job=="oblique20":
            raise ValueError("The spatial initial condition already uses a three-axis spin")
    if job=="oblique20":
        angle = np.deg2rad(7.)
        spin = np.linalg.norm(TARGET_SPIN_BODY)*np.array([np.sin(angle),np.cos(angle),0.])
    return dict(**cfg,**public_settings(),job=job,seed_trial=seed,first_port=1 if job=="swapped20" else 0,
        mode="relative" if job=="relative20" else "absolute", window="relative20" if job=="relative20"
        else "long60" if job.endswith("60") else "nominal20",sensing="public" if job=="public60" else "ideal",
        target_omega_body_rad_s=spin,target_linear_velocity_W_m_s=linear,motion_case=motion,
        spatial_initial_state_sha256=spatial_sha,gap_m=geometry["initial_pad_gap_m"])


def smoke():
    xml,manifest = load_frozen_scene()
    home = manifest["left_start_joints_rad"]
    cfg = configuration("nominal20")
    p = Plant(xml,home,cfg["target_omega_body_rad_s"],linear_velocity_W=cfg["target_linear_velocity_W_m_s"])
    q0,v0 = p.data.qpos.copy(),p.data.qvel.copy()
    for public in (False,True):
        cfg.update(sensing="public" if public else "ideal")
        app = Policy(xml,home,cfg)
        sensor = Frontend(cfg["sensors"],public=public)
        for k in range(6):
            p.data.time = k*p.model.opt.timestep
            mujoco.mj_forward(p.model,p.data)
            packet = sensor.sample(p,port_loads(p,p.data,interfaces(p,p.data)))
            flattened = {k:np.asarray([v]) for k,v in packet.record().items()}
            flattened["time_s"] = [packet.telemetry.time]
            action = app.decide(Packet.from_record(flattened,0,public))
            assert action.reason is None and action.command.shape==(14,) and action.approved==-1
            assert np.all(np.isfinite(action.command))
        assert app.prediction.estimator is None or app.prediction.latest.valid
    np.testing.assert_array_equal(p.data.qpos,q0)
    np.testing.assert_array_equal(p.data.qvel,v0)
    print("Ideal/public packet, estimator startup and 14-axis decision smoke passed with zero steps")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job",choices=(*JOBS,"smoke"))
    parser.add_argument("--name")
    parser.add_argument("--seed-trial")
    parser.add_argument("--motion", choices=("axial","spatial"))
    for field in CONTROL_FIELDS:
        parser.add_argument("--"+field.replace("_","-"),type=float)
    a = parser.parse_args()
    if a.job=="smoke":
        smoke()
        return
    if not a.name or (a.job!="nominal20" and not a.seed_trial):
        parser.error("Use --name, and specify --seed-trial for each qualification after nominal20")
    overrides = {field:getattr(a,field) for field in CONTROL_FIELDS if getattr(a,field) is not None}
    result = run(a.name,configuration(a.job,a.seed_trial,overrides,a.motion),development=a.job=="nominal20")
    print(result["status"],"capture",result["qualified_capture"],"absolute",result["qualified_absolute"],
          "relative",result["qualified_relative"],flush=True)


if __name__=="__main__":
    main()
