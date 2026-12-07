"""Repeat the symmetric-arm qualifications from the registered 0.79 m home scene."""

import argparse

import numpy as np

from tools.symmetric_dual_v2 import configuration
from v6_mujoco.dual_chain.dynamics import interfaces, port_loads
from v6_mujoco.full_chain.journal import read
from v6_mujoco.symmetric_dual.book import HISTORICAL_MATRIX, LIMITS, OUT, RESERVE, load, operation, sha, write
from v6_mujoco.symmetric_dual.contract import CONFIRMATION
from v6_mujoco.symmetric_dual.engine import run
from v6_mujoco.symmetric_dual.home_layout import ALIGNMENT_S, HOME_OUT, HOME_SCENE, load_home_plant
from v6_mujoco.symmetric_dual.policy import Policy
from v6_mujoco.symmetric_dual.sensing import Frontend, Packet


CAMPAIGN = OUT/"home079_rerun"
BASE = "e7196d03c0cb5bf609f773d9d84354e7de2cb909"
LAYOUT = HOME_OUT/"layout.json"
TRIALS = {
    "nominal20": "B01_home079_nominal20",
    "nominal60": "C01_home079_nominal60",
    "public60": "D01_home079_public60",
    "swapped20": "E01_home079_right_first",
    "relative20": "R01_home079_relative20",
}
REPLAY = "F01_home079_public_replay"
TIMING = ("alignment_s", "approach_s", "stagger_s", "capture_deadline_s", "attitude_gain")


def registration():
    return dict(baseline_commit=BASE, model_id=sha(HOME_SCENE), home_layout_sha256=sha(LAYOUT),
        historical_run_ledger_sha256=sha(OUT/"run_ledger.json"),
        original_27_items_sha256=sha(HISTORICAL_MATRIX),
        limits=LIMITS, reserved={**RESERVE, "formal_attempts": 4},
        scope="Independent repeat of the spatial target suite with the registered mirrored home")


def trial_configuration(job, seed=None):
    cfg = configuration(job)
    initial = load(LAYOUT)["initial"]
    for key in ("target_linear_velocity_W_m_s", "target_omega_body_rad_s"):
        np.testing.assert_array_equal(cfg[key], initial[key])
    cfg.pop("spatial_initial_state_sha256")
    cfg.update(home_layout_sha256=sha(LAYOUT), alignment_s=ALIGNMENT_S,
               capture_deadline_s=cfg["capture_deadline_s"]+ALIGNMENT_S)
    if seed is not None:
        folder = CAMPAIGN/"runs"/seed
        saved, verdict = load(folder/"config.json"), load(folder/"qualification.json")
        assert qualified(verdict) and saved["job"]=="nominal20" and saved["sensing"]=="ideal"
        assert saved["home_layout_sha256"]==cfg["home_layout_sha256"] and saved["model_id"]==sha(HOME_SCENE)
        cfg.update({key:saved[key] for key in TIMING}, seed_trial=seed)
    assert cfg["capture_deadline_s"] > cfg["alignment_s"]+cfg["approach_s"]+cfg["stagger_s"]+CONFIRMATION
    return cfg


def qualified(verdict):
    if verdict["mode"]=="relative":
        return verdict["qualified_relative"]
    return (verdict["qualified_absolute"] and verdict["absolute"]["fixed_pose_pass"]
            and (verdict["window_kind"]!="long60" or verdict["absolute"]["full_60s_window_pass"]))


def smoke():
    plant = load_home_plant()
    d = plant.data
    q0, v0 = d.qpos.copy(), d.qvel.copy()
    xml = HOME_SCENE.read_text(encoding="utf-8")
    first = trial_configuration("nominal20")
    for public in (False, True):
        cfg = dict(first, sensing="public" if public else "ideal")
        policy = Policy(xml, q0[plant.qj[:7]], cfg)
        frontend = Frontend(cfg["sensors"], public=public)
        for tick in range(6):
            d.time = tick*plant.model.opt.timestep
            packet = frontend.sample(plant, port_loads(plant, d, interfaces(plant, d)))
            fields = {key:np.asarray([value]) for key,value in packet.record().items()}
            fields["time_s"] = [d.time]
            decision = policy.decide(Packet.from_record(fields, 0, public))
            assert decision.reason is None and decision.request==-1 and decision.approved==-1
            assert decision.command.shape==(14,) and np.all(np.isfinite(decision.command))
        assert not public or policy.prediction.latest.valid
    np.testing.assert_array_equal(d.qpos, q0)
    np.testing.assert_array_equal(d.qvel, v0)
    print("Native home keyframe, ideal and public startup verified with zero integration steps", flush=True)


def trial_artifacts(trial):
    folder = CAMPAIGN/"runs"/trial
    cfg, verdict = load(folder/"config.json"), load(folder/"qualification.json")
    model = folder/"model.xml"
    assert qualified(verdict) and sha(model)==cfg["model_id"]==sha(HOME_SCENE)
    assert sha(folder/"raw/index.json")==verdict["raw_index_sha256"]
    return folder, cfg, verdict, model.read_text(encoding="utf-8")


def replay(trial):
    from tools.symmetric_dual_replay import control_time, fixed_input

    run_folder, cfg, verdict, xml = trial_artifacts(trial)
    assert cfg["sensing"]=="public" and verdict["absolute"]["full_60s_window_pass"]
    trace = read(run_folder/"raw")
    context = dict(trial=trial, model_id=cfg["model_id"], raw_index_sha256=verdict["raw_index_sha256"])
    with operation(REPLAY, "replay", output=CAMPAIGN, registration=registration()):
        folder = CAMPAIGN/"operations"/REPLAY
        actuator, dynamics = fixed_input(xml, cfg, trace)
        write(folder/"replay_actuator.json", dict(**context, **actuator))
        write(folder/"closed_dynamics.json", dict(**context, **dynamics))
        print(trial, "fixed input and independent dynamics PASS", flush=True)
        decisions = control_time(xml, cfg, trace)
        write(folder/"replay_control_time.json", dict(**context, **decisions))
        print(trial, "public packet and control/time replay PASS", flush=True)


def render(trial):
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from unittest.mock import patch
    from xml.etree import ElementTree

    from tools import symmetric_dual_media as media

    folder, cfg, verdict, xml = trial_artifacts(trial)
    trace = read(folder/"raw")
    archived_cameras = media.camera_xml

    def home_cameras(scene):
        root = ElementTree.fromstring(archived_cameras(scene))
        root.find("./worldbody/camera[@name='physical_top']").set("fovy", "1.94")
        root.find("./worldbody/camera[@name='physical_front']").set("fovy", "1.15")
        return ElementTree.tostring(root, encoding="unicode")

    with TemporaryDirectory(dir=folder, prefix=".render-") as temporary:
        stage = Path(temporary)
        curve, spatial = stage/"physical_curves.png", stage/"spatial_kinematics.png"
        movie, manifest = stage/"full_fixed_world.mp4", stage/"media.json"
        media.plot_trace(trace, verdict, curve)
        media.plot_spatial_motion(trace, verdict, spatial)
        with patch.object(media, "camera_xml", home_cameras):
            result = media.video(trace, cfg, xml, movie)
        write(manifest, dict(**result, curve_sha256=sha(curve), spatial_kinematics_sha256=sha(spatial),
                             raw_index_sha256=verdict["raw_index_sha256"]))
        for artifact in (curve, spatial, movie, manifest):
            artifact.replace(folder/artifact.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job", choices=(*TRIALS, "smoke", "replay", "media"))
    parser.add_argument("--name", help="Use a fresh operation identifier for a formal retry")
    parser.add_argument("--seed-trial", default=TRIALS["nominal20"])
    args = parser.parse_args()
    if args.job=="smoke":
        smoke()
        return
    if args.job=="replay":
        replay(args.name or TRIALS["public60"])
        return
    if args.job=="media":
        render(args.name or TRIALS["public60"])
        return
    development = args.job=="nominal20"
    cfg = trial_configuration(args.job, None if development else args.seed_trial)
    result = run(args.name or TRIALS[args.job], cfg, development=development,
                 run_output=CAMPAIGN, ledger_output=CAMPAIGN, registration=registration())
    print(result["status"], "capture", result["qualified_capture"], "qualified", qualified(result), flush=True)
    if not qualified(result):
        raise SystemExit(1)


if __name__=="__main__":
    main()
