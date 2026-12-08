"""Read and compare the two nominal records, then render the requested evidence."""

import argparse
from pathlib import Path
from unittest.mock import patch

from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.run import CONFIG, DEFAULT_STUDY, own_file, receipt
from tools.dual_opt_capture_figures import save, world_rate
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation


ROOT = physical.PROJECT_ROOT
OUTPUT = ROOT / "output/dual_capture_fusion"
METHODS = {
    "Sequential": dict(color="#252525", ls="--", lw=1.),
    "Force–position–shape": dict(color="#0072b2", ls="-", lw=1.),
}


def load_trial(result_path):
    result = receipt(result_path)
    if result_path.name == "result.json":
        attempt = result_path.parent
    else:
        attempt = result_path.parent.parent / "runs" / result["id"] / Path(result["attempt_dir"]).name
    folder = attempt / "runs/capture"
    cfg = physical.load_json(folder / "config.json")
    index = folder / "raw/index.json"
    if (physical.sha(index) != result["raw_index_sha256"] or
            physical.sha(folder / "model.xml") != cfg["model_id"] or cfg["model_id"] != physical.MODEL_SHA):
        raise ValueError(f"Record or frozen scene identity mismatch: {folder}")
    trace = physical.read(index.parent)
    return result, folder, cfg, trace


def read_pair(directory, name):
    selected = physical.load_json(DEFAULT_STUDY / "seed1_checkpoint72_validation.json")
    frozen_id = selected["selected"][selected["default_method"]]["id"]
    sequential = load_trial(DEFAULT_STUDY / "results" / (frozen_id + ".json"))
    fusion = load_trial(directory / "runs" / name / "result.json")
    if not all(trial[0]["physical_pass"] for trial in (sequential, fusion)):
        raise ValueError("Both records must cover qualified nominal capture and 20 s of hold")
    if physical.digest(sequential[0]["plan"]) != physical.digest(physical.load_json(CONFIG / "frozen_plan.json")):
        raise ValueError("Historical trajectory is not the default sequential method")
    method_keys = {"approach_s", "stagger_s", "first_port", "fusion", "source_git"}
    matched = [{k: v for k, v in trial[2].items() if k not in method_keys} for trial in (sequential, fusion)]
    if matched[0] != matched[1]:
        keys = [k for k in matched[0] | matched[1] if matched[0].get(k) != matched[1].get(k)]
        raise ValueError(f"Physical/evaluation inputs differ: {keys}")
    for key in ("qpos", "qvel", "eq_active"):
        np.testing.assert_array_equal(sequential[3][key][0], fusion[3][key][0])
    return dict(zip(METHODS, (sequential, fusion)))


def capture_panels(target, trials):
    fig, axes = plt.subplots(5, 2, figsize=(7.4, 8.5), sharex=True, layout="constrained")
    quantities = (("Position error", "mm", 1000.), ("Attitude error", "deg", 180. / np.pi),
                  ("Relative speed", "mm/s", 1000.), ("Relative angular speed", "deg/s", 180. / np.pi))
    for i, side in enumerate(("Left", "Right")):
        for j, (quantity, unit, scale) in enumerate(quantities):
            axis = axes[j, i]
            for method, (_, _, _, trace) in trials.items():
                values = trace["capture_si"][:, i, j] * scale
                axis.semilogy(trace["time_s"], np.maximum(values, 1e-7), label=method, **METHODS[method])
            axis.set_ylabel(f"{side} {quantity.lower()}\n({unit})")
        for method, (result, _, _, trace) in trials.items():
            angles = np.rad2deg(trace["arm_shape_angle_actual_rad"][:, i])
            reference = np.rad2deg(trace["arm_shape_reference_rad"][:, i])
            axes[-1, i].plot(trace["time_s"], angles, **METHODS[method])
            if method == "Force–position–shape":
                axes[-1, i].plot(trace["time_s"], reference, color=".5", ls=":", lw=.8, label="Shape reference")
            for axis in axes[:, i]:
                axis.axvline(result["events"][i]["actual_latch_s"], color=METHODS[method]["color"],
                             ls=METHODS[method]["ls"], lw=.7, alpha=.45)
        axes[-1, i].set_ylabel(f"{side} geometric angle\n(deg)")
        axes[-1, i].set_xlabel("Time since initialization (s)")
    methods, method_labels = axes[0, 0].get_legend_handles_labels()
    reference, reference_labels = axes[-1, 1].get_legend_handles_labels()
    fig.legend(methods + reference, method_labels + reference_labels,
               loc="outside upper center", ncols=3, fontsize=9)
    axes[0, 0].set_xlim(0., 6.)
    save(fig, target)


def disturbances(target, trials, base_indices):
    fig, axes = plt.subplots(3, 2, figsize=(7.4, 5.9), layout="constrained", sharex="row")
    quaternion = np.array(base_indices)[3:][[1, 2, 3, 0]]
    for method, (result, _, _, trace) in trials.items():
        t = trace["time_s"]
        common = t <= 6. + 1e-9
        second = result["qualification"]["latches"][-1]["time_s"]
        main = t <= second + 2. + 1e-9
        rotation = Rotation.from_quat(trace["qpos"][common][:, quaternion])
        attitude = rotation[0].inv() * rotation
        axes[0, 0].plot(t[common], world_rate(trace, "twist_B_W")[common], label=method, **METHODS[method])
        axes[0, 1].plot(t[common], np.rad2deg(attitude.magnitude()), **METHODS[method])
        rho = np.maximum(trace["rho_left"][main], trace["rho_ports"][main])
        rho[-1] = trace["rho_left"][main][-1]
        for i in range(2):
            axes[1, i].plot(t[main], rho[:, i], **METHODS[method])
            axes[2, i].plot(t[main], trace["contact_normal_N"][main, i], **METHODS[method])
            for axis in axes[1:, i]:
                axis.axvline(result["events"][i]["actual_latch_s"], color=METHODS[method]["color"],
                             ls=METHODS[method]["ls"], lw=.7, alpha=.45)
    axes[0, 0].set_ylabel("Base angular speed (rad/s)")
    axes[0, 1].set_ylabel("Base attitude excursion (deg)")
    axes[0, 0].set_xlim(0., 6.)
    axes[0, 0].legend(loc="upper right", fontsize=8)
    for row in axes[1:]:
        limits = np.array([axis.get_ylim() for axis in row])
        row[1].sharey(row[0])
        row[0].set_ylim(limits[:, 0].min(), limits[:, 1].max())
    for i, side in enumerate(("Left", "Right")):
        axes[1, i].set_ylabel(f"{side} utilization")
        axes[2, i].set_ylabel(f"{side} normal force (N)")
        axes[2, i].set_xlabel("Time since initialization (s)")
    save(fig, target)


def hold_panels(target, trials):
    fig, axes = plt.subplots(3, 2, figsize=(7.4, 5.9), sharex=True, layout="constrained")
    for method, (result, _, _, trace) in trials.items():
        t = trace["time_s"] - result["qualification"]["latches"][-1]["time_s"]
        hold = t >= -1e-9
        for axis, values in zip((axes[0, 0], *axes[1:].ravel()), (
            trace["K_relative_J"],
            np.linalg.norm(trace["v_rel_B"], axis=1),
            np.linalg.norm(trace["w_rel_B"], axis=1),
            np.max(abs(trace["joint_dq_rad_s"]), axis=1),
            np.max(trace["capture_si"][:, :, 2], axis=1),
        )):
            axis.semilogy(t[hold], np.maximum(values[hold], 1e-14), label=method, **METHODS[method])
        # Compare the two methods' base rates. Target and locked-inertia rates
        # belong to the fusion result and show its approach to common rotation.
        axes[0, 1].semilogy(t[hold], world_rate(trace, "twist_B_W")[hold],
                            label=f"{method} base", **METHODS[method])
        if method == "Force–position–shape":
            axes[0, 1].semilogy(t[hold], world_rate(trace, "twist_T_W")[hold],
                                color="#d55e00", ls="-.", lw=.9, label="Fusion target")
            axes[0, 1].semilogy(t[hold], np.linalg.norm(trace["omega_locked_W"][hold], axis=1),
                                color="#009e73", ls=":", lw=1.1, label="Fusion rigid-body rate")
    for axis, label in zip(axes.ravel(), ("Relative kinetic energy (J)", "Inertial angular speed (rad/s)",
                            "Target–base linear speed\n(m/s)", "Target–base angular speed\n(rad/s)",
                            "Maximum joint speed (rad/s)", "Maximum port relative speed\n(m/s)")):
        axis.set_ylabel(label)
    axes[0, 0].legend(fontsize=8)
    axes[0, 1].legend(fontsize=8)
    axes[0, 0].set_xlim(0., 20.)
    for axis in axes[-1]:
        axis.set_xlabel("Time after second latch (s)")
    save(fig, target)


def comparison(trials):
    anchor = receipt(DEFAULT_STUDY / "results/B0_full.json")["metrics"]
    answer = {}
    for method, (result, folder, cfg, trace) in trials.items():
        metrics, diag = result["metrics"], result["diagnostics"]
        q = result["qualification"]
        second = q["latches"][-1]["time_s"]
        i = int(round(second / cfg["dt_s"]))
        rho = np.maximum(trace["rho_left"][i + 1:], trace["rho_ports"][i + 1:])
        hold = np.vstack((trace["rho_ports"][i], rho))
        index = folder / "raw/index.json"
        if index.is_relative_to(ROOT):
            index = index.relative_to(ROOT)
        answer[method] = dict(
            run=result["id"], raw_index=index.as_posix(),
            raw_index_sha256=result["raw_index_sha256"], end_s=result["end_s"],
            base_index=np.sqrt(.5 * (metrics["B_omega_rad_s"] / anchor["B_omega_rad_s"])**2
                               + .5 * (metrics["B_R_rad"] / anchor["B_R_rad"])**2),
            rho_hold_by_port=np.max(hold, axis=0), metrics=metrics, events=result["events"],
            relative20=q["relative"], safety=result["safety"],
            relative_energy_at_second_lock_J=trace["K_relative_J"][i],
            relative_angular_speed_at_second_lock_rad_s=np.linalg.norm(trace["w_rel_B"][i]),
            diagnostics=diag, total_energy=q["energy"],
        )
    return answer


def replay(directory, trial):
    """Verify the recorded commands independently, then replay only public policy inputs."""
    from tools import symmetric_dual_replay as referee
    from v6_mujoco.dual_opt_capture.fusion import FusionAdapter, FusionSettings
    from v6_mujoco.dual_opt_capture.plan import Plan

    result, folder, cfg, trace = trial
    identity = physical.physical_identity(Plan(), "nominal", "post20", fusion=FusionSettings(**cfg["fusion"]))
    if identity != result["input_sha256"]:
        raise ValueError("Current source or environment differs from the trajectory's recorded controller")
    progress_path = directory / "progress.json"
    replay_path = directory / "independent_replay.json"
    adapter = FusionAdapter(Plan(), cfg, FusionSettings(**cfg["fusion"]))
    xml = (folder / "model.xml").read_bytes().decode("utf-8")
    budget = result["steps"]
    original = physical.mujoco.mj_step
    steps = 0

    def counted_step(model, data, nstep=1):
        nonlocal steps
        if steps + nstep > budget:
            raise RuntimeError("Replay exceeded the full trajectory's physical-step count")
        steps += nstep
        return original(model, data, nstep)

    def no_integration(*args, **kwargs):
        raise RuntimeError("Policy replay must use public packets without physical integration")

    def replay_plant(xml, *args, **kwargs):
        return adapter.truth_plant(xml)

    with own_file(directory / "study.lock"):
        progress = physical.load_json(progress_path)
        previous = physical.load_json(replay_path) if replay_path.is_file() else None
        if progress.get("replay_reserved_steps"):
            progress["used_steps"] += previous["steps"] if previous else progress["replay_reserved_steps"]
            progress["replay_reserved_steps"] = 0
            physical.write_atomic(progress_path, progress)
        if previous:
            if previous["raw_index_sha256"] != result["raw_index_sha256"]:
                raise ValueError("Existing independent replay does not certify the selected record")
            if previous["status"] == "PASS":
                return
            if previous["steps"] != 0:
                raise ValueError("A completed or partial physical replay failed; inspect its retained result")
            setup_error = directory / "independent_replay_setup_failure.json"
            if setup_error.exists():
                raise ValueError("Repeated replay setup failure; inspect its retained results")
            replay_path.rename(setup_error)
        if progress["used_steps"] + budget > progress["step_cap"]:
            raise RuntimeError("The independent replay would exceed the physics-step cap")

        progress["replay_reserved_steps"] = budget
        physical.write_atomic(progress_path, progress)
        evidence = dict(source=result["id"], raw_index_sha256=result["raw_index_sha256"], status="FAIL")
        try:
            with patch.object(referee, "Plant", replay_plant), patch.object(
                    physical.mujoco, "mj_step", counted_step):
                fixed, dynamics = referee.fixed_input(xml, cfg, trace)
            with patch.object(referee, "Policy", adapter.policy_factory), patch.object(
                    physical.mujoco, "mj_step", no_integration):
                public = referee.control_time(xml, cfg, trace)
            events = [{k: event[k] for k in ("port", "time_s")} for event in result["qualification"]["latches"]]
            if fixed["activated_ports"] != events or steps != budget:
                raise ValueError("Replay changed physical steps or lock events")
            evidence.update(status="PASS", fixed_input=fixed, dynamics=dynamics, public_packet=public)
        except Exception as error:
            evidence["error"] = repr(error)
            raise
        finally:
            evidence["steps"] = steps
            physical.write_atomic(replay_path, evidence)
            progress["used_steps"] += steps
            progress["replay_reserved_steps"] = 0
            progress["independent_replay"] = {"status": evidence["status"], "result": replay_path.name}
            physical.write_atomic(progress_path, progress)
    print(f"Independent replay passed using {steps} integration steps")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("--study", type=Path, default=OUTPUT)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--video", action="store_true")
    mode.add_argument("--replay", action="store_true")
    args = parser.parse_args()
    directory = args.study.resolve()
    trials = read_pair(directory, args.run)
    if args.replay:
        replay(directory, trials["Force–position–shape"])
        return
    figures = directory / "figures"
    figures.mkdir(parents=True, exist_ok=True)
    indices = physical.load_json(CONFIG / "scene_contract.json")["base_qpos_indices"]
    capture_panels(figures / "tracking_and_shape.pdf", trials)
    disturbances(figures / "base_and_interfaces.pdf", trials, indices)
    hold_panels(figures / "relative_motion_and_corotation.pdf", trials)
    physical.write_atomic(directory / "comparison.json", comparison(trials))
    if args.video:
        from tools.symmetric_dual_media import video

        result, folder, cfg, trace = trials["Force–position–shape"]
        movie = directory / "full_capture.mp4"
        receipt_path = directory / "media.json"
        if receipt_path.is_file() and movie.is_file():
            existing = physical.load_json(receipt_path)
            if (existing["raw_index_sha256"] == result["raw_index_sha256"]
                    and existing["video_sha256"] == physical.sha(movie)):
                return
        rendered = video(trace, cfg, (folder / "model.xml").read_text(encoding="utf-8"), movie)
        physical.write_atomic(receipt_path, dict(
            source=result["id"], raw_index_sha256=result["raw_index_sha256"], **rendered))


if __name__ == "__main__":
    main()
