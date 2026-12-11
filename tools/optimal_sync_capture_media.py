"""Capture-phase figures, a full mission video, and exact event frames."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.optimal_sync_detumbling_figures import DEFAULT, plot_events, save
from tools.dual_capture_fusion_report import load_trial
from tools.symmetric_dual_media import load_render_tick, render_plant, triad, video

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_opt_capture.evaluate import PROJECT_ROOT, load_json, sha, write_atomic
from v6_mujoco.dual_opt_capture.optimal_evidence import norm
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS
from v6_mujoco.symmetric_dual.model import compile_description
from v6_mujoco.symmetric_dual.policy import Phase


CAPTURE_WINDOW = (0., 6.)
ARMS = ("Left", "Right")
ARM_COLORS = ("#0072B2", "#D55E00")
JOINT_COLORS = ("#0072B2", "#D55E00", "#009E73", "#CC79A7", "#7B5EA7", "#A35D00", "#252525")
JOINT_STYLES = ("-", "--", "-.", ":", (0, (6, 2, 1, 2, 1, 2)), (0, (1, 2)), (0, (5, 3)))
FIGURES = ("capture_end_effector_pose_error", "capture_base_displacement",
           "capture_joint_kinematics", "capture_joint_acceleration_and_torque")
MATRIX = "capture_event_matrix"
PDF_METADATA = {"CreationDate": None}
VIDEO_OVERLAY = "coordinated-capture-v1"


def qualification_guides(ax, result, window):
    second = result["qualification"]["latches"][-1]["time_s"]
    if second < window[1]:
        ax.axvspan(max(second, window[0]), window[1], color="#a5afb9", alpha=.15, lw=0, zorder=0)
    plot_events(ax, result)
    ax.set_xlim(*window)
    ax.grid(axis="y", lw=.45, alpha=.21)


def pose_errors(figures, result, trace):
    time = trace["time_s"]
    shown = time <= CAPTURE_WINDOW[1] + 1.e-9
    actual = trace["capture_si"]
    np.testing.assert_allclose(actual[:, :, 0], norm(trace["tip_position_W"] - trace["goal_position_W"]),
                               atol=1.e-10, rtol=0.)
    fields = ("Position error (mm)", "Attitude error (deg)")
    factors = (1000., 180. / np.pi)
    fig, axes = plt.subplots(2, 2, figsize=(7.5, 4.5), sharex=True, layout="constrained")
    for arm, (side, color) in enumerate(zip(ARMS, ARM_COLORS)):
        ref_p = trace["sync_reference_position_W"][:, arm]
        ref_R = trace["sync_reference_rotation_W"][:, arm]
        valid = np.all(np.isfinite(ref_R), axis=(1, 2))
        orientation = np.full(len(time), np.nan)
        tip_R = trace["tip_rotation_W"][valid, arm]
        orientation[valid] = Rotation.from_matrix(ref_R[valid] @ tip_R.transpose(0, 2, 1)).magnitude()
        tracking = (norm(ref_p - trace["tip_position_W"][:, arm]), orientation)
        for k, (label, unit) in enumerate(zip(fields, factors)):
            ax = axes[k, arm]
            ax.semilogy(time[shown], actual[shown, arm, k] * unit, color=color, label="To physical grasp frame")
            ax.semilogy(time[shown], tracking[k][shown] * unit, color="#404040", ls="--",
                        label="To commanded reference")
            ax.axhline(CAPTURE_LIMITS[k] * unit, color="#838383", ls=":", lw=.8, label="Capture threshold")
            ax.set_ylabel(label)
            qualification_guides(ax, result, CAPTURE_WINDOW)
        axes[0, arm].set_title(f"{side} tool", loc="left")
        axes[1, arm].set_xlabel("Task time (s)")
    axes[0, 0].legend(loc="best", frameon=False)
    save(fig, figures, FIGURES[0], metadata=PDF_METADATA)


def base_displacement(figures, result, trace, baseline, model):
    base_start = model.jnt_qposadr[model.joint("base_free_joint").id]

    def shifts(record):
        pose = record["qpos"][:, base_start:base_start + 7]
        attitude = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
        return 1.e3 * (pose[:, :3] - pose[0, :3]), np.rad2deg((attitude * attitude[0].inv()).as_rotvec())

    time, base_time = trace["time_s"], baseline["time_s"]
    shown, old_shown = (t <= CAPTURE_WINDOW[1] + 1.e-9 for t in (time, base_time))
    motion, old_motion = shifts(trace), shifts(baseline)
    fig, axes = plt.subplots(2, 2, figsize=(7.5, 4.65), sharex=True, layout="constrained")
    row_labels = (("Position change (mm)", "Displacement norm (mm)"),
                  ("Rotation vector (deg)", "Rotation angle (deg)"))
    for row, (delta, old_delta) in enumerate(zip(motion, old_motion)):
        for k, (label, color, ls) in enumerate(zip(("X", "Y", "Z"), ("#0072B2", "#D55E00", "#009E73"),
                                                    ("-", "--", "-."))):
            axes[row, 0].plot(time[shown], delta[shown, k], color=color, ls=ls, label=label)
        axes[row, 1].plot(time[shown], norm(delta[shown]), color="#0072B2", label="Selected trajectory")
        axes[row, 1].plot(base_time[old_shown], norm(old_delta[old_shown]), color="#505050", ls="--",
                          label="Frozen fusion baseline")
        for col in range(2):
            qualification_guides(axes[row, col], result, CAPTURE_WINDOW)
            axes[row, col].set_ylabel(row_labels[row][col])
    axes[0, 0].legend(ncols=3, frameon=False)
    axes[0, 1].legend(frameon=False, loc="best")
    for ax in axes[-1]:
        ax.set_xlabel("Task time (s)")
    save(fig, figures, FIGURES[1], metadata=PDF_METADATA)


def joint_center_motion(model, qpos, qvel):
    """World motion of each hinge anchor, including free-base motion."""
    data = mujoco.MjData(model)
    joints = model.actuator_trnid[:, 0]
    bodies = model.jnt_bodyid[joints]
    anchors = np.empty((len(qpos), len(joints), 3))
    velocities = np.empty_like(anchors)
    jacobian = np.empty((3, model.nv))
    for i, (position, velocity) in enumerate(zip(qpos, qvel)):
        data.qpos[:] = position
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        anchors[i] = data.xanchor[joints]
        for j, (point, body) in enumerate(zip(anchors[i], bodies)):
            mujoco.mj_jac(model, data, jacobian, None, point, body)
            velocities[i, j] = jacobian @ velocity
    return anchors, velocities


def joint_figure(figures, result, rows, name):
    fig, axes = plt.subplots(len(rows), 2, figsize=(7.5, 7.1), layout="constrained")
    handles = [Line2D([0], [0], label=f"J{i}", color=c, ls=ls, lw=1.2)
               for i, (c, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES), start=1)]
    fig.legend(handles=handles, loc="outside upper center", ncols=7, frameon=False)
    for row, (time, values, label, window) in enumerate(rows):
        visible = (time >= window[0] - 1.e-9) & (time <= window[1] + 1.e-9)
        for arm, side in enumerate(ARMS):
            ax = axes[row, arm]
            for j, (color, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES)):
                ax.plot(time[visible], values[visible, 7 * arm + j], lw=.95, color=color, ls=ls)
            qualification_guides(ax, result, window)
            ax.set_ylabel(label)
            if row == 0:
                ax.set_title(f"{side} arm", loc="left")
            if row in (1, len(rows) - 1):
                ax.set_xlabel("Task time (s)")
    save(fig, figures, name, metadata=PDF_METADATA)


def joint_kinematics(figures, result, trace, model):
    time = trace["time_s"]
    keep = time <= CAPTURE_WINDOW[1] + 1.e-9
    anchors, velocity = joint_center_motion(model, trace["qpos"][keep], trace["qvel"][keep])
    rows = [(time[keep], data, label, CAPTURE_WINDOW) for data, label in (
        (trace["joint_q_rad"][keep], "Joint angle (rad)"),
        (1.e3 * norm(anchors - anchors[0]), "Joint center shift (mm)"),
        (1.e3 * norm(velocity), "Joint center speed (mm/s)"),
        (trace["joint_dq_rad_s"][keep], "Joint angular rate (rad/s)"),
    )]
    joint_figure(figures, result, rows, FIGURES[2])


def joint_dynamics(figures, result, trace):
    time = np.repeat(trace["time_s"], 2)
    # Emit both values at each tick. At weld activation and actuator updates the
    # two limits need not coincide, even though position and velocity are continuous.
    acceleration = np.stack((trace["qacc_left_rad_s2"], trace["joint_ddq_rad_s2"]), axis=1).reshape(-1, 14)
    torque = np.stack((trace["sensor_torque"], trace["actuator_torque_nm"]), axis=1).reshape(-1, 14)
    contact = min(event["first_contact_s"] for event in result["events"])
    second = result["qualification"]["latches"][-1]["time_s"]
    zoom = (contact - .045, second + .37)
    rows = [(time, data, label, window) for window in (CAPTURE_WINDOW, zoom) for data, label in (
        (acceleration, "Angular accel. (rad/s²)"),
        (torque, "Motor torque (N m)"),
    )]
    joint_figure(figures, result, rows, FIGURES[3])


def event_frames(result, trace, plant):
    time = trace["time_s"]
    latches = result["qualification"]["latches"]
    first_contact = min(event["first_contact_s"] for event in result["events"])
    simultaneous = [event["port"] for event in result["events"] if abs(event["first_contact_s"] - first_contact) < 1e-9]
    contact_label = "both ports" if len(simultaneous) == 2 else f"{ARMS[simultaneous[0]].lower()} port"
    if "closed_active" in trace and np.any(trace["closed_active"]):
        enabled = np.flatnonzero(trace["closed_active"])
        peak = enabled[np.argmax(np.max(np.abs(trace["actuator_torque_nm"][enabled]), axis=1))]
        peak_label = "Peak closed-chain motor torque"
    else:
        peak = np.argmax(np.max(np.abs(trace["detumble_torque_increment_Nm"]), axis=1))
        peak_label = "Peak supplemental motor torque"
    events = [
        ("Initial state", time[0]),
        ("Common approach reference endpoint", result["plan"]["alignment_s"] + result["plan"]["approach_s"]),
        (f"First contact · {contact_label}", first_contact),
        (f"Single lock · {ARMS[latches[0]['port']].lower()} port", latches[0]["time_s"]),
        ("Dual lock", latches[-1]["time_s"]),
        (peak_label, time[peak]),
        ("Onset of sustained stability", latches[-1]["time_s"] + result["diagnostics"]["stable_after_latch_s"]),
        ("20 s after dual lock", time[-1]),
    ]
    frames = []
    for label, moment in events:
        i = int(np.argmin(abs(time - moment)))
        if not np.isclose(time[i], moment, atol=1.e-9, rtol=0.):
            raise ValueError(f"Missing exact physical sample for {label}")
        states = ["locked" if trace["eq_active"][i, weld] else "contact" if trace["precontact"][i, k] else "open"
                  for k, weld in enumerate(plant.welds)]
        frames.append(dict(label=label, sample=i, time_s=time[i], port_states=states))
    return frames


def keyframe_matrix(figures, result, cfg, xml, trace, *, frames=None):
    plant = render_plant(xml, cfg)
    if frames is None:
        frames = event_frames(result, trace, plant)
    fig, axes = plt.subplots(4, 2, figsize=(7.5, 9.05), layout="constrained")
    width, height = 800, 420
    render_size = plant.model.vis.global_
    render_size.offwidth = max(render_size.offwidth, width)
    render_size.offheight = max(render_size.offheight, height)
    renderer = mujoco.Renderer(plant.model, height=height, width=width, max_geom=1024)
    try:
        for k, (ax, frame) in enumerate(zip(axes.flat, frames)):
            load_render_tick(plant, trace, frame["sample"])
            renderer.update_scene(plant.data, camera="physical_oblique")
            triad(renderer.scene, np.array([-.27, -.46, .01]), np.eye(3), .14, .008)
            pixels = renderer.render()
            ax.imshow(pixels[:, 115:754], interpolation="none")
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.set_title(f"({chr(97 + k)})  {frame['label']}", loc="left", fontsize=9)
            ax.set_title(f"{frame['time_s']:.3f} s", loc="right", fontsize=9, fontweight="bold")
            left, right = frame["port_states"]
            ax.set_xlabel(f"Left {left}   /   Right {right}", labelpad=3.)
    finally:
        renderer.close()
    fig.legend(handles=[Patch(color=c, label=label) for label, c in (
        ("Left arm", "#3694f2"), ("Right arm", "#fa7540"), ("Base", "#808ca3"), ("Target", "#e3ba4f"))],
        ncols=4, loc="outside lower center", frameon=False)
    fig.savefig(figures / f"{MATRIX}.png", dpi=200)
    save(fig, figures, MATRIX, metadata=PDF_METADATA)
    return frames


def mission_movie(directory, result, cfg, xml, trace):
    destination = directory / "full_capture.mp4"
    receipt = directory / "media.json"
    if destination.is_file() and receipt.is_file():
        meta = load_json(receipt)
        if (meta["raw_index_sha256"] == result["raw_index_sha256"]
                and meta["movie"].get("overlay_version") == VIDEO_OVERLAY
                and meta["movie"]["video_sha256"] == sha(destination)):
            print(f"{destination} (retained)")
            return meta["movie"]

    latches = result["qualification"]["latches"]
    second = latches[-1]["time_s"]
    hold_window = result["qualification"]["relative"]["window_s"]
    applied = np.max(np.abs(trace["detumble_torque_increment_Nm"]), axis=1)
    lock_times = "   ".join(f"{ARMS[event['port']]} lock {event['time_s']:.3f} s" for event in latches)

    def stage(i):
        t = trace["time_s"][i]
        phase = Phase(int(trace["phase"][i]))
        if t >= hold_window[0] - 1.e-9:
            return "HOLD QUALIFICATION", f"{lock_times}   |   Final hold check, 18 to 20 s after dual lock"
        if np.any(trace["eq_active"][i]):
            if applied[i] > 1.e-7:
                label = "COORDINATED BRAKING"
            elif phase == Phase.RELATIVE_HOLD:
                label = "RELATIVE HOLD"
            else:
                label = phase.name.replace("_", " ")
            timing = f"   |   Since dual lock {t - second:.3f} s" if t >= second - 1.e-9 else ""
            return label, f"{lock_times}{timing}   |   Peak torque increment {applied[i]:.4f} N m"
        return phase.name.replace("_", " "), lock_times

    with TemporaryDirectory(prefix="capture-video-", dir=directory) as temporary:
        movie = Path(temporary) / destination.name
        rendered = video(trace, cfg, xml, movie, overlay=stage)
        movie.replace(destination)
    return dict(rendered, overlay_version=VIDEO_OVERLAY)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=DEFAULT)
    directory = parser.parse_args().study
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "mathtext.fontset": "stix"})
    comparison = load_json(directory / "comparison.json")
    run = comparison["nominal_pair"]["coordinated"]
    result, folder, cfg, trace = load_trial(directory / "runs" / run / "result.json")
    progress = load_json(directory / "progress.json")
    archived = PROJECT_ROOT / "output/dual_capture_fusion/runs/single_lock_energy/result.json"
    historical = next((directory / row["result"] for row in progress["completed"]
                       if row["role"] == "baseline_regression" and row["status"] == "PASS"), archived)
    base_result, _, _, baseline = load_trial(historical)
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    figures = directory / "figures"
    artifacts = [f"{stem}.pdf" for stem in (*FIGURES, MATRIX)] + [f"{MATRIX}.png"]
    receipt = directory / "media.json"
    saved = load_json(receipt) if receipt.is_file() else {}
    figure_inputs = dict(source_sha256=sha(Path(__file__)), raw_index_sha256=result["raw_index_sha256"],
                         baseline_index_sha256=base_result["raw_index_sha256"])
    if saved.get("figure_inputs") == figure_inputs and all(
        (figures / name).is_file() and sha(figures / name) == saved["figures"].get(name)
        for name in artifacts
    ):
        frames, checksums = saved["keyframes"], saved["figures"]
        print(f"{len(artifacts)} verified figure files retained")
    else:
        model = compile_description(xml)
        pose_errors(figures, result, trace)
        base_displacement(figures, result, trace, baseline, model)
        joint_kinematics(figures, result, trace, model)
        joint_dynamics(figures, result, trace)
        frames = keyframe_matrix(figures, result, cfg, xml, trace)
        checksums = {name: sha(figures / name) for name in artifacts}
    movie = mission_movie(directory, result, cfg, xml, trace)
    write_atomic(receipt, dict(
        source=run, raw_index_sha256=result["raw_index_sha256"], model_sha256=cfg["model_id"],
        capture_plot_window_s=CAPTURE_WINDOW, movie=movie, keyframes=frames,
        figure_inputs=figure_inputs, figures=checksums))


if __name__ == "__main__":
    main()
