"""Render the Stage 1 mission deliverables from saved states, with no physics integration."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import SymmetricalLogLocator
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.optimal_sync_capture_media import (
    ARMS, ARM_COLORS, JOINT_COLORS, JOINT_STYLES, joint_center_motion,
)
from tools.symmetric_dual_media import load_render_tick, render_plant, triad, video
from v6_mujoco.dual_opt_capture.evaluate import load_json, sha, write_atomic
from v6_mujoco.dual_opt_capture.run import own_file
from v6_mujoco.dual_opt_capture.stage1_plan import OUTPUT, Stage1Settings
from v6_mujoco.symmetric_dual.model import compile_description
from v6_mujoco.symmetric_dual.policy import Phase

AXES = ("X", "Y", "Z")
XYZ = ("#0072B2", "#D55E00", "#00855E")
XYZ_LS = ("-", "--", "-.")
PDF_META = {"CreationDate": None, "ModDate": None}
MISSION_FILES = (
    "end_effector_pose_error.pdf", "end_effector_pose_error.png", "base_displacement.pdf",
    "joint_position_and_velocity.pdf", "joint_acceleration_and_motor_torque.pdf",
    "eight_frame_matrix.pdf", "eight_frame_matrix.png",
)


def use_style():
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "mathtext.fontset": "stix", "savefig.dpi": 250})


def events(result):
    return result["qualification"]["latches"]


def lock2(result):
    return events(result)[-1]["time_s"]


def event_guides(ax, result, limits):
    second = lock2(result)
    lo, hi = limits
    hold = second + 18.
    if hi > hold:
        ax.axvspan(max(lo, hold), hi, color="#d8e3ef", lw=0, zorder=0)
    for arm, entry in enumerate(result["events"]):
        for name, style in (("first_contact_s", ":"), ("actual_latch_s", "--")):
            moment = entry[name]
            if moment is not None and lo <= moment <= hi:
                ax.axvline(moment, color=ARM_COLORS[arm], ls=style, lw=.8, alpha=.55, zorder=1)
    ax.set_xlim(lo, hi)
    ax.grid(axis="y", color="#a6b0bd", lw=.55, alpha=.35)


def xyz(ax, time, values, labels=AXES):
    for column, (label, color, style) in enumerate(zip(labels, XYZ, XYZ_LS)):
        ax.plot(time, values[:, column], color=color, ls=style, lw=1.15, label=label)


def pose_data(trace):
    """TCP origin and TCP attitude in its corresponding moving capture frame."""
    p_tip, p_goal = trace["tip_position_W"], trace["goal_position_W"]
    r_tip, r_goal = trace["tip_rotation_W"], trace["goal_rotation_W"]
    goal_from_world = r_goal.swapaxes(-1, -2)
    local_p = (goal_from_world @ (p_tip - p_goal)[..., None])[..., 0]
    relative = (goal_from_world @ r_tip).reshape(-1, 3, 3)
    orientation = Rotation.from_matrix(relative)
    roll_pitch_yaw = orientation.as_euler("xyz", degrees=True).reshape(-1, 2, 3)
    angle = orientation.magnitude().reshape(-1, 2)
    np.testing.assert_allclose(np.linalg.norm(local_p, axis=-1), trace["capture_si"][:, :, 0],
                               atol=1e-10, rtol=0.)
    np.testing.assert_allclose(angle, trace["capture_si"][:, :, 1], atol=1e-10, rtol=0.)
    rebuilt = Rotation.from_euler("xyz", roll_pitch_yaw.reshape(-1, 3), degrees=True).as_matrix()
    np.testing.assert_allclose(rebuilt, relative, atol=1e-10, rtol=0.)
    return local_p * 1e3, roll_pitch_yaw


def pose_page(result, trace, displacement, attitude, limits, *, symlog):
    time = trace["time_s"]
    keep = (time >= limits[0] - 1e-9) & (time <= limits[1] + 1e-9)
    fig, axes = plt.subplots(2, 2, figsize=(11., 6.7), sharex=True, sharey="row", layout="constrained")
    for arm, side in enumerate(ARMS):
        for row, (data, labels, ylabel, linear_band) in enumerate((
            (displacement, AXES, "TCP minus capture origin (mm)", .01),
            (attitude, ("Roll X", "Pitch Y", "Yaw Z"), "TCP relative attitude (deg)", .001),
        )):
            ax = axes[row, arm]
            xyz(ax, time[keep], data[keep, arm], labels)
            if symlog:
                ax.set_yscale("symlog", linthresh=linear_band)
                locator = SymmetricalLogLocator(linthresh=linear_band, base=10)
                locator.set_params(numticks=11)
                ax.yaxis.set_major_locator(locator)
            ax.axhline(0., color="#525b65", lw=.55, alpha=.55)
            event_guides(ax, result, limits)
            if arm == 0:
                ax.set_ylabel(ylabel)
                ax.legend(ncols=3, frameon=False, loc="upper right", fontsize=9)
        axes[0, arm].set_title(f"{side} tool")
        axes[1, arm].set_xlabel("Task time (s)")
    fig.supxlabel("Each tool is expressed in its moving capture frame. "
                  "Dotted lines show contact, dashed lines show lock, and shading marks the final hold window.",
                  fontsize=8)
    return fig


def world_positions_page(result, trace):
    time = trace["time_s"]
    p_tip, p_goal = 1e3 * trace["tip_position_W"], 1e3 * trace["goal_position_W"]
    fig, axes = plt.subplots(3, 2, figsize=(10., 7.), sharex=True, layout="constrained")
    for arm, side in enumerate(ARMS):
        for i, axis in enumerate(AXES):
            ax = axes[i, arm]
            ax.plot(time, p_tip[:, arm, i], color=XYZ[i], lw=1.25, label="TCP origin")
            ax.plot(time, p_goal[:, arm, i], color="#323843", ls="--", lw=.95, label="Capture origin")
            ax.set_ylabel(f"World {axis} (mm)")
            event_guides(ax, result, (0., time[-1]))
        axes[0, arm].set_title(f"{side} tool")
        axes[-1, arm].set_xlabel("Task time (s)")
    axes[0, 0].legend(frameon=False)
    return fig


def pose_errors(directory, result, trace):
    time = trace["time_s"]
    position, angle = pose_data(trace)
    with PdfPages(directory / "end_effector_pose_error.pdf", metadata=PDF_META) as pdf:
        full = pose_page(result, trace, position, angle, (0., time[-1]), symlog=True)
        pdf.savefig(full)
        full.savefig(directory / "end_effector_pose_error.png", dpi=230)
        plt.close(full)
        detail = pose_page(result, trace, position, angle, (lock2(result), lock2(result) + 2.), symlog=False)
        pdf.savefig(detail)
        plt.close(detail)
        world = world_positions_page(result, trace)
        pdf.savefig(world)
        plt.close(world)
    return dict(
        xyz="R_goal.T @ (p_TCP - p_goal) in mm, relative to each moving capture-frame origin",
        rpy="Extrinsic xyz in degrees, R_goal.T @ R_TCP = Rz(yaw) Ry(pitch) Rx(roll)",
        pages=["Signed components, full mission (symmetric log)", "Signed components for the first 2 s after dual lock (linear)",
               "World XYZ of the TCP and corresponding capture origins, full mission"],
        position_peak_mm=np.max(np.abs(position), axis=0),
        euler_peak_deg=np.max(np.abs(angle), axis=0),
        final_position_mm=position[-1], final_euler_deg=angle[-1],
        sample_count=len(time), time_s=[time[0], time[-1]],
    )


def base_displacement(directory, result, trace, model):
    time = trace["time_s"]
    start = model.jnt_qposadr[model.joint("base_free_joint").id]
    pose = trace["qpos"][:, start:start + 7]
    rotation = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
    shift = (pose[:, :3] - pose[0, :3]) * 1e3
    world_rotation = (rotation * rotation[0].inv()).as_rotvec(degrees=True)
    fig, axes = plt.subplots(2, 2, figsize=(10., 5.8), sharex=True, layout="constrained")
    for row, (data, labels) in enumerate((
        (shift, ("World translation (mm)", "Translation norm (mm)")),
        (world_rotation, ("World rotation vector (deg)", "SO(3) angle (deg)")),
    )):
        xyz(axes[row, 0], time, data)
        axes[row, 1].plot(time, np.linalg.norm(data, axis=1), color="#232c3b", lw=1.2)
        for column, ax in enumerate(axes[row]):
            ax.set_ylabel(labels[column])
            event_guides(ax, result, (0., time[-1]))
    axes[0, 0].legend(ncols=3, frameon=False)
    for ax in axes[-1]:
        ax.set_xlabel("Task time (s)")
    fig.savefig(directory / "base_displacement.pdf", metadata=PDF_META)
    plt.close(fig)


def joint_figure(directory, result, rows, name):
    fig, axes = plt.subplots(len(rows), 2, figsize=(10., 2.1 * len(rows) + .55), layout="constrained")
    handles = [Line2D([0], [0], label=f"J{i}", color=c, ls=ls, lw=1.2)
               for i, (c, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES), start=1)]
    fig.legend(handles=handles, loc="outside upper center", ncols=7, frameon=False)
    for row, (time, values, label, limits) in enumerate(rows):
        visible = (time >= limits[0] - 1e-9) & (time <= limits[1] + 1e-9)
        for arm, side in enumerate(ARMS):
            ax = axes[row, arm]
            for j, (c, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES)):
                ax.plot(time[visible], values[visible, 7 * arm + j], lw=.85, color=c, ls=ls)
            event_guides(ax, result, limits)
            ax.set_ylabel(label)
            if row == 0:
                ax.set_title(f"{side} arm", loc="left")
            if row == len(rows) - 1 or limits != rows[row + 1][3]:
                ax.set_xlabel("Task time (s)")
    fig.savefig(directory / name, metadata=PDF_META)
    plt.close(fig)


def joints(directory, result, trace, model):
    time = trace["time_s"]
    limits = (0., time[-1])
    anchors, velocity = joint_center_motion(model, trace["qpos"], trace["qvel"])
    signals = (
        (trace["joint_q_rad"], "Joint angle (rad)"),
        (trace["joint_dq_rad_s"], "Joint angular rate (rad/s)"),
        (1e3 * np.linalg.norm(anchors - anchors[0], axis=-1), "Hinge center shift (mm)"),
        (1e3 * np.linalg.norm(velocity, axis=-1), "Hinge center speed (mm/s)"),
    )
    joint_figure(directory, result, [(time, data, label, limits) for data, label in signals],
                 "joint_position_and_velocity.pdf")

    # Preserve the incoming and outgoing samples at actuator and lock events.
    time2 = np.repeat(time, 2)
    accel = np.stack((trace["qacc_left_rad_s2"], trace["joint_ddq_rad_s2"]), axis=1).reshape(-1, 14)
    torque = np.stack((trace["sensor_torque"], trace["actuator_torque_nm"]), axis=1).reshape(-1, 14)
    contact = min(event["first_contact_s"] for event in result["events"])
    zoom = (max(0., contact - .045), min(time[-1], lock2(result) + .37))
    rows = [(time2, data, label, window) for window in (limits, zoom) for data, label in (
        (accel, "Joint angular accel. (rad/s²)"), (torque, "Motor torque (N m)"),
    )]
    joint_figure(directory, result, rows, "joint_acceleration_and_motor_torque.pdf")


def eight_frames(result, trace, plant):
    time = trace["time_s"]
    first, second = events(result)
    contact = min(result["events"], key=lambda row: row["first_contact_s"])
    shape = Stage1Settings(**result["plan"])
    peak = int(np.argmax(np.max(np.abs(trace["detumble_torque_increment_Nm"]), axis=1)))
    sustained = result["stage1_metrics"]["stable_after_lock2_s"]
    after = 2. if sustained is None else sustained
    candidates = (
        (time[0], "Initial state"),
        (shape.alignment_s, "Alignment reference endpoint"),
        (contact["first_contact_s"], f"First contact | {ARMS[contact['port']]}"),
        (first["time_s"], f"First lock | {ARMS[first['port']]}"),
        (second["time_s"], f"Second lock | {ARMS[second['port']]}"),
        (time[peak], "Peak supplemental torque") if peak > 0 else (second["time_s"] + .4, "Post-lock + 0.4 s"),
        (second["time_s"] + after, "Sustained stability onset" if sustained is not None else "Post-lock + 2 s"),
        (time[-1], "End of 20 s post-lock hold"),
    )
    frames = []
    for moment, label in sorted(candidates):
        index = int(np.argmin(abs(time - moment)))
        states = ["Locked" if trace["eq_active"][index, weld] else
                  "Contact" if trace["precontact"][index, arm] else "Open" for arm, weld in enumerate(plant.welds)]
        frames.append(dict(label=label, time_s=float(time[index]), sample=index, port_states=states))
    return frames


def frame_matrix(directory, result, cfg, xml, trace):
    plant = render_plant(xml, cfg)
    frames = eight_frames(result, trace, plant)
    fig, axes = plt.subplots(4, 2, figsize=(8.8, 10.5), layout="constrained")
    width, height = 850, 450
    render_size = plant.model.vis.global_
    render_size.offwidth = max(render_size.offwidth, width)
    render_size.offheight = max(render_size.offheight, height)
    renderer = mujoco.Renderer(plant.model, height=height, width=width, max_geom=1024)
    try:
        for index, (ax, frame) in enumerate(zip(axes.flat, frames)):
            load_render_tick(plant, trace, frame["sample"])
            renderer.update_scene(plant.data, camera="physical_oblique")
            triad(renderer.scene, np.array([-.27, -.46, .01]), np.eye(3), .14, .008)
            ax.imshow(renderer.render()[:, 82:815], interpolation="none")
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.set_title(f"({chr(97 + index)})  {frame['label']}", loc="left", fontsize=9)
            ax.set_title(f"{frame['time_s']:.3f} s", loc="right", fontsize=9, fontweight="bold")
            left, right = frame["port_states"]
            ax.set_xlabel(f"Left {left.lower()}   |   Right {right.lower()}", labelpad=2., fontsize=9)
    finally:
        renderer.close()
    fig.legend(handles=[Patch(color=c, label=label) for label, c in (
        ("Left arm", "#3694f2"), ("Right arm", "#fa7540"), ("Base", "#808ca3"), ("Target", "#e3ba4f"))],
        ncols=4, loc="outside lower center", frameon=False)
    fig.savefig(directory / "eight_frame_matrix.png", dpi=230)
    fig.savefig(directory / "eight_frame_matrix.pdf", metadata=PDF_META)
    plt.close(fig)
    return frames


def mission_video(directory, result, cfg, xml, trace):
    second = lock2(result)
    torque = np.max(np.abs(trace["detumble_torque_increment_Nm"]), axis=1)
    lock_times = "   ".join(f"{ARMS[e['port']]} lock {e['time_s']:.3f} s" for e in events(result))
    alignment = result["plan"]["alignment_s"]

    def overlay(i):
        t = trace["time_s"][i]
        phase = Phase(int(trace["phase"][i])).name.replace("_", " ")
        caption = lock_times
        if t >= second + 18. - 1e-9:
            phase = "FINAL HOLD QUALIFICATION"
            caption += "   |   Hold assessment from 18 to 20 s after dual lock"
        elif t >= second - 1e-9:
            if torque[i] > 1e-7:
                phase = "COORDINATED DETUMBLING"
            caption += f"   |   Dual lock + {t - second:.3f} s   |   Incremental torque peak {torque[i]:.4f} N m"
        elif t < alignment - 1e-9:
            phase = "GEOMETRIC ALIGNMENT"
        return phase, caption

    return video(trace, cfg, xml, directory / "full_mission_four_views.mp4", overlay=overlay)


def render(result_path, *, movie=True):
    result, folder, cfg, trace = load_trial(result_path)
    if not result["physical_pass"] or result["horizon"] != "post20":
        raise ValueError(f"Full mission graphics require a completed hold record: {result_path}")
    directory = OUTPUT / "visualizations" / result["id"]
    directory.mkdir(exist_ok=True, parents=True)
    record_path = directory / "media.json"
    with own_file(directory / "media.lock"):
        saved = load_json(record_path) if record_path.exists() else {}
        inputs = dict(source=result["id"], raw_index_sha256=result["raw_index_sha256"],
                      model_sha256=cfg["model_id"], renderer_sha256=sha(Path(__file__)))
        xml = (folder / "model.xml").read_text(encoding="utf-8")
        valid = saved.get("inputs") == inputs and all(
            (directory / file).is_file() and sha(directory / file) == saved["figures"].get(file)
            for file in MISSION_FILES
        )
        if not valid:
            model = compile_description(xml)
            metadata = pose_errors(directory, result, trace)
            base_displacement(directory, result, trace, model)
            joints(directory, result, trace, model)
            frames = frame_matrix(directory, result, cfg, xml, trace)
            saved = dict(inputs=inputs, pose_components=metadata, keyframes=frames,
                         figures={name: sha(directory / name) for name in MISSION_FILES})
            write_atomic(record_path, saved)
        destination = directory / "full_mission_four_views.mp4"
        if movie and (not destination.is_file() or sha(destination) != saved.get("movie", {}).get("video_sha256")):
            previous = destination.with_name("full_mission_four_views.previous.mp4")
            if destination.exists():
                destination.replace(previous)
            saved["movie"] = mission_video(directory, result, cfg, xml, trace)
            write_atomic(record_path, saved)
            previous.unlink(missing_ok=True)
        print(f"{result['id']}: verified {len(MISSION_FILES)} files, video={'movie' in saved}", flush=True)
    return record_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, nargs="*", default=[])
    parser.add_argument("--scenario", action="append")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    use_style()
    paths = args.result
    if not paths:
        results = load_json(OUTPUT / "comparison_p0_p3.json")
        paths = list(dict.fromkeys(
            OUTPUT / row["result"] for scene, result in results.items()
            if args.scenario is None or scene in args.scenario
            for row in result["methods"].values() if row
        ))
    for path in paths:
        render(path, movie=not args.no_video)


if __name__ == "__main__":
    main()
