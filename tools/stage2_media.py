"""Render Stage 2 mission snapshots, error curves, kinematics and four views."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.ticker import SymmetricalLogLocator
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.optimal_sync_capture_media import ARMS, ARM_COLORS, JOINT_COLORS, JOINT_STYLES, joint_center_motion
from tools.symmetric_dual_media import load_render_tick, render_plant, triad, video
from v6_mujoco.dual_robust_capture.run import load_run
from v6_mujoco.dual_robust_capture.scenes import baseline
from v6_mujoco.symmetric_dual.policy import Phase


XYZ = ("#0072B2", "#D55E00", "#00855E")
XYZ_LS = ("-", "--", "-.")
PDF_META = {"CreationDate": None, "ModDate": None}


def use_style():
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "mathtext.fontset": "stix", "savefig.dpi": 300})


def latches(result):
    return result["qualification"]["latches"]


def guides(ax, result, limits):
    lo, hi = limits
    events = latches(result)
    if len(events) == 2:
        hold = events[-1]["time_s"] + 18.
        if hi > hold:
            ax.axvspan(max(lo, hold), hi, color="#d8e3ef", lw=0, alpha=.65, zorder=0)
    for i, entry in enumerate(result["events"]):
        for key, style in (("first_contact_s", ":"), ("actual_latch_s", "--")):
            moment = entry[key]
            if moment is not None and lo <= moment <= hi:
                ax.axvline(moment, color=ARM_COLORS[i], ls=style, lw=.75, alpha=.5)
    ax.set_xlim(lo, hi)
    ax.grid(axis="y", color="#a6b0bd", lw=.55, alpha=.33)


def xyz(ax, time, values, labels):
    for index, (label, color, style) in enumerate(zip(labels, XYZ, XYZ_LS)):
        ax.plot(time, values[:, index], color=color, ls=style, lw=1.05, label=label)


def save_pair(fig, directory, name):
    fig.savefig(directory / f"{name}.pdf", metadata=PDF_META)
    fig.savefig(directory / f"{name}.png", dpi=240)
    plt.close(fig)


def pose_values(trace):
    p_tip, p_goal = trace["tip_position_W"], trace["goal_position_W"]
    goal_from_world = trace["goal_rotation_W"].swapaxes(-1, -2)
    world = p_tip - p_goal
    translation = (goal_from_world @ world[..., None])[..., 0]
    relative = (goal_from_world @ trace["tip_rotation_W"]).reshape(-1, 3, 3)
    orientation = Rotation.from_matrix(relative)
    rpy = orientation.as_euler("xyz", degrees=True).reshape(-1, 2, 3)
    np.testing.assert_allclose(np.linalg.norm(translation, axis=-1), trace["capture_si"][:, :, 0], atol=1e-10, rtol=0.)
    np.testing.assert_allclose(orientation.magnitude().reshape(-1, 2), trace["capture_si"][:, :, 1], atol=1e-10, rtol=0.)
    rebuilt = Rotation.from_euler("xyz", rpy.reshape(-1, 3), degrees=True).as_matrix()
    np.testing.assert_allclose(rebuilt, relative, atol=1e-10, rtol=0.)
    return translation * 1e3, rpy, world * 1e3


def pose_page(result, trace, translation, rpy, limits, *, symmetric_log):
    time = trace["time_s"]
    keep = (time >= limits[0] - 1e-9) & (time <= limits[1] + 1e-9)
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.4), sharex=True, sharey="row", layout="constrained")
    signals = ((translation, ("X", "Y", "Z"), "TCP position error (mm)", .01),
               (rpy, ("Roll", "Pitch", "Yaw"), "TCP attitude error (deg)", .001))
    for row, (values, labels, y_label, threshold) in enumerate(signals):
        for i, side in enumerate(ARMS):
            ax = axes[row, i]
            xyz(ax, time[keep], values[keep, i], labels)
            if symmetric_log:
                ax.set_yscale("symlog", linthresh=threshold)
                ax.yaxis.set_major_locator(SymmetricalLogLocator(linthresh=threshold, base=10, subs=(1,)))
            guides(ax, result, limits)
            ax.axhline(0., color="#606976", lw=.55, alpha=.45)
            if i == 0:
                ax.set_ylabel(y_label)
                ax.legend(ncols=3, frameon=False, loc="upper right")
            if row == 0:
                ax.set_title(f"{side} capture frame", loc="left")
            else:
                ax.set_xlabel("Task time (s)")
    fig.supxlabel("Dotted lines mark first contact, dashed lines mark lock, and shading marks final hold.",
                  fontsize=8)
    return fig


def world_positions(result, trace):
    time = trace["time_s"]
    fig, axes = plt.subplots(3, 2, figsize=(10.5, 7.), sharex=True, layout="constrained")
    for i, side in enumerate(ARMS):
        for j, dimension in enumerate("XYZ"):
            ax = axes[j, i]
            ax.plot(time, 1e3 * trace["tip_position_W"][:, i, j], color="#0072B2", lw=1.2, label="TCP origin")
            ax.plot(time, 1e3 * trace["goal_position_W"][:, i, j], color="#D55E00", ls="--", lw=.95,
                    label="Capture origin")
            ax.set_ylabel(f"World {dimension} (mm)")
            guides(ax, result, (0., time[-1]))
        axes[0, i].set_title(f"{side} interface", loc="left")
        axes[-1, i].set_xlabel("Task time (s)")
    axes[0, 0].legend(frameon=False)
    return fig


def pose_errors(directory, result, trace):
    time = trace["time_s"]
    translation, rpy, world = pose_values(trace)
    lock_times = [event["time_s"] for event in latches(result)]
    contact = [event["first_contact_s"] for event in result["events"] if event["first_contact_s"] is not None]
    detail = (max(0., min(contact, default=time[-1] / 2.) - .08),
              min(time[-1], (lock_times[-1] + 2. if lock_times else time[-1])))
    with PdfPages(directory / "end_effector_pose_error.pdf", metadata=PDF_META) as pdf:
        full = pose_page(result, trace, translation, rpy, (time[0], time[-1]), symmetric_log=True)
        pdf.savefig(full)
        full.savefig(directory / "end_effector_pose_error.png", dpi=240)
        plt.close(full)
        detail_page = pose_page(result, trace, translation, rpy, detail, symmetric_log=False)
        pdf.savefig(detail_page)
        plt.close(detail_page)
        coordinates = world_positions(result, trace)
        pdf.savefig(coordinates)
        plt.close(coordinates)
    components = ("capture_dx_mm", "capture_dy_mm", "capture_dz_mm", "roll_deg", "pitch_deg", "yaw_deg",
                  "world_dx_mm", "world_dy_mm", "world_dz_mm", "tcp_world_x_mm", "tcp_world_y_mm",
                  "tcp_world_z_mm", "goal_world_x_mm", "goal_world_y_mm", "goal_world_z_mm")
    values = np.concatenate((translation, rpy, world, 1e3 * trace["tip_position_W"], 1e3 * trace["goal_position_W"]), axis=2)
    header = ["time_s"] + [f"{side.lower()}_{k}" for side in ARMS for k in components]
    np.savetxt(directory / "end_effector_pose_components.csv",
               np.column_stack((time, values.reshape(len(time), -1))), fmt="%.10g", delimiter=",",
               header=",".join(header), comments="")
    return dict(sample_count=len(time), time_s=[time[0], time[-1]],
                xyz="R_goal.T @ (p_TCP - p_goal), in millimeters",
                rpy="Extrinsic xyz of R_goal.T @ R_TCP, in degrees",
                peak_capture_xyz_mm=np.max(abs(translation), axis=0), peak_rpy_deg=np.max(abs(rpy), axis=0),
                final_capture_xyz_mm=translation[-1], final_rpy_deg=rpy[-1])


def base_displacement(directory, result, trace, model):
    time = trace["time_s"]
    start = model.jnt_qposadr[model.joint("base_free_joint").id]
    pose = trace["qpos"][:, start:start + 7]
    rotation = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
    shift = 1e3 * (pose[:, :3] - pose[0, :3])
    angle = (rotation * rotation[0].inv()).as_rotvec(degrees=True)
    fig, axes = plt.subplots(2, 2, figsize=(10., 5.7), sharex=True, layout="constrained")
    for row, (values, labels) in enumerate(((shift, ("World displacement (mm)", "Displacement norm (mm)")),
                                         (angle, ("World rotation vector (deg)", "Rotation angle (deg)")))):
        xyz(axes[row, 0], time, values, ("X", "Y", "Z"))
        axes[row, 1].plot(time, np.linalg.norm(values, axis=1), color="#232c3b", lw=1.1)
        for ax, label in zip(axes[row], labels):
            ax.set_ylabel(label)
            guides(ax, result, (time[0], time[-1]))
    axes[0, 0].legend(ncols=3, frameon=False)
    for ax in axes[-1]:
        ax.set_xlabel("Task time (s)")
    save_pair(fig, directory, "base_displacement")


def joint_page(result, time, rows, limits):
    view = (time >= limits[0] - 1e-9) & (time <= limits[1] + 1e-9)
    fig, axes = plt.subplots(len(rows), 2, figsize=(10.5, 2.15 * len(rows) + .55),
                             sharex=True, sharey="row", layout="constrained")
    handles = [Line2D([0], [0], label=f"J{i}", color=c, ls=ls, lw=1.2)
               for i, (c, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES), start=1)]
    fig.legend(handles=handles, loc="outside upper center", ncols=7, frameon=False)
    for row, (values, label) in enumerate(rows):
        for arm, side in enumerate(ARMS):
            ax = axes[row, arm]
            for joint, (color, ls) in enumerate(zip(JOINT_COLORS, JOINT_STYLES)):
                ax.plot(time[view], values[view, 7 * arm + joint], lw=.86, color=color, ls=ls)
            guides(ax, result, limits)
            if arm == 0:
                ax.set_ylabel(label)
            if row == 0:
                ax.set_title(f"{side} arm", loc="left")
            if row == len(rows) - 1:
                ax.set_xlabel("Task time (s)")
    return fig


def joints(directory, result, trace, model):
    time = trace["time_s"]
    limits = (time[0], time[-1])
    anchors, velocity = joint_center_motion(model, trace["qpos"], trace["qvel"])
    kinematics = ((trace["joint_q_rad"], "Joint angle (rad)"),
                  (trace["joint_dq_rad_s"], "Joint angular rate (rad/s)"),
                  (1e3 * np.linalg.norm(anchors - anchors[0], axis=-1), "Hinge center shift (mm)"),
                  (1e3 * np.linalg.norm(velocity, axis=-1), "Hinge center speed (mm/s)"))
    save_pair(joint_page(result, time, kinematics, limits), directory, "joint_position_and_velocity")
    # Plot incoming and outgoing actuator and acceleration values at each event.
    time2 = np.repeat(time, 2)
    accel = np.stack((trace["qacc_left_rad_s2"], trace["joint_ddq_rad_s2"]), axis=1).reshape(-1, 14)
    torque = np.stack((trace["sensor_torque"], trace["actuator_torque_nm"]), axis=1).reshape(-1, 14)
    dynamics = ((accel, "Angular acceleration (rad/s²)"), (torque, "Motor torque (N m)"))
    name = "joint_acceleration_and_motor_torque"
    with PdfPages(directory / f"{name}.pdf", metadata=PDF_META) as pdf:
        fig = joint_page(result, time2, dynamics, limits)
        pdf.savefig(fig)
        fig.savefig(directory / f"{name}.png", dpi=240)
        plt.close(fig)
        events = latches(result)
        if events:
            start = max(time[0], events[0]["time_s"] - .12)
            stop = min(time[-1], events[-1]["time_s"] + .37)
            zoom = joint_page(result, time2, dynamics, (start, stop))
            pdf.savefig(zoom)
            plt.close(zoom)


def eight_frames(result, trace, plant):
    time = trace["time_s"]
    events = latches(result)
    end = "End of qualified hold" if result["physical_pass"] else (
        "End of hold assessment" if result["stop_status"] == "COMPLETED" else "Recorded stop")
    selected = {0: "Initial state", len(time) - 1: end}

    def add(moment, label):
        tick = int(np.argmin(abs(time - moment)))
        selected.setdefault(tick, label)

    if time[-1] >= result["plan"]["alignment_s"]:
        add(result["plan"]["alignment_s"], "Alignment endpoint")
    if len(events) < 2 and time[-1] >= result["plan"]["alignment_s"] + result["plan"]["approach_s"]:
        add(result["plan"]["alignment_s"] + result["plan"]["approach_s"], "Approach endpoint")
    contacts = [e for e in result["events"] if e["first_contact_s"] is not None]
    if contacts:
        first = min(contacts, key=lambda event: event["first_contact_s"])
        add(first["first_contact_s"], f"First contact ({ARMS[first['port']].lower()})")
    for i, event in enumerate(events):
        add(event["time_s"], f"{'First' if i == 0 else 'Second'} lock ({ARMS[event['port']].lower()})")
    if len(events) == 2:
        peak = int(np.argmax(np.max(abs(trace["detumble_torque_increment_Nm"]), axis=1)))
        if peak:
            add(time[peak], "Peak supplemental torque")
        stable = (result.get("diagnostics") or {}).get("stable_after_latch_s")
        add(events[-1]["time_s"] + (2. if stable is None else stable),
            "Two seconds after lock" if stable is None else "Sustained stability")
    for tick in np.linspace(0, len(time) - 1, 13, dtype=int):
        if len(selected) >= 8:
            break
        selected.setdefault(int(tick), "Trajectory sample")
    if len(selected) != 8:
        raise ValueError("The record must supply eight distinct snapshots")
    return [dict(label=label, sample=tick, time_s=time[tick],
                 port_states=["locked" if trace["eq_active"][tick, weld] else
                              "contact" if trace["precontact"][tick, arm] else "open"
                              for arm, weld in enumerate(plant.welds)]) for tick, label in sorted(selected.items())]


def frame_matrix(directory, result, cfg, xml, trace):
    plant = render_plant(xml, cfg)
    frames = eight_frames(result, trace, plant)
    fig, axes = plt.subplots(4, 2, figsize=(9., 10.), layout="constrained")
    width, height = 850, 450
    size = plant.model.vis.global_
    size.offwidth, size.offheight = max(size.offwidth, width), max(size.offheight, height)
    with mujoco.Renderer(plant.model, height=height, width=width, max_geom=1024) as renderer:
        for ax, frame in zip(axes.flat, frames):
            load_render_tick(plant, trace, frame["sample"])
            renderer.update_scene(plant.data, camera="physical_oblique")
            triad(renderer.scene, np.array([-.27, -.46, .01]), np.eye(3), .14, .008)
            ax.imshow(renderer.render()[:, 82:815], interpolation="none")
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.set_title(frame["label"], loc="left", fontsize=9)
            ax.set_title(f"{frame['time_s']:.3f} s", loc="right", fontsize=9, fontweight="bold")
            left, right = frame["port_states"]
            ax.set_xlabel(f"Left {left}   |   Right {right}", fontsize=9, labelpad=2.)
    save_pair(fig, directory, "eight_frame_matrix")
    return frames


def mission_video(directory, result, cfg, xml, trace):
    events = latches(result)
    second = events[1]["time_s"] if len(events) == 2 else np.inf
    identity = result["id"]
    time = trace["time_s"]
    torque = np.max(abs(trace["detumble_torque_increment_Nm"]), axis=1)
    locks = "   ".join(f"{ARMS[event['port']]} lock {event['time_s']:.3f} s" for event in events)

    def overlay(i):
        phase = Phase(int(trace["phase"][i])).name.replace("_", " ")
        caption = f"Stage 2  {identity}   |   {locks}" if locks else f"Stage 2  {identity}"
        if i == len(time) - 1 and not result["physical_pass"]:
            phase = "HOLD QUALIFICATION FAILED" if result["stop_status"] == "COMPLETED" else "RECORDED STOP"
            caption += f"   |   {result['status']}"
        elif time[i] >= second + 18. - 1e-9:
            phase = "FINAL HOLD QUALIFICATION"
        elif time[i] >= second - 1e-9 and torque[i] > 1e-7:
            phase = "COORDINATED DETUMBLING"
            caption += f"   |   Incremental torque peak {torque[i]:.4f} N m"
        elif time[i] < result["plan"]["alignment_s"] - 1e-9:
            phase = "GEOMETRIC ALIGNMENT"
        return phase, caption

    with TemporaryDirectory(prefix="render-", dir=directory) as temporary:
        name = "full_mission_four_views.mp4"
        temporary_video = Path(temporary) / name
        receipt = video(trace, cfg, xml, temporary_video, overlay=overlay)
        temporary_video.replace(directory / name)
    return receipt


def render(result_path, directory, *, movie=True):
    result, cfg, xml, trace = load_run(result_path)
    use_style()
    directory.mkdir(parents=True, exist_ok=True)
    pose_info = pose_errors(directory, result, trace)
    plant = render_plant(xml, cfg)
    base_displacement(directory, result, trace, plant.model)
    joints(directory, result, trace, plant.model)
    frames = frame_matrix(directory, result, cfg, xml, trace)
    record = dict(source=result["id"], source_receipt=str(result_path), raw_index_sha256=result["raw_index_sha256"],
                  complete_mission=result["physical_pass"], stop_status=result["stop_status"],
                  pose=pose_info, eight_frame_samples=frames)
    if movie:
        record["movie"] = mission_video(directory, result, cfg, xml, trace)
    baseline.write_atomic(directory / "media.json", record)
    print(directory, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve(), movie=not args.no_video)


if __name__ == "__main__":
    main()
