"""Render a complete run and its original 2 ms samples."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.optimal_sync_capture_media import ARMS, JOINT_COLORS, JOINT_STYLES, MATRIX, joint_center_motion, keyframe_matrix
from tools.optimal_sync_detumbling_figures import save
from tools.symmetric_dual_media import video
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.symmetric_dual.model import compile_description
from v6_mujoco.symmetric_dual.policy import Phase


AXIS_COLORS = ("#0072B2", "#D55E00", "#009E73")
AXIS_STYLES = ("-", "--", "-.")
PDF_METADATA = {"CreationDate": None}
POSE_STEM = "full_task_tcp_pose_error"


def pose_components(trace):
    """Signed TCP displacement and ZYX orientation in each moving grasp frame."""
    grasp_from_world = trace["goal_rotation_W"].swapaxes(-1, -2)
    world_error = trace["tip_position_W"] - trace["goal_position_W"]
    displacement = (grasp_from_world @ world_error[..., None])[..., 0]
    relative_rotation = grasp_from_world @ trace["tip_rotation_W"]
    rotation = Rotation.from_matrix(relative_rotation.reshape(-1, 3, 3))
    angles = rotation.as_euler("ZYX")[:, ::-1].reshape(displacement.shape)
    np.testing.assert_allclose(np.linalg.norm(displacement, axis=-1), trace["capture_si"][..., 0],
                               atol=1e-10, rtol=0.)
    np.testing.assert_allclose(rotation.magnitude().reshape(angles.shape[:-1]), trace["capture_si"][..., 1],
                               atol=1e-10, rtol=0.)
    return 1e3 * displacement, np.rad2deg(angles), 1e3 * world_error


def event_times(result):
    contacts = sorted(event["first_contact_s"] for event in result["events"] if event["first_contact_s"] is not None)
    latches = [event["time_s"] for event in result["qualification"]["latches"]]
    stable_after = (result["diagnostics"] or {}).get("stable_after_latch_s")
    stable = latches[-1] + stable_after if len(latches) == 2 and stable_after is not None else None
    return contacts, latches, stable


def timeline(ax, result, window, end):
    contacts, latches, stable = event_times(result)
    if contacts:
        ax.axvspan(contacts[0], latches[-1] if len(latches) == 2 else end, color="#f2dcae", alpha=.30, lw=0)
    if len(latches) == 2:
        ax.axvspan(latches[-1], stable if stable is not None else end, color="#bfd8ef", alpha=.36, lw=0)
    if stable is not None:
        ax.axvspan(stable, end, color="#dcebe0", alpha=.52, lw=0)
    for t in contacts:
        ax.axvline(t, color="#755930", lw=.65, ls=":", zorder=2)
    for t in latches:
        ax.axvline(t, color="#344965", lw=.65, ls="--", zorder=2)
    ax.set_xlim(*window)
    ax.grid(axis="y", color="#54616a", lw=.5, alpha=.20)


def draw_channels(ax, time, data):
    for channel, (color, style) in enumerate(zip(AXIS_COLORS, AXIS_STYLES)):
        ax.plot(time, data[:, channel], color=color, ls=style, lw=.95)


def pose_page(time, result, xyz, angles, window, units):
    scale, position_unit, angle_unit = units
    keep = (time >= window[0] - 1e-10) & (time <= window[1] + 1e-10)
    fig, axes = plt.subplots(2, 2, figsize=(8.4, 5.05), sharex=True, sharey="row", layout="constrained")
    for side, name in enumerate(ARMS):
        axes[0, side].set_title(f"{name} TCP in its grasp frame", loc="left")
        for row, values in enumerate((xyz, angles)):
            ax = axes[row, side]
            timeline(ax, result, window, time[-1])
            ax.axhline(0., lw=.55, color="#818181")
            draw_channels(ax, time[keep], scale * values[keep, side])
        axes[1, side].set_xlabel("Simulation time (s)")
    axes[0, 0].set_ylabel(f"Position error ({position_unit})")
    axes[1, 0].set_ylabel(f"Angle error ({angle_unit})")
    handles = [Line2D([], [], color=c, ls=s, label=label) for c, s, label in
               zip(AXIS_COLORS, AXIS_STYLES, ("X / Roll", "Y / Pitch", "Z / Yaw"))]
    contacts, latches, _ = event_times(result)
    if contacts:
        handles.append(Line2D([], [], ls=":", color="#755930", label="First contact per port"))
    if latches:
        handles.append(Line2D([], [], ls="--", color="#344965", label="Weld activation"))
    fig.legend(handles=handles, loc="outside upper center", ncols=len(handles), frameon=False)
    return fig


def pose_figures(directory, result, trace):
    time = trace["time_s"]
    xyz, angles, world_error = pose_components(trace)
    contacts, latches, _ = event_times(result)
    windows = [((time[0], time[-1]), (1., "mm", "deg"))]
    if contacts:
        close = latches[-1] if latches else contacts[-1]
        windows.append(((max(time[0], contacts[0] - .012), min(time[-1], close + .11)),
                        (1000., "µm", "mdeg")))
    relative = result["qualification"].get("relative") or {}
    if relative.get("window_s") and len(latches) == 2 and relative["window_s"][1] <= time[-1] + 1e-9:
        windows.append((relative["window_s"], (1000., "µm", "mdeg")))
    with PdfPages(directory / f"{POSE_STEM}.pdf", metadata=PDF_METADATA) as pdf:
        for index, (window, units) in enumerate(windows):
            fig = pose_page(time, result, xyz, angles, window, units)
            pdf.savefig(fig, dpi=300)
            if index == 0:
                fig.savefig(directory / f"{POSE_STEM}.png", dpi=240)
            plt.close(fig)
    np.savez_compressed(directory / "full_task_tcp_pose_components.npz", time_s=time,
                        tcp_position_W_m=trace["tip_position_W"], grasp_position_W_m=trace["goal_position_W"],
                        world_xyz_mm=world_error, grasp_xyz_mm=xyz, grasp_roll_pitch_yaw_deg=angles)


def base_figure(directory, result, trace, model):
    time = trace["time_s"]
    start = model.jnt_qposadr[model.joint("base_free_joint").id]
    pose = trace["qpos"][:, start:start + 7]
    shift = 1e3 * (pose[:, :3] - pose[0, :3])
    attitude = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
    turn = np.rad2deg((attitude * attitude[0].inv()).as_rotvec())
    fig, axes = plt.subplots(2, 2, figsize=(8.4, 5.0), sharex=True, layout="constrained")
    for index, (values, unit, label) in enumerate(((shift, "mm", "Base translation"), (turn, "deg", "Base rotation"))):
        draw_channels(axes[index, 0], time, values)
        axes[index, 1].plot(time, np.linalg.norm(values, axis=1), color="#252525", lw=1)
        axes[index, 0].set_ylabel(f"{label} ({unit})")
        axes[index, 1].set_ylabel(f"Magnitude ({unit})")
        for ax in axes[index]:
            timeline(ax, result, (time[0], time[-1]), time[-1])
    for ax in axes[-1]:
        ax.set_xlabel("Simulation time (s)")
    fig.legend(handles=[Line2D([], [], color=c, ls=s, label=label) for c, s, label in
                       zip(AXIS_COLORS, AXIS_STYLES, ("World X", "World Y", "World Z"))],
               loc="outside upper center", ncols=3, frameon=False)
    save(fig, directory, "full_task_base_displacement", metadata=PDF_METADATA)


def joint_page(directory, result, rows, end, stem):
    fig, axes = plt.subplots(len(rows), 2, figsize=(8.4, 2.05 * len(rows)), layout="constrained")
    fig.legend(handles=[Line2D([], [], label=f"J{i}", color=c, ls=s) for i, (c, s) in
                       enumerate(zip(JOINT_COLORS, JOINT_STYLES), start=1)],
               loc="outside upper center", ncols=7, frameon=False)
    for row, (time, values, label, window) in enumerate(rows):
        keep = (time >= window[0] - 1e-10) & (time <= window[1] + 1e-10)
        for side, name in enumerate(ARMS):
            ax = axes[row, side]
            for joint, (color, style) in enumerate(zip(JOINT_COLORS, JOINT_STYLES)):
                ax.plot(time[keep], values[keep, 7 * side + joint], color=color, ls=style, lw=.82)
            timeline(ax, result, window, end)
            ax.set_ylabel(label)
            if row == 0:
                ax.set_title(f"{name} arm", loc="left")
            if row == len(rows) - 1 or rows[row + 1][3] != window:
                ax.set_xlabel("Simulation time (s)")
    save(fig, directory, stem, metadata=PDF_METADATA)


def joint_figures(directory, result, trace, model):
    t = trace["time_s"]
    full = (t[0], t[-1])
    anchor, velocity = joint_center_motion(model, trace["qpos"], trace["qvel"])
    kinematics = [(t, trace["joint_q_rad"], "Joint position (rad)", full),
                  (t, trace["joint_dq_rad_s"], "Joint speed (rad/s)", full),
                  (t, 1e3 * np.linalg.norm(anchor - anchor[0], axis=-1), "Hinge center shift (mm)", full),
                  (t, 1e3 * np.linalg.norm(velocity, axis=-1), "Hinge center speed (mm/s)", full)]
    joint_page(directory, result, kinematics, t[-1], "full_task_joint_kinematics")
    # Plot both physical sides of each tick at its original timestamp.
    paired_t = np.repeat(t, 2)
    acceleration = np.stack((trace["qacc_left_rad_s2"], trace["joint_ddq_rad_s2"]), axis=1).reshape(-1, 14)
    torque = np.stack((trace["sensor_torque"], trace["actuator_torque_nm"]), axis=1).reshape(-1, 14)
    windows = [full]
    contacts, latches, _ = event_times(result)
    if contacts:
        close = latches[-1] if latches else contacts[-1]
        windows.append((max(t[0], contacts[0] - .04), min(t[-1], close + .35)))
    dynamics = [(paired_t, data, label, window) for window in windows for data, label in
                ((acceleration, "Angular accel. (rad/s²)"), (torque, "Motor torque (N m)"))]
    joint_page(directory, result, dynamics, t[-1], "full_task_joint_acceleration_and_torque")


def incomplete_frames(result, trace):
    """Use actual available events and fill the remaining panels with recorded samples."""
    time = trace["time_s"]
    contacts, latches, _ = event_times(result)
    endpoint = result["plan"]["alignment_s"] + result["plan"]["approach_s"]
    moments = [("Initial state", time[0]), ("Alignment endpoint", result["plan"]["alignment_s"]),
               ("Approach endpoint", endpoint), ("Last physical sample", time[-1])]
    moments += [(f"{ARMS[event['port']]} contact", event["first_contact_s"])
                for event in result["events"] if event["first_contact_s"] is not None]
    moments += [(f"{ARMS[event['port']]} lock", event["time_s"]) for event in result["qualification"]["latches"]]
    chosen = {int(np.argmin(abs(time - t))): label for label, t in moments if t <= time[-1] + 1e-9}
    for index in np.rint(np.linspace(0, len(time) - 1, 17)).astype(int):
        if len(chosen) >= 8:
            break
        chosen.setdefault(index, "Recorded state")
    assert len(chosen) == 8
    states = lambda i, j: "locked" if trace["eq_active"][i, j] else "contact" if trace["precontact"][i, j] else "open"
    return [dict(label=label, sample=index, time_s=time[index],
                 port_states=[states(index, port) for port in range(2)]) for index, label in sorted(chosen.items())]


def render(result_path, output):
    result, folder, cfg, trace = load_trial(result_path)
    output.mkdir(parents=True, exist_ok=True)
    figures = output / "figures"
    figures.mkdir(exist_ok=True)
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "mathtext.fontset": "stix"})
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    model = compile_description(xml)
    pose_figures(figures, result, trace)
    base_figure(figures, result, trace, model)
    joint_figures(figures, result, trace, model)
    _, latches, stable = event_times(result)
    chosen = None if result["physical_pass"] and len(latches) == 2 and stable is not None else incomplete_frames(result, trace)
    frames = keyframe_matrix(figures, result, cfg, xml, trace, frames=chosen)
    method = cfg.get("motion_sync", {}).get("method", "Archived baseline")
    cfg = dict(cfg, sensing="known target" if "motion_sync" in cfg else cfg["sensing"])

    def caption(i):
        name = Phase(int(trace["phase"][i])).name.replace("_", " ")
        if "closed_active" in trace and trace["closed_active"][i]:
            if trace["closed_blend"][i] < .999:
                name = "CLOSED-CHAIN TRANSFER"
            elif name != "RELATIVE HOLD":
                name = "CLOSED-CHAIN FORCE, POSE AND SHAPE"
        note = f"Method {method}   /   Final verdict {result['status']}"
        if latches and trace["time_s"][i] >= latches[0] - 1e-9:
            note += "   |   " + "   /   ".join(f"Lock {j + 1} at {t:.3f} s" for j, t in enumerate(latches))
        return name, note

    with TemporaryDirectory(prefix="capture-video-", dir=output) as temporary:
        path = Path(temporary) / "full_capture.mp4"
        movie = video(trace, cfg, xml, path, overlay=caption)
        path.replace(output / path.name)
    files = [f"{POSE_STEM}.pdf", f"{POSE_STEM}.png", "full_task_tcp_pose_components.npz",
             "full_task_base_displacement.pdf", "full_task_joint_kinematics.pdf",
             "full_task_joint_acceleration_and_torque.pdf", f"{MATRIX}.pdf", f"{MATRIX}.png"]
    write_atomic(output / "media.json", dict(source_run=result["id"], status=result["status"], method=method,
                 source_receipt_sha256=sha(result_path), model_sha256=cfg["model_id"],
                 raw_index_sha256=result["raw_index_sha256"], sample_count=len(trace["time_s"]),
                 position_definition="R_WG.T @ (p_W_TCP - p_W_G)",
                 orientation_definition="R_WG.T @ R_W_TCP = Rz(yaw) @ Ry(pitch) @ Rx(roll)",
                 movie=movie, keyframes=frames, figures={name: sha(figures / name) for name in files}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve())


if __name__ == "__main__":
    main()
