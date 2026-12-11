"""Render synchronized motion, measured latch loads, and detumbling evidence."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.motion_sync_media import ARMS, PDF_METADATA, event_times, timeline
from tools.optimal_sync_detumbling_figures import save


BLUE = "#0072B2"
ORANGE = "#D55E00"
GREEN = "#009E73"
PURPLE = "#9C529A"


def norm(value):
    return np.linalg.norm(value, axis=-1)


def tracked_errors(trace):
    observed = trace["capture_si"]
    time = trace["time_s"]
    physical_error = np.concatenate((observed, norm((trace["tip_acceleration_out_W"]
                                    - trace["goal_acceleration_out_W"]).reshape(-1, 2, 2, 3))), axis=-1)
    target_R, tcp_R = trace["sync_reference_rotation_W"], trace["tip_rotation_W"]
    valid = np.isfinite(target_R).all(axis=(-1, -2))
    rotation_error = np.full((len(time), 2), np.nan)
    rotation_error[valid] = Rotation.from_matrix(target_R[valid] @ tcp_R[valid].swapaxes(-1, -2)).magnitude()
    desired_v = (trace["tip_twist_W"] - trace["sync_reference_twist_W"]).reshape(-1, 2, 2, 3)
    if "sync_reference_acceleration_W" in trace:
        desired_a = norm((trace["tip_acceleration_out_W"] - trace["sync_reference_acceleration_W"]).reshape(-1, 2, 2, 3))
    else:
        desired_a = np.full((len(time), 2, 2), np.nan)
    planned_error = np.concatenate((norm(trace["tip_position_W"] - trace["sync_reference_position_W"])[..., None],
                                    rotation_error[..., None], norm(desired_v), desired_a), axis=-1)
    return physical_error, planned_error


def sync_figure(directory, result, trace):
    t = trace["time_s"]
    physical, commanded = tracked_errors(trace)
    columns = (("Position (mm)", 1e3), ("Attitude (deg)", 180. / np.pi),
               ("Linear rate (mm/s)", 1e3), ("Angular rate (deg/s)", 180. / np.pi),
               ("Linear accel. (m/s²)", 1.), ("Angular accel. (rad/s²)", 1.))
    contacts, locks, _ = event_times(result)
    windows = [(t[0], t[-1])]
    if contacts:
        windows.append((max(t[0], contacts[0] - .14), min(t[-1], (locks[-1] if locks else contacts[-1]) + .12)))
    with PdfPages(directory / "second_order_synchronization.pdf", metadata=PDF_METADATA) as pdf:
        for window in windows:
            fig, axes = plt.subplots(6, 2, figsize=(9, 10), sharex=True, layout="constrained")
            use = (t >= window[0]) & (t <= window[1])
            for i, (title, gain) in enumerate(columns):
                for j, arm in enumerate(ARMS):
                    ax = axes[i, j]
                    ax.plot(t[use], gain * physical[use, j, i], color=BLUE, lw=.9, label="Physical grasp frame")
                    ax.plot(t[use], gain * commanded[use, j, i], color=ORANGE, lw=.78, ls="--", label="Command reference")
                    timeline(ax, result, window, t[-1])
                    if j == 0:
                        ax.set_ylabel(title)
                    if i == 0:
                        ax.set_title(arm, loc="left")
                    if i == len(columns) - 1:
                        ax.set_xlabel("Simulation time (s)")
            handles, labels = axes[0, 0].get_legend_handles_labels()
            fig.legend(handles, labels, loc="outside upper center", ncols=2, frameon=False)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def stream(ax, series, result, time, window):
    for sample_t, value, color, style, label in series:
        subset = (sample_t >= window[0] - 1e-9) & (sample_t <= window[1] + 1e-9)
        ax.plot(sample_t[subset], value[subset], color=color, ls=style, lw=.9, label=label)
    timeline(ax, result, window, time[-1])
    if len(series) >= 2:
        ax.legend(loc="best", frameon=False, fontsize=8)


def wrench_figures(directory, result, trace):
    t = trace["time_s"]
    full = (t[0], t[-1])
    _, locks, _ = event_times(result)
    physical = np.stack((trace["load_left_local"], trace["load_local"]), axis=1).reshape(-1, 2, 6)
    repeated_t = np.repeat(t, 2)
    closed = "closed_active" in trace and np.any(trace["closed_active"])
    rows = []
    for i, side in enumerate(ARMS):
        label = f"{side} interface"
        reference = trace["closed_port_reference_W"][:, i] if closed else None
        rows.append((label, repeated_t, physical[:, i], reference))
    if closed:
        rows.append(("Target net wrench", t, trace["closed_net_measured_W"], trace["closed_net_reference_W"]))
        internal = trace["closed_internal_measured_W"].reshape(-1, 2, 6)
        target = trace["closed_internal_reference_W"].reshape(-1, 2, 6)
        rows.append(("Internal wrench, left port", t, internal[:, 0], target[:, 0]))
        rows.append(("Internal wrench, right port", t, internal[:, 1], target[:, 1]))
    with PdfPages(directory / "interface_and_closed_chain_wrenches.pdf", metadata=PDF_METADATA) as pdf:
        for window in (full, (max(t[0], locks[0] - .09), min(t[-1], locks[-1] + .16))) if locks else (full,):
            fig, axes = plt.subplots(len(rows), 2, figsize=(9, 2.0 * len(rows)), layout="constrained")
            for row, (label, sample_t, actual, desired) in enumerate(rows):
                for i, (part, quantity) in enumerate(((slice(0, 3), "Force (N)"), (slice(3, 6), "Moment (N m)"))):
                    series = [(sample_t, norm(actual[:, part]), BLUE, "-", "Measured")]
                    if desired is not None:
                        series.append((t, norm(desired[:, part]), ORANGE, "--", "Reference"))
                    ax = axes[row, i]
                    stream(ax, series, result, t, window)
                    ax.set_ylabel(quantity)
                    ax.set_title(label, loc="left", fontsize=10)
                    if row == len(rows) - 1:
                        ax.set_xlabel("Simulation time (s)")
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def tcp_positions(directory, result, trace):
    t = trace["time_s"]
    window = (t[0], t[-1])
    fig, axes = plt.subplots(3, 2, figsize=(8.4, 6.3), sharex=True, sharey="row", layout="constrained")
    for row, label in enumerate(("World X (mm)", "World Y (mm)", "World Z (mm)")):
        axes[row, 0].set_ylabel(label)
        for port, side in enumerate(ARMS):
            ax = axes[row, port]
            ax.plot(t, 1e3 * trace["tip_position_W"][:, port, row], color=BLUE, lw=1., label="TCP center")
            ax.plot(t, 1e3 * trace["goal_position_W"][:, port, row], color=ORANGE, lw=.9, ls="--",
                    label="Grasp site")
            timeline(ax, result, window, t[-1])
            if row == 0:
                ax.set_title(side, loc="left")
            if row == 2:
                ax.set_xlabel("Simulation time (s)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside upper center", ncols=2, frameon=False)
    save(fig, directory, "full_task_tcp_and_grasp_coordinates", metadata=PDF_METADATA)


def dynamics_figure(directory, result, trace):
    t = trace["time_s"]
    window = (t[0], t[-1])
    fig, axes = plt.subplots(4, 2, figsize=(9, 9.7), layout="constrained")
    colors = (BLUE, ORANGE, GREEN, PURPLE)

    def show(row, col, data, axis, names):
        series = [(t, y, color, style, name) for y, color, style, name in
                  zip(data, colors, ("-", "--", "-.", ":"), names)]
        stream(axes[row, col], series, result, t, window)
        axes[row, col].set_ylabel(axis)

    show(0, 0, [np.rad2deg(norm(trace[key][:, 3:])) for key in ("twist_T_W", "twist_B_W")]
         + [np.rad2deg(norm(trace["omega_locked_W"]))], "World angular rate (deg/s)",
         ("Target", "Base", "Locked-inertia reference"))
    show(0, 1, [1e3 * norm(trace["v_rel_B"])], "Relative linear rate (mm/s)", ("Target to base",))
    show(1, 0, [1e3 * trace[key] for key in ("K_relative_J", "K_total_J", "K_locked_J")],
         "Kinetic energy (mJ)", ("Internal relative", "Total", "Locked rotation"))
    show(1, 1, [np.rad2deg(norm(trace["w_rel_B"]))], "Relative angular rate (deg/s)", ("Target to base",))
    show(2, 0, [norm(trace["H_group_C_W"][:, i]) for i in range(4)], "Angular momentum magnitude (N m s)",
         ("Base", "Left arm", "Right arm", "Target"))
    show(2, 1, [np.rad2deg(trace["arm_shape_angle_actual_rad"][:, 0]),
                  np.rad2deg(trace["arm_shape_reference_rad"][:, 0])], "Left arm shape (deg)", ("Actual", "Reference"))
    work = np.vstack((np.zeros(4), np.cumsum(.5 * (trace["power_right_W"][:-1] + trace["power_left_W"][1:])
                                             * np.diff(t)[:, None], axis=0)))
    show(3, 0, [work[:, i] for i in range(4)], "Accumulated work (J)", ("Motor", "Passive", "Weld", "Other contact"))
    show(3, 1, [np.rad2deg(trace["arm_shape_angle_actual_rad"][:, 1]),
                  np.rad2deg(trace["arm_shape_reference_rad"][:, 1])], "Right arm shape (deg)", ("Actual", "Reference"))
    for ax in axes[-1]:
        ax.set_xlabel("Simulation time (s)")
    save(fig, directory, "detumbling_energy_and_arm_shape", metadata=PDF_METADATA)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result, _, _, trace = load_trial(args.result)
    args.output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "pdf.fonttype": 42})
    sync_figure(args.output, result, trace)
    tcp_positions(args.output, result, trace)
    wrench_figures(args.output, result, trace)
    dynamics_figure(args.output, result, trace)


if __name__ == "__main__":
    main()
