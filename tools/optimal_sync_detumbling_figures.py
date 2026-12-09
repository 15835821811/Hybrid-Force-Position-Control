"""Render the four comparison figures from verified raw trajectories."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_opt_capture.evaluate import PROJECT_ROOT, load_json
from v6_mujoco.dual_opt_capture.optimal_evidence import norm, world_loads
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS, G5


DEFAULT = PROJECT_ROOT / "output/dual_opt_capture/optimal_sync_detumbling"
PORTS = ("Left", "Right")
COLORS = ("#0072B2", "#D55E00")


def save(fig, directory, name, *, metadata=None):
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / (name + ".pdf")
    fig.savefig(path, dpi=300, metadata=metadata)
    plt.close(fig)
    print(path)


def plot_events(axes, record, *, color="#606060"):
    for event in record["events"]:
        if event["first_contact_s"] is not None:
            axes.axvline(event["first_contact_s"], color=color, lw=.65, ls=":")
        if event["actual_latch_s"] is not None:
            axes.axvline(event["actual_latch_s"], color=color, lw=.65, ls="--")


def approach_figure(directory, unoptimized, selected):
    selection, _, _, trace = selected
    terminal = selection["plan"]["alignment_s"] + selection["plan"]["approach_s"]
    end = selection["qualification"]["latches"][-1]["time_s"]
    fig, axes = plt.subplots(3, 2, figsize=(7.4, 6.7), layout="constrained")
    fields = (("Position error (mm)", 1.e3), ("Attitude error (deg)", 180. / np.pi),
              ("Relative linear speed (mm/s)", 1.e3), ("Relative angular speed (deg/s)", 180. / np.pi))
    times = trace["time_s"]
    displayed_window = (3.47, end + .06)
    visible = (times >= displayed_window[0]) & (times <= displayed_window[1])
    for k, (label, unit) in enumerate(fields):
        ax = axes.flat[k]
        for i, (side, color) in enumerate(zip(PORTS, COLORS)):
            ax.plot(times[visible], trace["capture_si"][visible, i, k] * unit, color=color, label=side)
            if unoptimized[0]["id"] != selection["id"]:
                previous = unoptimized[3]
                pt = previous["time_s"]
                use = (pt >= displayed_window[0]) & (pt <= displayed_window[1])
                ax.plot(pt[use], previous["capture_si"][use, i, k] * unit,
                        color=color, alpha=.56, ls="-.", label=f"{side}, zero offset")
        ax.axhline(CAPTURE_LIMITS[k] * unit, color="#909090", lw=.75, ls=":")
        plot_events(ax, selection)
        ax.axvline(terminal, color="#606060", lw=.65, ls="-.")
        ax.set(xlim=displayed_window, ylabel=label)
    axes[0, 0].legend(ncol=2, loc="best", frameon=False)
    for i, (side, color) in enumerate(zip(PORTS, COLORS)):
        ax = axes[2, i]
        home = trace["arm_shape_angle_actual_rad"][0, i]
        ax.plot(times, trace["arm_shape_angle_actual_rad"][:, i] - home, color=color, label="Actual")
        ax.plot(times, trace["arm_shape_reference_rad"][:, i] - home, color="#343434", ls="--", label="Reference")
        if unoptimized[0]["id"] != selection["id"]:
            previous = unoptimized[3]
            ax.plot(previous["time_s"], previous["arm_shape_angle_actual_rad"][:, i] - home,
                    color=color, alpha=.5, ls="-.", label="Actual, zero offset")
        ax.set(xlim=(0., 6.), ylabel=f"{side} shape offset (rad)")
        ax.legend(frameon=False, loc="best")
        plot_events(ax, selection)
        ax.axvline(terminal, color="#606060", lw=.65, ls="-.")
    for ax in axes.flat:
        ax.set_xlabel("Task time (s)")
    save(fig, directory, "synchronous_approach")


def contact_figure(directory, historical, selected):
    selection, _, _, trace = selected
    result, _, _, baseline = historical
    fig, axes = plt.subplots(3, 2, figsize=(7.4, 7.4), layout="constrained")
    times = trace["time_s"]
    old_t = baseline["time_s"]
    begin = min(min(event["first_contact_s"] for event in item["events"]) for item in (selection, result)) - .06
    end = max(item["qualification"]["latches"][-1]["time_s"] for item in (selection, result)) + .08
    for i, (side, color) in enumerate(zip(PORTS, COLORS)):
        ax = axes[0, i]
        ax.plot(old_t, baseline["contact_normal_N"][:, i], color="#505050", ls="-.", label="Fusion baseline")
        ax.plot(times, trace["contact_normal_N"][:, i], color=color, label="Actual")
        ax.plot(times, trace["sync_normal_reference_N"][:, i], color=color, ls="--", label="Reference")
        plot_events(ax, selection)
        ax.set(xlim=(begin, end), ylabel=f"{side} normal force (N)")
        ax.legend(frameon=False, loc="best")
        ax = axes[1, i]
        contact = selection["events"][i]["first_contact_s"]
        latch = selection["events"][i]["actual_latch_s"]
        visible = (times >= contact - .012) & (times <= latch + .012)
        ax.plot(times[visible], trace["contact_normal_N"][visible, i], color=color, label="Actual")
        ax.plot(times[visible], trace["sync_normal_reference_N"][visible, i], color=color,
                ls="--", label="Reference")
        plot_events(ax, selection)
        ax.set(xlim=(contact - .012, latch + .012), ylabel=f"{side} preload detail (N)")

    ax = axes[2, 0]
    ax.plot(old_t, norm(baseline["twist_B_W"][:, 3:]), color="#505050", ls="-.", label="Fusion baseline")
    ax.plot(times, norm(trace["twist_B_W"][:, 3:]), color=COLORS[0], label="Selected")
    ax.set(xlim=(0., 6.), ylabel="Base angular speed (rad/s)")
    ax.legend(frameon=False, loc="best")
    ax = axes[2, 1]
    for item, data, linestyle, suffix in ((result, baseline, "-.", "fusion"), (selection, trace, "-", "selected")):
        second = item["qualification"]["latches"][-1]["time_s"]
        window = data["time_s"] <= second + 2. + 1.e-9
        loads = np.maximum(data["rho_left"], data["rho_ports"])
        for i, (side, color) in enumerate(zip(PORTS, COLORS)):
            ax.plot(data["time_s"][window], loads[window, i], color=color, ls=linestyle, label=f"{side}, {suffix}")
    ax.set(xlim=(0., 6.), ylabel="Interface utilization")
    ax.legend(frameon=False, loc="best", ncol=2)
    plot_events(ax, selection)
    for ax in axes.flat:
        ax.set_xlabel("Task time (s)")
    save(fig, directory, "progressive_contact")


def post_lift(trial, limit=20.):
    result, _, _, trace = trial
    t = trace["time_s"] - result["qualification"]["latches"][-1]["time_s"]
    keep = (t >= -1.e-9) & (t <= limit + 1.e-9)
    return t[keep], {key: values[keep] for key, values in trace.items()}


def braking_figure(directory, common, coordinated):
    # Highlight the first two seconds and retain the complete phase in figure four.
    t, trace = post_lift(coordinated, 2.)
    bt, baseline = post_lift(common, 2.)
    wrench = world_loads(trace)
    net = np.einsum("nij,nj->ni", trace["grasp"], wrench.reshape(-1, 12))
    common_net = np.einsum("nij,nj->ni", baseline["grasp"], world_loads(baseline).reshape(-1, 12))
    fig, axes = plt.subplots(3, 2, figsize=(7.5, 7.1), layout="constrained")
    for col, (part, label) in enumerate(((slice(3), "force (N)"), (slice(3, 6), "moment (N m)"))):
        ax = axes[0, col]
        ax.plot(t, norm(trace["detumble_desired_wrench_W"][:, part]), color="#222222", ls="--", label="Requested")
        ax.plot(t, norm(trace["detumble_predicted_increment_W"][:, part]), color=COLORS[0], label="Predicted")
        ax.plot(t, norm((net - common_net)[:, part]), color=COLORS[1], ls=":", label="Actual paired difference")
        ax.set_ylabel(f"Incremental target {label}")
        ax.legend(frameon=False, loc="best")
        ax = axes[1, col]
        for i, (side, color) in enumerate(zip(PORTS, COLORS)):
            ax.plot(t, norm(wrench[:, i, part]), color=color, label=side)
        ax.set_ylabel(f"Port {label}")
        ax.legend(frameon=False, loc="best")
    ax = axes[2, 0]
    ax.plot(t, norm(trace["twist_T_W"][:, 3:]), color=COLORS[0], label="Target, coordinated")
    ax.plot(bt, norm(baseline["twist_T_W"][:, 3:]), color="#505050", ls="-.", label="Target, common")
    ax.plot(t, norm(trace["twist_B_W"][:, 3:]), color=COLORS[1], label="Base, coordinated")
    ax.plot(t, norm(trace["omega_locked_W"]), color="#222222", ls=":", label="Co-rotation")
    ax.plot(t, norm(trace["corotation_T_residual_W"]), color="#6F4C9B", ls="--", label="Target minus co-rotation")
    ax.set_ylabel("Angular speed (rad/s)")
    ax.legend(frameon=False, loc="best")
    ax = axes[2, 1]
    ax.semilogy(t, trace["K_relative_J"], color=COLORS[0], label="Coordinated")
    ax.semilogy(bt, baseline["K_relative_J"], color="#505050", ls="-.", label="Common")
    ax.set_ylabel("Relative kinetic energy (J)")
    ax.legend(frameon=False, loc="best")
    for ax in axes.flat:
        ax.set(xlim=(0., 2.), xlabel="Time since second lock (s)")
    save(fig, directory, "coordinated_braking")


def hold_figure(directory, common, coordinated):
    t, trace = post_lift(coordinated)
    bt, baseline = post_lift(common)
    fig, axes = plt.subplots(4, 2, figsize=(7.5, 8.3), layout="constrained")
    fields = (("v_rel_B", "Target–base relative speed (m/s)", G5["relative_linear_m_s"]),
              ("w_rel_B", "Target–base relative rate (rad/s)", G5["relative_angular_rad_s"]),
              ("joint_dq_rad_s", "Maximum joint speed (rad/s)", G5["joint_speed_rad_s"]))
    for ax, (key, label, bound) in zip(axes.flat, fields):
        aggregate = (lambda values: np.max(abs(values), axis=1)) if key == "joint_dq_rad_s" else norm
        ax.semilogy(t, aggregate(trace[key]), color=COLORS[0], label="Coordinated")
        ax.semilogy(bt, aggregate(baseline[key]), color="#505050", ls="-.", label="Common")
        ax.axhline(bound, color="#505050", ls=":", lw=.8)
        ax.set_ylabel(label)
    axes[0, 0].legend(frameon=False, loc="best")
    initial = coordinated[3]
    for ax, key, unit in ((axes[1, 1], "P_W", "kg m/s"), (axes[2, 0], "H_C_W", "kg m²/s")):
        ax.plot(t, norm(trace[key] - initial[key][0]), color=COLORS[0])
        ax.set_ylim(bottom=0.)
        ax.set_ylabel(f"{'Linear' if key == 'P_W' else 'Angular'} momentum drift\n({unit})")
    direction = initial["H_C_W"][0] / norm(initial["H_C_W"][0])
    spin_and_orbit = trace["H_group_C_W"] @ direction
    ax = axes[2, 1]
    for i, (label, style, color) in enumerate(zip(("Base", "Left arm", "Right arm", "Target"),
                                                ("-", "--", "-.", ":"), ("#444444", *COLORS, "#6F4C9B"))):
        ax.plot(t, spin_and_orbit[:, i], color=color, ls=style, label=label)
    ax.set_ylabel("Angular momentum projection\n(kg m²/s)")
    ax.legend(frameon=False, loc="best", ncol=2)
    axes[3, 0].semilogy(t, norm(trace["corotation_T_residual_W"]), color=COLORS[0])
    axes[3, 0].semilogy(bt, norm(baseline["corotation_T_residual_W"]), color="#505050", ls="-.")
    axes[3, 0].set_ylabel("Target–co-rotation rate (rad/s)")
    axes[3, 1].plot(t, np.max(abs(trace["detumble_torque_increment_Nm"]), axis=1), color=COLORS[0])
    axes[3, 1].set_ylabel("Peak joint torque increment (N m)")
    applied = np.flatnonzero(norm(trace["detumble_torque_increment_Nm"]) > 1.e-7)
    if len(applied):
        for event in (applied[0], applied[-1]):
            axes[3, 1].axvline(t[event], color="#606060", ls=":", lw=.7)
    stable = coordinated[0]["diagnostics"]["stable_after_latch_s"]
    for ax in axes.flat:
        ax.axvspan(18., 20., color="#aaaaaa", alpha=.22, linewidth=0, zorder=0)
        if stable is not None:
            ax.axvline(stable, color="#606060", ls="--", lw=.7)
        ax.set(xlim=(0., 20.), xlabel="Time since second lock (s)")
    save(fig, directory, "hold_and_conservation")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=DEFAULT)
    directory = parser.parse_args().study
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "axes.formatter.use_mathtext": True})
    evidence = load_json(directory / "comparison.json")
    progress = load_json(directory / "progress.json")

    def trial(summary):
        return load_trial(directory / "runs" / summary["id"] / "result.json")

    figures = directory / "figures"
    unoptimized = trial(evidence["unoptimized"])
    selected = trial(evidence["optimized_common"])
    regression = next((directory / item["result"] for item in progress["completed"]
                       if item["role"] == "baseline_regression" and item["status"] == "PASS"), None)
    historical = load_trial(regression or PROJECT_ROOT /
                            "output/dual_capture_fusion/runs/single_lock_energy/result.json")
    approach_figure(figures, unoptimized, selected)
    contact_figure(figures, historical, selected)
    pair = evidence["nominal_pair"]
    if pair:
        coordinated = trial({"id": pair["coordinated"]})
        braking_figure(figures, selected, coordinated)
        hold_figure(figures, selected, coordinated)
    else:
        hold_figure(figures, selected, selected)


if __name__ == "__main__":
    main()
