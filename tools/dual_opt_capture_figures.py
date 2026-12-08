"""Generate the four report figures directly from checksummed experiment records."""
import argparse
import csv
from pathlib import Path

from v6_mujoco.dual_opt_capture.run import DEFAULT_STUDY, latest_validation, receipt, trial_trace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

COLORS = {"B0": "#252525", "B1": "#0072b2", "B2": "#d55e00", "B3": "#009e73"}
STYLES = {"B0": "--", "B1": "-", "B2": "-.", "B3": ":"}
POINTS = {"B0": "X", "B1": "o", "B2": "^", "B3": "s"}

plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"], "font.size": 10,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
    "mathtext.fontset": "stix", "figure.dpi": 120, "savefig.dpi": 300, "pdf.fonttype": 42,
})


def save(fig, target):
    fig.savefig(target, bbox_inches="tight", pad_inches=.05)
    plt.close(fig)


def world_rate(trace, quantity):
    return np.linalg.norm(trace[quantity][:, 3:], axis=1)


def capture_panels(target, runs, traces):
    joint = runs["B3"]["plan"]
    label = "B3" if any(joint["left_shape_coefficients"] + joint["right_shape_coefficients"]) else "B2"
    q = runs[label]
    trace = traces[label]
    ref = traces["B0"]
    fig, ax = plt.subplots(2, 2, figsize=(7.4, 4.1), sharex=True, layout="constrained")
    colors = ("#0072b2", "#d55e00")
    for port, side in enumerate(("Left", "Right")):
        color = colors[port]
        ax[0,port].semilogy(ref["time_s"], 1e3*np.maximum(ref["capture_si"][:, port, 0], 1e-10),
                            color="#252525", ls="--", label="B0")
        ax[0,port].semilogy(trace["time_s"], 1e3*np.maximum(trace["capture_si"][:, port, 0], 1e-10),
                            color=color, label=label)
        ax[0,port].axhline(.1, color=".55", lw=.7, ls=":")
        ax[1,port].plot(ref["time_s"], np.rad2deg(ref["arm_shape_angle_actual_rad"][:, port]),
                        color="#252525", ls="--", label="B0 actual")
        ax[1,port].plot(trace["time_s"], np.rad2deg(trace["arm_shape_angle_actual_rad"][:, port]),
                        color=color, label=f"{label} actual")
        ax[1,port].plot(trace["time_s"], np.rad2deg(trace["arm_shape_reference_rad"][:, port]),
                        color=color, ls=":", label=f"{label} reference")
        ev = q["events"][port]
        for axis in ax[:,port]:
            if ev["first_contact_s"] is not None:
                axis.axvline(ev["first_contact_s"], color=".55", lw=.7, ls="--")
            axis.axvline(ev["actual_latch_s"], color=color, alpha=.5, lw=.8)
            axis.set_xlim(0., 6.)
        ax[0,port].set_ylabel(f"{side} position error (mm)")
        ax[1,port].set_ylabel(f"{side} arm angle (deg)")
        ax[1,port].set_xlabel("Time since initialization (s)")
    ax[0,1].legend(loc="upper right", ncol=2)
    ax[1,1].legend(loc="best", fontsize=8)
    save(fig, target)


def loads(target, runs, traces):
    fig, ax = plt.subplots(3, 1, figsize=(6.4, 5.2), sharex=True, layout="constrained")
    for method, trace in traces.items():
        t = trace["time_s"]
        use = t < 6. + 1e-9
        var = dict(label=method, color=COLORS[method], ls=STYLES[method], lw=1.)
        ax[0].plot(t[use], world_rate(trace, "twist_B_W")[use], **var)
        for port in range(2):
            ax[port+1].plot(t[use], np.maximum(trace["rho_left"], trace["rho_ports"])[use, port], **var)
            event = runs[method]["events"][port]
            ax[port+1].scatter(event["actual_latch_s"], event["rho_event_right"][port],
                               c=COLORS[method], marker=POINTS[method], s=18, zorder=4)
    ax[0].set_ylabel("Base angular speed\n(rad/s)")
    ax[0].legend(ncol=4, loc="upper right")
    for port, side in enumerate(("Left", "Right"), start=1):
        ax[port].set_ylabel(f"{side} utilization")
        ax[port].axhline(1., lw=.6, color=".5", ls=":")
    ax[-1].set_xlabel("Time since initialization (s)")
    ax[-1].set_xlim(0, 6)
    save(fig, target)


def pareto_plot(target, core, rows, runs):
    fig, ax = plt.subplots(figsize=(5.5, 3.5), layout="constrained")
    xy = []
    for method, color in COLORS.items():
        trials = [(float(row["B"]), float(row["L"])) for row in rows
                  if row["method"] == method and row["status"] == "SAFE_COMPLETE_PREFIX"]
        if trials:
            b, l = zip(*trials)
            xy.extend(trials)
            ax.scatter(b, l, c=color, marker=POINTS[method], s=19, alpha=.36)
        b = core["selected"][method]["score"]["B"]
        l = runs[method]["metrics"]["L"]
        if method != "B0" and core["selected"][method]["used_baseline"]:
            continue
        ax.scatter(b, l, c=color, marker=POINTS[method], s=55, edgecolors="black", linewidths=.35, label=method)
        xy.append((b, l))
    front = sorted(set((b, l) for b, l in xy if not any(
        a <= b and z <= l and (a < b or z < l) for a, z in xy)))
    if len(front) > 1:
        ax.plot(*zip(*front), color=".35", ls="--", lw=.7, zorder=1)
    ax.axvline(1., color=".65", lw=.6)
    ax.axhline(runs["B0"]["metrics"]["L"], color=".65", lw=.6)
    ax.set_xlabel("Normalized base disturbance, $B$")
    ax.set_ylabel("Peak two-port utilization, $L$")
    ax.legend(ncol=2)
    save(fig, target)


def postcapture(target, runs, traces, default):
    fig, ax = plt.subplots(2, 1, figsize=(6.2, 4.2), sharex=True, layout="constrained")
    for method, trace in traces.items():
        t = trace["time_s"] - runs[method]["qualification"]["latches"][-1]["time_s"]
        use = t >= -1e-9
        ax[0].semilogy(t[use], np.maximum(trace["K_relative_J"][use], 1e-14),
                       color=COLORS[method], ls=STYLES[method], label=method)
        if method != default:
            continue
        ax[1].plot(t[use], world_rate(trace, "twist_B_W")[use], label="Base", color="#0072b2", lw=1.1)
        ax[1].plot(t[use], world_rate(trace, "twist_T_W")[use], label="Target", color="#d55e00", ls="--")
        ax[1].plot(t[use], np.linalg.norm(trace["omega_locked_W"][use], axis=1),
                   label="Momentum-compatible rigid rotation", color="#252525", ls=":")
    ax[0].legend(ncol=4)
    ax[1].legend(loc="best")
    ax[0].set_ylabel("Relative kinetic energy (J)")
    ax[1].set_ylabel("Inertial angular speed (rad/s)")
    ax[1].set_xlabel("Time after second latch (s)")
    ax[1].set_xlim(0, 20)
    save(fig, target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=DEFAULT_STUDY)
    parser.add_argument("--checkpoint", type=int)
    args = parser.parse_args()
    if args.checkpoint:
        from v6_mujoco.dual_opt_capture.evaluate import load_json
        core = load_json(args.study / f"seed1_checkpoint{args.checkpoint}_validation.json")
    else:
        core = latest_validation(argparse.Namespace(path=args.study))
    runs = {key: receipt(args.study / "results" / (row["id"] + ".json")) for key, row in core["selected"].items()}
    traces = {key: trial_trace(run) for key, run in runs.items()}
    with (args.study / "candidates.csv").open(encoding="utf-8", newline="") as file:
        rows = [row for row in csv.DictReader(file) if int(row["id"].split("_")[1][1:]) <= core["checkpoint"]//24]
    directory = args.study / "figures" / f"checkpoint{core['checkpoint']}"
    directory.mkdir(parents=True, exist_ok=True)
    capture_panels(directory / "01_timing_and_shape.pdf", runs, traces)
    loads(directory / "02_base_and_port_forces.pdf", runs, traces)
    pareto_plot(directory / "03_disturbance_load_pareto.pdf", core, rows, runs)
    postcapture(directory / "04_postcapture_energy_and_rotation.pdf", runs, traces, core["default_method"])
    print(directory)


if __name__ == "__main__":
    main()
