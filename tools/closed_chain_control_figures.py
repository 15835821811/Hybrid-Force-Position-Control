"""Render publication figures from the verified, paired physical trajectories."""

import argparse

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt, rcParams
import numpy as np

from tools.closed_chain_control_report import RESULTS, report_wrenches, study
from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_closed_chain_control.grasp_matrix import PORT_SCALE
from v6_mujoco.mission_audit.common import G5


FIGURES = RESULTS.parent / "figures"
STYLES = {"D1": dict(color="#333333", linestyle="--"), "D2": dict(color="#D55E00", linestyle=":"),
          "D5": dict(color="#0072B2", linestyle="-")}
PALETTE = ["#0072B2", "#D55E00", "#009E73", "#CC79A7"]


def finish(fig, axes, name, *, legend_axes=None):
    for index, ax in enumerate(axes.flat):
        ax.grid(axis="y", color="#d9d9d9", linewidth=.45)
        ax.set_axisbelow(True)
        ax.text(0., 1.02, f"({chr(97+index)})", transform=ax.transAxes, weight="bold")
    if legend_axes is not None:
        handles, names = legend_axes.get_legend_handles_labels()
        fig.legend(handles, names, loc="outside upper center",
                   ncols=len(handles), frameon=False)
    FIGURES.mkdir(parents=True, exist_ok=True)
    for extension in ("pdf", "png"):
        fig.savefig(FIGURES/f"{name}.{extension}", dpi=300)
    plt.close(fig)


def get_trace(method, case="nominal"):
    return load_trial(study.OUTPUT/"trials"/f"F_{method}_{case}"/"result.json")[-1]


def postlock(trace):
    index = np.flatnonzero(trace["latch_applied"] >= 0)[-1]
    return index, trace["time_s"][index:] - trace["time_s"][index]


def nominal_transients():
    fig, axes = plt.subplots(3, 2, figsize=(7.5, 6.9), layout="constrained", sharex=True)
    for method, style in STYLES.items():
        a = get_trace(method)
        j, t = postlock(a)
        last = j + np.searchsorted(t, 2.+1.e-9)
        region = slice(j, last)
        t = t[:last-j]
        _, _, internal = report_wrenches(a)
        values = (a["K_relative_J"][region]*1.e3, np.linalg.norm(a["corotation_T_residual_W"][region], axis=1)*1.e3,
                  a["rho_ports"][region, 0], a["rho_ports"][region, 1],
                  np.linalg.norm(internal[region]/PORT_SCALE, axis=1),
                  np.linalg.norm(a["corotation_B_residual_W"][region], axis=1)*1.e3)
        for ax, y in zip(axes.flat, values):
            ax.plot(t, y, lw=1.25, label=method, **style)
    for ax, label in zip(axes.flat, ("Relative kinetic energy (mJ)", "Object co-rotation error (mrad/s)",
                                     "Left port utilization", "Right port utilization",
                                     "Normalized internal wrench", "Base co-rotation error (mrad/s)")):
        ax.set(ylabel=label, xlim=(0., 2.))
    for i, j in [(0, 0), (0, 1), (2, 1)]:
        axes[i, j].set_yscale("log")
    for ax in axes[-1]:
        ax.set_xlabel("Time after second lock (s)")
    finish(fig, axes, "post_lock_transients", legend_axes=axes[0, 0])


def momentum_and_energy():
    a = get_trace("D5")
    j, t = postlock(a)
    fig, axes = plt.subplots(2, 2, figsize=(7.5, 4.9), layout="constrained")
    axis = a["H_C_W"][j] / np.linalg.norm(a["H_C_W"][j])
    group = a["H_group_C_W"][j:] @ axis
    for i, name in enumerate(("Base", "Left arm", "Right arm", "Target")):
        axes[0, 0].plot(t, group[:, i]*1.e3, color=PALETTE[i],
                        linestyle=("-", "--", "-.", ":")[i], label=name, lw=1.25)
    axes[0, 0].set(xlim=(0., 20.), ylabel=r"Angular momentum (mN m s)")
    axes[0, 0].legend(frameon=False, fontsize=7, ncols=2, loc="upper right")

    drift = ((np.linalg.norm(a["P_W"][j:] - a["P_W"][0], axis=1), 1.e-4, r"$P$"),
             (np.linalg.norm(a["H_C_W"][j:] - a["H_C_W"][0], axis=1), 1.e-5, r"$H_C$"))
    for k, (curve, tolerance, label) in enumerate(drift):
        axes[0, 1].plot(t, curve/tolerance, color=PALETTE[k], linestyle=("-", "--")[k], label=label)
    axes[0, 1].set(xlim=(0.,20.), yscale="log", ylabel="Drift / frozen tolerance")
    axes[0, 1].legend(frameon=False, fontsize=8)

    mean_w = .5*(a["power_right_W"][j:-1]+a["power_left_W"][j+1:])
    cumulative = np.vstack((np.zeros(4), np.cumsum(mean_w*np.diff(t)[:, None], axis=0)))
    rigid = a["K_locked_J"][j:] + a["K_translation_J"][j:]
    rigid_change = rigid - rigid[0]
    rel_change = a["K_relative_J"][j:] - a["K_relative_J"][j]
    for k, (curve, label) in enumerate(zip((cumulative[:, 0], cumulative[:, 1], -rigid_change, rel_change),
                                          ("Motors", "Passive", r"$-\Delta K_c$", r"$\Delta K_{rel}$"))):
        axes[1, 0].plot(t, curve*1.e3, color=PALETTE[k], linestyle=("-", "--", "-.", ":")[k],
                        lw=1.25, label=label)
    axes[1, 0].set(xlim=(0., 2.), ylabel="Work or energy change (mJ)")
    axes[1, 0].legend(frameon=False, fontsize=7, ncols=2, loc="center right")
    axes[1, 1].plot(t, (rel_change+rigid_change-cumulative.sum(axis=1))*1.e6, color=PALETTE[0],
                    lw=1.15, label="Balance residual")
    axes[1, 1].plot(t, cumulative[:, 2]*1.e6, color=PALETTE[1], linestyle="--",
                    lw=1.15, label="Weld work")
    axes[1, 1].set(xlim=(0., 2.), ylabel=r"Residual and weld work ($\mu$J)")
    axes[1, 1].legend(frameon=False, fontsize=7, loc="best")
    for ax in axes.flat:
        ax.set_xlabel("Time after second lock (s)")
    finish(fig, axes, "momentum_and_energy")


def nominal_ablation():
    rows = [r for r in study.physical.load_json(RESULTS/"formal_results.json")["trials"]
            if r["case"] == "nominal"]
    labels = {"D5_no_internal": "D5-I", "D5_no_base": "D5-B", "D5_no_energy": "D5-E", "D5_4ms": "4 ms"}
    methods = [r["method"] for r in rows]
    fig, axes = plt.subplots(2, 2, figsize=(7.5, 4.7), layout="constrained")
    x = np.arange(len(rows))
    colors = ["#0072B2" if method == "D5" else "#666666" if method in ("D0","D1") else "#b5b5b5"
              for method in methods]
    e = [r["metrics"] for r in rows]
    metrics = (([r["first_stable_s"] for r in e], "First stable state (s)"),
               ([r["energy_integral_0_2_Js"]*1.e3 for r in e], "Relative-energy integral (mJ s)"),
               ([r["rms_internal_0_2_norm"] for r in e], "Internal wrench RMS, 0–2 s"),
               ([r["rho_peak_after_takeover"][1] for r in e], "Peak right utilization after takeover"))
    for ax, (data, label) in zip(axes.flat, metrics):
        ax.bar(x, data, .68, color=colors, edgecolor="#444444", linewidth=.45)
        ax.set(ylabel=label, xticks=x, xticklabels=[labels.get(m, m) for m in methods])
        ax.tick_params(axis="x", labelrotation=33)
    finish(fig, axes, "nominal_ablation")


def delay_hold():
    fig, axes = plt.subplots(2, 1, figsize=(6.7, 4.35), layout="constrained", sharex=True)
    for method in ("D1", "D5"):
        a = get_trace(method, "post_pose_delay6")
        j, t = postlock(a)
        interval = t >= 18.-1.e-9
        speed = np.max(abs(a["joint_dq_rad_s"][j:]), axis=1)
        energy = a["K_relative_J"][j:]
        axes[0].plot(t[interval], speed[interval], label=method, lw=1.05, **STYLES[method])
        axes[1].plot(t[interval], energy[interval], label=method, lw=1.05, **STYLES[method])
    axes[0].axhline(G5["joint_speed_rad_s"], color="#AA5A10", lw=1., linestyle=":", label="Frozen gate", zorder=4)
    axes[0].set(ylabel="Max joint speed (rad/s)", yscale="log")
    axes[1].set(ylabel="Relative kinetic energy (J)", yscale="log",
                xlim=(18.,20.), xlabel="Time after second lock (s)")
    finish(fig, axes, "delayed_pose_hold", legend_axes=axes[0])


def main():
    rcParams.update({"font.size": 9, "font.family": "serif", "font.serif": ["DejaVu Serif"],
                     "axes.spines.top": False, "axes.spines.right": False,
                     "xtick.labelsize": 8, "ytick.labelsize": 8, "mathtext.fontset": "stix",
                     "pdf.fonttype": 42})
    plots = dict(transients=nominal_transients, momenta=momentum_and_energy,
                 ablation=nominal_ablation, delay=delay_hold)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("figures", nargs="*", metavar="PLOT")
    choice = parser.parse_args().figures
    for plot in choice or plots:
        if plot not in plots:
            parser.error(f"Unknown figure {plot}. Choose from {', '.join(plots)}")
        plots[plot]()


if __name__ == "__main__":
    main()
