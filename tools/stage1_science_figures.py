"""Four scientific figures for the Stage 1 reference-planning experiment."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.colors import TwoSlopeNorm
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.stage1_media import use_style
from v6_mujoco.dual_opt_capture.evaluate import load_json
from v6_mujoco.dual_opt_capture.stage1 import FULL, METHODS, SCENES, SHORT
from v6_mujoco.dual_opt_capture.stage1_plan import BOUNDS, LABELS, OUTPUT
from v6_mujoco.dual_opt_capture.plan import wrap_angle

STEMS = (
    "fig1_sensitivity_and_search_space", "fig2_p0_p3_bar_and_pareto",
    "fig3_trajectory_and_shape_comparison", "fig4_post_capture_detumbling_linkage",
)
COLORS = dict(zip(METHODS, ("#4d5664", "#008761", "#0072B2", "#D55E00", "#8f63a6")))
DASHES = dict(zip(METHODS, ("--", ":", "-.", "-", (0, (5, 2, 1, 2)))))
DISPLAY = dict(zip(METHODS, ("P0", "P1", "P2", "P3", "P3 no post")))
OBJECTIVE_KEYS = ("B_norm", "L_norm", "C_norm", "E_norm")
BRIEF_SCENES = dict(zip(SCENES, ("S1  Nominal", "S2  Skew-axis", "S3  Faster tumble")))
METRIC_TABLE = (
    ("Base rate RMS / mrad s⁻¹", "B_omega_rad_s", 1e3),
    ("Base angle / mrad", "B_R_rad", 1e3),
    ("Left peak load / 1", "L_left", 1.),
    ("Right peak load / 1", "L_right", 1.),
    ("Left impulse / mN s", "C_left_Ns", 1e3),
    ("Right impulse / mN s", "C_right_Ns", 1e3),
    ("Energy integral / mJ s", "E_integral_Js", 1e3),
)


def save(fig, stem, target):
    for suffix in (".png", ".pdf"):
        metadata = {"CreationDate": None, "ModDate": None} if suffix == ".pdf" else None
        fig.savefig(target / (stem + suffix), dpi=260, metadata=metadata)
    plt.close(fig)


def sensitivity(probe, target):
    fig, (domain, changes) = plt.subplots(1, 2, figsize=(10.8, 5.2), layout="constrained",
                                          gridspec_kw={"width_ratios": [1.35, 1.]})
    bounds = np.asarray(BOUNDS)
    for axis, name in enumerate(LABELS):
        lo, hi = bounds[axis]
        yy = len(LABELS) - 1 - axis
        domain.hlines(yy, -1, 1, color="#c7d0da", lw=7, zorder=1)
        domain.text(-1.05, yy, f"{lo:g}", ha="right", va="center")
        domain.text(1.05, yy, f"{hi:g}", ha="left", va="center")
        for row in [r for r in probe["probes"] if r["variable"] == name]:
            x = 2 * (row["z"][axis] - lo) / (hi - lo) - 1
            status = row["status"] == SHORT
            domain.scatter(x, yy, color="#0072B2" if status else "#D55E00",
                           marker="o" if status else "x", s=38, zorder=3)
            if row["objective"]:
                domain.text(x, yy + .16, f"{row['objective']['J_co']:.3f}", ha="center", va="bottom", fontsize=8)
    domain.set_yticks(np.arange(len(LABELS)), tuple(reversed(("T ref (s)", "Time offset (s)", "a left (rad)",
                                                             "b left (rad)", "a right (rad)", "b right (rad)"))))
    domain.set(xlim=(-1.48, 1.45), ylim=(-.45, 5.62), xlabel="Fraction of frozen variable interval")
    tick = np.linspace(-1., 1., 5)
    domain.set_xticks(tick, ["0%", "25%", "50%", "75%", "100%"], fontsize=9)
    domain.legend(handles=[Line2D([], [], color="#0072B2", marker="o", lw=0, label="Short feasible"),
                           Line2D([], [], color="#D55E00", marker="x", lw=0, label="Failed or excluded")],
                  loc="upper center", bbox_to_anchor=(.5, -.12), ncols=2, frameon=False, fontsize=8)
    domain.set_title("Frozen search intervals and observed cost")

    base = probe["baseline"]["objective"]
    ratios = np.array([[row["objective"][key] / base[key] if row["objective"] else np.nan
                        for key in OBJECTIVE_KEYS] for row in probe["probes"]])
    log = np.log2(np.clip(ratios, .0625, 16.))
    cmap = matplotlib.colormaps["BrBG_r"].with_extremes(bad="#e8ecf1")
    picture = changes.imshow(log, cmap=cmap, norm=TwoSlopeNorm(vmin=-3.5, vcenter=0., vmax=3.5), aspect="auto")
    for (i, j), value in np.ndenumerate(ratios):
        changes.text(j, i, f"{value:.2f}×" if np.isfinite(value) else "—",
                     ha="center", va="center", fontsize=8, color="white" if abs(log[i, j]) > 2.6 else "#202a38")
    changes.set_yticks(range(len(ratios)), [f"{r['variable']} {'+' if r['direction'] > 0 else '−'}"
                                            for r in probe["probes"]], fontsize=8)
    changes.set_xticks(range(4), ("Base B", "Load L", "Impulse C", "Energy E"), fontsize=8)
    changes.set_title("Normalized terms relative to S1 P0")
    bar = fig.colorbar(picture, ax=changes, fraction=.045, pad=.04)
    bar.set_ticks([-3., -2., -1., 0., 1., 2., 3.], labels=["⅛×", "¼×", "½×", "1×", "2×", "4×", "8×"])
    save(fig, STEMS[0], target)


def tradeoff_points(rows, status):
    return np.array([(r["objective"]["J_pre"], 1e3 * r["stage1_metrics"]["raw"]["E_integral_Js"])
                     for r in rows if r["status"] == status],
                    dtype=float).reshape(-1, 2)


def frontier(points):
    chosen, best_energy = [], np.inf
    for x, energy in sorted(points, key=lambda value: (value[0], value[1])):
        if energy < best_energy:
            chosen.append((x, energy))
            best_energy = energy
    return np.array(chosen).reshape(-1, 2)


def comparison(results, target):
    fig, axes = plt.subplots(3, 3, figsize=(15.1, 10.8), layout="constrained",
                             gridspec_kw={"height_ratios": [1.0, 1.05, .87]})
    ymax = max(row["objective"]["J_co"] for result in results.values() for row in result["methods"].values() if row)
    for col, (name, result) in enumerate(results.items()):
        bars, plane, data = axes[:, col]
        methods = result["methods"]
        for i, method in enumerate(METHODS):
            row = methods[method]
            if row:
                value = row["objective"]["J_co"]
                bars.bar(i, value, width=.65, color=COLORS[method])
                bars.text(i, value + .025 * ymax, f"{value:.3f}", ha="center", fontsize=8)
            else:
                bars.text(i, .04 * ymax, "No full\nsolution", ha="center", fontsize=7)
        bars.set_title(BRIEF_SCENES[name])
        bars.set_xticks(range(5), [DISPLAY[m] for m in METHODS], fontsize=8)
        bars.set(xlim=(-.55, 4.55), ylim=(0., ymax * 1.16), ylabel="Joint objective")
        bars.grid(axis="y", alpha=.24)

        for key, status, color, marker, ls in (
            ("short", SHORT, "#8da2bb", ".", "--"), ("full", FULL, "#28394d", "o", "-"),
        ):
            points = tradeoff_points(result["same_pool"][key], status)
            plane.scatter(*points.T, color=color, marker=marker, s=21 if key == "full" else 12,
                          alpha=.87 if key == "full" else .53, linewidth=.6)
            f = frontier(points)
            if len(f):
                plane.plot(*f.T, color=color, ls=ls, lw=1.1, marker=marker, ms=3.8,
                           label="Full feasible front" if key == "full" else "Short feasible front")
        for method in ("P3", "P3_no_post"):
            row = methods[method]
            if row:
                x, y = tradeoff_points([row], FULL)[0]
                plane.scatter(x, y, facecolors="none", edgecolors=COLORS[method], s=125 if method == "P3" else 62,
                              marker="o" if method == "P3" else "s", linewidth=1.4, zorder=4)
        plane.set(xscale="log", xlabel="Pre-capture objective (log scale)", ylabel="Post-lock energy integral (mJ s)")
        plane.grid(alpha=.2)
        if col == 0:
            handles, labels = plane.get_legend_handles_labels()
            for method, marker in (("P3", "o"), ("P3_no_post", "s")):
                handles.append(Line2D([0], [0], ls="", marker=marker, mfc="none", mec=COLORS[method], mew=1.3))
                labels.append(DISPLAY[method])
            plane.legend(handles, labels, frameon=False, fontsize=7, ncols=2)

        data.axis("off")
        row_labels = ["Pre-capture objective", *[label for label, _, _ in METRIC_TABLE], "P3 vs best single"]
        raw_cells = [[f"{methods[m]['objective']['J_pre']:.3f}" if methods[m] else "—" for m in METHODS]]
        raw_cells += [[f"{methods[m]['stage1_metrics']['raw'][metric] * factor:.3g}" if methods[m] else "—"
                       for m in METHODS] for _, metric, factor in METRIC_TABLE]
        p1, p2, p3 = [methods[name] for name in ("P1", "P2", "P3")]
        gain = None
        if p1 and p2 and p3:
            best_single = min(p1["objective"]["J_co"], p2["objective"]["J_co"])
            if best_single > 0.:
                gain = 1. - p3["objective"]["J_co"] / best_single
        raw_cells.append(["", "", "", "—" if gain is None else f"{gain:.2%}", ""])
        widths = [.28, .136, .136, .136, .136, .176]
        table = data.table(cellText=[[label, *values] for label, values in zip(row_labels, raw_cells)],
                           colLabels=["Metric", *[DISPLAY[m] for m in METHODS]], cellLoc="center",
                           colWidths=widths, loc="center", bbox=(0., .0, 1., 1.))
        table.auto_set_font_size(False)
        table.set_fontsize(7.7)
        for (row, column), cell in table.get_celld().items():
            cell.set_linewidth(.25)
            cell.set_edgecolor("#d5dce5")
            if row == 0:
                cell.set_facecolor("#ecf1f7")
                cell.set_text_props(weight="bold")
            elif column == 0:
                cell.set_text_props(ha="left", fontsize=7.1)
    save(fig, STEMS[1], target)


def trajectories(result, target, base_indices):
    methods = tuple(m for m in METHODS[:-1] if result["methods"][m] is not None)
    trials = {m: load_trial(OUTPUT / result["methods"][m]["result"]) for m in methods}
    fig, axes = plt.subplots(6, 2, figsize=(12.5, 13.7), layout="constrained")
    for ax, title in zip(axes.flat, (
        "Left geometry angle", "Right geometry angle", "Base attitude", "Base angular speed",
        "Left contact normal", "Right contact normal", "Left engineering load", "Right engineering load",
        "Left interface events", "Right interface events", "Pre-lock normal impulse", "Target-side angular impulse",
    )):
        ax.set_title(title, loc="left", fontsize=10)
        ax.grid(axis="y", alpha=.25)
    for index, (method, (row, _, _, trace)) in enumerate(trials.items()):
        t = trace["time_s"]
        valid = t <= 6. + 1.e-9
        time = t[valid]
        actual = trace["arm_shape_angle_actual_rad"][valid]
        reference = trace["arm_shape_reference_rad"][valid]
        base_q = trace["qpos"][valid][:, np.asarray(base_indices)[[4, 5, 6, 3]]]
        attitude = Rotation.from_quat(base_q)
        color, style = COLORS[method], DASHES[method]
        b_rate = np.rad2deg(np.linalg.norm(trace["twist_B_W"][valid, 3:], axis=1))
        b_angle = np.rad2deg((attitude[0].inv() * attitude).magnitude())
        axes[1, 0].plot(time, b_angle, color=color, ls=style, lw=1.25)
        axes[1, 1].plot(time, b_rate, color=color, ls=style, lw=1.25)
        for arm in range(2):
            axes[0, arm].plot(time, wrap_angle(actual[:, arm] - actual[0, arm]), color=color, lw=1.35)
            axes[0, arm].plot(time, wrap_angle(reference[:, arm] - actual[0, arm]), color=color, ls="--", lw=.95)
            axes[2, arm].plot(time, trace["contact_normal_N"][valid, arm], color=color, ls=style, lw=1.2)
            rho = np.column_stack((trace["rho_left"][valid, arm], trace["rho_ports"][valid, arm])).ravel()
            axes[3, arm].plot(np.repeat(time, 2), rho, color=color, ls=style, lw=1.2)
            e = row["events"][arm]
            axes[4, arm].hlines(index, e["first_contact_s"], e["actual_latch_s"], color=color, lw=1.1)
            axes[4, arm].scatter([e["first_contact_s"]], [index], color=color, marker="o", s=22)
            axes[4, arm].scatter([e["actual_latch_s"]], [index], color=color, marker="D", s=28)
        stats = row["stage1_metrics"]
        offset = .18 * (index - (len(methods) - 1) / 2)
        axes[5, 0].bar(np.arange(2) + offset, [1e3 * stats["raw"][key] for key in ("C_left_Ns", "C_right_Ns")],
                       width=.16, color=color)
        impulse = stats["angular_impulse"]
        norm = [np.sqrt(v) * 1e3 for v in (*impulse["by_port_squared_Nms2"], impulse["net_squared_Nms2"])]
        axes[5, 1].bar(np.arange(3) + offset, norm, width=.16, color=color)
    for ax in axes[:4].flat:
        ax.set_xlim(0., 6.)
    for ax in axes[3]:
        ax.set_xlabel("Task time (s)")
    event_times = [event[field] for trial in trials.values() for event in trial[0]['events']
                   for field in ('first_contact_s', 'actual_latch_s')]
    limits = min(event_times) - .025, max(event_times) + .025
    for ax in axes[4]:
        ax.set(xlim=limits, xlabel="Task time (s)", yticks=np.arange(len(methods)), yticklabels=methods)
        ax.legend(handles=[Line2D([], [], c="#424650", ls="", marker="o", label="Touch"),
                           Line2D([], [], c="#424650", ls="", marker="D", label="Lock")],
                  frameon=False, fontsize=8, ncols=2)
    for row, labels in enumerate((
        ("Offset (rad)", "Offset (rad)"), ("Angle (deg)", "Angular speed (deg/s)"),
        ("Force (N)", "Force (N)"), ("Load utilization", "Load utilization"),
    )):
        for ax, label in zip(axes[row], labels):
            ax.set_ylabel(label)
    axes[5, 0].set(xticks=[0, 1], xticklabels=["Left", "Right"], ylabel="Normal impulse (mN s)")
    axes[5, 1].set(xticks=[0, 1, 2], xticklabels=["Left", "Right", "Net"], ylabel="Norm (mN m s)")
    legend = [Line2D([0], [0], lw=1.4, ls=DASHES[m], color=COLORS[m], label=m) for m in methods]
    fig.legend(handles=legend + [Line2D([], [], color="#445163", lw=1.2, ls="--", label="Shape reference (row 1)")],
               loc="outside upper center", frameon=False, ncols=5)
    save(fig, STEMS[2], target)


def detumbling(results, target):
    methods = ("P0", "P3_no_post", "P3")
    fig, axes = plt.subplots(len(results), 3, figsize=(14.2, 3.38 * len(results)), squeeze=False,
                             layout="constrained", gridspec_kw={"width_ratios": [1., 1.08, 1.]})
    for index, (name, result) in enumerate(results.items()):
        decay, summary, momentum = axes[index]
        cells = []
        for method in methods:
            row = result["methods"][method]
            if row is None:
                cells.append(["—"] * 4)
                continue
            result_data, _, _, trace = load_trial(OUTPUT / row["result"])
            second = result_data["qualification"]["latches"][-1]["time_s"]
            time = trace["time_s"]
            post = time >= second - 1.e-9
            color, style = COLORS[method], DASHES[method]
            decay.plot(time[post] - second, 1e3 * trace["K_relative_J"][post], color=color, ls=style, lw=1.25)
            h = trace["H_C_W"]
            momentum.plot(time, 1e9 * np.linalg.norm(h - h[0], axis=1), color=color, ls=style, lw=1.15)
            stats = row["stage1_metrics"]
            values = (1e3 * stats["E_at_lock2_J"], 1e3 * stats["raw"]["E_integral_Js"],
                      stats["stable_after_lock2_s"], stats["stable_from_start_s"])
            cells.append([f"{value:.4g}" if value is not None else "—" for value in values])
        decay.axvline(2., color="#596473", ls=":", lw=1.1)
        decay.set(xlabel="Time after second lock (s)", ylabel="Relative energy (mJ)")
        decay.set_title(BRIEF_SCENES[name], loc="left")
        decay.set_yscale("symlog", linthresh=1.e-4)
        decay.set_ylim(bottom=0.)
        momentum.set(xlabel="Task time (s)", ylabel="Angular momentum drift (nN m s)")
        decay.grid(axis="y", alpha=.25)
        momentum.grid(axis="y", alpha=.25)
        summary.axis("off")
        labels = ("Method", "Energy at lock\n(mJ)", "First 2 s integral\n(mJ s)",
                  "Lock to stable\n(s)", "Start to stable\n(s)")
        content = [[DISPLAY[m], *values] for m, values in zip(methods, cells)]
        table = summary.table(cellText=content, colLabels=labels, cellLoc="center",
                              colWidths=(.20, .19, .23, .19, .19), bbox=(.01, .33, .98, .44))
        table.auto_set_font_size(False)
        table.set_fontsize(8.4)
        for (r, c), cell in table.get_celld().items():
            cell.set_linewidth(.4)
            cell.set_edgecolor("#d5dce5")
            if r == 0:
                cell.set_facecolor("#ecf1f7")
            elif c == 0:
                cell.set_text_props(color=COLORS[methods[r - 1]], weight="bold")
        co, pre = (result["methods"][m] for m in ("P3", "P3_no_post"))
        if co and pre and co["id"] == pre["id"]:
            summary.text(.5, .24, "Both objectives selected the same trajectory", ha="center", fontsize=8.5)
    fig.legend(handles=[Line2D([0], [0], color=COLORS[m], ls=DASHES[m], lw=1.3, label=DISPLAY[m])
                        for m in methods], loc="outside upper center", ncols=3, frameon=False)
    save(fig, STEMS[3], target)


def render_science():
    use_style()
    target = OUTPUT / "figures"
    target.mkdir(exist_ok=True, parents=True)
    results = load_json(OUTPUT / "comparison_p0_p3.json")
    contract = load_json(OUTPUT / "contract.json")
    sensitivity(load_json(OUTPUT / "sensitivity_probe.json"), target)
    comparison(results, target)
    specimen = next((name for name in SCENES if name in results and results[name]["methods"]["P3"]), None)
    if specimen:
        trajectories(results[specimen], target, contract["numerical_scene"]["base_qpos_indices"])
    detumbling(results, target)
    return specimen


if __name__ == "__main__":
    print("Trajectory comparison scene", render_science())
