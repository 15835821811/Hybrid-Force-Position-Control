"""Build publication figures from independently qualified physical journals."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_capture_planning.readback import load_run
from v6_mujoco.dual_opt_capture import evaluate as physical


COLORS = {"P0": "#292c33", "P1": "#0072b2", "P2": "#e69f00", "P3": "#a35389", "P4": "#007a5c"}
PORT_STYLES = ("-", "--")
METHODS = tuple(COLORS)

plt.rcParams.update({
    "font.size": 10, "font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
    "axes.labelsize": 10, "axes.titlesize": 10, "axes.spines.top": False, "axes.spines.right": False,
    "xtick.labelsize": 9, "ytick.labelsize": 9, "legend.fontsize": 8.5,
    "figure.dpi": 120, "savefig.dpi": 300, "savefig.bbox": "tight", "pdf.fonttype": 42,
    "mathtext.fontset": "stix",
})


def save(fig, figures, name):
    for extension in ("pdf", "png"):
        fig.savefig(figures / f"{name}.{extension}", facecolor="white")
    plt.close(fig)


def finish(ax, xlabel, ylabel, title):
    ax.set(xlabel=xlabel, ylabel=ylabel, title=title)
    ax.grid(axis="y", linewidth=.45, color="#d4d9de", alpha=.55)
    ax.set_axisbelow(True)


def trajectory_figures(study, nominal, figures):
    f1, plots = plt.subplots(2, 2, figsize=(7.1, 5.25), layout="constrained")
    pose, shape, base, motion = plots.ravel()
    f2, plots = plt.subplots(2, 2, figsize=(7.1, 5.25), layout="constrained")
    forces, loads, energy, speed = plots.ravel()
    for method in ("P0", "P4"):
        record = nominal["verification"][method]
        result, _, _, trace = load_run(study / "runs" / record["id"])
        t = trace["time_s"]
        second = result["qualification"]["latches"][-1]["time_s"]
        color = COLORS[method]
        common = t <= 6.
        post = t >= second - 1.e-9
        before = t <= second + .50
        zoom = before & (t >= second - .55)
        base_omega = np.linalg.norm(trace["twist_B_W"][:, 3:], axis=1)
        joints = np.max(abs(trace["joint_dq_rad_s"]), axis=1)
        for port, ls in enumerate(PORT_STYLES):
            error = 1000.*trace["capture_si"][common, port, 0]
            pose.plot(t[common], np.maximum(error, 1.e-7), ls, color=color, linewidth=1.)
            angles = trace["arm_shape_angle_actual_rad"][:, port]
            offset = np.arctan2(np.sin(angles-angles[0]), np.cos(angles-angles[0]))
            shape.plot(t[common], 1000.*offset[common], ls, color=color, linewidth=1.)
            forces.plot(t[zoom]-second, trace["contact_normal_N"][zoom, port],
                        ls, color=color, linewidth=1.)
            rho = np.maximum(trace["rho_left"][:, port], trace["rho_ports"][:, port])
            loads.plot(t[zoom]-second, rho[zoom], ls, color=color, linewidth=1.)
        base.plot(t[common], base_omega[common], color=color, linewidth=1.1)
        motion.plot(t[common], joints[common], color=color, linewidth=1.1)
        energy.plot(t[post]-second, np.maximum(trace["K_relative_J"][post]*1.e3, 1.e-13),
                    color=color, linewidth=1.1)
        inertial = np.linalg.norm(trace["twist_T_W"][:, 3:], axis=1)
        corotating = np.linalg.norm(trace["corotation_T_residual_W"], axis=1)
        speed.plot(t[post]-second, np.maximum(inertial[post], 1.e-10), "-", color=color, linewidth=1.)
        speed.plot(t[post]-second, np.maximum(corotating[post], 1.e-10), "--", color=color, linewidth=1.)
    pose.set_yscale("log")
    energy.set_yscale("log")
    speed.set_yscale("log")
    labels1 = [
        (pose, "Task time (s)", "Position error (mm)", "(a) Tool–target separation"),
        (shape, "Task time (s)", "Arm shape from home (mrad)", "(b) Geometric arm shape"),
        (base, "Task time (s)", "Angular speed (rad/s)", "(c) Base motion"),
        (motion, "Task time (s)", "Peak across joints (rad/s)", "(d) Joint motion"),
    ]
    labels2 = [
        (forces, "Time from double lock (s)", "Normal contact force (N)", "(a) Finite contact"),
        (loads, "Time from double lock (s)", "Load utilization", "(b) Interface load"),
        (energy, "Time from double lock (s)", "Relative kinetic energy (mJ)", "(c) Internal energy"),
        (speed, "Time from double lock (s)", "Angular speed (rad/s)", "(d) Target angular motion"),
    ]
    for item in labels1 + labels2:
        finish(*item)
    methods = [Line2D([0], [0], color=COLORS[m], label=m) for m in ("P0", "P4")]
    ports = [Line2D([0], [0], color="#6c6e72", ls=ls, label=label)
             for ls, label in zip(PORT_STYLES, ("Left port", "Right port"))]
    shape.legend(handles=methods+ports, loc="best", ncol=2, frameon=False)
    loads.legend(handles=methods+ports, loc="upper right", ncol=2, frameon=False)
    speed.set_xlim(0., 10.)
    speed.legend(handles=[
        Line2D([0], [0], color="#6c6e72", label="Inertial"),
        Line2D([0], [0], color="#6c6e72", ls="--", label="Relative to co-rotation"),
    ], loc="upper right", frameon=False)
    for ax in (forces, loads):
        ax.axvline(0, color="#777d83", linewidth=.7, linestyle=":")
    save(f1, figures, "nominal_kinematics")
    save(f2, figures, "nominal_contact_and_detumbling")


def impulse_samples(study, records, anchor):
    points = []
    for record in records:
        folder = anchor if record["role"] == "reference-equivalence" else study / "runs" / record["id"]
        data = physical.load_json(folder / "analysis.json")
        if not data.get("observed"):
            continue
        for event in data["observed"]["impact"]["predictions"]:
            for i, port in enumerate(event["ports"]):
                points.append(dict(
                    id=record["id"], port=port, qualified=record["qualified"],
                    prior_welds=len(event["prior_weld_ports"]),
                    predicted=event["normal_impulse_Ns"][i],
                    actual_10ms=event["measured_normal_impulse_first_10ms_Ns"][i],
                    actual_to_lock=event["measured_normal_impulse_to_lock_Ns"][i],
                    duration_10ms=event["actual_window_s"][i],
                    actual_direction_mass=event["direction_mass_kg"][i],
                    free_direction_mass=event["free_direction_mass_kg"][i],
                ))
    return points


def front_figures(study, nominal, anchor, figures, certified):
    fig, axes = plt.subplots(1, 2, figsize=(7.1, 3.35), layout="constrained")
    fit, tradeoff = axes
    samples = impulse_samples(study, nominal["candidates"], anchor)
    for mode, color, marker, label in ((0, "#0072b2", "o", "Free"), (1, "#d55e00", "^", "One weld active")):
        part = [r for r in samples if r["prior_welds"] == mode and r["duration_10ms"] >= .009999]
        if not part:
            continue
        x = np.asarray([r["predicted"] for r in part])*1000.
        y = np.asarray([r["actual_10ms"] for r in part])*1000.
        fit.scatter(x, y, color=color, marker=marker, alpha=.62, s=18, edgecolors="none", label=label)
    bound = max(*fit.get_xlim(), *fit.get_ylim())
    fit.plot([0, bound], [0, bound], ":", linewidth=.8, color="#5f6268")
    fit.set(xlim=(-.025*bound, bound), ylim=(-.025*bound, bound))
    fit.legend(loc="upper left", frameon=False)

    def xy(rows):
        metrics = [row["physical_metrics"] for row in rows]
        return ([1000.*sum(p["impulse"]) for p in metrics],
                [1000.*p["post_energy"] for p in metrics])

    candidates = [row for row in nominal["candidates"] if row["qualified"]]
    tradeoff.scatter(*xy(candidates), s=22, color="#b1bac3", label="Qualified candidates")
    certified_ids = set(certified["shared_replay_certified_pareto"])
    proved = [row for row in candidates if row["id"] in certified_ids]
    tradeoff.scatter(*xy(proved), s=30, facecolors="none", edgecolors="#4d6175",
                     label="Replay-certified front")
    tradeoff.scatter(*xy([nominal["verification"]["P0"]]), marker="D", s=38, zorder=5,
                     color=COLORS["P0"], label="P0")
    tradeoff.scatter(*xy([certified["certified_representatives"]["P4"]]), marker="D", s=38, zorder=5,
                     color=COLORS["P4"], label="P4, certified")
    nominee = nominal["selected"]["P4"]
    if nominee["id"] not in certified_ids:
        tradeoff.scatter(*xy([nominee]), marker="x", s=42, zorder=5,
                         color="#bb4704", label="P4, replay failed")
    tradeoff.legend(loc="best", frameon=False)
    finish(fit, "Predicted impulse (mN·s)", "Measured 10 ms impulse (mN·s)", "(a) Initial contact impulse")
    finish(tradeoff, "Sum of pre-lock impulses (mN·s)", "Post-lock energy integral (mJ·s)",
           "(b) Measured trade-off")
    save(fig, figures, "impact_prediction_and_pareto")
    return samples


def validation_figures(validation, figures):
    cases = validation["cases"]
    pixels = np.array([[2 if rows[method]["qualified"] else int(rows[method]["captured"])
                        for method in METHODS] for rows in cases.values()])
    colors = ["#e7eaf0", "#f5c460", "#168367"]
    fig, ax = plt.subplots(figsize=(6.6, 6.6), layout="constrained")
    ax.imshow(pixels, aspect="auto", cmap=ListedColormap(colors),
              norm=BoundaryNorm([-.5, .5, 1.5, 2.5], len(colors)))
    readable = dict(spin_060="Spin 0.048 rad/s", spin_080="Spin 0.064 rad/s",
                    spin_120="Spin 0.096 rad/s", spin_165="Spin 0.132 rad/s",
                    spin_axis="Spin axis", position="Target position", attitude="Target attitude",
                    mass="Target mass", inertia="Target inertia", com="Target center of mass",
                    joint_home="Initial arm pose", port_layout="Asymmetric ports",
                    contact_time="Contact time constant", measurement_noise="Pose measurement noise",
                    delay2="Pure delay, 2 ms", delay10="Archived delay + noise, 10 ms")
    ax.set(xticks=np.arange(len(METHODS)), xticklabels=METHODS, yticks=np.arange(len(cases)),
           yticklabels=[readable.get(case, case.replace("_", " ").capitalize()) for case in cases],
           title="Reference selections before the independent replay audit")
    ax.tick_params(length=0)
    ax.set_xticks(np.arange(len(METHODS)+1)-.5, minor=True)
    ax.set_yticks(np.arange(len(cases)+1)-.5, minor=True)
    ax.grid(which="minor", color="white", linewidth=.8)
    ax.tick_params(which="minor", length=0)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.legend(handles=[Patch(facecolor=color, label=label) for color, label in
                       zip(colors, ("Capture failed", "Capture only", "Complete"))],
              loc="upper center", bbox_to_anchor=(.5, -0.075), frameon=False, ncol=3)
    save(fig, figures, "heldout_task_feasibility")


def boundary_figures(study, nominal, validation, figures):
    scope = physical.load_json(study / "boundaries/validation.json")["cases"]
    panels = [
        (["spin_060", "spin_080", "nominal", "spin_120", "spin_165",
          "boundary_spin_200", "boundary_spin_275", "boundary_spin_400"],
         ["0.048", "0.064", "0.080", "0.096", "0.132", "0.160", "0.220", "0.320"],
         "Initial target spin (rad/s)", "(a) Spin at zero delay"),
        (["nominal", "delay2", *[f"boundary_delay_{ms:02d}" for ms in (4, 6, 8, 10, 14)]],
         ["0", "2", "4", "6", "8", "10", "14"], "Pure perception delay (ms)",
         "(b) Delay at nominal spin"),
    ]
    colors = ["#e7eaf0", "#f5c460", "#168367"]
    fig, axes = plt.subplots(1, 2, figsize=(7.30, 2.8), layout="constrained")
    cases = {**validation["cases"], **scope, "nominal": nominal["verification"]}
    for ax, (keys, ticks, xlabel, title) in zip(axes, panels):
        pixels = np.array([[2 if cases[name][m]["qualified"] else int(cases[name][m]["captured"])
                            for name in keys] for m in METHODS])
        ax.imshow(pixels, aspect="auto", cmap=ListedColormap(colors),
                  norm=BoundaryNorm([-.5, .5, 1.5, 2.5], len(colors)))
        ax.set(xticks=np.arange(len(keys)), xticklabels=ticks,
               yticks=np.arange(len(METHODS)), yticklabels=METHODS, xlabel=xlabel, title=title)
        ax.tick_params(length=0)
        ax.tick_params(axis="x", labelrotation=30)
        ax.set_xticks(np.arange(len(keys)+1)-.5, minor=True)
        ax.set_yticks(np.arange(len(METHODS)+1)-.5, minor=True)
        ax.grid(which="minor", color="white", linewidth=.75)
        ax.tick_params(which="minor", length=0)
        for spine in ax.spines.values():
            spine.set_visible(False)
    axes[0].legend(handles=[Patch(facecolor=color, label=label) for color, label in
                            zip(colors, ("Capture failed", "Capture only", "Complete"))],
                   loc="upper left", bbox_to_anchor=(0, -.31), frameon=False, ncol=3)
    save(fig, figures, "spin_and_delay_boundaries")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    parser.add_argument("--reference-check", type=Path, default=OUTPUT / "reference_regression")
    options = parser.parse_args()
    study = options.study
    nominal = physical.load_json(study / "nominal.json")
    figures = study / "figures"
    figures.mkdir(exist_ok=True)
    certified = physical.load_json(study / "certified_nominal.json")
    qualified_method = certified["validation_reference_transfer"]["P4"]
    plotted = dict(nominal, verification=dict(nominal["verification"],
                    P4=nominal["verification"][qualified_method]))
    trajectory_figures(study, plotted, figures)
    samples = front_figures(study, nominal, options.reference_check, figures, certified)
    heldout = study / "heldout"
    if (heldout / "validation.json").is_file():
        validation = physical.load_json(heldout / "validation.json")
        panel = {entry["id"]: entry for rows in validation["cases"].values() for entry in rows.values()}
        independent = impulse_samples(heldout, panel.values(), options.reference_check)
        validation_figures(validation, figures)
        if (study / "boundaries/validation.json").is_file():
            boundary_figures(study, nominal, validation, figures)
    else:
        independent = []
    physical.write_atomic(figures / "impulse_samples.json", dict(nominal=samples, heldout=independent))


if __name__ == "__main__":
    main()
