"""Five publication figures derived from the frozen Stage 2 receipts."""

import argparse
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

from tools.stage2_media import guides, save_pair, use_style
from v6_mujoco.dual_robust_capture.inertial import target_parameters
from v6_mujoco.dual_robust_capture.run import load_run
from v6_mujoco.dual_robust_capture.scenes import baseline
from v6_mujoco.symmetric_dual.contract import ACTUAL_LOAD, CAPTURE_LIMITS, PREDICTED_LOAD


COLORS = dict(R0="#3f4b5a", R1="#0072B2", R2="#00855E", R3="#D55E00")
STYLES = dict(R0="--", R1=":", R2="-.", R3="-")


def source(root, label, method):
    return load_run(root / "formal" / f"{label}_{method}" / "result.json")


def confirm_ticks(trace, arm):
    clean = trace["precontact"][:, arm] & (trace["contact_normal_N"][:, arm] > 0.) & (
        trace["contact_normal_N"][:, arm] <= 2.) & (trace["rho_left"][:, arm] <= ACTUAL_LOAD) & np.all(
            trace["capture_si"][:, arm] <= CAPTURE_LIMITS, axis=1)
    consecutive = np.zeros(len(clean), dtype=int)
    for i in range(1, len(clean)):
        if clean[i]:
            consecutive[i] = consecutive[i - 1] + 1
    return consecutive


def figure_delay(root, directory, rows):
    methods = ("R0", "R1", "R3")
    fig, axes = plt.subplots(3, 3, figsize=(12.2, 9.0), layout="constrained")
    trials = [source(root, "T03", method) for method in methods]
    for method, (result, _, _, t) in zip(methods, trials):
        latches = result["qualification"]["latches"]
        stop = min(t["time_s"][-1], latches[-1]["time_s"] + .02 if latches else 6.)
        keep = (t["time_s"] >= 3.56) & (t["time_s"] <= stop)
        x = t["time_s"][keep]
        style = dict(color=COLORS[method], ls=STYLES[method], lw=1.05, label=method)
        guards = ((axes[0, 0], 0, 1e3, "Max TCP position error (mm)"),
                  (axes[0, 1], 1, 180./np.pi, "Max TCP attitude error (deg)"),
                  (axes[0, 2], 2, 1e3, "Max relative linear speed (mm/s)"),
                  (axes[1, 0], 3, 180./np.pi, "Max relative angular rate (deg/s)"))
        for ax, field, factor, label in guards:
            ax.semilogy(x, np.maximum(1e-7, factor*t["capture_si"][keep, :, field].max(axis=1)), **style)
            ax.set_ylabel(label)
            ax.set_xlabel("T03 task time (s)")
        axes[1, 1].plot(x, confirm_ticks(t, 0)[keep], **style)
        cases = [rows[case, method] for case in ("T00", "T01", "T02", "T03")]
        delays = [row["planned_pose_delay_ms"] for row in cases]
        e = [row["estimator"] for row in cases]
        axes[1, 2].plot(delays, [x["position_RMS_mm"] for x in e], marker="o", **style)
        axes[2, 0].plot(delays, [x["velocity_RMS_mm_s"] for x in e], marker="o", **style)
        axes[2, 1].plot(delays, [x["omega_RMS_deg_s"] for x in e], marker="o", **style)
    for ax, field, factor, _ in guards:
        ax.axhline(factor*CAPTURE_LIMITS[field], color="#888888", lw=.7)
    axes[1, 1].axhline(21, color="#888888", lw=.7)
    axes[1, 1].set_xlabel("T03 task time (s)")
    axes[1, 1].set_ylabel("Consecutive true gate ticks, left")
    matrix = [[outcome(rows[case, method]) for method in methods] for case in ("T00", "T01", "T02", "T03", "T04")]
    status_matrix(axes[2, 2], matrix, methods, ("0 ms", "5 ms", "10 ms", "20 ms", "10/10 ms"))
    axes[2, 2].set_title("Pose delay and dual-channel delay", loc="left")
    axes[2, 2].legend(handles=[Patch(facecolor=STATUS_COLORS[index], label=STATUS_LABELS[index])
                              for index in sorted(set(np.ravel(matrix)))],
                      fontsize=8, frameon=False, loc="upper right", bbox_to_anchor=(1, -.04))
    axes[0, 0].legend(frameon=False)
    for ax, label in zip((axes[1, 2], *axes[2, :2]),
                         ("Position RMS (mm)", "Velocity RMS (mm/s)", "Angular rate RMS (deg/s)")):
        ax.set_xlabel("Configured pose delay (ms)")
        ax.set_ylabel(label)
    save_pair(fig, directory, "fig1_delay_robust_capture")


def figure_compliance(root, directory, rows):
    fig, axes = plt.subplots(4, 2, figsize=(10.5, 9.0), sharex=False, layout="constrained")
    for col, case in enumerate(("T05", "T06")):
        base, _, _, a = source(root, case, "R0")
        robust, _, _, b = source(root, case, "R1")
        i = 0
        events = robust["qualification"]["latches"]
        moment = robust["events"][i]["first_contact_s"]
        moment = 3.95 if moment is None else moment
        lo = max(3.76, moment - .045)
        hi = min(b["time_s"][-1], (events[-1]["time_s"] + .07) if len(events) == 2 else 5.90)
        for t, method, record in ((a, "R0", base), (b, "R1", robust)):
            time = t["time_s"]
            own_lock = record["events"][i]["actual_latch_s"]
            limit = min(hi, own_lock + 1e-9) if own_lock is not None else hi
            visible = (time >= lo) & (time <= limit)
            q = t["contact_normal_N"][visible, i]
            axes[0, col].plot(time[visible], q, color=COLORS[method], ls=STYLES[method], lw=1.1,
                              label=f"{method} physical force")
        visible = (b["time_s"] >= lo) & (b["time_s"] <= hi)
        t = b["time_s"][visible]
        measured = b["sensor_normal_N"][visible, i]
        bound = b["stage2_force_bound_N"][visible, i]
        r1_lock = robust["events"][i]["actual_latch_s"]
        open_port = t <= r1_lock + 1e-9 if r1_lock is not None else np.ones(len(t), dtype=bool)
        axes[0, col].plot(t[open_port], measured[open_port], color="#8b5792", lw=.8, alpha=.7, label="R1 measured force")
        axes[0, col].fill_between(t[open_port], (measured - bound)[open_port], (measured + bound)[open_port],
                                 color="#8b5792", alpha=.14, lw=0, label="R1 force interval")
        axes[1, col].step(t, b["stage2_contact_state"][visible, i], where="post", color=COLORS["R1"], lw=1.1)
        axes[1, col].set_yticks([0, 1, 2, 3, 4, 5], ["Open", "Possible", "Confirmed", "Uncertain", "Lost", "Latched"])
        stage = axes[1, col].twinx()
        stage.plot(t, b["sync_normal_reference_N"][visible, i], color="#D55E00", lw=1., ls="--")
        stage.set_ylabel("Preload reference (N)")
        for ax in axes[:2, col]:
            guides(ax, robust, (lo, hi))
        axes[0, col].set_title(f"F{col + 1} measurement pressure, left port", loc="left")
        axes[0, col].set_ylabel("Normal force (N)")
        axes[1, col].set_xlabel("Task time (s)")
        values = [[rows[case, method]["contacts"][arm]["normal_impulse_Ns"] for arm in (0, 1)] for method in ("R0", "R1")]
        for n, method in enumerate(("R0", "R1")):
            axes[2, col].bar(np.arange(2) + .28*n, values[n], width=.24, color=COLORS[method], label=method)
            axes[3, col].bar(np.arange(2) + .28*n, rows[case, method]["peak_rho"], width=.24, color=COLORS[method])
        axes[2, col].set_xticks([.14, 1.14], ["Left", "Right"])
        axes[2, col].set_ylabel("Prelock normal impulse (N s)")
        axes[2, col].legend(frameon=False)
        axes[3, col].set_xticks([.14, 1.14], ["Left", "Right"])
        axes[3, col].set_ylabel("Peak true port utilization")
        axes[3, col].axhline(ACTUAL_LOAD, ls="--", lw=.65, color="#767676")
    axes[0, 0].legend(frameon=False, fontsize=8)
    save_pair(fig, directory, "fig2_uncertainty_aware_compliance")


def figure_identification(root, directory, case):
    result, cfg, _, trace = source(root, case, "R3")
    time = trace["time_s"]
    available = np.all(np.isfinite(trace["stage2_theta"]), axis=1)
    second = result["qualification"]["latches"][-1]["time_s"]
    t = time[available] - second
    theta = trace["stage2_theta"][available]
    sigma = trace["stage2_theta_sigma"][available]
    mass, center, inertia = map(np.array, zip(*(target_parameters(row) for row in theta)))
    fig, axes = plt.subplots(2, 3, figsize=(13., 7.), layout="constrained")
    ax = axes[0, 0]
    ax.plot(t, mass, color=COLORS["R3"], lw=1.05, label="Estimate")
    ax.fill_between(t, mass - sigma[:, 0], mass + sigma[:, 0], color=COLORS["R3"], alpha=.15, lw=0, label="Recorded radius")
    ax.axhline(20.*cfg["truth_mass_factor"], ls="--", color="#484848", lw=1., label="Offline truth")
    ax.set_ylabel("Mass (kg)")
    ax.legend(frameon=False)
    diag = np.diagonal(inertia, axis1=1, axis2=2)
    for i, (name, color) in enumerate(zip("XYZ", ("#0072B2", "#D55E00", "#00855E"))):
        for axis, data, radius, ref in (
            (axes[0, 1], 1e3*center[:, i], 1e3*sigma[:, 1+i]/mass, 1e3*cfg["truth_com_offset_m"][i]),
            (axes[0, 2], diag[:, i], sigma[:, 4+i], .3*cfg["truth_inertia_factor"][i]),
        ):
            axis.plot(t, data, label=name, lw=1., color=color)
            axis.fill_between(t, data - radius, data + radius, color=color, alpha=.10, lw=0)
            axis.axhline(ref, color=color, ls="--", lw=.65)
    axes[0, 1].set_ylabel("COM offset (mm)")
    axes[0, 2].set_ylabel("Centroidal I diagonal (kg m²)")
    axes[0, 1].legend(frameon=False, ncols=3)
    singular = trace["stage2_id_singular"][available]
    for i in range(singular.shape[1]):
        axes[1, 0].semilogy(t, np.where(singular[:, i] > 0., singular[:, i], np.nan), lw=.75, color=plt.cm.viridis(i/10))
    axes[1, 0].set_ylabel("Scaled regression singular values")
    axes[1, 1].step(t, trace["stage2_id_rank"][available], where="post", color=COLORS["R1"], lw=1.)
    axes[1, 1].set_ylim(-.2, 10.4)
    axes[1, 1].set_ylabel("Effective rank")
    residual = trace["stage2_id_residual"][available]
    for i, label in enumerate(("Before candidate update", "After accepted update")):
        axes[1, 2].semilogy(t, np.maximum(1e-6, residual[:, i]), lw=1., label=label, color=(COLORS["R0"], COLORS["R3"])[i])
    axes[1, 2].set_ylabel("Normalized impulse residual")
    axes[1, 2].legend(frameon=False, fontsize=8)
    for ax in axes.flat:
        ax.set_xlabel("Time from dual lock (s)")
        ax.grid(axis="y", alpha=.20, lw=.5)
    save_pair(fig, directory, "fig3_inertial_estimation_and_observability")


def figure_detumbling(root, directory, case):
    fig, axes = plt.subplots(3, 3, figsize=(12.5, 8.7), layout="constrained")
    for method in ("R1", "R3"):
        r, _, _, t = source(root, case, method)
        time = t["time_s"]
        first = r["qualification"]["latches"][1]["time_s"]
        visible = time >= first - 1e-9
        index = np.flatnonzero(visible)[0]
        x = time[visible] - first
        rel_rate = np.linalg.norm(t["corotation_T_residual_W"][visible, -3:], axis=1)
        styles = dict(color=COLORS[method], ls=STYLES[method], lw=1.0, label=method)
        axes[0, 0].semilogy(x, np.maximum(1e-12, t["K_relative_J"][visible]), **styles)
        axes[0, 1].plot(x, np.rad2deg(rel_rate), **styles)
        rho = np.maximum(t["rho_left"][visible], t["rho_ports"][visible]).max(axis=1)
        axes[0, 2].plot(x, rho, **styles)
        if method == "R3":
            envelope = t["stage2_rho_envelope"][visible] + t["stage2_rho_margin"][visible]
            logged = np.all(np.isfinite(envelope), axis=1)
            axes[0, 2].plot(x[logged], envelope[logged].max(axis=1), color="#8b5792", ls=":", lw=.8,
                            label="R3 model envelope")
        axes[1, 0].plot(x, abs(t["joint_ddq_rad_s2"][visible]).max(axis=1), **styles)
        axes[1, 1].plot(x, abs(t["actuator_torque_nm"][visible]).max(axis=1), **styles)
        axes[1, 2].plot(x, 1e3*(t["K_total_J"][visible] - t["K_total_J"][index]), **styles)
        p = np.linalg.norm(t["P_W"][visible]-t["P_W"][index], axis=1)
        h = np.linalg.norm(t["H_C_W"][visible]-t["H_C_W"][index], axis=1)
        axes[2, 0].semilogy(x, np.maximum(1e-14, p), **styles)
        axes[2, 1].semilogy(x, np.maximum(1e-14, h), **styles)
        if method == "R3":
            axes[2, 2].step(x, t["stage2_fallback"][visible], where="post", **styles)
    labels = ("Relative kinetic energy (J)", "Target co-rotation error (deg/s)", "Peak port utilization",
              "Peak joint acceleration (rad/s²)", "Peak motor torque (N m)", "Total kinetic energy change (mJ)",
              "Linear momentum change (kg m/s)", "Angular momentum change (kg m²/s)", "R3 fallback code")
    axes[0, 2].axhline(PREDICTED_LOAD, color="#767676", ls="--", lw=.65, label="Prediction gate")
    axes[0, 2].axhline(ACTUAL_LOAD, color="#5d3434", ls="-.", lw=.65, label="True limit")
    axes[1, 0].axhline(4., color="#767676", ls="--", lw=.65)
    axes[2, 2].set_yticks([0, 1, 2, 3], ["Accepted", "Ramp down", "Projected", "Stop"])
    axes[0, 0].legend(frameon=False)
    axes[0, 2].legend(frameon=False, fontsize=8)
    for ax, label in zip(axes.flat, labels):
        ax.set_xlabel("Time from dual lock (s)")
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=.22, lw=.5)
    save_pair(fig, directory, "fig4_robust_closed_chain_detumbling")


STATUS_COLORS = ("#d9dfe6", "#be634e", "#e1bc5f", "#489888")
STATUS_LABELS = ("Pending", "No dual lock", "Dual lock, incomplete", "Full pass")


def outcome(row):
    if row["execution_status"] != "EXECUTED":
        return 0
    return 3 if row["full_pass"] else 2 if row["captured"] else 1


def status_matrix(ax, values, methods, labels):
    ax.imshow(values, aspect="auto", interpolation="none", cmap=ListedColormap(STATUS_COLORS), vmin=0, vmax=3)
    ax.set_xticks(range(len(methods)), methods)
    ax.set_yticks(range(len(labels)), labels)
    for spine in ax.spines.values():
        spine.set_visible(False)


def figure_benchmark(directory, comparison, blind):
    fig, axes = plt.subplots(2, 4, figsize=(14., 7.8), layout="constrained")
    formal_ids = [f"T{i:02d}" for i in range(14)]
    blind_ids = [f"B{i:02d}" for i in range(1, 33)]
    formal = {(row["case"], row["method"]): row for row in comparison["rows"]}
    random = {(row["case"], row["method"]): row for row in blind["rows"]}
    methods = ("R0", "R1", "R2", "R3")
    status_matrix(axes[0, 0], [[outcome(formal[case, method]) for method in methods] for case in formal_ids], methods, formal_ids)
    status_matrix(axes[0, 1], [[outcome(random[case, method]) for method in ("R0", "R3")] for case in blind_ids],
                  ("R0", "R3"), [case if int(case[1:]) % 4 == 0 or case == "B01" else "" for case in blind_ids])
    fig.legend(handles=[Patch(facecolor=color, label=label) for color, label in zip(STATUS_COLORS[1:], STATUS_LABELS[1:])],
               ncols=3, loc="outside upper center", frameon=False)
    axes[0, 0].set_title("Formal cases", loc="left")
    axes[0, 1].set_title("Frozen random cases", loc="left")
    for i, method in enumerate(("R0", "R3")):
        stats = blind["rates"][method]
        p = stats["completed"] / stats["total"]
        interval = stats["success_95_Wilson"]
        axes[0, 2].errorbar(i, p, yerr=[[max(0., p - interval[0])], [max(0., interval[1] - p)]],
                            color=COLORS[method], fmt="o", capsize=4)
    axes[0, 2].set_xlim(-.5, 1.5)
    axes[0, 2].set_ylim(0., 1.02)
    axes[0, 2].set_ylabel("Full pass rate (95% Wilson CI)")
    axes[0, 2].set_xticks([0, 1], ["R0", "R3"])
    stops = Counter(row.get("physical_status", "Not executed") for row in blind["rows"] if not row["full_pass"])
    reasons, counts = zip(*stops.most_common(5))
    axes[0, 3].barh(range(len(reasons)), counts, color="#9b6060")
    axes[0, 3].set_yticks(range(len(reasons)), [reason.replace("_", " ").capitalize() for reason in reasons], fontsize=8)
    axes[0, 3].invert_yaxis()
    axes[0, 3].set_xlabel("Random method-case failures")
    for i, method in enumerate(("R0", "R3")):
        outcomes = [random[case, method] for case in blind_ids if random[case, method]["execution_status"] == "EXECUTED"]
        signal = ([max(row["peak_rho"]) for row in outcomes],
                  [row["max_joint_acceleration_rad_s2"] for row in outcomes],
                  [(row.get("trajectory_diagnostics") or {}).get("stable_after_latch_s") for row in outcomes],
                  [row["timings"]["full_controller"]["p95_ms"] for row in outcomes if row["timings"]["full_controller"]])
        for ax, values in zip(axes[1], signal):
            valid = np.array([value for value in values if value is not None])
            if len(valid):
                ax.scatter(i + np.linspace(-.16, .16, len(valid)), valid, s=17, alpha=.56, color=COLORS[method], lw=0)
    for ax, label in zip(axes[1], ("Peak true port utilization", "Peak joint acceleration (rad/s²)",
                                  "Sustained stability from dual lock (s)", "Controller p95 (ms)")):
        ax.set_xticks([0, 1], ["R0", "R3"])
        ax.set_xlim(-.45, 1.45)
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=.2)
    axes[1, 3].axhline(2., color="#6a7781", ls="--", lw=.7)
    save_pair(fig, directory, "fig5_robustness_benchmark")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    root = parser.parse_args().output.resolve()
    use_style()
    directory = root / "figures"
    directory.mkdir(parents=True, exist_ok=True)
    formal = baseline.load_json(root / "comparison_r0_r3.json")
    blind = baseline.load_json(root / "blind_test_results.json")
    case = baseline.load_json(root / "evidence_selection.json")["inertia_case"]
    lookup = {(row["case"], row["method"]): row for row in formal["rows"]}
    figure_delay(root, directory, lookup)
    figure_compliance(root, directory, lookup)
    figure_identification(root, directory, case)
    figure_detumbling(root, directory, case)
    figure_benchmark(directory, formal, blind)
    print(directory, flush=True)


if __name__ == "__main__":
    main()
