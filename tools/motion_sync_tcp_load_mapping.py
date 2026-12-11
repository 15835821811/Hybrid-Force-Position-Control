"""Plot signed TCP loads and recover the nominal motor-to-load response."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
import mujoco
import numpy as np

from tools.dual_capture_fusion_report import load_trial
from tools.motion_sync_media import ARMS, AXIS_COLORS, PDF_METADATA, event_times, timeline
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_opt_capture.acceleration_sync import constraint_response
from v6_mujoco.dual_opt_capture.adapter import Step2Adapter
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.dual_opt_capture.plan import Plan


COMPONENTS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
JOINTS = tuple(f"{side}{joint}" for side in ("L", "R") for joint in range(1, 8))
ROWS = tuple(f"{side}_{quantity}" for side in ("L", "R") for quantity in COMPONENTS)
SCALES = np.tile(np.repeat([1. / 50., 1. / 2.], 3), 2)
WRENCH_PDF = "full_task_tcp_wrench_components.pdf"
MAPPING_PDF = "tcp_wrench_motor_torque_mapping.pdf"
COMPARISON_PDF = "tcp_load_joint_torque_comparison.pdf"
DATA_FILE = "tcp_wrench_motor_torque_mapping.npz"
MATRIX_FILE = "double_lock_wrench_per_motor_torque.csv"


def reaction_at_tcp(wrench_W, tcp_R, goal_from_tcp_W):
    """Transport each [force; moment] column from G to E and reverse its sign."""
    force = wrench_W[..., :3, :]
    moment = wrench_W[..., 3:, :]
    moment = moment + np.cross(goal_from_tcp_W[..., None, :], force.swapaxes(-1, -2)).swapaxes(-1, -2)
    inverse = tcp_R.swapaxes(-1, -2)
    return -np.concatenate((inverse @ force, inverse @ moment), axis=-2)


def recorded_wrenches(trace):
    pair = np.stack((trace["load_left_local"], trace["load_local"]), axis=-1)
    goal_R = trace["goal_rotation_W"]
    at_goal_W = np.concatenate((goal_R @ pair[..., :3, :], goal_R @ pair[..., 3:, :]), axis=-2)
    return reaction_at_tcp(at_goal_W, trace["tip_rotation_W"], trace["goal_position_W"] - trace["tip_position_W"])


def load_tick(plant, trace, index, initial_contype, initial_affinity):
    model, data = plant.model, plant.data
    data.time = trace["time_s"][index]
    data.qpos[:] = trace["qpos"][index]
    data.qvel[:] = trace["qvel"][index]
    data.ctrl[:] = trace["ctrl_nm"][index]
    data.eq_active[:] = trace["eq_active"][index]
    locked = data.eq_active[plant.welds].astype(bool)
    model.geom_contype[plant.pads] = np.where(locked, 0, initial_contype)
    model.geom_conaffinity[plant.pads] = np.where(locked, 0, initial_affinity)
    data.qacc_warmstart[:] = 0.
    mujoco.mj_forward(model, data)


def representative_samples(trace):
    t = trace["time_s"]
    locks = np.count_nonzero(trace["eq_active"], axis=1)
    touching = (trace["contact_normal_N"] > 0.).any(axis=1)
    candidates = [("Open", np.flatnonzero((locks == 0) & ~touching)),
                  ("Soft contact", np.flatnonzero((locks == 0) & touching)),
                  ("Single lock", np.flatnonzero(locks == 1)),
                  ("Double lock", np.flatnonzero(locks == 2))]
    selected = {}
    for label, indices in candidates:
        if not len(indices):
            continue
        if label == "Open":
            index = indices[np.argmin(abs(t[indices] - 3.7))]
        elif label == "Double lock":
            index = indices[np.argmax(abs(trace["actuator_torque_nm"][indices]).max(axis=1))]
        elif label == "Soft contact":
            index = indices[np.argmax(trace["contact_normal_N"][indices].sum(axis=1))]
        else:
            index = indices[len(indices) // 2]
        selected[label] = int(index)
    return selected


def finite_difference(plant, ports, nominal_map, delta_p, tcp_R, initial_step=1e-4):
    """Validate columns only when both probes retain the current active set."""
    model, data = plant.model, plant.data
    base = data.ctrl.copy()

    def active_signature():
        return tuple(x.tobytes() for x in (data.efc_type, data.efc_id, data.efc_state))

    def replay(torque):
        data.ctrl[:] = torque
        data.qacc_warmstart[:] = 0.
        mujoco.mj_forward(model, data)
        world = port_loads(plant, data, ports)["wrench_W"]
        return reaction_at_tcp(world[..., None], tcp_R, delta_p).ravel(), active_signature()

    signature = active_signature()
    estimates = np.full((12, 14), np.nan)
    used_step = np.zeros(14)
    for joint in range(14):
        for step in (initial_step, initial_step / 10., initial_step / 100.):
            perturbation = np.zeros(14)
            perturbation[joint] = step
            plus, plus_signature = replay(base + perturbation)
            minus, minus_signature = replay(base - perturbation)
            if plus_signature == signature == minus_signature:
                estimates[:, joint] = (plus - minus) / (2. * step)
                used_step[joint] = step
                break
    replay(base)
    valid = used_step > 0.
    if not np.any(valid):
        return dict(columns_valid=0, steps_Nm=used_step, peak_force_error_per_m=None, peak_moment_error=None)
    d = (estimates[:, valid] - nominal_map[:, valid]).reshape(2, 6, -1)
    return dict(columns_valid=np.count_nonzero(valid), steps_Nm=used_step,
                peak_force_error_per_m=np.max(abs(d[:, :3, :])), peak_moment_error=np.max(abs(d[:, 3:, :])))


def evaluate_maps(plant, trace, measured):
    model, data = plant.model, plant.data
    assert model.nu == len(JOINTS)
    assert np.all(model.actuator_trntype == int(mujoco.mjtTrn.mjTRN_JOINT))
    np.testing.assert_array_equal(model.jnt_dofadr[model.actuator_trnid[:, 0]], plant.vdrive)
    np.testing.assert_array_equal(model.actuator_gear[:, 0], np.ones(14))
    initial_types = model.geom_contype[plant.pads].copy()
    initial_affinity = model.geom_conaffinity[plant.pads].copy()
    n = len(trace["time_s"])
    local_to_joint = np.empty((n, 14, 12))
    joint_to_load = np.empty((n, 12, 14))
    interface_load_error = np.zeros((2, 6))
    virtual_work_error = 0.
    matched_pose_error = 0.
    motor_balance_error = 0.
    snapshots = {}
    selected = {i: label for label, i in representative_samples(trace).items()}
    for i in range(n):
        load_tick(plant, trace, i, initial_types, initial_affinity)
        ports = interfaces(plant, data)
        tcp = [plant.site(data, site) for site in plant.tool]
        rotations = np.array([R for _, R, _ in tcp])
        tcp_positions = np.array([p for p, _, _ in tcp])
        offset = np.array([port.target_p for port in ports]) - tcp_positions
        matched_pose_error = max(matched_pose_error, float(np.max(abs(tcp_positions - trace["tip_position_W"][i]))))

        local_jacobians = []
        for _, R, J in tcp:
            local_jacobians.append(np.vstack((R.T @ J[:3], R.T @ J[3:]))[:, plant.vdrive])
        local_to_joint[i] = np.vstack(local_jacobians).T

        M = mass_matrix(model, data)
        _, wrench_map_W = constraint_response(plant, data, M, ports)
        joint_to_load[i] = reaction_at_tcp(wrench_map_W.reshape(2, 6, 14), rotations, offset).reshape(12, 14)
        current = port_loads(plant, data, ports)["wrench_W"]
        rebuilt = reaction_at_tcp(current[..., None], rotations, offset)[..., 0]
        target = measured[i, ..., 1]
        interface_load_error = np.maximum(interface_load_error, abs(rebuilt - target))
        projected = local_to_joint[i] @ target.ravel()
        constraint = data.qfrc_constraint[plant.vdrive]
        virtual_work_error = max(virtual_work_error, float(np.max(abs(constraint - projected))))
        joint_required = (M @ data.qacc + data.qfrc_bias - data.qfrc_passive)[plant.vdrive]
        motor_balance_error = max(motor_balance_error, float(np.max(
            abs(trace["actuator_torque_nm"][i] - (joint_required - projected)))))

        if i in selected:
            response = joint_to_load[i]
            scaled = SCALES[:, None] * response
            cross = np.r_[scaled[:6, 7:].ravel(), scaled[6:, :7].ravel()]
            scale = np.linalg.norm(scaled)
            singular = np.linalg.svd(scaled, compute_uv=False)
            snapshots[selected[i]] = dict(sample=i, time_s=trace["time_s"][i],
                                          wrench_rank=np.count_nonzero(singular > 1e-6),
                                          normalized_singular_values=singular,
                                          normalized_cross_arm_fraction=np.linalg.norm(cross) / scale if scale else 0.,
                                          finite_difference=finite_difference(plant, ports, response, offset, rotations))
    audits = dict(max_rebuilt_tcp_position_error_m=matched_pose_error, max_rebuilt_wrench_error=interface_load_error,
                  max_generalized_load_difference_Nm=virtual_work_error, max_motor_balance_error_Nm=motor_balance_error,
                  snapshots=snapshots)
    return local_to_joint, joint_to_load, audits


def pair_values(samples):
    """Present incoming and outgoing values at the identical simulation time."""
    return np.moveaxis(samples, -1, 1).reshape(-1, *samples.shape[1:-1])


def time_windows(result, time, include_hold=False):
    contacts, locks, _ = event_times(result)
    windows = [(time[0], time[-1])]
    if contacts:
        activation = locks[-1] if locks else contacts[-1]
        windows.append((max(time[0], contacts[0] - .015), min(time[-1], activation + .28)))
    hold = result["qualification"].get("relative")
    if include_hold and hold and hold["coverage_complete"]:
        windows.append(tuple(hold["window_s"]))
    return windows


def wrench_figure(directory, result, time, sampled):
    t = np.repeat(time, 2)
    values = pair_values(sampled)
    with PdfPages(directory / WRENCH_PDF, metadata=PDF_METADATA) as pdf:
        for window in time_windows(result, time, include_hold=True):
            keep = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
            fig, axes = plt.subplots(6, 2, figsize=(8.4, 10), sharex=True, sharey="row", layout="constrained")
            for channel, quantity in enumerate(COMPONENTS):
                for port, side in enumerate(ARMS):
                    ax = axes[channel, port]
                    timeline(ax, result, window, time[-1])
                    ax.axhline(0., color="#777777", lw=.5)
                    ax.plot(t[keep], values[keep, port, channel], color=AXIS_COLORS[channel % 3], lw=.9)
                    if channel == 0:
                        ax.set_title(f"{side} TCP", loc="left")
                    if channel == 5:
                        ax.set_xlabel("Simulation time (s)")
                unit = "N" if channel < 3 else "N m"
                axes[channel, 0].set_ylabel(f"{quantity} ({unit})")
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def mapping_figure(directory, joint_to_load, snapshots):
    with PdfPages(directory / MAPPING_PDF, metadata=PDF_METADATA) as pdf:
        for label, meta in snapshots.items():
            if not meta["wrench_rank"]:
                continue
            response = joint_to_load[meta["sample"]].reshape(2, 6, 14)
            fig, axes = plt.subplots(2, 1, figsize=(8.8, 6.3), sharex=True, layout="constrained")
            axes[0].set_title(f"{label} at {meta['time_s']:.3f} s", loc="left")
            for i, (section, unit) in enumerate(((slice(0, 3), "N per N m"), (slice(3, 6), "N m per N m"))):
                rows = response[:, section, :].reshape(6, 14)
                span = max(1e-12, np.max(abs(rows)))
                ax = axes[i]
                heat = ax.imshow(rows, vmin=-span, vmax=span, cmap="RdBu_r", aspect="auto", interpolation="nearest")
                ax.set_yticks(np.arange(6), [f"{side} {q}" for side in ("L", "R") for q in COMPONENTS[section]])
                ax.axhline(2.5, lw=.7, color="#2e2e2e")
                ax.axvline(6.5, lw=.7, color="#2e2e2e")
                fig.colorbar(heat, ax=ax, label=unit, fraction=.045, pad=.025)
            axes[1].set_xticks(np.arange(14), JOINTS)
            axes[1].set_xlabel("Motor torque increment at the sampled state")
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def torque_figure(directory, result, time, motor, equivalent):
    t = np.repeat(time, 2)
    values = pair_values(motor)
    load_component = pair_values(equivalent)
    with PdfPages(directory / COMPARISON_PDF, metadata=PDF_METADATA) as pdf:
        for window in time_windows(result, time):
            keep = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
            fig, axes = plt.subplots(7, 2, figsize=(8.5, 10.3), sharex=True, layout="constrained")
            for joint, axial in enumerate(axes):
                for port, ax in enumerate(axial):
                    index = 7 * port + joint
                    timeline(ax, result, window, time[-1])
                    ax.axhline(0., color="#777777", lw=.5)
                    ax.plot(t[keep], values[keep, index], color=AXIS_COLORS[0], lw=.9)
                    ax.plot(t[keep], load_component[keep, index], color=AXIS_COLORS[1], lw=.9, ls="--")
                    ax.set_ylabel(f"{JOINTS[index]} (N m)")
                    if joint == 6:
                        ax.set_xlabel("Simulation time (s)")
            handles = [Line2D([], [], color=AXIS_COLORS[0], label="Actual motor torque"),
                       Line2D([], [], color=AXIS_COLORS[1], ls="--", label="TCP load compensation")]
            fig.legend(handles=handles, loc="outside upper center", ncols=2, frameon=False)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def render(result_file, directory):
    result, folder, config, trace = load_trial(result_file)
    directory.mkdir(exist_ok=True, parents=True)
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    plant = Step2Adapter(Plan(), config).truth_plant(xml)
    measured = recorded_wrenches(trace)
    local_to_joint, joint_to_load, audits = evaluate_maps(plant, trace, measured)
    motor = np.stack((trace["sensor_torque"], trace["actuator_torque_nm"]), axis=-1)
    external_joint_torque = local_to_joint @ measured.reshape(-1, 12, 2)
    time = trace["time_s"]
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "pdf.fonttype": 42})
    wrench_figure(directory, result, time, measured)
    mapping_figure(directory, joint_to_load, audits["snapshots"])
    torque_figure(directory, result, time, motor, -external_joint_torque)
    np.savez_compressed(directory / DATA_FILE, time_s=time, row_labels=ROWS, motor_labels=JOINTS,
                        incoming_outgoing=["before_decision", "after_decision"], load_tcp=measured,
                        actuator_torque_Nm=motor, external_joint_torque_Nm=external_joint_torque,
                        jacobian_transpose=local_to_joint, d_wrench_d_motor_torque_out=joint_to_load,
                        eq_active=trace["eq_active"], contact_before=trace["precontact"])
    sample = audits["snapshots"]["Double lock"]["sample"]
    with (directory / MATRIX_FILE).open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["TCP component per motor N m", *JOINTS])
        writer.writerows((row, *(f"{v:.10g}" for v in values)) for row, values in zip(ROWS, joint_to_load[sample]))
    files = (WRENCH_PDF, MAPPING_PDF, COMPARISON_PDF, DATA_FILE, MATRIX_FILE)
    write_atomic(directory / "tcp_wrench_motor_torque_mapping.json", dict(
        source_run=result["id"], source_receipt_sha256=sha(result_file), raw_index_sha256=result["raw_index_sha256"],
        times_s=(time[0], time[-1]), sample_count=len(time), row_labels=ROWS, motor_labels=JOINTS,
        wrench_frame="Target force and moment on arm, equivalent at each TCP center, expressed in TCP axes",
        components_peak_abs=np.max(abs(measured), axis=(0, 3)),
        components_rms_out=np.sqrt(np.mean(measured[..., 1]**2, axis=0)), audits=audits,
        files={name: sha(directory / name) for name in files}))
    print(result["id"], len(time), "samples", {k: v["time_s"] for k, v in audits["snapshots"].items()}, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve())


if __name__ == "__main__":
    main()
