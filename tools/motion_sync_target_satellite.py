"""Recover target motion, inertia and kinetic-energy evidence from a verified trial."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from tools.motion_sync_media import AXIS_COLORS, AXIS_STYLES, PDF_METADATA, event_times
from v6_mujoco.dual_opt_capture.adapter import Step2Adapter
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.dual_opt_capture.plan import Plan


POSE = "target_satellite_inertial_pose_offset.pdf"
VELOCITY = "target_satellite_velocity_decay.pdf"
ENERGY = "target_satellite_energy_dissipation.pdf"
DATA = "target_satellite_motion_energy.npz"
METADATA = "target_satellite_motion_energy.json"
COLORS = (*AXIS_COLORS, "#80538D", "#444444", "#9D7528")
POWER_NAMES = ("motor", "passive", "weld", "other_contact_and_joint_limits")


def norm(values):
    return np.linalg.norm(values, axis=-1)


def vector_energy(mass, inertia_W, twist):
    v, omega = twist[:, :3], twist[:, 3:]
    return .5 * mass * np.sum(v**2, axis=1), .5 * np.einsum("ni,nij,nj->n", omega, inertia_W, omega)


def cumulative_power(time, power_in, power_out):
    interval_work = .5 * np.diff(time)[:, None] * (power_out[:-1] + power_in[1:])
    return np.vstack((np.zeros(power_in.shape[-1]), np.cumsum(interval_work, axis=0)))


def target_data(result, config, xml, trace):
    plant = Step2Adapter(Plan(), config).truth_plant(xml)
    m, body = plant.model, plant.target
    members = np.flatnonzero((m.body_rootid == body) & (m.body_mass > 0.))
    np.testing.assert_array_equal(members, [body])
    mass = m.body_mass[body]
    geom = m.geom("tumbling_target_geom")
    inertia_q = m.body_iquat[body]
    principal_to_body = Rotation.from_quat(inertia_q[[1, 2, 3, 0]]).as_matrix()
    diagonal = m.body_inertia[body]
    inertia_body = (principal_to_body * diagonal) @ principal_to_body.T

    t = trace["time_s"]
    p = trace["target_com_W"]
    R = trace["target_orientation_W"]
    twist = trace["twist_T_W"]
    np.testing.assert_allclose(trace["target_com_position_in_W"], p, rtol=0., atol=1e-12)
    np.testing.assert_allclose(trace["target_rotation_in_W"], R, rtol=0., atol=1e-12)
    np.testing.assert_allclose(trace["target_twist_in_W"], twist, rtol=0., atol=1e-12)
    np.testing.assert_allclose(np.diff(t), config["dt_s"], rtol=0., atol=1e-12)
    inertia_W = R @ inertia_body @ R.swapaxes(-1, -2)
    inertia_WO = inertia_W[0] + mass * ((p[0] @ p[0]) * np.eye(3) - np.outer(p[0], p[0]))
    spin = (inertia_W @ twist[:, 3:, None])[..., 0]
    group = result["qualification"]["H_labels"].index("target")
    np.testing.assert_allclose(spin, trace["H_group_spin_W"][:, group], rtol=0., atol=1e-12)

    rotation = Rotation.from_matrix(R @ R[0].T)
    quat_xyzw = Rotation.from_matrix(R).as_quat()
    omega_locked = trace["omega_locked_W"]
    v_locked = trace["P_W"] / trace["mass_kg"][:, None] + np.cross(omega_locked, p - trace["center_W"])
    corotation = np.column_stack((v_locked, omega_locked))
    relative = twist - corotation
    K_v, K_w = vector_energy(mass, inertia_W, twist)
    K_vrel, K_wrel = vector_energy(mass, inertia_W, relative)
    work = cumulative_power(t, trace["power_left_W"], trace["power_right_W"])
    K_tot = trace["K_total_J"]
    energy_balance = K_tot - K_tot[0] - work.sum(axis=1)
    booked = result["qualification"]["energy"]
    names = ["actuator_work_J", "internal_passive_work_J", "latch_work_J", "other_contact_and_limit_work_J"]
    np.testing.assert_allclose(work[-1], [booked[key] for key in names], rtol=0., atol=1e-12)
    np.testing.assert_allclose(energy_balance[-1], booked["balance_residual_J"], rtol=0., atol=1e-12)
    np.testing.assert_allclose(K_tot, trace["K_relative_J"] + trace["K_locked_J"] + trace["K_translation_J"],
                               rtol=0., atol=1e-12)
    model = dict(body_name=m.body(body).name, model_mass_kg=mass, geometry_full_side_lengths_m=2. * geom.size,
                 com_in_target_frame_m=m.body_ipos[body], principal_to_target_quaternion_wxyz=inertia_q,
                 principal_inertias_kg_m2=diagonal, inertia_at_com_in_target_kg_m2=inertia_body,
                 initial_inertia_at_com_in_world_kg_m2=inertia_W[0], initial_inertia_at_world_origin_kg_m2=inertia_WO)
    arrays = dict(time_s=t, com_position_W_m=p, com_displacement_W_m=p - p[0], target_attitude_R_WT=R,
                  quaternion_WT_wxyz=quat_xyzw[:, [3, 0, 1, 2]],
                  attitude_offset_world_roll_pitch_yaw_deg=rotation.as_euler("ZYX", degrees=True)[:, ::-1],
                  geodesic_attitude_offset_deg=np.rad2deg(rotation.magnitude()),
                  target_twist_W=twist, corotation_twist_W=corotation, twist_minus_corotation_W=relative,
                  incoming_acceleration_W=trace["target_acceleration_in_W"],
                  outgoing_acceleration_W=trace["target_acceleration_out_W"],
                  inertia_at_com_W_kg_m2=inertia_W, spin_angular_momentum_W_Nms=spin,
                  target_translation_energy_J=K_v, target_rotation_energy_J=K_w, target_kinetic_energy_J=K_v + K_w,
                  target_energy_relative_to_corotation_J=K_vrel + K_wrel,
                  system_kinetic_energy_J=K_tot, system_corotation_energy_J=trace["K_locked_J"] + trace["K_translation_J"],
                  system_internal_relative_energy_J=trace["K_relative_J"],
                  power_columns=POWER_NAMES, power_in_W=trace["power_left_W"], power_out_W=trace["power_right_W"],
                  cumulative_signed_work_J=work, system_work_balance_residual_J=energy_balance)
    return model, arrays


def take_sample(a, i):
    twist = a["target_twist_W"][i]
    relative = a["twist_minus_corotation_W"][i]
    return dict(time_s=a["time_s"][i], position_W_m=a["com_position_W_m"][i],
                displacement_W_m=a["com_displacement_W_m"][i], quaternion_WT_wxyz=a["quaternion_WT_wxyz"][i],
                roll_pitch_yaw_offset_deg=a["attitude_offset_world_roll_pitch_yaw_deg"][i],
                linear_velocity_W_m_s=twist[:3], angular_velocity_W_rad_s=twist[3:],
                speed_m_s=norm(twist[:3]), angular_speed_rad_s=norm(twist[3:]),
                linear_corotation_error_m_s=norm(relative[:3]), angular_corotation_error_rad_s=norm(relative[3:]),
                incoming_linear_acceleration_W_m_s2=a["incoming_acceleration_W"][i, :3],
                incoming_angular_acceleration_W_rad_s2=a["incoming_acceleration_W"][i, 3:],
                K_target_translation_J=a["target_translation_energy_J"][i],
                K_target_rotation_J=a["target_rotation_energy_J"][i],
                K_target_J=a["target_kinetic_energy_J"][i], K_total_J=a["system_kinetic_energy_J"][i],
                K_internal_relative_J=a["system_internal_relative_energy_J"][i])


def segment(a, start, stop):
    delta_Kt = a["target_kinetic_energy_J"][stop] - a["target_kinetic_energy_J"][start]
    delta_K = a["system_kinetic_energy_J"][stop] - a["system_kinetic_energy_J"][start]
    interval = a["time_s"][start:stop + 1]
    relative = a["system_internal_relative_energy_J"][start:stop + 1]
    integral = np.trapz(relative, interval)
    net_work = a["cumulative_signed_work_J"][stop] - a["cumulative_signed_work_J"][start]
    return dict(interval_s=(interval[0], interval[-1]), K_target_change_J=delta_Kt, K_system_change_J=delta_K,
                system_internal_energy_integral_Js=integral, signed_work_J=dict(zip(POWER_NAMES, net_work)),
                net_motor_extraction_J=-net_work[0], passive_energy_dissipated_J=-net_work[1],
                work_energy_residual_J=delta_K - net_work.sum())


def event_guides(ax, result, window, *, offset=0.):
    contacts, locks, stable = event_times(result)
    events = [(lock, "--", "#405976") for lock in locks]
    if contacts:
        events.insert(0, (min(contacts), ":", "#946339"))
    if stable is not None:
        events.append((stable, "-.", "#42735F"))
    for t, style, color in events:
        if window[0] - 1e-9 <= t <= window[1] + 1e-9:
            ax.axvline(t - offset, color=color, ls=style, lw=.7, alpha=.9)
    ax.set_xlim(window[0] - offset, window[1] - offset)
    ax.grid(axis="y", lw=.55, alpha=.24)


def event_legend(fig, include_contact=True):
    handles = [Line2D([], [], ls="--", color="#405976", label="Lock"),
               Line2D([], [], ls="-.", color="#42735F", label="Sustained stability")]
    if include_contact:
        handles.insert(0, Line2D([], [], ls=":", color="#946339", label="First contact"))
    fig.legend(handles=handles, loc="outside upper center", ncols=len(handles), frameon=False)


def pose_figure(path, result, a):
    t = a["time_s"]
    window = (t[0], t[-1])
    fig, axes = plt.subplots(3, 2, sharex=True, figsize=(8.35, 6.1), layout="constrained")
    axes[0, 0].set_title("Center-of-mass displacement from initial state", loc="left", fontsize=10)
    axes[0, 1].set_title("Attitude relative to initial orientation", loc="left", fontsize=10)
    for row in range(3):
        for col, (values, labels) in enumerate(((1e3 * a["com_displacement_W_m"], ("X (mm)", "Y (mm)", "Z (mm)")),
                                               (a["attitude_offset_world_roll_pitch_yaw_deg"],
                                                ("Roll (deg)", "Pitch (deg)", "Yaw (deg)")))):
            ax = axes[row, col]
            ax.plot(t, values[:, row], color=COLORS[row], lw=1.12)
            ax.axhline(0., color="#707070", lw=.55)
            ax.set_ylabel(labels[row])
            event_guides(ax, result, window)
            if row == 2:
                ax.set_xlabel("Simulation time (s)")
    event_legend(fig)
    with PdfPages(path, metadata=PDF_METADATA) as pdf:
        pdf.savefig(fig)
        plt.close(fig)
        fig, axes = plt.subplots(3, 1, sharex=True, figsize=(8.0, 5.45), layout="constrained")
        for row, (ax, name) in enumerate(zip(axes, ("X", "Y", "Z"))):
            ax.plot(t, 1e3 * a["com_position_W_m"][:, row], color=COLORS[row], lw=1.12)
            ax.set_ylabel(f"World {name} (mm)")
            event_guides(ax, result, window)
        axes[0].set_title("Center-of-mass coordinates from the inertial origin", loc="left", fontsize=10)
        axes[-1].set_xlabel("Simulation time (s)")
        event_legend(fig)
        pdf.savefig(fig)
        plt.close(fig)


def lines(ax, t, series, result, window, *, offset=0., log=False):
    keep = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
    for index, (label, values) in enumerate(series):
        data = values[keep]
        if log:
            data = np.where(data > 0., data, np.nan)
        ax.plot(t[keep] - offset, data, color=COLORS[index], ls=AXIS_STYLES[index % 3], lw=1.02, label=label)
    if log:
        ax.set_yscale("log")
    event_guides(ax, result, window, offset=offset)
    if len(series) > 1:
        ax.legend(frameon=False, loc="best", fontsize=8)


def velocity_figure(path, result, a, second):
    t = a["time_s"]
    initial_window = (t[0], t[-1])
    post = (second, t[-1])
    with PdfPages(path, metadata=PDF_METADATA) as pdf:
        fig, axes = plt.subplots(2, 2, sharex=True, figsize=(8.45, 5.5), layout="constrained")
        for i, (slice_, scale, unit) in enumerate(((slice(0, 3), 1e3, "mm/s"),
                                                   (slice(3, 6), 180. / np.pi, "deg/s"))):
            measured = scale * a["target_twist_W"][:, slice_]
            reference = scale * a["corotation_twist_W"][:, slice_]
            lines(axes[i, 0], t, list(zip(("World X", "World Y", "World Z"), measured.T)),
                  result, initial_window)
            lines(axes[i, 1], t, [("Target", norm(measured)), ("Co-rotation reference", norm(reference))],
                  result, initial_window)
            for j, suffix in enumerate(("components", "magnitude")):
                quantity = "Linear velocity" if i == 0 else "Angular velocity"
                axes[i, j].set_ylabel(f"{quantity} {suffix} ({unit})")
        for ax in axes[-1]:
            ax.set_xlabel("Simulation time (s)")
        pdf.savefig(fig)
        plt.close(fig)

        fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8., 5.4), layout="constrained")
        for i, (slice_, scale, name, unit) in enumerate(((slice(0, 3), 1e3, "Linear", "mm/s"),
                                                         (slice(3, 6), 180. / np.pi, "Angular", "deg/s"))):
            measured = scale * norm(a["target_twist_W"][:, slice_])
            reference = scale * norm(a["twist_minus_corotation_W"][:, slice_])
            label = "Inertial magnitude" if i == 0 else "Inertial angular rate"
            lines(axes[i], t, [(label, measured), ("Error to co-rotation", reference)],
                  result, post, offset=second, log=True)
            axes[i].set_ylabel(f"{name} speed ({unit})")
        axes[-1].set_xlabel("Time since double lock (s)")
        event_legend(fig, include_contact=False)
        pdf.savefig(fig)
        plt.close(fig)


def energy_figure(path, result, a, latch_index):
    t = a["time_s"]
    second = t[latch_index]
    full = (t[0], t[-1])
    post = (second, t[-1])
    first_two = (second, min(t[-1], second + 2.))
    signed_work = a["cumulative_signed_work_J"]
    balance = a["system_work_balance_residual_J"]
    K = a["system_kinetic_energy_J"]
    K_rel = a["system_internal_relative_energy_J"]
    K_target = [(label, 1e3 * a[key]) for label, key in (
        ("Target total", "target_kinetic_energy_J"), ("Target translation", "target_translation_energy_J"),
        ("Target rotation", "target_rotation_energy_J"))]
    with PdfPages(path, metadata=PDF_METADATA) as pdf:
        fig, axes = plt.subplots(2, 2, sharex=True, figsize=(8.5, 5.75), layout="constrained")
        lines(axes[0, 0], t, K_target, result, full)
        lines(axes[0, 1], t, [("System total", K), ("System internal relative", K_rel)], result, full)
        lines(axes[1, 0], t, [("Motor work on system", signed_work[:, 0]),
                             ("Passive energy dissipated", -signed_work[:, 1])], result, full)
        lines(axes[1, 1], t, [("Energy balance residual", 1e6 * balance)], result, full)
        for ax, label in zip(axes.flat, ("Target kinetic energy (mJ)", "System kinetic energy (J)",
                                        "Accumulated work or dissipation (J)", "Energy balance residual (µJ)")):
            ax.set_ylabel(label)
        for ax in axes[-1]:
            ax.set_xlabel("Simulation time (s)")
        pdf.savefig(fig)
        plt.close(fig)

        relative_work = signed_work - signed_work[latch_index]
        removed = K[latch_index] - K
        fig, axes = plt.subplots(2, 2, figsize=(8.5, 5.75), layout="constrained")
        lines(axes[0, 0], t, K_target, result, first_two, offset=second)
        lines(axes[0, 1], t, [("System kinetic energy removed", 1e3 * removed),
                             ("Net motor extraction", -1e3 * relative_work[:, 0]),
                             ("Passive energy dissipated", -1e3 * relative_work[:, 1])], result, post, offset=second)
        lines(axes[1, 0], t, [("System internal relative", 1e3 * K_rel),
                             ("Target relative to co-rotation", 1e3 * a["target_energy_relative_to_corotation_J"])],
              result, first_two, offset=second)
        lines(axes[1, 1], t, [("Weld work on system", 1e9 * relative_work[:, 2]),
                             ("Other constraint work on system", 1e9 * relative_work[:, 3]),
                             ("Work-energy residual", 1e9 * (balance - balance[latch_index]))],
              result, post, offset=second)
        for ax, label in zip(axes.flat, ("Target kinetic energy (mJ)", "Accumulated energy removal (mJ)",
                                        "Relative kinetic energy (mJ)", "Constraint work and residual (nJ)")):
            ax.set_ylabel(label)
            ax.set_xlabel("Time since double lock (s)")
        pdf.savefig(fig)
        plt.close(fig)


def render(result_file, directory):
    result, folder, config, trace = load_trial(result_file)
    contacts, locks, stable = event_times(result)
    if not result["physical_pass"] or len(locks) != 2:
        raise ValueError("The target detumbling figures require a qualified double-lock trial")
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    model, data = target_data(result, config, xml, trace)
    t = data["time_s"]
    index = int(np.argmin(abs(t - locks[1])))
    end_two = int(np.argmin(abs(t - locks[1] - 2.)))
    np.testing.assert_allclose(t[[index, end_two]], [locks[1], locks[1] + 2.], rtol=0., atol=1e-9)
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "axes.unicode_minus": True})
    directory.mkdir(parents=True, exist_ok=True)
    pose_figure(directory / POSE, result, data)
    velocity_figure(directory / VELOCITY, result, data, locks[1])
    energy_figure(directory / ENERGY, result, data, index)
    np.savez_compressed(directory / DATA, **data)

    labels = ["initial", "double_lock", "final"]
    samples = dict(zip(labels, (take_sample(data, i) for i in (0, index, len(t) - 1))))
    speed_reduction = 1. - samples["final"]["speed_m_s"] / samples["initial"]["speed_m_s"]
    spin_reduction = 1. - samples["final"]["angular_speed_rad_s"] / samples["initial"]["angular_speed_rad_s"]
    write_atomic(directory / METADATA, dict(
        source_run=result["id"], source_receipt_sha256=sha(result_file), raw_index_sha256=result["raw_index_sha256"],
        model_sha256=config["model_id"], samples=len(t), time_step_s=config["dt_s"], mass_properties=model,
        events=dict(first_contact_s=min(contacts) if contacts else None, lock_s=locks, stable_s=stable),
        motion=samples, relative_to_initial=dict(linear_speed_reduction_fraction=speed_reduction,
                                                 angular_speed_reduction_fraction=spin_reduction),
        energy=dict(full=segment(data, 0, len(t) - 1), double_lock_first_2s=segment(data, index, end_two),
                    double_lock_to_end=segment(data, index, len(t) - 1),
                    peak_absolute_full_energy_balance_residual_J=np.max(abs(data["system_work_balance_residual_J"]))),
        files={name: sha(directory / name) for name in (POSE, VELOCITY, ENERGY, DATA)}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve())


if __name__ == "__main__":
    main()
