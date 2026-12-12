"""Reproduce the 3.700–6.000 s interval, check continuity and export the 2 ms record."""
import argparse
import csv
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_opt_capture.adapter import Step2Adapter
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.dual_opt_capture.motion_state import read_target
from v6_mujoco.dual_opt_capture.plan import Plan

FIELDS = """
time_s qpos qvel ctrl_nm sensor_torque sensor_latched precontact eq_active latch_applied
target_com_W target_orientation_W twist_T_W target_twist_in_W target_acceleration_in_W target_acceleration_out_W
twist_B_W tip_twist_W goal_twist_W capture_si tip_position_W goal_position_W goal_rotation_W
H_group_C_W H_group_spin_W H_group_orbital_C_W H_C_W P_W center_W omega_locked_W K_relative_J K_total_J
closed_active closed_blend closed_net_reference_W closed_net_measured_W closed_retreat
load_left_local load_local grasp contact_normal_N
""".split()
SIDES = ("L", "R")
GROUPS = ("base", "left_arm", "right_arm", "target")
STEM = "lock_transition_2ms"


def norm(x):
    return np.linalg.norm(x, axis=-1)


def replay(plant, a):
    """Start once at 3.700 s. No velocity projection, state reloads or controller edits."""
    m, d = plant.model, plant.data
    t = a["time_s"]
    d.time, d.qpos[:], d.qvel[:], d.ctrl[:] = t[0], a["qpos"][0], a["qvel"][0], a["sensor_torque"][0]
    np.testing.assert_array_equal(m.body_inertia[plant.target], np.full(3, .30))
    np.testing.assert_equal(m.body_mass[plant.target], 20.)
    changes = []
    max_error = np.zeros(4)
    for i, ts in enumerate(t):
        mujoco.mj_forward(m, d)
        q, v = d.qpos.copy(), d.qvel.copy()
        incoming = read_target(plant).center
        np.testing.assert_array_equal(d.eq_active, a["sensor_latched"][i])
        np.testing.assert_array_equal(d.ctrl, a["sensor_torque"][i])
        port = int(a["latch_applied"][i])
        if port >= 0:
            plant.latch(port)
        d.ctrl[:] = a["ctrl_nm"][i]
        mujoco.mj_forward(m, d)
        outgoing = read_target(plant).center
        np.testing.assert_array_equal(d.eq_active, a["eq_active"][i])
        np.testing.assert_array_equal(d.qpos, q)
        np.testing.assert_array_equal(d.qvel, v)
        np.testing.assert_array_equal(incoming.twist, outgoing.twist)
        err = [np.max(abs(q - a["qpos"][i])), np.max(abs(v - a["qvel"][i])),
               np.max(abs(incoming.acceleration - a["target_acceleration_in_W"][i])),
               np.max(abs(outgoing.acceleration - a["target_acceleration_out_W"][i]))]
        max_error = np.maximum(max_error, err)
        np.testing.assert_allclose(d.time, ts, atol=1e-12, rtol=0.)
        np.testing.assert_array_equal(incoming.twist, a["target_twist_in_W"][i])
        if port >= 0:
            changes.append(dict(port=SIDES[port], time_s=ts, qpos_equal=True, qvel_equal=True,
                                before_twist_W=incoming.twist, after_twist_W=outgoing.twist,
                                before_alpha_W=incoming.acceleration[3:], after_alpha_W=outgoing.acceleration[3:],
                                speed_slope_after_rad_s2=outgoing.acceleration[3:] @ outgoing.twist[3:]
                                / norm(outgoing.twist[3:]), next_step_delta_speed_rad_s=(
                                    norm(a["twist_T_W"][i+1, 3:]) - norm(outgoing.twist[3:]))))
        if i + 1 < len(t):
            plant.step(a["ctrl_nm"][i])
    np.testing.assert_array_equal(max_error[:2], 0.)
    np.testing.assert_allclose(max_error[2:], 0., atol=1e-9)
    return dict(samples=len(t), physical_steps=len(t) - 1, from_one_initial_state=True, controls="archived ctrl_nm",
                max_abs_errors_qpos_qvel_acc_in_acc_out=max_error, switches=changes)


def extract(result_path):
    r, folder, cfg, trace = load_trial(result_path)
    if r["id"] != "D_nominal_02" or cfg["motion_sync"]["method"] != "D" or not r["physical_pass"]:
        raise ValueError("The event analysis is defined for the nominal D record")
    if tuple(r["qualification"]["H_labels"]) != GROUPS:
        raise ValueError("Subsystem order has changed")
    ids = np.flatnonzero((trace["time_s"] >= 3.7 - 1e-9) & (trace["time_s"] <= 6. + 1e-9))
    a = {key: trace[key][ids] for key in FIELDS}
    t = a["time_s"]
    np.testing.assert_allclose(t, np.arange(1850, 3001) * .002, atol=1e-9, rtol=0.)
    np.testing.assert_array_equal(a["twist_T_W"], a["target_twist_in_W"])
    np.testing.assert_array_equal(ids, np.arange(1850, 3001))
    right, lock = np.flatnonzero(a["latch_applied"] >= 0)
    np.testing.assert_array_equal(a["latch_applied"][[right, lock]], [1, 0])
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    plant = Step2Adapter(Plan(), cfg).truth_plant(xml)
    check = replay(plant, a)
    a["sample_id"] = ids
    a["time_after_lock_ms"] = (ids - ids[lock]) * 2
    velocity, w = np.split(a["twist_T_W"], 2, axis=-1)
    speed = norm(w)
    axis = w[lock] / speed[lock]
    delta = a["goal_position_W"] - a["target_com_W"][:, None]
    np.testing.assert_allclose(a["goal_twist_W"][:, :, :3], velocity[:, None] + np.cross(w[:, None], delta),
                               atol=1e-12, rtol=0.)
    tcp_error = a["tip_twist_W"] - a["goal_twist_W"]
    np.testing.assert_allclose(a["capture_si"][:, :, 2:],
                               norm(tcp_error.reshape(len(t), 2, 2, 3)), rtol=0., atol=1e-12)
    R = a["target_orientation_W"]
    rot = Rotation.from_matrix(R @ R[lock].T)
    inc = Rotation.from_matrix(R[1:] @ R[:-1].transpose(0, 2, 1))
    a.update(target_speed_m_s=norm(velocity), target_spin_rad_s=speed,
             target_signed_spin_rad_s=w @ axis, base_spin_rad_s=norm(a["twist_B_W"][:, 3:]),
             target_rotvec_lock_W_deg=np.rad2deg(rot.as_rotvec()), target_angle_lock_deg=np.rad2deg(rot.magnitude()),
             target_rotvec_start_W_deg=np.rad2deg(Rotation.from_matrix(R @ R[0].T).as_rotvec()),
             target_rpy_W_deg=Rotation.from_matrix(R).as_euler("ZYX", degrees=True)[:, ::-1],
             path_rotation_from_window_start_deg=np.r_[0., np.cumsum(np.rad2deg(inc.magnitude()))],
             tcp_error_W=tcp_error, group_labels=np.array(GROUPS), H_axis_W=a["H_C_W"][lock] / norm(a["H_C_W"][lock]),
             lock_spin_axis_W=axis)
    a["H_projected_Nms"] = a["H_group_C_W"] @ a["H_axis_W"]
    a["H_drift_Nms"] = norm(a["H_C_W"] - a["H_C_W"][0])
    a["target_rot_energy_J"] = .15 * speed**2
    np.testing.assert_allclose(a["H_group_C_W"].sum(axis=1), a["H_C_W"], atol=1e-12, rtol=0.)
    np.testing.assert_allclose(a["H_group_spin_W"] + a["H_group_orbital_C_W"], a["H_group_C_W"], atol=1e-12, rtol=0.)
    np.testing.assert_allclose(a["H_group_spin_W"][:, 3], .3 * w, atol=1e-12, rtol=0.)
    errors = {}
    for side, key in [("in", "load_left_local"), ("out", "load_local")]:
        local = a[key].reshape(len(t), 2, 2, 3)
        world = np.einsum("nkij,nkmj->nkmi", a["goal_rotation_W"], local)
        force, at_site = world[:, :, 0], world[:, :, 1]
        arm = np.cross(delta, force)
        moments = at_site + arm
        net = moments.sum(axis=1)
        acc = a[f"target_acceleration_{side}_W"]
        np.testing.assert_allclose(net, .3 * acc[:, 3:], rtol=0., atol=1e-10)
        np.testing.assert_allclose(force.sum(axis=1), 20. * acc[:, :3], rtol=0., atol=1e-10)
        np.testing.assert_allclose((a["grasp"] @ world.reshape(len(t), 12, 1))[:, 3:, 0], net, rtol=0., atol=1e-12)
        errors[side] = dict(max_norm_tau_minus_Ialpha_Nm=norm(net - .3 * acc[:, 3:]).max(),
                            max_norm_F_minus_ma_N=norm(force.sum(axis=1) - 20. * acc[:, :3]).max())
        a[f"port_force_{side}_W_N"] = force
        a[f"port_moment_at_goal_{side}_W_Nm"] = at_site
        a[f"port_lever_moment_{side}_W_Nm"] = arm
        a[f"port_moment_at_com_{side}_W_Nm"] = moments
        a[f"net_moment_{side}_W_Nm"] = net
        a[f"spin_slope_{side}_rad_s2"] = (acc[:, 3:] * w).sum(axis=1) / speed
        a[f"spin_power_{side}_W"] = (net * w).sum(axis=1)
    # This integral checks the logged endpoint torques only, without RK4 internal stages.
    dH = .5 * np.diff(t)[:, None] * (a["net_moment_out_W_Nm"][:-1] + a["net_moment_in_W_Nm"][1:])
    a["spin_impulse_residual_W_Nms"] = np.vstack((np.zeros(3), dH.cumsum(axis=0))) - .3 * (w - w[0])
    return a, trace, dict(source_run=r["id"], source_receipt_sha256=sha(result_path),
                   raw_index_sha256=r["raw_index_sha256"], model_sha256=cfg["model_id"],
                   config_sha256=sha(folder / "config.json"), physical_samples=len(t), sample_id_0_based=ids[[0, -1]],
                   nominal_dt_s=cfg["dt_s"], replay=check, newton_euler=errors,
                   max_H_group_sum_error_Nms=norm(a["H_group_C_W"].sum(axis=1) - a["H_C_W"]).max(),
                   peak_H_drift_Nms=a["H_drift_Nms"].max(), peak_H_drift_relative=a["H_drift_Nms"].max()/norm(a["H_C_W"][0]),
                   peak_P_drift_Ns=norm(a["P_W"]-a["P_W"][0]).max(),
                   peak_trapezoid_spin_impulse_error_Nms=norm(a["spin_impulse_residual_W_Nms"]).max(),
                   transfer_setting_s=cfg["motion_sync"]["transfer_s"], closed_angular_damping=cfg["motion_sync"]["closed_angular_damping"],
                   confirmation_windows_s={SIDES[row["port"]]: [row["actual_confirmation_start_s"], row["time_s"]]
                                           for row in r["qualification"]["latches"]})



def events(a):
    w, t = a["target_spin_rad_s"], a["time_s"]
    right, lock = np.flatnonzero(a["latch_applied"] >= 0)
    first = lambda mask: int(np.flatnonzero(mask)[0])
    post = lambda x, fn: lock + int(fn(x[lock:]))
    minimum = post(w, np.argmin)
    peak = post(w, np.argmax)
    e = dict(start=0, contact=first(a["precontact"].any(axis=1)), right=right, lock=lock,
             active=first(a["closed_active"]), nonzero=first(a["closed_blend"] > 0.), full=first(a["closed_blend"] >= 1.),
             peak=peak, below_lock=post(w < w[lock], first), minimum=minimum,
             negative=post(a["target_signed_spin_rad_s"] < 0., first), rebound=minimum + int(np.argmax(w[minimum:])),
             peak_braking=int(np.argmin(a["spin_slope_out_rad_s2"])),
             peak_alpha=int(np.argmax(norm(a["target_acceleration_out_W"][:, 3:]))),
             peak_base=int(np.argmax(a["base_spin_rad_s"])), peak_v=post(a["target_speed_m_s"], np.argmax),
             minimum_v=post(a["target_speed_m_s"], np.argmin), max_angle=post(a["target_angle_lock_deg"], np.argmax),
             peak_energy=post(a["K_relative_J"], np.argmax), end=len(t) - 1)
    for pct in [90, 75, 50, 25, 10, 5, 2, 1]:
        e[f"pct_{pct}"] = post(w <= .01 * pct * w[lock], first)
    return e


def summary(a, e):
    lock = e["lock"]
    signed = a["target_signed_spin_rad_s"]
    speed = a["target_spin_rad_s"]
    def row(i):
        return dict(time_s=a["time_s"][i], after_lock_ms=a["time_after_lock_ms"][i],
                    target_twist_W=a["twist_T_W"][i], linear_m_s=a["target_speed_m_s"][i],
                    omega_norm_rad_s=speed[i], omega_fraction=speed[i]/speed[lock], omega_projected_rad_s=signed[i],
                    axis_angle_deg=np.rad2deg(np.arccos(np.clip(signed[i]/speed[i], -1., 1.))),
                    alpha_norm_in_rad_s2=norm(a["target_acceleration_in_W"][i, 3:]),
                    alpha_norm_out_rad_s2=norm(a["target_acceleration_out_W"][i, 3:]),
                    spin_slope_rad_s2=a["spin_slope_out_rad_s2"][i],
                    base_spin_rad_s=a["base_spin_rad_s"][i], angle_from_lock_deg=a["target_angle_lock_deg"][i],
                    tcp_speeds_m_s=norm(a["tip_twist_W"][i, :, :3]), port_moments_Nm=a["port_moment_at_com_out_W_Nm"][i],
                    net_moment_Nm=a["net_moment_out_W_Nm"][i], net_norm_Nm=norm(a["net_moment_out_W_Nm"][i]),
                    kinetic_relative_J=a["K_relative_J"][i], target_rotation_J=a["target_rot_energy_J"][i],
                    group_H_projected_Nms=a["H_projected_Nms"][i], closed_blend=a["closed_blend"][i])
    j = int(np.argmin(np.diff(speed)))
    return dict(events={k: row(i) for k, i in e.items()}, group_order=GROUPS, H_axis_W=a["H_axis_W"],
                post_lock_H_group_delta_Nms=a["H_group_C_W"][-1] - a["H_group_C_W"][lock],
                post_lock_H_projected_delta_Nms=a["H_projected_Nms"][-1] - a["H_projected_Nms"][lock],
                max_step_omega_drop_rad_s=speed[j] - speed[j+1], peak_drop_interval_s=a["time_s"][j:j+2],
                max_step_drop_over_lock_speed=(speed[j] - speed[j+1])/speed[lock],
                post_lock_max_capture_error_si=a["capture_si"][lock:].max(axis=0),
                full_blend_max_capture_error_si=a["capture_si"][e["full"]:].max(axis=0),
                accumulated_rotation_since_lock_deg=a["path_rotation_from_window_start_deg"][-1] -
                a["path_rotation_from_window_start_deg"][lock], lock_spin_axis_W=a["lock_spin_axis_W"])


def csv_data(path, a):
    """Flat numeric fields for direct conversion to plotting software."""
    out = {"time_s": np.round(a["time_s"], 6), "ms_after_lock": a["time_after_lock_ms"], "sample_id": a["sample_id"]}
    def vec(name, x, unit):
        for j, axis in enumerate("xyz"):
            out[f"{name}_{axis}_{unit}"] = x[:, j]
    def twist(name, x):
        vec(name + "_v", x[:, :3], "m_s")
        vec(name + "_omega", x[:, 3:], "rad_s")
        out[name + "_speed_m_s"] = norm(x[:, :3])
        out[name + "_spin_rad_s"] = norm(x[:, 3:])
    twist("T", a["twist_T_W"])
    out["omega_projected_rad_s"] = a["target_signed_spin_rad_s"]
    twist("B", a["twist_B_W"])
    vec("T_COM", a["target_com_W"], "m")
    vec("T_rotvec_from_lock", a["target_rotvec_lock_W_deg"], "deg")
    vec("T_rotvec_from_start", a["target_rotvec_start_W_deg"], "deg")
    for j, label in enumerate(["roll", "pitch", "yaw"]):
        out[f"T_{label}_deg"] = a["target_rpy_W_deg"][:, j]
    for key in ["target_angle_lock_deg", "closed_active", "closed_blend", "K_relative_J", "target_rot_energy_J"]:
        out[key] = a[key]
    for j, tag in enumerate(SIDES):
        out[f"{tag}_contact_in"] = a["precontact"][:, j]
        out[f"{tag}_locked_out"] = a["eq_active"][:, j]
        for name, key in [("TCP", "tip_twist_W"), ("grasp", "goal_twist_W"), ("difference", "tcp_error_W")]:
            twist(tag + "_" + name, a[key][:, j])
    for side in ("in", "out"):
        alpha = a[f"target_acceleration_{side}_W"][:, 3:]
        vec(f"T_alpha_{side}", alpha, "rad_s2")
        out[f"T_alpha_norm_{side}_rad_s2"] = norm(alpha)
        out[f"T_speed_slope_{side}_rad_s2"] = a[f"spin_slope_{side}_rad_s2"]
        out[f"T_spin_power_{side}_W"] = a[f"spin_power_{side}_W"]
        for j, tag in enumerate(SIDES):
            vec(f"{tag}_force_{side}", a[f"port_force_{side}_W_N"][:, j], "N")
            for prefix, label in [("at_goal", "M_goal"), ("at_com", "M_T")]:
                vec(f"{tag}_{label}_{side}", a[f"port_moment_{prefix}_{side}_W_Nm"][:, j], "Nm")
        vec(f"net_M_T_{side}", a[f"net_moment_{side}_W_Nm"], "Nm")
        out[f"net_M_T_norm_{side}_Nm"] = norm(a[f"net_moment_{side}_W_Nm"])
    for j, label in enumerate(GROUPS):
        vec("H_" + label, a["H_group_C_W"][:, j], "Nms")
        out[f"H_{label}_projected_Nms"] = a["H_projected_Nms"][:, j]
    vec("H_system", a["H_C_W"], "Nms")
    out["H_system_drift_Nms"] = a["H_drift_Nms"]
    table = np.column_stack(tuple(out.values()))
    if not np.isfinite(table).all():
        raise ValueError("Invalid scalar in exported traces")
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(out.keys())
        for row in table:
            writer.writerow([format(value, ".17g") if j else f"{value:.3f}" for j, value in enumerate(row)])
    return len(out)


def viewer(a, e, directory):
    from tools.motion_sync_latch_figures import NAMES
    labels = ["目标角速度 rad/s", "角加速度前 rad/s²", "角加速度后 rad/s²", "基座角速 mrad/s",
              "质心线速 mm/s", "左 TCP mm/s", "右 TCP mm/s", "左臂力矩 N·m", "右臂力矩 N·m",
              "合力矩前 N·m", "合力矩后 N·m", "相对姿态 °"]
    vectors = [a["twist_T_W"][:, 3:], a["target_acceleration_in_W"][:, 3:], a["target_acceleration_out_W"][:, 3:],
               1e3*a["twist_B_W"][:, 3:], 1e3*a["twist_T_W"][:, :3], 1e3*a["tip_twist_W"][:, 0, :3],
               1e3*a["tip_twist_W"][:, 1, :3], a["port_moment_at_com_out_W_Nm"][:, 0],
               a["port_moment_at_com_out_W_Nm"][:, 1], a["net_moment_in_W_Nm"], a["net_moment_out_W_Nm"],
               a["target_rotvec_lock_W_deg"]]
    data = np.column_stack([np.column_stack((x, norm(x))) for x in vectors] +
                           [a["target_signed_spin_rad_s"], a["closed_blend"]])
    buttons = [("接触", "contact"), ("右锁", "right"), ("双锁", "lock"), ("转速峰值", "peak"),
               ("制动峰值", "peak_braking"), ("降至一半", "pct_50"), ("降至一成", "pct_10"),
               ("转速低谷", "minimum"), ("反向回升", "rebound"), ("末拍", "end")]
    titles = ["总览", "目标角速度", "目标角加速度", "基座角速度", "目标质心线速度", "双 TCP 速度",
              "双臂对目标的合力矩", "各子系统角动量", "目标姿态变化"]
    page = Path(__file__).with_name("motion_sync_latch_viewer.html").read_text(encoding="utf-8")
    for tag, payload in [("TRACE", data.round(12).tolist()), ("LABELS", labels),
                         ("EVENTS", [(name, int(e[key])) for name, key in buttons]),
                         ("CHARTS", [(text, f"{i:02}_{NAMES[i]}") for i, text in enumerate(titles)])]:
        page = page.replace(f"__{tag}__", json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":")))
    (directory / "index.html").write_bytes(page.encode("utf-8"))
    return "index.html"


def full_velocity(path, trace, axis):
    """Full mission. Preserve all inertial motion, including the final nonzero co-rotation."""
    t, twist = trace["time_s"], trace["twist_T_W"]
    np.testing.assert_allclose(t, .002*np.arange(len(t)), atol=1e-9, rtol=0.)
    np.testing.assert_array_equal(twist, trace["target_twist_in_W"])
    columns = ["time_s", "vx_m_s", "vy_m_s", "vz_m_s", "omega_x_rad_s", "omega_y_rad_s", "omega_z_rad_s",
               "speed_m_s", "omega_norm_rad_s", "omega_on_lock_axis_rad_s", "L_locked_out", "R_locked_out",
               "control_decided", "closed_blend_recorded"]
    matrix = np.column_stack((t, twist, norm(twist[:, :3]), norm(twist[:, 3:]), twist[:, 3:] @ axis,
                              trace["eq_active"], trace["control_decided"], trace["closed_blend"]))
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for row in matrix:
            writer.writerow([f"{row[0]:.3f}"] + [format(v, ".17g") for v in row[1:]])
    return dict(file=path.name, samples=len(t), limits_s=t[[0, -1]], fields=columns)


def render(result_path, directory, with_figures=True):
    a, trace, meta = extract(result_path)
    e = events(a)
    directory.mkdir(exist_ok=True, parents=True)
    names = [STEM + ".npz", STEM + ".csv", "D_full_target_velocity_2ms.csv"]
    meta["full_velocity"] = full_velocity(directory / names[2], trace, a["lock_spin_axis_W"])
    np.savez_compressed(directory / names[0], **a)
    meta["csv_columns"] = csv_data(directory / names[1], a)
    meta.update(summary(a, e))
    if with_figures:
        from tools.motion_sync_latch_figures import figures
        names.extend(figures(a, e, directory))
        names.append(viewer(a, e, directory))
    meta["artifacts_sha256"] = {name: sha(directory / name) for name in names}
    write_atomic(directory / "lock_diagnostics.json", meta)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--data-only", action="store_true")
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve(), not args.data_only)
