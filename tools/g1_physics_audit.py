"""Independent G1 actuator replay and physical truth evaluation."""

import argparse
import copy
import gzip
import json

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.g1_candidate_common import CASES, G0, OUT, M1, load, operation, plant, run_config, sha, write
from tools.g1_candidate_model import MATING, NEW_SITE, faces_world, site_world
from tools.g1_candidate_run import S02_CASE, run_folder, verify
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.metrics import capture_summary, energy_summary, latch_neighbourhood, relative_window, safety_summary, window_indices
from v6_mujoco.mission_audit.physics import Observer, point_jacobian, transport_velocity
from v6_mujoco.mission_audit.pipeline import SOURCE_KEYS, add_estimates, event_check, stack
from v6_mujoco.system_capture.estimation.persistence import completed_inputs, validate


class CandidateObserver(Observer):
    def observe(self, real, H0=None, ctrl=None):
        row = super().observe(real, H0, ctrl)
        d = copy.copy(real)
        mujoco.mj_forward(self.m, d)
        E, G_face = faces_world(self.m, d)
        D = G_face @ MATING
        L = site_world(self.m, d, NEW_SITE)
        sid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, NEW_SITE)
        v_new = point_jacobian(self.m, d, int(self.m.site_bodyid[sid]), L[:3, 3]) @ d.qvel
        v_T = row["twist_T_W"]
        v_D = transport_velocity(v_T[:3], v_T[3:], D[:3, 3] - row["T_WT"][:3, 3])
        v_F = row["twist_F_W"]
        v_E = transport_velocity(v_F[:3], v_F[3:], E[:3, 3] - row["T_WF"][:3, 3])
        independent_face = np.r_[E[:3, 3] - D[:3, 3],
            Rotation.from_matrix(D[:3, :3].T @ E[:3, :3]).as_rotvec(), v_E - v_D, v_F[3:] - v_T[3:]]
        legacy_face = np.concatenate([row["face_" + key] for key in ("ep_W", "eR_G", "ev_W", "ew_W")])
        np.testing.assert_allclose(independent_face, legacy_face, atol=1e-12, rtol=0)
        row["T_WG_face"] = G_face
        row["T_WD_physical_mating"] = D
        row["T_Wnew_site"] = L
        row["new_ep_W"] = L[:3, 3] - row["T_WG"][:3, 3]
        row["new_eR_G"] = Rotation.from_matrix(row["T_WG"][:3, :3].T @ L[:3, :3]).as_rotvec()
        row["new_ev_W"] = v_new[:3] - row["twist_G_W"][:3]
        row["new_ew_W"] = v_new[3:] - row["twist_G_W"][3:]
        return row


def executed_inputs(name, folder, z):
    n = len(z["time_s"]) - 1
    if name == S02_CASE:
        source = folder / "raw"
        valid = validate(source)
        assert valid["passed"] and valid["completed_steps"] == n
        inputs = []
        for i, (applied, row) in enumerate(completed_inputs(source)):
            assert applied["step"] == i
            assert abs(applied["time"] - z["time_s"][i]) < 1e-10
            assert abs(row["time"] - z["time_s"][i + 1]) < 1e-10
            inputs.append(applied["tau"])
        return np.array(inputs).reshape(n, 7), valid
    source = folder / "packets.jsonl.gz"
    inputs = []
    with gzip.open(source, "rt", encoding="utf-8") as f:
        for i, line in enumerate(f):
            row = json.loads(line)
            assert abs(row["packet"]["time"] - z["time_s"][i]) < 1e-10
            if i < n:
                np.testing.assert_array_equal(row["torque"], z["ctrl_nm"][i])
                inputs.append(row["torque"])
    assert len(inputs) == n
    return np.array(inputs).reshape(n, 7), {"packets_sha256": sha(source), "completed_steps": n}


def force_window(a, start, end):
    t = a["time_s"]
    ids, complete = window_indices(t, start, end)
    if not len(ids):
        return {"status": "NOT_EVALUATED", "window_s": [start, end], "samples": 0}
    right = a["wrench_G"][ids]
    j = ids[:-1]
    left = a["interval_end_wrench_G"][j]
    dt = np.diff(t[ids])
    peak_force = np.linalg.norm(np.vstack((right[:, :3], left[:, :3])), axis=1).max()
    peak_moment = np.linalg.norm(np.vstack((right[:, 3:], left[:, 3:])), axis=1).max()
    impulse = [np.sum(.5 * (np.linalg.norm(right[:-1, columns], axis=1) +
                     np.linalg.norm(left[:, columns], axis=1)) * dt) for columns in (slice(0, 3), slice(3, 6))]
    rate = np.linalg.norm(left[:, :3] - right[:-1, :3], axis=1) / dt
    rho = np.r_[a["rho_load"][ids], a["interval_end_rho_load"][j]]
    return {"status": "PASS" if complete else "NOT_EVALUATED", "coverage_complete": complete,
            "window_s": [start, end], "actual_bounds_s": [t[ids[0]], t[ids[-1]]], "samples": len(ids),
            "peak_interface_force_N": peak_force, "peak_interface_moment_Nm": peak_moment, "max_rho": max(rho),
            "force_impulse_Ns": impulse[0], "moment_impulse_Nms": impulse[1],
            "peak_intrastep_force_rate_N_s": max(rate) if len(rate) else None,
            "scope": "net physical interface wrench at target datum; integrated over actual 2 ms intervals",
            "impulse_threshold_qualification": "NOT_EVALUATED"}


def phase_acceleration(a, time_latch, first_contact):
    t = a["time_s"]
    output = {}
    for key, array, times in (
            ("right", a["joint_ddq_rad_s2"], t), ("left", a["interval_end_joint_ddq_rad_s2"], t[1:])):
        samples, joints = np.where(np.abs(array) > 4. + 1e-8)
        items = []
        for i, joint in zip(samples, joints):
            at = times[i]
            if time_latch is not None and abs(at - time_latch) <= .01 + 1e-10:
                phase = "latch_neighbourhood"
            elif time_latch is not None and at > time_latch:
                phase = "post_latch"
            elif first_contact is not None and at >= first_contact - 1e-10:
                phase = "prelatch_contact"
            else:
                phase = "free_approach"
            items.append({"time_s": at, "joint": int(joint) + 1, "actual_rad_s2": array[i, joint], "phase": phase})
        output[key] = {"sampled_times_over_limit": len(np.unique(samples)), "events_per_joint": items}
    ddt = np.diff(t)[:, None]
    if len(ddt):
        output["max_velocity_finite_difference_rad_s2"] = np.abs(np.diff(a["joint_dq_rad_s"], axis=0) / ddt).max(axis=0)
    return output


def audit(name):
    identify = verify()
    folder = run_folder(name)
    dest = OUT / "audited_runs" / name
    dest.mkdir(parents=True, exist_ok=False)
    runner_metrics = load(folder / "metrics.json")
    activations = load(folder / "activation_events.json")
    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        source = {key: z[key] for key in SOURCE_KEYS}
    inputs, stream = executed_inputs(name, folder, source)
    cfg = run_config(name)
    real = plant(cfg)
    model = real.model
    observer = CandidateObserver(model)
    contract = observer.model_contract(real.data)
    data = real.data
    errors = np.zeros(3)
    rows, intervals, events = [], [], []
    H0 = None
    times = source["time_s"]
    seconds = [event["time_s"] for event in activations]
    assert len(seconds) <= 1
    time_latch = seconds[0] if seconds else None
    event_index = None
    if time_latch is not None:
        found, = np.flatnonzero(np.abs(times - time_latch) < 1e-10)
        event_index = int(found)
    masks_ok = True
    command = f"python -m tools.g1_physics_audit {name}"
    try:
        with operation("independent_audit_" + name, "actuator", command):
            for i, timestamp in enumerate(times):
                tau = inputs[min(i, len(inputs) - 1)] if len(inputs) else np.zeros(7)
                if name != S02_CASE and i == event_index:
                    events.append(event_check(real, observer, ctrl=tau))
                errors = np.maximum(errors, [np.max(abs(data.qpos - source["qpos"][i])),
                    np.max(abs(data.qvel - source["qvel"][i])), abs(data.time - timestamp)])
                mask = np.vstack((model.geom_contype[pads(model)], model.geom_conaffinity[pads(model)]))
                masks_ok &= bool(np.array_equal(mask, source["interface_geom_masks"][i])
                                 and np.array_equal(data.eq_active, source["eq_active"][i]))
                if not (np.all(errors < [1e-10, 1e-9, 1e-10]) and masks_ok):
                    raise RuntimeError(f"{name} independent replay diverged at row {i}: {errors}, masks={masks_ok}")
                if name == S02_CASE and i == event_index:
                    events.append(event_check(real, observer, ctrl=tau))
                row = observer.observe(data, H0, ctrl=tau)
                if H0 is None:
                    H0 = row["H_C_W"].copy()
                rows.append(row)
                if i < len(inputs):
                    real.step(inputs[i])
                    intervals.append(observer.dynamics(data, tau))
                if i % 2500 == 0:
                    print(dict(run=name, audited_step=i, t_s=round(float(timestamp), 3)), flush=True)
            real.assert_frozen()
    except Exception:
        if rows:
            np.savez_compressed(dest / "partial_audit_trace.npz", **stack(rows))
        write(dest / "actuator_replay.json", {"status": "FAIL", "errors_qpos_qvel_time": errors, "masks_match": masks_ok,
              "prefix_rows": len(rows), "first_mismatch_row": len(rows)})
        raise
    a = stack(rows)
    a["applied_ctrl_nm"] = np.vstack((inputs, inputs[-1])) if len(inputs) else np.zeros((1, 7))
    if intervals:
        for key, value in stack(intervals).items():
            a["interval_end_" + key] = value
    else:
        for key in ("wrench_G", "rho_load", "joint_ddq_rad_s2"):
            a["interval_end_" + key] = a[key][:0]
    add_estimates(a, source, model, observer)
    capture = capture_summary(a, time_latch, events)
    if time_latch is not None:
        for event, recorded in zip(events, activations):
            assert event["qpos_jump"] == event["qvel_jump"] == 0.
            assert np.array_equal(recorded["qpos_before"], recorded["qpos_after"])
            assert np.array_equal(recorded["qvel_before"], recorded["qvel_after"])
            assert np.array_equal(recorded["qpos_before"], a["qpos"][event_index])
            assert np.array_equal(recorded["qvel_before"], a["qvel"][event_index])
        translated = dict(a)
        for key in ("ep_W", "eR_G", "ev_W", "ew_W"):
            translated["face_" + key] = a["new_" + key]
        # The new site is audited separately, using the independently checked
        # identical pre-event state, never an after-event force sample.
        new_at = [float(np.linalg.norm(a["new_" + k][event_index])) for k in ("ep_W", "eR_G", "ev_W", "ew_W")]
        new_event = {**events[0], "pre_activation_face_si": new_at}
        capture["new_latch_site"] = capture_summary(translated, time_latch, [new_event])["physical_pad_face"]
    else:
        capture["new_latch_site"] = {"status": "NOT_EVALUATED"}
    detected = np.flatnonzero(a["contact_count"] > 0)
    first_contact = float(times[detected[0]]) if len(detected) else None
    transition = latch_neighbourhood(a, time_latch, events)
    transition["recorded_formal_activations"] = activations
    with np.load(folder / "trace.npz", allow_pickle=False) as legacy:
        transition["terminal_gate_observation"] = {
            "time_s": times[-1], "legacy_runner_status": runner_metrics["status"],
            "legacy_recorded_load_fraction": legacy["load_fraction"][-1],
            "independently_replayed_load_at_last_applied_input": a["rho_load"][-1],
            "legacy_recorded_ctrl_nm": source["ctrl_nm"][-1],
            "last_completed_input_nm": inputs[-1] if len(inputs) else None,
            "legacy_force_grasp_N": legacy["force_grasp_n"][-1],
            "legacy_moment_grasp_Nm": legacy["moment_grasp_nm"][-1],
            "no_outgoing_interval_at_terminal_sample": True,
        }
    if time_latch is not None:
        transition["latch_wrench_20ms"] = force_window(a, time_latch - .01, time_latch + .01)
        post20 = relative_window(a, time_latch + 18., time_latch + 20.)
        post_ids, complete = window_indices(times, time_latch + 18., time_latch + 20.)
        if complete:
            post20["physical_interface_max_si"] = [np.max(np.linalg.norm(a["face_" + k][post_ids], axis=1))
                                                    for k in ("ep_W", "eR_G", "ev_W", "ew_W")]
    else:
        post20 = {"status": "NOT_EVALUATED"}
    if first_contact is not None:
        transition["first_contact_20ms"] = force_window(a, first_contact, first_contact + .020)
        if time_latch is not None:
            transition["first_contact_through_latch_plus_10ms"] = force_window(a, first_contact, time_latch + .01)
    else:
        transition["first_contact_20ms"] = {"status": "NOT_EVALUATED"}
    transition["first_contact_s"] = first_contact
    old_history = G0 / "runs" / name / "audit_trace.npz"
    with np.load(old_history, allow_pickle=False) as z:
        old_t, old_q, old_v = z["time_s"], z["qpos"], z["qvel"]
        old_inputs, old_eq = z["applied_ctrl_nm"], z["eq_active"]
    old_latch_index, = np.flatnonzero(np.any(np.diff(old_eq, axis=0), axis=1)) + 1
    k = min(len(times) - 1, event_index if event_index is not None else len(times) - 1, old_latch_index)
    prefix = {"samples_including_left_endpoint": k + 1, "time_s": times[k],
              "qpos_max_difference": np.max(abs(a["qpos"][:k+1] - old_q[:k+1])),
              "qvel_max_difference": np.max(abs(a["qvel"][:k+1] - old_v[:k+1])),
              "time_max_difference_s": np.max(abs(times[:k+1] - old_t[:k+1])),
              "actual_input_max_difference_nm": np.max(abs(inputs[:k] - old_inputs[:k])) if k else 0.}
    prefix["status"] = "PASS" if all(prefix[x] == 0. for x in ("qpos_max_difference", "qvel_max_difference",
                                                         "time_max_difference_s", "actual_input_max_difference_nm")) else "FAIL"
    conservation = {key: {"initial": a[key][0], "maximum_drift": np.max(np.linalg.norm(a[key] - a[key][0], axis=1))}
                    for key in ("P_W", "H_C_W")}
    replay = {"status": "PASS", "qpos_qvel_time_max_errors": errors, "masks_and_eq_match": masks_ok,
              "physical_steps": len(inputs), "t0_only": True, "controller_calls": 0, "event_times_s": seconds,
              "source_trace_sha256": sha(folder / "trace.npz"), "source_input": stream}
    np.savez_compressed(dest / "audit_trace.npz", **a)
    write(dest / "actuator_replay.json", dict(replay, audit_trace_sha256=sha(dest / "audit_trace.npz")))
    write(dest / "metrics.json", {"run_id": name, "model_id": identify["models"]["M1"], "model_sha256": sha(M1),
          "config_sha256": identify["effective_config_sha256"][name], "runner_status": runner_metrics["status"],
          "runner_failure_reason": runner_metrics.get("reason"), "legacy_online_safety_events": runner_metrics.get("actual_safety_violations", []),
          "trace_coverage_s": [times[0], times[-1]], "prelatch_pair": prefix, "capture": capture, "post20": post20,
          "latch_transition": transition, "safety": safety_summary(a, contract), "momentum": conservation,
          "energy": energy_summary(a), "acceleration": phase_acceleration(a, time_latch, first_contact),
          "capture_gate_limits_si": CAPTURE_LIMITS})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=list(CASES))
    audit(parser.parse_args().name)
