"""Continuous physical evaluation using the Step 2 engine and independent windows."""
from contextlib import contextmanager
from dataclasses import asdict
from functools import lru_cache
from hashlib import sha256
import json
import os
from pathlib import Path
import platform
import sys
from time import perf_counter
from unittest.mock import patch

from .adapter import ARCHIVE, PROJECT_ROOT, STEP2, Step2Adapter, legacy
from .plan import BASELINE, LAYOUT_SHA, MODEL_SHA, Plan, wrap_angle

import mujoco
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

from v6_mujoco.full_chain.journal import Journal, read
from v6_mujoco.mission_audit.common import G5, plain, sha
from v6_mujoco.mission_audit.metrics import window_indices

SCENE = PROJECT_ROOT / "models/flexiv_rizon4s_symmetric_cubes_single_arm_home.xml"
LAYOUT = PROJECT_ROOT / "output/dual_arm_symmetric_no_wheel_v2/single_arm_home/layout.json"
CASES = dict(nominal="L01_nominal20_loadfix", public2ms="L02_public2ms20_loadfix",
             right_reference="L03_nominal20_rightfirst_loadfix", delay10="R01_delay_10ms",
             inertia25="R06_inertia_plus25", com_inertia="R08_com_offset_inertia")
HORIZONS = {"short": (2., 4000), "post20": (20., 13000), "post60": (60., 33000)}
DT = .002
THREAD_VARS = ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS")
LITE_FIELDS = set("""
time_s qpos qvel actuator_torque_nm qacc_left_rad_s2 joint_ddq_rad_s2 joint_q_rad joint_dq_rad_s
eq_active precontact contact_normal_N rho_left rho_ports rho_load load_left_local load_local
clearance_margin_m capture_si actual_confirmation_ready power_left_W power_right_W command_executed
latch_requested latch_approved latch_applied arm_shape_angle_actual_rad arm_shape_reference_rad
shape_mode shape_rank shape_singular_values shape_scale shape_task_residual_m_s shape_primary_residual_m_s
shape_weld_residual_si shape_ref_rate_rad_s shape_tracking_error_rad P_W H_C_W H_group_C_W
projected_task_residual_m_s projected_weld_twist_si
H_group_spin_W H_group_orbital_C_W K_total_J K_relative_J decomposition_residual_J T_BT v_rel_B
w_rel_B v_naive_B corotation_B_residual_W corotation_T_residual_W twist_B_W twist_T_W
I_locked_W omega_locked_W sensor_ideal_pose sensor_ideal_velocity
""".split())


def load_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def digest(value):
    return sha256(json.dumps(plain(value), ensure_ascii=False, allow_nan=False, sort_keys=True,
                            separators=(",", ":")).encode("utf-8")).hexdigest()


def write_atomic(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f"{path.name}.{os.getpid()}.pending")
    with temporary.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(plain(value), stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def environment():
    exact = dict(mujoco="3.3.2", numpy="1.26.4", scipy="1.11.2")
    actual = dict(mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__)
    threads = {name: os.environ.get(name) for name in THREAD_VARS}
    if actual != exact or set(threads.values()) != {"1"}:
        raise RuntimeError(f"Frozen numerical dependencies and single-thread settings required: {actual}, {threads}")
    return dict(**actual, threads=threads, python=platform.python_version(), platform=platform.platform())


@lru_cache(maxsize=1)
def code_identity():
    files = [*STEP2.glob("*.py"), *PROJECT_ROOT.joinpath("v6_mujoco").rglob("*.py"),
             PROJECT_ROOT / "tools/symmetric_dual_replay.py"]
    # The dispatcher/config/optimizer identities are committed separately in the study.
    files = [p for p in files if p != Path(__file__).with_name("run.py")]
    return digest({p.relative_to(PROJECT_ROOT).as_posix(): sha(p) for p in sorted(files)})


def case_config(case, plan, *, ideal_motion=False):
    if case not in CASES and case not in {f"BT{i:02d}" for i in range(1, 11)}:
        raise ValueError(f"Unregistered case: {case}")
    archived = load_json(ARCHIVE / "runs" / CASES.get(case, case) / "effective_config.json")
    config = archived["effective"]
    if digest(config) != archived["effective_sha256"]:
        raise ValueError("Archived Step 2 effective configuration hash mismatch")
    if ideal_motion and case == "inertia25":
        nominal = case_config("nominal", plan)
        # Vary only mass and inertia in the matched known-state comparison.
        for key in ("truth_mass_factor", "truth_inertia_factor"):
            nominal[key] = config[key]
        config = nominal
    config.update(first_port=plan.first_port, approach_s=plan.approach_duration_s,
                  stagger_s=plan.port_stagger_s)
    return config


def physical_identity(plan, case, horizon, *, fusion=None, motion_sync=None):
    parameters = plan.physical_parameters() if fusion is None else asdict(fusion)
    if motion_sync is not None:
        parameters = dict(controller=parameters, motion_sync=asdict(motion_sync))
    return digest(dict(baseline=BASELINE, code=code_identity(), model=MODEL_SHA, layout=LAYOUT_SHA,
                       parameters=parameters, case=case, dt_s=DT,
                       effective_config=case_config(case, plan, ideal_motion=motion_sync is not None), horizon=horizon,
                       recording="light" if horizon == "short" else "full", environment=environment(),
                       objective=plan.objective_definition_id))


def scene_contract():
    if sha(SCENE) != MODEL_SHA or sha(LAYOUT) != LAYOUT_SHA:
        raise ValueError("Frozen nominal model or layout digest mismatch")
    legacy()
    from v6_mujoco.dual_chain.engine import Truth
    from v6_mujoco.symmetric_dual.contract import (
        ACTUAL_LOAD, CAPTURE_LIMITS, CONFIRMATION, H_DRIFT, JOINT_ACCELERATION_LIMIT,
        LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT, P_DRIFT, PREDICTED_LOAD, WINDOWS,
    )

    config = case_config("nominal", Plan())
    adapter = Step2Adapter(Plan(), config)
    plant = adapter.truth_plant(SCENE.read_text(encoding="utf-8"))
    model, data = plant.model, plant.data
    archived = load_json(ARCHIVE / "runs" / CASES["nominal"] / "effective_config.json")["initial"]
    np.testing.assert_array_equal(data.qpos, archived["qpos"])
    np.testing.assert_array_equal(data.qvel, archived["qvel"])
    np.testing.assert_array_equal(data.qpos[plant.tq[:3]], [.79, 0., 0.])
    np.testing.assert_array_equal(model.body_mass[[plant.base, plant.target]], [500., 20.])
    np.testing.assert_allclose(model.body_inertia[[plant.base, plant.target]], [[20.833333333]*3, [.3]*3],
                               atol=5e-10, rtol=0.)
    np.testing.assert_array_equal(model.opt.gravity, np.zeros(3))
    layout = load_json(LAYOUT)
    for index, side in enumerate(("left", "right")):
        np.testing.assert_array_equal(data.qpos[plant.qj[index*7:(index+1)*7]],
                                      layout["initial"][side + "_joints_rad"])
    dimensions = [model.nq, model.nv, model.nu, model.neq, model.nmocap]
    assert dimensions == [28, 26, 14, 2, 0] and data.time == 0.
    assert model.opt.timestep == DT and model.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4
    assert config["capture_deadline_s"] == 6. and config["gap_m"] == .035 and config["alignment_s"] == 2.
    clearance = dict(zip([p.name for p in plant.collision_pairs], Truth(plant).minimum_clearance))
    return dict(schema_version=1, baseline_commit=BASELINE, model_sha256=MODEL_SHA, layout_sha256=LAYOUT_SHA,
                model_path=SCENE.relative_to(PROJECT_ROOT).as_posix(),
                layout_path=LAYOUT.relative_to(PROJECT_ROOT).as_posix(), environment=environment(),
                nq_nv_nu_neq_nmocap=dimensions, gravity_m_s2=model.opt.gravity, integrator="RK4",
                dt_s=DT, initial_qpos=data.qpos, initial_qvel=data.qvel, base_qpos_indices=plant.bq,
                base_mass_kg=model.body_mass[plant.base], base_principal_inertia_kg_m2=model.body_inertia[plant.base],
                target_mass_kg=model.body_mass[plant.target],
                target_principal_inertia_kg_m2=model.body_inertia[plant.target],
                joint_ranges_rad=plant.range, joint_speed_rad_s=plant.speed, actuator_torque_nm=plant.torque,
                per_pair_clearance_min_m=clearance, capture_deadline_s=config["capture_deadline_s"],
                capture_limits_si=CAPTURE_LIMITS, confirmation_s=CONFIRMATION,
                confirmation_samples=round(CONFIRMATION / DT) + 1, confirmation_normal_N="0 < N <= 2",
                predicted_rho=PREDICTED_LOAD, actual_rho=ACTUAL_LOAD,
                acceleration_rad_s2=JOINT_ACCELERATION_LIMIT, predicted_acceleration_rad_s2=3.65,
                closed_port_pose_si=[LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT],
                momentum_drift_si=dict(linear=P_DRIFT, angular=H_DRIFT),
                relative_limits=G5, windows=dict(inherited=WINDOWS, common_s=[0, 6], cap_after_second_s=2,
                                                 event_before_after_s=[.04, .5], long_after_second_s=60),
                effective_config=case_config("nominal", Plan()),
                gate_sources=["v6_mujoco/symmetric_dual/contract.py", "v6_mujoco/symmetric_dual/engine.py",
                              "v6_mujoco/dual_chain/engine.py", "v6_mujoco/mission_audit/common.py",
                              "v6_mujoco/symmetric_dual/evaluate.py"])


def integrate_pair(a, b, time):
    """Trapezoids from a tick's outgoing value to the next tick's incoming value."""
    return np.tensordot(np.diff(time), .5 * (a[:-1] + b[1:]), axes=1)


def segment_energy(trace, start_tick, end_tick):
    use = slice(start_tick, end_tick + 1)
    time = trace["time_s"][use]
    incoming, outgoing = trace["power_left_W"][use], trace["power_right_W"][use]
    work = integrate_pair(outgoing, incoming, time)
    energy = trace["K_total_J"]
    change = float(energy[end_tick] - energy[start_tick])
    return dict(window_s=[time[0], time[-1]], kinetic_change_J=change,
                actuator_positive_J=integrate_pair(np.maximum(outgoing[:, 0], 0.), np.maximum(incoming[:, 0], 0.), time),
                actuator_negative_J=integrate_pair(np.minimum(outgoing[:, 0], 0.), np.minimum(incoming[:, 0], 0.), time),
                passive_J=work[1], weld_J=work[2], other_contact_limit_J=work[3],
                residual_J=change - work.sum())


def measurements(trace, latches, base_qpos_indices):
    t = trace["time_s"]
    common, common_ok = window_indices(t, 0., 6.)
    n = trace["contact_normal_N"]
    contact = trace["precontact"]
    rho_left, rho_right = trace["rho_left"], trace["rho_ports"]
    rho = np.maximum(rho_left, rho_right)
    events = []
    for i in range(2):
        event = next((event for event in latches if event["port"] == i), None)
        requests = np.flatnonzero(trace["latch_requested"] == i)
        approvals = np.flatnonzero(trace["latch_approved"] == i)
        entry = np.flatnonzero(contact[:, i])
        positive = np.flatnonzero(contact[:, i] & (n[:, i] > 0.))
        event_time = None if event is None else event["time_s"]
        k = len(t) - 1 if event is None else int(round(event_time / DT))
        pre = slice(0, k + 1)
        touches = contact[pre, i] & (n[pre, i] > 0.)
        sample = dict(port=i, first_contact_s=None if not len(entry) else t[entry[0]],
                      first_positive_contact_s=None if not len(positive) else t[positive[0]],
                      first_contact_relative_speed_si=None if not len(entry) else trace["capture_si"][entry[0], i, 2:],
                      first_requested_s=None if not len(requests) else t[requests[0]], requests=len(requests),
                      first_approved_s=None if not len(approvals) else t[approvals[0]], approvals=len(approvals),
                      actual_latch_s=event_time, pre_latch_normal_peak_N=float(np.max(n[pre, i])),
                      normal_peak_N=float(np.max(n[:, i])),
                      pre_latch_normal_impulse_Ns=np.trapz(n[pre, i], t[pre]) if event is not None else None,
                      pre_latch_detachments=int(np.count_nonzero(touches[:-1] & ~touches[1:])))
        if event is not None:
            before, complete = window_indices(t, event_time - .04, event_time)
            after, post_complete = window_indices(t, event_time, event_time + .5)
            before_both = np.vstack((rho[before[:-1]], rho_left[k]))
            after_both = np.vstack((rho_right[k], rho[after[1:]]))
            normal = n[before, i]
            sample.update(
                confirmation_start_s=event["confirmation_start_s"],
                actual_confirmation_start_s=event["actual_confirmation_start_s"],
                confirmation_samples=len(before), confirmation_positive=bool(
                    complete and np.all(contact[before, i]) and np.all((normal > 0.) & (normal <= 2.))),
                actual_rho_both=event["actual"]["rho"], predicted_rho_both=event["predicted"]["rho"],
                rho_event_left=rho_left[k], rho_event_right=rho_right[k],
                rho_pre_40ms_both=np.max(before_both, axis=0),
                rho_post_0p5s_both=np.max(after_both, axis=0) if post_complete else None,
                confirmation_capture_max_si=np.max(trace["capture_si"][before, i], axis=0),
            )
        events.append(sample)

    result = dict(events=events, end_s=t[-1], common_window_complete=common_ok,
                  cap_window_complete=False, metrics=None, diagnostics=None)
    if len(latches) != 2 or not common_ok:
        return result
    second = latches[-1]["time_s"]
    cap, covered = window_indices(t, 0., second + 2.)
    stab, stab_ok = window_indices(t, second, second + 2.)
    result["cap_window_complete"] = bool(covered and stab_ok)
    if not result["cap_window_complete"]:
        return result

    omega = np.linalg.norm(trace["twist_B_W"][common, 3:], axis=1)
    base_q = np.asarray(base_qpos_indices)[3:][[1, 2, 3, 0]]
    attitude = Rotation.from_quat(trace["qpos"][common][:, base_q])
    force_l, force_r = trace["load_left_local"][cap], trace["load_local"][cap]
    force_impulse = integrate_pair(np.linalg.norm(force_r[:, :, :3], axis=2),
                                   np.linalg.norm(force_l[:, :, :3], axis=2), t[cap])
    moment_impulse = integrate_pair(np.linalg.norm(force_r[:, :, 3:], axis=2),
                                    np.linalg.norm(force_l[:, :, 3:], axis=2), t[cap])
    # A fixed window ends at the incoming sample. A subsequent command issued
    # by a longer run at that same timestamp belongs to the following interval.
    cap_rho = np.vstack((rho[cap[:-1]], rho_left[cap[-1]]))
    common_rho = np.vstack((rho[common[:-1]], rho_left[common[-1]]))
    result["metrics"] = dict(
        B_omega_rad_s=float(np.sqrt(np.trapz(omega**2, t[common]) / 6.)),
        B_R_rad=float(np.max((attitude[0].inv() * attitude).magnitude())),
        base_rate_peak_rad_s=float(np.max(omega)),
        base_attitude_path_rad=float(np.sum((attitude[:-1].inv() * attitude[1:]).magnitude())),
        L=float(np.max(cap_rho)), rho_cap_by_port=np.max(cap_rho, axis=0),
        rho_common_by_port=np.max(common_rho, axis=0), rho_full_by_port=np.max(rho, axis=0),
        C_normal_Ns=[event["pre_latch_normal_impulse_Ns"] for event in events],
        S_integral_Js=np.trapz(trace["K_relative_J"][stab], t[stab]),
        E_rel_at_2_s_J=trace["K_relative_J"][stab[-1]], force_impulse_cap_Ns=force_impulse,
        moment_impulse_cap_Nms=moment_impulse,
    )

    levels = [
        np.linalg.norm(trace["v_rel_B"], axis=1) <= G5["relative_linear_m_s"],
        np.linalg.norm(trace["w_rel_B"], axis=1) <= G5["relative_angular_rad_s"],
        np.max(np.abs(trace["joint_dq_rad_s"]), axis=1) <= G5["joint_speed_rad_s"],
    ]
    good = np.flatnonzero(np.all(levels, axis=0) & (t >= second - 1e-9))
    segments = np.split(good, np.flatnonzero(np.diff(good) > 1) + 1) if len(good) else []
    stable = next((segment for segment in segments if len(segment) >= 501), None)
    cov = slice(0, cap[-1] + 1)
    actual = trace["arm_shape_angle_actual_rad"][cov]
    expected = trace.get("arm_shape_reference_rad", np.full_like(trace["arm_shape_angle_actual_rad"], np.nan))[cov]
    active = np.all(np.isfinite(expected), axis=1)
    observed = wrap_angle(actual - actual[0])
    result["diagnostics"] = dict(
        stable_after_latch_s=None if stable is None else t[stable[0]] - second,
        subsequent_exit_s=None if stable is None or stable[-1] == len(t)-1 else t[stable[-1]+1],
        actual_shape_peak_from_home_rad=np.max(np.abs(observed), axis=0),
        actual_shape_at_latch2_rad=actual[stab[0]], actual_shape_at_2s_rad=actual[stab[-1]],
        reference_peak_from_home_rad=np.max(np.abs(wrap_angle(expected[active] - actual[0])), axis=0)
            if np.any(active) else None,
        shape_error_rms_rad=np.sqrt(np.mean(wrap_angle(expected[active] - actual[active])**2, axis=0))
            if np.any(active) else None,
        base_displacement_peak_m=float(np.max(np.linalg.norm(
            trace["qpos"][common][:, np.asarray(base_qpos_indices)[:3]]
            - trace["qpos"][0, np.asarray(base_qpos_indices)[:3]], axis=1))),
        base_linear_speed_peak_m_s=float(np.max(np.linalg.norm(trace["twist_B_W"][common, :3], axis=1))),
        omega_base_final_rad_s=float(np.linalg.norm(trace["twist_B_W"][-1, 3:])),
        omega_target_final_rad_s=float(np.linalg.norm(trace["twist_T_W"][-1, 3:])),
        omega_locked_final_rad_s=float(np.linalg.norm(trace["omega_locked_W"][-1])),
        H_C_W_final=trace["H_C_W"][-1],
    )
    inertia = trace["I_locked_W"][-1]
    axes, directions = np.linalg.eigh(inertia)
    H = trace["H_C_W"][-1]
    alignment = abs(float(directions[:, -1] @ H)) / np.linalg.norm(H) if np.any(H) else None
    result["diagnostics"].update(
        inertia_eigenvalues_final_kg_m2=axes,
        principal_axis_angle_final_deg=None if alignment is None or axes[-1] - axes[-2] < 1e-8
            else np.rad2deg(np.arccos(np.clip(alignment, 0., 1.))),
        locked_rotation_excess_final_J=.5 * (H @ np.linalg.solve(inertia, H) - H @ H / axes[-1]),
    )
    i0 = int(round(min(event["first_contact_s"] for event in events) / DT))
    i1 = int(round(latches[0]["time_s"] / DT))
    i2 = stab[0]
    parts = dict(approach=(0, i0), contact_to_first_lock=(i0, i1), single_lock=(i1, i2),
                 post_0_to_2=(i2, stab[-1]))
    if t[-1] >= second + 20. - 1e-9:
        parts["post_2_to_20"] = (stab[-1], int(round((second + 20.) / DT)))
    result["diagnostics"]["segment_energy"] = {label: segment_energy(trace, *ticks) for label, ticks in parts.items()}
    result["diagnostics"]["latch_power_left_right_W"] = [
        [trace[field][index] for field in ("power_left_W", "power_right_W")] for index in (i1, i2)]
    return result


def shape_diagnostics(trace):
    active = trace["shape_rank"] >= 0
    answer = {}

    def peak(field, mask):
        values = trace[field][mask]
        finite = values[np.isfinite(values)]
        return None if not finite.size else float(np.max(finite))

    for mask, label in ((active & (trace["shape_mode"] == 0), "M0"),
                        (active & (trace["shape_mode"] == 1), "M1")):
        if not np.any(mask):
            continue
        singular = trace["shape_singular_values"][mask]
        answer[label] = dict(samples=int(mask.sum()), ranks=np.unique(trace["shape_rank"][mask]),
                             singular_value_minimum=np.min(singular[:, :12 if label == "M0" else 6], axis=0),
                             speed_or_shape_limited_ticks=int(np.count_nonzero(trace["shape_scale"][mask] < 1. - 1e-12)),
                             peak_scaled_task_error_m_s=peak("shape_task_residual_m_s", mask),
                             peak_weld_twist_residual_si=peak("shape_weld_residual_si", mask),
                             peak_primary_clip_delta_m_s=peak("shape_primary_residual_m_s", mask),
                             reference_rate_peak_rad_s=np.max(abs(trace["shape_ref_rate_rad_s"][mask]), axis=0),
                             tracking_error_peak_rad=np.max(abs(trace["shape_tracking_error_rad"][mask]), axis=0))
    return answer


def failure_reason(q, refusals, info, horizon):
    status = q["status"]
    if status == "COMPLETED":
        capture = q["qualified_capture"] and all(event.get("confirmation_positive") for event in info["events"])
        if not capture or not info["cap_window_complete"]:
            return "INCOMPLETE_PHYSICAL_EVIDENCE"
        if horizon != "short" and not q["qualified_relative"]:
            return "RELATIVE_HOLD_GATE"
        return None
    if status == "ESTIMATE_UNRELIABLE":
        return status
    if "LATCH" in status or status == "UNCONFIRMED_ACTUAL_CONTACT" or (status == "CAPTURE_TIMEOUT" and refusals):
        return "LATCH_REFUSED"
    if status == "CAPTURE_TIMEOUT":
        return status
    if status in ("NONFINITE", "EXTERNAL_FORCE_OR_SOLVER_WARNING"):
        return "NUMERICAL_ERROR"
    return "HARD_LIMIT_VIOLATION" if status != "IMPLEMENTATION_ERROR" else "NUMERICAL_ERROR"


def assess_record(run_folder, trace, plant, horizon, steps, decision_times_ns):
    q = load_json(run_folder / "qualification.json")
    assert q["raw_index_sha256"] == sha(run_folder / "raw/index.json")
    assert q["physical_steps"] == steps == len(trace["time_s"]) - 1
    np.testing.assert_allclose(trace["time_s"], DT*np.arange(steps + 1), atol=5e-10, rtol=0.)
    assert np.isnan(trace["sensor_ideal_pose"]).all() and np.isnan(trace["sensor_ideal_velocity"]).all()
    info = measurements(trace, q["latches"], plant.bq)
    refusals = load_json(run_folder / "refused_latches.json")
    failure = failure_reason(q, refusals, info, horizon)
    pass_label = "SAFE_COMPLETE_PREFIX" if horizon == "short" else "PASS"
    safety = dict(max_rho=q["max_rho"], max_joint_acceleration_rad_s2=q["max_acceleration_rad_s2"],
                  min_joint_margin_rad=float(np.min(np.minimum(trace["joint_q_rad"] - plant.range[:, 0],
                                                                plant.range[:, 1] - trace["joint_q_rad"]))),
                  min_joint_speed_margin_rad_s=float(np.min(plant.speed - abs(trace["joint_dq_rad_s"]))),
                  min_actuator_margin_nm=float(np.min(plant.torque - abs(trace["actuator_torque_nm"]))),
                  min_margin_m_by_pair=dict(zip([pair.name for pair in plant.collision_pairs],
                                                np.min(trace["clearance_margin_m"], axis=0))),
                  momentum_drift=q["momentum_drift"])
    decision_ms = np.array(decision_times_ns) * 1e-6
    decision_timing = None if not len(decision_ms) else dict(
        samples=len(decision_ms), mean_ms=np.mean(decision_ms), p95_ms=np.percentile(decision_ms, 95),
        p99_ms=np.percentile(decision_ms, 99), max_ms=np.max(decision_ms),
        beyond_2ms=int(np.count_nonzero(decision_ms > 2.)))
    return dict(status=failure or pass_label, stop_status=q["status"], physical_pass=failure is None,
                qualification=q, safety=safety, refusals=refusals, **info, decision_timing=decision_timing,
                shape=shape_diagnostics(trace), raw_index_sha256=q["raw_index_sha256"], raw_directory="runs/capture/raw")


def evaluate_candidate(plan, case, horizon, budget, directory, *, fusion=None, motion_sync=None):
    """Start at the frozen keyframe. The policy factory closes only over the public config."""
    started = perf_counter()
    token, timeout_s = budget["max_steps"], budget["timeout_s"]
    duration, nominal_steps = HORIZONS[horizon]
    assert 0 < token <= nominal_steps
    legacy()
    from v6_mujoco.symmetric_dual import engine

    identity = physical_identity(plan, case, horizon, fusion=fusion, motion_sync=motion_sync)
    if sha(SCENE) != MODEL_SHA or sha(LAYOUT) != LAYOUT_SHA:
        raise ValueError("Frozen inputs changed")
    config = case_config(case, plan, ideal_motion=motion_sync is not None)
    config.update(window={"short": "dual_opt_prefix", "post20": "relative20",
                          "post60": "dual_opt_long"}[horizon], post_latch_s=duration)
    if motion_sync is not None:
        from .motion_sync import MotionSyncAdapter
        config.update(first_port=None, stagger_s=0., alignment_s=fusion.alignment_s,
                      approach_s=fusion.approach_s, fusion=asdict(fusion),
                      motion_sync=asdict(motion_sync), measurement="known_target_second_order")
        adapter = MotionSyncAdapter(plan, config, fusion, motion_sync)
    elif fusion is None:
        adapter = Step2Adapter(plan, config)
    else:
        from .fusion import FusionAdapter
        config.update(first_port=None, stagger_s=0., alignment_s=fusion.alignment_s,
                      approach_s=fusion.approach_s, fusion=asdict(fusion))
        if "shape_offsets_rad" in config["fusion"]:
            from .synchronized import OptimalAdapter
            adapter = OptimalAdapter(plan, config, fusion)
        else:
            adapter = FusionAdapter(plan, config, fusion)
    directory = Path(directory)
    result_data = dict(id=budget["id"], input_sha256=identity, case=case, horizon=horizon, plan=plan.as_dict(),
                       effective_config_sha256=digest(config), status="INFRA_INTERRUPTED", physical_pass=False)
    if fusion is not None:
        result_data["plan"] = asdict(fusion)
    steps = 0
    integration_s = 0.
    journal_s = 0.
    init_s = None
    loop_stop = None
    run_folder = directory / "runs/capture"

    @contextmanager
    def guarded_operation(*args, **kwargs):
        original = mujoco.mj_step

        def counted_step(model, data, nstep=1):
            nonlocal steps, integration_s
            before = perf_counter()
            if before - started >= timeout_s or steps + nstep > token:
                raise TimeoutError("Reserved per-candidate time or physical-step limit")
            steps += nstep
            try:
                return original(model, data, nstep)
            finally:
                integration_s += perf_counter() - before

        with patch.object(mujoco, "mj_step", counted_step):
            yield

    class MeasuredJournal(Journal):
        def __init__(self, path, chunk_size=512):
            nonlocal init_s
            super().__init__(path, chunk_size)
            init_s = perf_counter() - started

        def append(self, row):
            nonlocal journal_s
            then = perf_counter()
            super().append(row if horizon != "short" else {k: row[k] for k in LITE_FIELDS})
            journal_s += perf_counter() - then

        def close(self):
            nonlocal loop_stop, journal_s
            loop_stop = perf_counter()
            try:
                self.commit()
                self.trace = read(self.path)
                return self.trace
            finally:
                journal_s += perf_counter() - loop_stop

    journals = []

    def make_journal(*args, **kwargs):
        journal = MeasuredJournal(*args, **kwargs)
        journals.append(journal)
        return journal

    try:
        windows = {"dual_opt_prefix": (0., 2.), "dual_opt_long": (58., 60.)}
        with adapter.engine_factories(engine), patch.multiple(
            engine, operation=guarded_operation, Journal=make_journal
        ), patch.dict(engine.WINDOWS, windows):
            engine.run("capture", config, development=False, run_output=directory,
                       minimum_end_s=6. if horizon == "short" else 0.,
                       positive_confirmation=True, extra_record=adapter.extra_record)
        if horizon != "short":
            times_file = run_folder / "decision_times_ns.npy"
            np.save(times_file, np.array(adapter.decision_times_ns, dtype=np.int64))
        result_data.update(assess_record(run_folder, journals[0].trace, adapter.plant, horizon, steps,
                                         adapter.decision_times_ns))
        if fusion is not None:
            trace = journals[0].trace
            for mode, label in enumerate(("M0", "M1")):
                if label not in result_data["shape"]:
                    continue
                selected = (trace["shape_rank"] >= 0) & (trace["shape_mode"] == mode)
                for key in ("projected_task_residual_m_s", "projected_weld_twist_si"):
                    valid = trace[key][selected & np.isfinite(trace[key])]
                    result_data["shape"][label][key] = None if not len(valid) else float(np.max(valid))
    except Exception as exc:
        import traceback
        result_data.update(status="INFRA_INTERRUPTED", physical_pass=False, error=repr(exc),
                           exception_traceback=traceback.format_exc())
    total_s = perf_counter() - started
    result_data.update(steps=steps, timing=dict(
        total_s=total_s, initialization_s=init_s, integration_s=integration_s, journal_s=journal_s,
        closed_loop_wall_s=None if loop_stop is None else loop_stop - started - init_s,
        postprocess_s=None if loop_stop is None else total_s - (loop_stop - started)),
        attempt_dir=str(directory))
    write_atomic(directory / "result.json", dict(result=result_data, sha256=digest(result_data)))
    return plain(result_data)
