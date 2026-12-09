"""Independent fixed-input replay for capture refusal and phased public telemetry."""

import mujoco
import numpy as np

from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.dual_chain.dynamics import interfaces, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.symmetric_dual import engine
from v6_mujoco.symmetric_dual.contract import ACTUAL_LOAD, CAPTURE_LIMITS, CONFIRMATION
from v6_mujoco.symmetric_dual.sensing import Packet


def capture_refusal(plant, trace, result):
    """Reintegrate the recorded input and independently check its event refusal."""
    if result["stop_status"] != "UNCONFIRMED_ACTUAL_CONTACT" or np.any(trace["latch_applied"] >= 0):
        raise ValueError("This refusal verifier requires a failed real confirmation of the first port")
    model, data = plant.model, plant.data
    judge = Truth(plant)
    clocks = [ConfirmationWindow(model.opt.timestep, CONFIRMATION) for _ in range(2)]
    mujoco.mj_forward(model, data)
    initial = judge.observe(data)
    steps = trace["command_executed"]
    if not np.all(steps[:-1]) or steps[-1]:
        raise ValueError("A refusal trace must stop before the terminal integration")
    for index, time in enumerate(trace["time_s"]):
        mujoco.mj_forward(model, data)
        ports = interfaces(plant, data)
        load = port_loads(plant, data, ports)
        capture = np.array([port.values() for port in ports])
        ready = [clock.update(data.time, bool(load["contacts"][i] and 0. < load["normal_N"][i] <= 2.
                                and load["rho"][i] <= ACTUAL_LOAD and np.all(capture[i] <= CAPTURE_LIMITS)))
                 for i, clock in enumerate(clocks)]
        for name, observed in (("qpos", data.qpos), ("qvel", data.qvel), ("time_s", data.time),
                               ("eq_active", data.eq_active), ("precontact", load["contacts"]),
                               ("contact_normal_N", load["normal_N"]), ("rho_left", load["rho"]),
                               ("actual_confirmation_ready", ready), ("capture_si", capture)):
            np.testing.assert_allclose(observed, trace[name][index], rtol=0., atol=1.e-10, err_msg=name)
        if engine.safety(judge, data, ports, load, plant.clearance(data),
                         judge.gaps(data, ports), judge.observe(data), initial):
            raise ValueError(f"Replayed physical state violated an invariant at {time}")
        if steps[index]:
            data.ctrl[:] = trace["ctrl_nm"][index]
            mujoco.mj_forward(model, data)
            right_ports = interfaces(plant, data)
            right_load = port_loads(plant, data, right_ports)
            np.testing.assert_allclose(data.qacc[plant.vj], trace["joint_ddq_rad_s2"][index],
                                       atol=1.e-8, rtol=0.)
            np.testing.assert_allclose(right_load["wrench_local"], trace["load_local"][index],
                                       atol=1.e-8, rtol=0.)
            plant.step(trace["ctrl_nm"][index])
    request = int(trace["latch_requested"][-1])
    if request < 0 or trace["latch_approved"][-1] != request or ready[request]:
        raise ValueError("Terminal actual-contact refusal was not reproduced")
    return dict(status="PASS", refused_port=request, time_s=float(data.time),
                actual_confirmation_ready=ready, terminal_command_applied=False,
                integration_steps=int(steps.sum()), from_registered_t0=True)


def packet_schedule(policy, config, trace):
    """Check a declared change in pose delivery time and replay values only."""
    times = trace["time_s"]
    seen = trace["sensor_pose_present"]
    stamps = trace["sensor_pose_stamp_s"][seen]
    ages = times[seen] - stamps
    post = trace["sensor_latched"][seen].all(axis=1)
    base_delay = config["sensors"]["delay_s"]
    delay = config.get("post_lock_measurement", {}).get("pose_delay_s", 0.)
    np.testing.assert_allclose(ages, base_delay + delay*post, atol=1.e-9, rtol=0.)
    np.testing.assert_allclose(np.diff(stamps), config["sensors"]["pose_period_s"], atol=1.e-9, rtol=0.)
    if np.any(np.isfinite(trace["sensor_ideal_pose"])) or np.any(np.isfinite(trace["sensor_ideal_velocity"])):
        raise ValueError("Public replay cannot supply ground truth")
    command_error = 0.
    decisions = 0
    for i in np.flatnonzero(trace["control_decided"]):
        decision = policy.decide(Packet.from_record(trace, i, True))
        np.testing.assert_array_equal((int(decision.phase), decision.request, decision.approved),
                                     (trace["policy_phase"][i], trace["latch_requested"][i],
                                      trace["latch_approved"][i]))
        expected = trace["proposed_ctrl_nm"][i]
        if decision.command is None:
            if i != len(times)-1 or not np.isnan(expected).all():
                raise ValueError("Unexpected controller stop in public replay")
        else:
            np.testing.assert_allclose(decision.command, expected, atol=1.e-10, rtol=0.)
            command_error = max(command_error, float(np.max(abs(decision.command-expected))))
        for key, value in policy.prediction.estimate_record().items():
            np.testing.assert_allclose(value, trace[key][i], atol=1.e-12, rtol=0., equal_nan=True, err_msg=key)
        decisions += 1
    return dict(status="PASS", integration_steps=0, decisions=decisions, telemetry_packets=len(times),
                deliveries=len(stamps), delivery_age_min_max_s=[float(ages.min()), float(ages.max())],
                maximum_command_difference_nm=command_error, physical_truth_fields_supplied=False)


def phase_dynamics(plant, trace):
    """Reintegrate one complete input and localize generalized-force error by phase."""
    from tools.symmetric_dual_replay import independently_sum_momentum
    from v6_mujoco.dual_chain.dynamics import mass_matrix
    from v6_mujoco.mission_audit.physics import constraint_jacobian

    model, data = plant.model, plant.data
    judge = Truth(plant)
    mujoco.mj_forward(model, data)
    initial = judge.observe(data)
    steps = trace["command_executed"]
    events, stages = [], {}
    max_q, max_v, max_a = 0., 0., 0.
    if not np.all(steps[:-1]) or steps[-1]:
        raise ValueError("Expected a contiguous fixed-input run with a terminal state")
    for i, t in enumerate(trace["time_s"]):
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(t, data.time, rtol=0., atol=1.e-10)
        max_q = max(max_q, float(np.max(abs(data.qpos-trace["qpos"][i]))))
        max_v = max(max_v, float(np.max(abs(data.qvel-trace["qvel"][i]))))
        max_a = max(max_a, float(np.max(abs(data.qacc[plant.vj]-trace["qacc_left_rad_s2"][i]))))
        latch = int(trace["latch_applied"][i])
        if latch >= 0:
            plant.latch(latch)
            events.append(dict(port=latch,time_s=float(t)))
        if trace["second_forward"][i]:
            data.ctrl[:] = trace["ctrl_nm"][i]
            mujoco.mj_forward(model, data)
        np.testing.assert_array_equal(data.eq_active, trace["eq_active"][i])
        max_a = max(max_a, float(np.max(abs(data.qacc[plant.vj]-trace["joint_ddq_rad_s2"][i]))))
        ports = interfaces(plant, data)
        load = port_loads(plant, data, ports)
        np.testing.assert_allclose(load["wrench_local"], trace["load_local"][i], rtol=0., atol=1.e-8)
        linear, angular, _, _ = independently_sum_momentum(model, data, judge.bodies)
        current = dict(P_W=linear, H_C_W=angular)
        if engine.safety(judge, data, ports, load, plant.clearance(data), judge.gaps(data, ports), current, initial):
            raise ValueError(f"Physical safety disagreed at {t}")
        count = int(data.eq_active[plant.welds].sum())
        phase = ("capture_contact" if data.ncon else "precontact") if count == 0 else (
            "single_weld" if count == 1 else "dual_weld")
        stage = stages.setdefault(phase, dict(samples=0, maximum_generalized_force_residual=0.,
                                              maximum_regularized_weld_residual=0., violations=0))
        rows = constraint_jacobian(model, data)
        generalized = mass_matrix(model, data) @ data.qacc - data.qfrc_smooth - rows.T@data.efc_force
        value = float(np.max(abs(generalized)))
        stage["samples"] += 1
        stage["violations"] += int(value >= 1.e-7)
        if value >= stage["maximum_generalized_force_residual"]:
            stage.update(maximum_generalized_force_residual=value, time_s=float(t), sample=i,
                         active_constraints=data.nefc, contact_count=data.ncon,
                         solver_niter=data.solver_niter.copy())
        equality = data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
        residual = rows[equality] @ data.qacc + data.efc_R[equality]*data.efc_force[equality]-data.efc_aref[equality]
        stage["maximum_regularized_weld_residual"] = max(stage["maximum_regularized_weld_residual"],
                                                        float(np.max(abs(residual), initial=0.)))
        if steps[i]:
            plant.step(trace["ctrl_nm"][i])
    if len(events) != 2 or max_q > 1.e-10 or max_v > 1.e-9 or max_a > 1.e-7:
        raise ValueError("Independent fixed-input replay error exceeds the original tolerance")
    fixed = dict(status="PASS", integration_steps=int(steps.sum()), maximum_qpos_error=max_q,
                 maximum_qvel_error=max_v, maximum_joint_acceleration_error=max_a, events=events)
    passed = all(item["violations"] == 0 for item in stages.values())
    dynamics = dict(status="PASS" if passed else "FAIL", generalized_force_tolerance=1.e-7,
                    evidence_by_phase=stages)
    return fixed, dynamics
