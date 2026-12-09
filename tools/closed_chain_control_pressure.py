"""Static actuator and internal-wrench support bounds on real dual-lock states."""

import argparse
import os

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[name] = "1"

import mujoco
import numpy as np
from scipy.optimize import linprog

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_closed_chain_control import benchmark as study
from v6_mujoco.dual_closed_chain_control.constrained_dynamics import ideal_kinematics, soft_weld_response
from v6_mujoco.dual_closed_chain_control.grasp_matrix import PORT_SCALE, grasp_matrix
from v6_mujoco.dual_closed_chain_control.relative_energy import locked_motion, relative_power, rigid_modes
from v6_mujoco.dual_closed_chain_control.safety import predict
from v6_mujoco.dual_opt_capture.detumbling import load_utilization

from .closed_chain_control_report import RESULTS


def limits(cost, gate, *, eq=None, rate=True):
    low, high = gate.lower_torque, gate.upper_torque
    if rate:
        low, high = np.maximum(low, -gate.rate), np.minimum(high, gate.rate)
    if np.any(low > high):
        return None
    records = []
    for direction in cost:
        answer = linprog(-direction, A_ub=gate.matrix, b_ub=gate.limit, A_eq=eq,
                         b_eq=None if eq is None else np.zeros(len(eq)), bounds=list(zip(low, high)),
                         method="highs")
        if not answer.success:
            return None
        if not gate.verify(answer.x, rate=rate):
            raise ValueError("The optimum of the inner safety approximation failed the physical-unit certificate")
        records.append(dict(support=float(direction @ answer.x), delta=answer.x,
                            smallest_affine_margin=float(np.min(gate.limit-gate.matrix@answer.x))))
    return records


def local_audit(plant, slew):
    model, data = plant.model, plant.data
    mass = mass_matrix(model, data)
    ports = interfaces(plant, data)
    observed = port_loads(plant, data, ports)["wrench_W"].ravel()
    response = soft_weld_response(plant, data, mass, ports)
    jacobian, drift = ideal_kinematics(plant, data, ports)
    entry = dict(time_s=float(data.time), max_speed_ratio=float(np.max(abs(data.qvel[plant.vj])/plant.speed)),
                 max_acceleration_rad_s2=float(np.max(abs(data.qacc[plant.vj]))),
                 actual_rho=load_utilization(observed), active_welds=int(data.eq_active.sum()))
    try:
        gate = predict(plant, data, ports, observed, response, jacobian, drift, slew)
    except ValueError as error:
        return dict(**entry, status="CURRENT_STATE_REJECTED", reason=str(error))

    grasp = grasp_matrix([port.target_p for port in ports], data.xipos[plant.target])
    net = grasp.matrix @ response.wrench_map
    internal = grasp.internal_basis.T @ (response.wrench_map / PORT_SCALE[:, None])
    directions = np.vstack((internal, -internal))
    rate = limits(directions, gate, eq=net)
    without_rate = limits(directions, gate, eq=net, rate=False)
    motors = limits(np.vstack((np.eye(model.nu), -np.eye(model.nu))), gate, rate=False)
    motion = locked_motion(plant, data, mass)
    offset, slope = relative_power(plant, data, motion, response)
    energy = limits((-slope,), gate)
    peak = None
    if motors is not None:
        unit = np.asarray([item["support"] for item in motors]).reshape(2, model.nu)
        peak = float(np.max(np.maximum(data.ctrl + unit[0], -data.ctrl + unit[1]) / plant.torque))
    if rate is not None:
        # Check a fixed-net endpoint with an independent native forward solve
        # on the diagnostic plant, never on the closed-loop experiment.
        delta = rate[0]["delta"]
        data.ctrl[:] = response.origin + delta
        mujoco.mj_forward(model, data)
        changed = port_loads(plant, data, ports)["wrench_W"].ravel()
        np.testing.assert_allclose(grasp.matrix @ (changed - observed), 0., atol=1.e-8, rtol=0.)
        endpoint = dict(rho=load_utilization(changed), net_difference=grasp.matrix @ (changed-observed),
                        predicted_difference=changed-response.at(response.origin+delta)[1])
        data.ctrl[:] = response.origin
        mujoco.mj_forward(model, data)
    else:
        endpoint = None
    return dict(**entry, status="FEASIBLE" if motors is not None else "INFEASIBLE",
                fixed_net_safe_with_slew=rate, fixed_net_safe_without_slew=without_rate, internal_basis=grasp.internal_basis,
                peak_motor_limit_fraction_within_weld_and_acceleration_gates=peak,
                minimum_relative_power_W=None if energy is None else offset-energy[0]["support"],
                energy_bound_W=-5.*motion.energy, endpoint_native_check=endpoint)


def audit(trial):
    directory = study.trial_directory(study.OUTPUT, trial)
    result, folder, config, trace = load_trial(directory/"result.json")
    settings = study.OptimalSettings(**result["plan"])
    adapter = study.adapter_for(config, settings, "D1")
    plant = adapter.truth_plant((folder/"model.xml").read_text(encoding="utf-8"))
    data, model = plant.data, plant.model
    for port in range(2):
        plant.latch(port)
    latches = np.flatnonzero(trace["latch_applied"] >= 0)
    if len(latches) != 2:
        raise ValueError("Pressure analysis requires a real double-lock trajectory")
    handover = latches[-1]
    rows = dict(second_lock=handover, braking=handover+50, final=len(trace["time_s"])-1)
    report = {}
    for label, i in rows.items():
        data.qpos[:], data.qvel[:], data.ctrl[:] = [trace[key][i] for key in ("qpos", "qvel", "ctrl_nm")]
        data.time = trace["time_s"][i]
        data.qacc_warmstart[:] = 0.
        mujoco.mj_forward(model, data)
        report[label] = local_audit(plant, settings.torque_slew_Nm_s)
    # Diagnostic-only pressure initial velocity. Add a tangent velocity at
    # fixed centroidal momentum until one joint reaches 97% of its speed limit.
    mass = mass_matrix(model, data)
    jacobian, _ = ideal_kinematics(plant, data, interfaces(plant, data))
    _, rigid = rigid_modes(plant, data)
    _, _, vh = np.linalg.svd(np.vstack((jacobian, rigid.T @ mass)), full_matrices=True)
    direction = vh[-1]
    joints = direction[plant.vj]
    v = data.qvel.copy()
    t = (.97*plant.speed-np.sign(joints)*v[plant.vj])/np.maximum(abs(joints), 1.e-15)
    data.qvel[:] = v + t.min()*direction
    mujoco.mj_forward(model, data)
    report["tangent_near_joint_speed"] = local_audit(plant, settings.torque_slew_Nm_s)
    report["tangent_near_joint_speed"].update(
        momentum_variation=rigid.T @ mass @ (data.qvel-v),
        closure_velocity_variation=jacobian @ (data.qvel-v))
    study.physical.write_atomic(RESULTS/f"actuator_pressure_{trial}.json", dict(
        source=result["raw_index_sha256"], integration_steps=0, scenarios=report))
    for label, evaluation in report.items():
        print(f"{label}: {evaluation['status']} speed ratio={evaluation['max_speed_ratio']:.6f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", nargs="?", default="F_D1_nominal")
    audit(parser.parse_args().trial)


if __name__ == "__main__":
    main()
