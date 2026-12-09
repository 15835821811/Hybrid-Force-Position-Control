"""Audit dual-lock tangent dynamics on physical trajectory samples, without stepping."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.mission_audit.physics import point_jacobian
from v6_mujoco.symmetric_dual.engine import powers

from . import benchmark
from .constrained_dynamics import bilateral_inverse, ideal_acceleration, ideal_kinematics, soft_weld_response
from .grasp_matrix import PORT_SCALE, grasp_matrix
from .internal_wrench import realizability, spectrum
from .object_dynamics import corotation_error
from .relative_energy import locked_motion, relative_power


def errors(plant, truth):
    model, data = plant.model, plant.data
    ports = interfaces(plant, data)
    mass = mass_matrix(model, data)
    soft = soft_weld_response(plant, data, mass, ports)
    jac, drift = ideal_kinematics(plant, data, ports)
    mobility, schur = bilateral_inverse(mass, jac)
    scale = np.sqrt(np.diag(schur))
    jac_info = spectrum(jac * np.tile(np.repeat([1., .10], 3), 2)[:, None])
    force = data.qfrc_smooth.copy()
    actuation = np.eye(model.nv)[:, plant.vdrive]
    ideal_a, ideal_l = ideal_acceleration(mass, jac, force, drift)
    zeros = np.zeros((12, 12))
    kkt = np.block([[mass, -jac.T], [jac, zeros]])
    kkt_a = np.linalg.solve(kkt, np.r_[force, -drift])
    lift = np.linalg.solve(mass, jac.T)
    ideal_lambda_map = -np.linalg.solve(schur, jac @ np.linalg.solve(mass, actuation))
    np.testing.assert_allclose(mass @ (mobility @ actuation), actuation + jac.T @ ideal_lambda_map,
                               rtol=1.e-10, atol=1.e-10)

    grasp = grasp_matrix([port.target_p for port in ports], data.xipos[plant.target])
    from v6_mujoco.dual_chain.allocation import wrench_response
    ideal_wrench_map = wrench_response(plant, ports, ideal_lambda_map, jac, np.repeat(plant.welds, 6))
    motion = locked_motion(plant, data, mass)
    object_frame = corotation_error(model, data, plant.target, data.xipos[plant.target], motion)
    actual = truth.observe(data)
    wrench = port_loads(plant, data, ports)["wrench_W"].ravel()
    net, carried, internal = grasp.split(wrench)
    target_jacobian = point_jacobian(model, data, plant.target, data.xipos[plant.target])
    offset, _ = relative_power(plant, data, motion, soft)
    physical_acceleration = data.qacc.copy()
    values = {
        "mass_symmetry": np.max(abs(mass - mass.T)),
        "ideal_null_residual": np.max(abs(jac @ mobility)),
        "ideal_kkt_solution": np.max(abs(kkt_a - np.r_[ideal_a, ideal_l])),
        "ideal_acceleration_residual": np.max(abs(jac @ ideal_a + drift)),
        "soft_generalized_force_residual": np.max(abs(mass @ soft.acceleration - force - soft.jacobian.T @ soft.multiplier)),
        "soft_reference_residual": np.max(abs(soft.jacobian @ soft.acceleration +
                                        soft.regularizer * soft.multiplier - soft.reference)),
        "native_acceleration": np.max(abs(soft.acceleration - physical_acceleration)),
        "native_wrench": np.max(abs(soft.wrench - wrench)),
        "native_multiplier": np.max(abs(soft.multiplier - data.efc_force)),
        "net_virtual_work": np.max(abs((target_jacobian.T @ net)[plant.tv] - data.qfrc_constraint[plant.tv])),
        "internal_net": np.max(abs(grasp.matrix @ internal)),
        "normalized_projection_orthogonality": abs((internal / PORT_SCALE) @ (carried / PORT_SCALE)),
        "wrench_reconstruction": np.max(abs(wrench - carried - internal)),
        "rigid_work_orthogonality": np.max(abs(motion.rigid.T @ mass @ motion.relative_velocity)),
        "relative_energy": abs(motion.energy - actual["K_relative_J"]),
        "locked_inertia": np.max(abs(motion.inertia - actual["I_locked_W"])),
        "angular_momentum": np.max(abs(motion.momentum[3:] - actual["H_C_W"])),
        "native_relative_power": abs(offset - (sum(powers(model, data)) + motion.geometry_power)),
    }
    # Independent native forward derivative with all fourteen motor axes.
    probes = np.eye(model.nu) * 1.e-4
    for name in ("torque_acceleration_fd", "torque_wrench_fd", "torque_multiplier_fd"):
        values[name] = 0.
    for i, perturbation in enumerate(probes):
        result = []
        for sign in (-1., 1.):
            data.ctrl[:] = soft.origin + sign * perturbation
            data.qacc_warmstart[:] = 0.
            mujoco.mj_forward(model, data)
            result.append((data.qacc.copy(), port_loads(plant, data, ports)["wrench_W"].ravel(), data.efc_force.copy()))
        maps = (soft.acceleration_map, soft.wrench_map, soft.multiplier_map)
        for key, mapping, a, b in zip(("torque_acceleration_fd", "torque_wrench_fd", "torque_multiplier_fd"),
                                       maps, *result):
            values[key] = max(values[key], np.max(abs((b - a) / 2.e-4 - mapping[:, i])))

    # Directional derivatives at the logged velocity and acceleration. The
    # compact body sum is evaluated independently on both perturbations.
    q, v = data.qpos.copy(), data.qvel.copy()
    h = 1.e-5
    gradients = []
    for sign in (-1., 1.):
        data.qpos[:] = q
        mujoco.mj_integratePos(model, data.qpos, v, sign * h)
        data.qvel[:] = v + sign * h * physical_acceleration
        data.ctrl[:] = soft.origin
        mujoco.mj_forward(model, data)
        sample = truth.observe(data)
        r = data.xipos[plant.target] - sample["center_W"]
        reference = np.r_[sample["P_W"] / sample["mass_kg"] + np.cross(sample["omega_locked_W"], r),
                          sample["omega_locked_W"]]
        gradients.append((sample["I_locked_W"], sample["K_relative_J"], sample["twist_T_W"] - reference,
                          np.r_[sample["P_W"], sample["H_C_W"]]))
    idir, edir, odir, hdir = [(b - a) / (2. * h) for a, b in zip(*gradients)]
    values.update(inertia_rate_fd=np.max(abs(idir - motion.inertia_rate)),
                  relative_power_fd=abs(edir - offset + motion.twist @ hdir),
                  object_acceleration_fd=np.max(abs(odir - object_frame.jacobian @ physical_acceleration - object_frame.drift)))
    return dict(errors={k: float(v) for k, v in values.items()}, ideal_condition=float(np.linalg.cond(
                schur / scale[:, None] / scale[None, :])), soft_condition=soft.condition,
                ideal_jacobian=jac_info, ideal_tangent_dim=model.nv-jac_info["rank"],
                soft_actuator=realizability(grasp, soft.wrench_map, plant.torque),
                ideal_actuator=realizability(grasp, ideal_wrench_map, plant.torque))


def audit(trial):
    from tools.dual_capture_fusion_report import load_trial

    directory = benchmark.trial_directory(benchmark.OUTPUT, trial)
    _, folder, config, trace = load_trial(directory / "result.json")
    adapter = benchmark.OptimalAdapter(benchmark.Plan(), config, benchmark.OptimalSettings(**config["fusion"]))
    plant = adapter.truth_plant((folder / "model.xml").read_text(encoding="utf-8"))
    truth = Truth(plant)
    candidates = np.flatnonzero(np.all(trace["eq_active"], axis=1))
    if not len(candidates):
        raise ValueError("No double lock in the source trajectory")
    first, final = candidates[[0, -1]]
    indices = np.unique(np.r_[first, first + 1, first + 5, first + 20, first + 100,
                              first + 250, first + 500, first + 1000, first + 2000, final])
    for port in np.flatnonzero(trace["eq_active"][first][plant.welds]):
        plant.latch(int(port))
    data = plant.data
    records = []
    for index in indices[indices <= final]:
        data.qpos[:], data.qvel[:], data.ctrl[:] = [trace[key][index] for key in ("qpos", "qvel", "ctrl_nm")]
        data.time = trace["time_s"][index]
        data.qacc_warmstart[:] = 0.
        mujoco.mj_forward(plant.model, data)
        records.append(dict(index=int(index), time_s=float(data.time), **errors(plant, truth)))
    greatest = {name: max(row["errors"][name] for row in records) for name in records[0]["errors"]}
    limits = {name: 1.e-7 for name in greatest}
    limits.update(ideal_kkt_solution=1.e-6, object_acceleration_fd=5.e-6, inertia_rate_fd=5.e-7,
                  torque_wrench_fd=1.e-5, torque_acceleration_fd=1.e-5, torque_multiplier_fd=1.e-5)
    failures = {name: value for name, value in greatest.items() if value > limits[name]}
    path = benchmark.OUTPUT / f"dynamics_{trial}.json"
    benchmark.physical.write_atomic(path, dict(source=trial, status="FAIL" if failures else "PASS", failures=failures,
                                              max_errors=greatest, limits=limits, samples=records, integration_steps=0))
    print(f"{len(records)} samples: {failures or 'PASS'}")
    return not failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial")
    return 0 if audit(parser.parse_args().trial) else 1


if __name__ == "__main__":
    raise SystemExit(main())
