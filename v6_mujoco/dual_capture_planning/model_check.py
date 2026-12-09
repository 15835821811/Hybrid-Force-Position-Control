"""Numerically audit the model on reconstructed, independently integrated states."""

import mujoco
import numpy as np

from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.dual_opt_capture.adapter import Step2Adapter
from v6_mujoco.dual_opt_capture.plan import Plan

from .configuration import double_lock_configuration, joint_task_map
from .impact_dynamics import active_weld_jacobian, constrained_inverse_mass, predict
from .kinematics import balance_residual, capture_geometry, relative_energy, rigid_velocity_map, weld_rows
from .readback import AnalysisState, load_run


def check_jacobian(plant, data):
    velocity = np.random.default_rng(61813).normal(size=plant.model.nv)
    epsilon = 1e-6
    frames = []
    for sign in (-1., 1.):
        perturbed = mujoco.MjData(plant.model)
        perturbed.qpos[:] = data.qpos
        mujoco.mj_integratePos(plant.model, perturbed.qpos, velocity, sign * epsilon)
        mujoco.mj_forward(plant.model, perturbed)
        tip = perturbed.site_xpos[plant.tool]
        goal = perturbed.site_xpos[plant.goal]
        frames.append(tip - goal)
    derivative = (frames[1] - frames[0]) / (2. * epsilon)
    analytic = np.array([port.relative_J[:3] @ velocity for port in interfaces(plant, data)])
    return float(np.max(abs(derivative - analytic)))


def check_model(run_directory):
    result, config, xml, trace = load_run(run_directory)
    latches = result["qualification"]["latches"]
    if not result["physical_pass"] or len(latches) != 2:
        raise ValueError("The audit needs a qualified frozen trace with both events")
    adapter = Step2Adapter(Plan(), config)
    plant = adapter.truth_plant(xml)
    isolated = AnalysisState(plant)
    independent = Truth(plant)
    steps = [0, round(latches[0]["time_s"] / .002) - 1,
             round(latches[0]["time_s"] / .002), round(latches[1]["time_s"] / .002),
             len(trace["time_s"]) - 1]
    sums = []
    for tick in steps:
        data = isolated.sample(trace, tick)
        M = mass_matrix(plant.model, data)
        Z = rigid_velocity_map(plant, data)
        locked = data.eq_active[plant.welds].astype(bool)
        geom = capture_geometry(plant, data)
        A = active_weld_jacobian(geom, locked)
        K = constrained_inverse_mass(M, A)
        truth = independent.observe(data)
        expected = np.r_[truth["P_W"], truth["H_C_W"]]
        record = dict(tick=tick, active_welds=int(locked.sum()),
                      actual_weld_rows=int(len(weld_rows(plant, data))),
                      min_mass_eigenvalue=float(np.linalg.eigvalsh(M)[0]),
                      newton_euler_residual=float(np.max(abs(balance_residual(plant, data)))),
                      momentum_difference=float(np.max(abs(Z.T @ M @ data.qvel - expected))),
                      energy_difference_J=abs(relative_energy(M, Z, data.qvel) - truth["K_relative_J"]),
                      corotation_relative_jacobian_error=float(np.max(abs(geom.relative_jacobian_W @ Z))),
                      relative_translation_fd_error=float(check_jacobian(plant, data)),
                      constrained_mobility_tangency=float(np.linalg.norm(A @ K)),
                      constrained_mobility_residual=float(np.linalg.norm(K @ M @ K - K)),
                      constrained_basis_dimension=int(plant.model.nv - np.linalg.matrix_rank(A)
                                                     if len(A) else plant.model.nv))
        if not np.all(locked):
            task, drift = joint_task_map(plant, data, M)
            actual = np.concatenate([port.relative_twist for port, active in
                                     zip(interfaces(plant, data), locked) if not active])
            record.update(open_task_rank=int(np.linalg.matrix_rank(task)),
                          affine_task_residual=float(np.linalg.norm(task @ data.qvel[plant.vj]+drift-actual)))
            impact = predict(plant, data, M, np.flatnonzero(~locked), locked, data.subtree_com[0])
            record["impact_momentum_residual"] = float(np.linalg.norm(impact["total_momentum_increment_W"]))
        else:
            record["double_lock"] = double_lock_configuration(plant, data, M)
        sums.append(record)
    limits = dict(newton_euler_residual=1.e-8, momentum_difference=1.e-9,
                  energy_difference_J=1.e-10, corotation_relative_jacobian_error=1.e-10,
                  relative_translation_fd_error=1.e-7, constrained_mobility_tangency=1.e-9,
                  constrained_mobility_residual=1.e-8, affine_task_residual=1.e-10,
                  impact_momentum_residual=1.e-9)
    passed = all(
        row["min_mass_eigenvalue"] > 0
        and row["actual_weld_rows"] == 6 * row["active_welds"]
        and row["constrained_basis_dimension"] == 26 - 6 * row["active_welds"]
        and all(row.get(key, 0.) <= tolerance for key, tolerance in limits.items())
        for row in sums
    )
    return dict(status="PASS" if passed else "FAIL", run_id=result["id"],
                source_raw_index_sha256=result["raw_index_sha256"],
                samples=sums, tolerances=limits, physical_steps=0)
