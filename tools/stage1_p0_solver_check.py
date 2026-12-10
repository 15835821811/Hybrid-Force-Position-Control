"""Reconstruct the solver inputs at the two archived Stage 1 P0 audit failures."""

import mujoco
import numpy as np

from tools.dual_capture_fusion_report import load_trial
from tools.symmetric_dual_replay import constraint_jacobian, interfaces, mass_matrix, port_loads
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.stage1_plan import OUTPUT, Stage1Settings
from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter


INTEGRATION_STATE = mujoco.mjtState.mjSTATE_INTEGRATION


def match_trajectory(plant, trace, i):
    """Use the existing fixed-input replay tolerances for state at this sample."""
    d = plant.data
    np.testing.assert_allclose(d.qpos, trace["qpos"][i], atol=1e-10, rtol=0.)
    np.testing.assert_allclose(d.qvel, trace["qvel"][i], atol=1e-9, rtol=0.)
    np.testing.assert_allclose(d.time, trace["time_s"][i], atol=1e-10, rtol=0.)
    np.testing.assert_array_equal(d.eq_active, trace["eq_active"][i])


def recover_forward_input(plant, trace, sample):
    """Replay only the pre-lock prefix to restore the native warm-start state."""
    m, d = plant.model, plant.data
    if np.any(trace["latch_applied"][:sample + 1] >= 0):
        raise ValueError("The single-state check expects a pre-lock sample")
    for i in range(sample + 1):
        match_trajectory(plant, trace, i)
        mujoco.mj_forward(m, d)
        np.testing.assert_allclose(d.qacc[plant.vj], trace["qacc_left_rad_s2"][i], atol=1e-7, rtol=0.)
        if not trace["second_forward"][i]:
            raise ValueError("The archived sample has no outgoing forward solve")
        d.ctrl[:] = trace["ctrl_nm"][i]
        if i == sample:
            state = np.empty(mujoco.mj_stateSize(m, INTEGRATION_STATE))
            mujoco.mj_getState(m, d, state, INTEGRATION_STATE)
            return state
        mujoco.mj_forward(m, d)
        np.testing.assert_allclose(d.qacc[plant.vj], trace["joint_ddq_rad_s2"][i], atol=1e-7, rtol=0.)
        plant.step(trace["ctrl_nm"][i])


def solve_at_state(plant, state, sample_data, tolerance, *, cold=False):
    m = plant.model
    d = mujoco.MjData(m)
    mujoco.mj_setState(m, d, state, INTEGRATION_STATE)
    if cold:
        d.qacc_warmstart[:] = 0.
    registered_tolerance = m.opt.tolerance
    m.opt.tolerance = tolerance
    try:
        mujoco.mj_forward(m, d)
    finally:
        m.opt.tolerance = registered_tolerance
    mass = mass_matrix(m, d)
    generalized = constraint_jacobian(m, d).T @ d.efc_force
    equation = mass @ d.qacc + d.qfrc_bias - d.qfrc_passive - d.qfrc_actuator - generalized
    native_equation = mass @ (d.qacc - d.qacc_smooth) - d.qfrc_constraint
    wrench = port_loads(plant, d, interfaces(plant, d))["wrench_local"]
    iterations = int(d.solver_niter[0])
    last = d.solver[iterations - 1] if iterations else None
    return dict(
        tolerance=tolerance,
        solver_iterations=iterations,
        contact_geom_pairs=[[int(c.geom1), int(c.geom2)] for c in d.contact],
        applied_welds=d.eq_active.copy(),
        max_generalized_force_residual=float(np.max(abs(equation))),
        max_native_constraint_residual=float(np.max(abs(native_equation))),
        max_force_map_difference=float(np.max(abs(generalized - d.qfrc_constraint))),
        max_joint_acceleration_error_rad_s2=float(np.max(abs(d.qacc[plant.vj] - sample_data["qacc"]))),
        max_local_wrench_component_error=float(np.max(abs(wrench - sample_data["wrench"]))),
        last_solver_improvement=None if last is None else last.improvement,
        last_solver_gradient=None if last is None else last.gradient,
    )


def inspect_case(run_id, diagnostic):
    result, folder, config, trace = load_trial(OUTPUT / "runs" / run_id / "result.json")
    adapter = OptimalAdapter(physical.Plan(), config, Stage1Settings(**result["plan"]))
    plant = adapter.truth_plant((folder / "model.xml").read_text(encoding="utf-8"))
    peak = diagnostic["peak_sample"]
    sample = peak["sample"]
    state = recover_forward_input(plant, trace, sample)
    sample_data = dict(qacc=trace["joint_ddq_rad_s2"][sample], wrench=trace["load_local"][sample])
    tolerance = float(plant.model.opt.tolerance)
    original = solve_at_state(plant, state, sample_data, tolerance)
    np.testing.assert_allclose(original["max_generalized_force_residual"], peak["generalized_force_residual"],
                               rtol=1e-8, atol=1e-12)
    np.testing.assert_allclose(original["max_joint_acceleration_error_rad_s2"], 0., atol=1e-7)
    np.testing.assert_allclose(original["max_local_wrench_component_error"], 0., atol=1e-5)
    np.testing.assert_equal(original["solver_iterations"], peak["solver_iterations"][0])
    tighter = solve_at_state(plant, state, sample_data, tolerance * .01)
    cold = solve_at_state(plant, state, sample_data, tolerance, cold=True)
    for observation in (original, tighter, cold):
        if observation["contact_geom_pairs"] != original["contact_geom_pairs"] or np.any(observation["applied_welds"]):
            raise ValueError("The numerical comparison changed the contact geometry or weld activity")
    return dict(
        source=f"runs/{run_id}/result.json", index_sha256=result["raw_index_sha256"], sample=sample,
        time_s=float(trace["time_s"][sample]), prefix_integration_steps=sample,
        formal_replay_status=diagnostic["original_judge"]["status"],
        balance_threshold=diagnostic["strict_threshold"], solver=mujoco.mjtSolver(plant.model.opt.solver).name,
        iteration_limit=int(plant.model.opt.iterations), archived_peak_residual=peak["generalized_force_residual"],
        registered_warm_start=original, tighter_warm_start=tighter, registered_cold_start=cold,
    )


def main():
    version = physical.environment()["mujoco"]
    diagnostics = physical.load_json(OUTPUT / "balance_diagnostic.json")
    ledger = physical.load_json(OUTPUT / "run_ledger.json")
    steps = sum(row["peak_sample"]["sample"] for row in diagnostics.values())
    total_steps = ledger["used_steps"] + steps
    if total_steps > ledger["total_cap_steps"]:
        raise ValueError("The study and diagnostic together exceed the registered step limit")
    cases = {run_id: inspect_case(run_id, row) for run_id, row in diagnostics.items()}
    output = dict(
        evidence_type="fixed_state_solver_diagnostic", mujoco_version=version,
        formal_search_and_replay_records="archived",
        archived_study_steps=ledger["used_steps"], integrated_prefix_steps=steps,
        total_steps_including_diagnostic=total_steps, study_step_limit=ledger["total_cap_steps"],
        diagnostic_forward_solves_per_sample=3, cases=cases,
    )
    physical.write_atomic(OUTPUT / "p0_solver_consistency.json", output)
    for run_id, case in cases.items():
        print(run_id, case["time_s"], case["registered_warm_start"], case["tighter_warm_start"], case["registered_cold_start"])


if __name__ == "__main__":
    main()
