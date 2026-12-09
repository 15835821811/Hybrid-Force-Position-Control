"""Locate a frozen replay force-balance failure without altering the integration."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_capture_planning.readback import load_run
from v6_mujoco.dual_capture_planning.simulation import adapter_for_case
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.synchronized import OptimalSettings
from v6_mujoco.mission_audit.physics import constraint_jacobian
from tools import symmetric_dual_replay as referee


def diagnose(source, destination):
    result, cfg, xml, trace = load_run(source)
    adapter = adapter_for_case(cfg, OptimalSettings(**result["plan"]), None)
    source_steps = result["steps"]
    native_mass = referee.mass_matrix
    original_step = mujoco.mj_step
    samples = []
    maximum = 0.
    steps = 0

    def inspect(model, data):
        nonlocal maximum
        matrix = native_mass(model, data)
        generalized = constraint_jacobian(model, data).T @ data.efc_force
        error = matrix @ data.qacc + data.qfrc_bias - data.qfrc_passive - data.qfrc_actuator - generalized
        residual = float(np.max(abs(error)))
        maximum = max(maximum, residual)
        if residual >= 1.e-7:
            samples.append(dict(
                time_s=data.time, dof=int(np.argmax(abs(error))), residual=residual,
                solver_iterations=data.solver_niter.copy(), efc_types=data.efc_type.copy(),
                constraints=data.nefc, contacts=data.ncon, active_welds=int(data.eq_active.sum()),
                native_force_residual=float(np.max(abs(matrix @ data.qacc-data.qfrc_smooth-data.qfrc_constraint))),
                smooth_force_residual=float(np.max(abs(matrix @ data.qacc_smooth-data.qfrc_smooth))),
                constraint_force_readback_error=float(np.max(abs(data.qfrc_constraint-generalized))),
                external_applied=bool(np.any(data.qfrc_applied) or np.any(data.xfrc_applied)),
                acceleration_from_smooth_response_residual=float(np.max(abs(
                    data.qacc - data.qacc_smooth - np.linalg.solve(matrix, generalized)))),
                engine_warning_count=sum(item.number for item in data.warning),
            ))
        return matrix

    def truth(content, *args, **options):
        return adapter.truth_plant(content)

    def count_steps(model, data, nstep=1):
        nonlocal steps
        if steps + nstep > source_steps:
            raise RuntimeError("Registered diagnostic step bound exceeded")
        steps += nstep
        return original_step(model, data, nstep)

    status, error = "PASS", None
    try:
        with patch.object(referee, "Plant", truth), patch.object(referee, "mass_matrix", inspect), patch.object(
                mujoco, "mj_step", count_steps):
            referee.fixed_input(xml, cfg, trace)
    except (AssertionError, ValueError) as failure:
        status, error = "FAIL", str(failure)
    report = dict(source=result["id"], threshold=1.e-7, maximum_residual=maximum,
                  samples_above_threshold=samples, steps=steps, frozen_replay_status=status,
                  raw_index_sha256=result["raw_index_sha256"], error=error)
    physical.write_atomic(destination, report)
    return dict(id=result["id"], status=status, residual=maximum, count=len(samples), steps=steps)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    parser.add_argument("--source", action="append", help="Run ID from the study, at most twice")
    parser.add_argument("--output", type=Path, help="Fresh diagnostic output directory")
    options = parser.parse_args()
    study = options.study
    sources = options.source or ["verify-nominal-d5be45b91fb6", "nominal-nominal-27c4e865a2b5"]
    if not 1 <= len(sources) <= 2 or len(set(sources)) != len(sources):
        parser.error("Choose one or two distinct sources")
    target = options.output or study / "replay_diagnostics"
    target.mkdir(exist_ok=False)
    physical.write_atomic(target / "registration.json", dict(sources=sources, step_cap=26000,
                          per_source_step_cap=13000, stops="original frozen referee and raw source length"))
    with ProcessPoolExecutor(max_workers=2) as pool:
        rows = [pool.submit(diagnose, study / "runs" / name, target / (name+".json")) for name in sources]
        reports = [row.result() for row in rows]
    physical.write_atomic(target/"summary.json", reports)
    for report in reports:
        print(report, flush=True)


if __name__ == "__main__":
    main()
