"""Locate balance residuals from failed fixed-input replays without changing the judge."""

from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import inspect
import sys

import numpy as np

from tools import symmetric_dual_replay as referee
from v6_mujoco.dual_opt_capture import evaluate as physical, stage1
from v6_mujoco.dual_opt_capture.run import own_file, receipt
from v6_mujoco.dual_opt_capture.stage1_plan import OUTPUT


def diagnose(job):
    source, first = inspect.getsourcelines(referee.fixed_input)
    monitor_line = first + next(i for i, line in enumerate(source) if "wrench_difference = " in line)
    rows = []
    largest = None

    def observe(frame, event, _):
        nonlocal largest
        if event != "line" or frame.f_lineno != monitor_line:
            return observe
        state = frame.f_locals
        magnitude = state["hard_residual"]
        if magnitude < 1e-7:
            return observe
        model, data = state["m"], state["d"]
        force_map_difference = float(np.max(np.abs(state["generalized"] - data.qfrc_constraint)))
        native_error = (referee.mass_matrix(model, data) @ (data.qacc - data.qacc_smooth)
                        - data.qfrc_constraint)
        row = dict(sample=state["i"], time_s=float(state["t"]), generalized_force_residual=magnitude,
                   dof=int(np.argmax(abs(state["equation"]))), contact_count=data.ncon,
                   active_welds=data.eq_active.copy(), solver_iterations=data.solver_niter.copy(),
                   native_constraint_equation_residual=float(np.max(abs(native_error))),
                   force_map_difference=force_map_difference)
        rows.append(row)
        if largest is None or magnitude > largest["generalized_force_residual"]:
            largest = row
        return observe

    def select(frame, event, _):
        if event == "call" and frame.f_code is referee.fixed_input.__code__:
            return observe
        return None

    prior = sys.gettrace()
    try:
        sys.settrace(select)
        audit = stage1.replay(job)
    finally:
        sys.settrace(prior)
    trace = dict(source=job["source"], input_sha256=job["input_sha256"], original_judge=audit,
                 strict_threshold=1e-7, exceeding_samples=rows, peak_sample=largest,
                 steps=audit["steps"], wall_s=audit["wall_s"])
    physical.write_atomic(Path(job["directory"]) / "result.json", dict(result=trace, sha256=physical.digest(trace)))
    return trace


def main():
    original = physical.load_json(OUTPUT / "replay_audit.json")
    failed = [a for a in original.values() if a["status"] == "FAIL" and a["steps"] > 0
              and "Arrays are not less-ordered" in a["fixed_input"].get("error", "")]
    with own_file(OUTPUT / "study.lock"), ProcessPoolExecutor(max_workers=2) as pool:
        study = stage1.Study(OUTPUT, pool, 2, inherited=None, replay_only=True)
        jobs = []
        figures = {}
        for audit in failed:
            source = next(r for r in study.ledger["entries"] if r["id"] == audit["source"])
            run_id = "balance_diagnostic_" + source["id"]
            folder = OUTPUT / "diagnostics" / run_id
            previous = next((r for r in study.ledger["entries"] if r["id"] == run_id), None)
            if previous is not None:
                if study.path_for(previous).exists():
                    figures[source["id"]] = receipt(study.path_for(previous))
                continue
            row = dict(id=run_id, source=source["id"], scenario=source["scenario"], role="balance_diagnostic",
                       phase="validation", horizon="replay", input_sha256=audit["input_sha256"],
                       result=(folder / "result.json").relative_to(OUTPUT).as_posix())
            budget = study.reserve(row, source["steps"])
            row["horizon"] = "balance_diagnostic"
            study.ledger["entries"].append(row)
            if budget:
                jobs.append((row, dict(id=run_id, source=source["id"], source_path=str(study.path_for(source)),
                                       directory=str(folder), input_sha256=audit["input_sha256"], budget=budget)))
        study.save()
        futures = [pool.submit(diagnose, job) for _, job in jobs]
        for (row, _), future in zip(jobs, futures):
            try:
                result = future.result()
                if result["steps"] > row["reserved_steps"] or result["input_sha256"] != row["input_sha256"]:
                    raise ValueError(f"Balance diagnostic exceeded or invalidated its reservation: {row['id']}")
                row.update(status="DIAGNOSTIC_COMPLETE", steps=result["steps"], wall_s=result["wall_s"])
                figures[row["source"]] = result
            except Exception as exc:
                row.update(status="NOT_EVALUATED", reason=repr(exc), steps=row["reserved_steps"])
            study.save()
        physical.write_atomic(OUTPUT / "balance_diagnostic.json", figures)
        print({k: v["peak_sample"] for k, v in figures.items()})


if __name__ == "__main__":
    main()
