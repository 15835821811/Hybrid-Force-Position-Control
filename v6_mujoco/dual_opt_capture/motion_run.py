"""Run one registered continuous capture trial with ideal target motion input."""

import argparse
from pathlib import Path
import re

from .run import own_file, receipt
from . import evaluate as physical
from .motion_sync import MotionSync
from .plan import Plan
from .synchronized import OptimalSettings


ROOT = physical.PROJECT_ROOT
REGISTRATION = ROOT / "configs/dual_opt_capture/motion_sync_v1.json"
ARCHIVE = ROOT / "output/dual_opt_capture/optimal_sync_detumbling"


def trial(output, method, case, attempt, variant="full"):
    registration = physical.load_json(REGISTRATION)
    if case not in registration["cases"]:
        raise ValueError(f"Unknown registered case {case}")
    source = receipt(ARCHIVE / "runs" / registration["baseline_run"] / "result.json")
    controller = OptimalSettings(**source["plan"])
    options = dict(registration["observation"])
    if method == "D":
        options.update(registration["closed_chain"])
    elif variant != "full":
        raise ValueError("Closed-chain variants require method D")
    options.update(closed_internal_feedback=variant != "no-internal", closed_shape_control=variant != "no-shape")
    motion = MotionSync(method=method, **options)
    identity = physical.physical_identity(Plan(), case, "post20", fusion=controller, motion_sync=motion)
    # Each attempt has its own directory and each result carries its exact input hash.
    label = method if variant == "full" else f"{method}_{variant}"
    name = f"{label}_{case}_{attempt}"
    directory = output.resolve() / "runs" / name
    with own_file(directory / "run.lock"):
        if (directory / "result.json").exists():
            result = receipt(directory / "result.json")
            if result["input_sha256"] != identity:
                raise ValueError("An existing result has different inputs. Supply a new attempt name.")
            return result
        reservation = dict(name=name, baseline_commit=registration["baseline_commit"],
                           input_sha256=identity, code_sha256=physical.code_identity(),
                           scene=physical.scene_contract(), registration=registration)
        physical.write_atomic(directory / "registration.json", reservation)
        budget = dict(id=name, max_steps=registration["physics_steps_per_attempt"],
                      timeout_s=registration["integration_timeout_s"])
        return physical.evaluate_candidate(Plan(), case, "post20", budget, directory,
                                           fusion=controller, motion_sync=motion)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--method", choices=("A", "B", "C", "D"), default="A")
    parser.add_argument("--case", default="nominal")
    parser.add_argument("--attempt", default="01")
    parser.add_argument("--variant", choices=("full", "no-internal", "no-shape"), default="full")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_-]{1,24}", args.attempt):
        parser.error("--attempt must be 1–24 ASCII letters, digits, hyphens or underscores")
    result = trial(args.output, args.method, args.case, args.attempt, args.variant)
    print(f"{result['id']} {result['status']} ({result['steps']} physical steps)", flush=True)
    if result.get("error"):
        print(result["exception_traceback"], flush=True)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
