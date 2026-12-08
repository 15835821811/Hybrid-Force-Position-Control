"""Run one complete nominal fusion trajectory and retain its physical-step ledger."""

from dataclasses import asdict
import re

from . import evaluate as physical
from .fusion import FusionSettings
from .plan import Plan
from .run import own_file, receipt

START_COMMIT = "e80a7b2571413a85d6013ad971e81ededb146356"
STEP_CAP = 200_000


def run_nominal(directory, settings_path, name):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
        raise ValueError("The run identifier must be a simple directory name")
    settings = FusionSettings(**physical.load_json(settings_path))
    plan, horizon = Plan(), "post20"
    identity = physical.physical_identity(plan, "nominal", horizon, fusion=settings)
    reservation = physical.HORIZONS[horizon][1]
    path = directory / "progress.json"
    output = directory / "runs" / name
    with own_file(directory / "study.lock"):
        progress = physical.load_json(path) if path.is_file() else dict(
            start_commit=START_COMMIT, step_cap=STEP_CAP, used_steps=0, completed=[],
            viable_method=None, blocker=None, pending=None, next_command=None)
        if progress["start_commit"] != START_COMMIT or progress["step_cap"] != STEP_CAP:
            raise ValueError("Study ledger does not match the frozen start or step cap")
        pending = progress["pending"]
        if pending is not None:
            previous_path = directory / pending["result"]
            previous = receipt(previous_path) if previous_path.is_file() else None
            if previous is not None and previous["input_sha256"] != pending["input_sha256"]:
                raise ValueError("Pending result identity does not match its reservation")
            progress["used_steps"] += previous["steps"] if previous else pending["reserved_steps"]
            progress["completed"].append(dict(
                **pending, steps=previous["steps"] if previous else None,
                status=previous["status"] if previous else "INTERRUPTED_RESERVATION"))
            if previous and previous["physical_pass"]:
                progress["viable_method"] = pending["result"]
            progress["pending"] = None
            physical.write_atomic(path, progress)

        if (output / "result.json").is_file():
            result = receipt(output / "result.json")
            if result["input_sha256"] != identity:
                raise ValueError("Existing trajectory has a different controller or settings. Use a new run ID.")
            print(f"{name}: {result['status']}; {result['steps']} steps (retained)")
            return
        if output.exists():
            raise FileExistsError(f"Interrupted trajectory retained at {output}. Use a new run ID.")
        if progress["used_steps"] + reservation > STEP_CAP:
            raise RuntimeError("Physics step cap would be exceeded")

        entry = dict(id=name, input_sha256=identity, code_sha256=physical.code_identity(),
                     settings=asdict(settings), reserved_steps=reservation,
                     result=(output / "result.json").relative_to(directory).as_posix())
        progress["pending"] = entry
        physical.write_atomic(path, progress)
        result = physical.evaluate_candidate(plan, "nominal", horizon,
                                             dict(id=name, max_steps=reservation, timeout_s=720.),
                                             output, fusion=settings)
        progress["pending"] = None
        progress["used_steps"] += result["steps"]
        progress["completed"].append(dict(**entry, steps=result["steps"], status=result["status"]))
        if result["physical_pass"]:
            progress["viable_method"] = entry["result"]
        progress["blocker"] = None if result["physical_pass"] else result["status"]
        physical.write_atomic(path, progress)
        print(f"{name}: {result['status']}; {result['steps']} steps; study total {progress['used_steps']}")
