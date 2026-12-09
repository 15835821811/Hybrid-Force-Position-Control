"""Certify choices on the shared measured pool using frozen replay receipts."""

import argparse
from pathlib import Path

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_capture_planning.objective import METHODS, method_axes, nondominated
from v6_mujoco.dual_opt_capture import evaluate as physical


def select(rows, method):
    front = nondominated(rows, lambda row: method_axes(method, row["objective"]))
    return min(front, key=lambda row: (row["objective"]["scores"][method], row["id"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    options = parser.parse_args()
    study = options.study
    nominal = physical.load_json(study/"nominal.json")
    replay = physical.load_json(study/"replay/summary.json")["replays"]
    anchor = "reference_equivalence"
    candidates = [row for row in nominal["candidates"] if row["qualified"]]
    accepted = [row for row in candidates if row["id"] == anchor or replay[row["id"]]["status"] == "PASS"]
    rejected = {row["id"]: replay[row["id"]]["error"] for row in candidates if row not in accepted}
    chosen = {"P0": nominal["verification"]["P0"], **{m: select(accepted, m) for m in METHODS}}
    if replay[chosen["P0"]["id"]]["status"] != "PASS":
        raise ValueError("The independent nominal P0 representative was not replayed")

    references = physical.load_json(study/"selected_references.json")
    transfer = {}
    for m, row in chosen.items():
        match = next((name for name, ref in references.items() if ref == row["reference"]), None)
        transfer[m] = match
        if match is not None:
            verification = nominal["verification"][match]
            if replay[verification["id"]]["status"] != "PASS":
                raise ValueError(f"The independently repeated {match} source did not pass replay")
    measured_front = nondominated(accepted, lambda row: row["objective"]["measured_axes"])
    report = dict(
        original_nominal_sha256=physical.sha(study/"nominal.json"),
        original_replay_sha256=physical.sha(study/"replay/summary.json"),
        original_holdout_sha256=physical.sha(study/"heldout/validation.json"),
        status="PASS", measured_physically_qualified=len(candidates), certified=len(accepted),
        shared_replay_certified_pareto=[row["id"] for row in measured_front],
        failed_full_replay=rejected, certified_representatives=chosen,
        validation_reference_transfer=transfer,
        qualification="Frozen physical qualification, fixed inputs, force balance and public packets",
    )
    if any(source is None for source in transfer.values()):
        report["status"] = "VALIDATION_REQUIRED"
    physical.write_atomic(study/"certified_nominal.json", report)
    print(f"{len(accepted)}/{len(candidates)} fully certified; held-out sources {transfer}")
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
