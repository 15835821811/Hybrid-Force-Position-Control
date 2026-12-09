"""Independent replay and whole-campaign raw journal audit."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_capture_planning.simulation import replay
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.run import own_file


def audit_indices(study, ledger):
    blocks = 0
    checked = []
    for trial in ledger["trials"]:
        root = study / "runs" / trial
        row = physical.load_json(root / "analysis.json")
        expected = row.get("raw_index_sha256")
        index = root / "runs/capture/raw/index.json"
        if expected and physical.sha(index) != expected:
            raise ValueError(f"Raw index checksum differs: {trial}")
        if row.get("physical_result_sha256") and physical.sha(root / "result.json") != row["physical_result_sha256"]:
            raise ValueError(f"Physical receipt checksum differs: {trial}")
        if index.is_file():
            metadata = physical.load_json(index)
            for block in metadata["blocks"]:
                if physical.sha(index.parent / block["file"]) != block["sha256"]:
                    raise ValueError(f"Physical block checksum differs: {trial}/{block['file']}")
                blocks += 1
            checked.append(trial)
    return dict(status="PASS", trials_with_journals=len(checked), checksummed_blocks=blocks, sources=checked)


def nominal_sources(study, nominal):
    repeated = [row["id"] for row in nominal["verification"].values() if row["repeat_pass"]]
    # The equivalence anchor already has its frozen independent replay in R01.
    candidates = [row["id"] for row in nominal["candidates"]
                  if row["qualified"] and row["role"] != "reference-equivalence"]
    return [study / "runs" / name for name in dict.fromkeys([*repeated, *candidates])]


def run_one(source, destination):
    with own_file(destination.with_suffix(".lock")):
        if destination.is_file():
            existing = physical.load_json(destination)
            if existing["raw_index_sha256"] != physical.sha(source / "runs/capture/raw/index.json"):
                raise ValueError("Retained replay belongs to a different raw journal")
            return existing
        return replay(source, destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    parser.add_argument("--workers", type=int, default=4, choices=range(1, 9), metavar="1–8")
    options = parser.parse_args()
    directory = options.study / "replay"
    nominal = physical.load_json(options.study / "nominal.json")
    ledger = physical.load_json(options.study / "ledger.json")
    sources = nominal_sources(options.study, nominal)
    reserved = {source.name: physical.load_json(source / "analysis.json")["steps"] for source in sources}
    if len(sources) > 33 or sum(reserved.values()) > 429000:
        raise ValueError("Replay exceeds the registered nominal audit bound")
    with own_file(directory / "replay.lock"):
        physical.write_atomic(directory / "registered.json", dict(
            sources=reserved, total_step_cap=sum(reserved.values()), public_packet_integration_steps=0))
        reports = {}
        with ProcessPoolExecutor(max_workers=options.workers) as pool:
            tasks = {pool.submit(run_one, source, directory / (source.name + ".json")): source.name
                     for source in sources}
            for completed in as_completed(tasks):
                name = tasks[completed]
                report = completed.result()
                reports[name] = dict(status=report["status"], steps=report["steps"],
                                     raw_index_sha256=report["raw_index_sha256"], error=report.get("error"))
                print(f"{name} replay: {report['status']}", flush=True)
        heldout = options.study / "heldout"
        integrity = dict(nominal=audit_indices(options.study, ledger),
                         heldout=audit_indices(heldout, physical.load_json(heldout / "ledger.json")))
        boundaries = options.study / "boundaries"
        integrity["boundaries"] = audit_indices(boundaries, physical.load_json(boundaries / "ledger.json"))
        physical.write_atomic(directory / "summary.json", dict(replays=reports, raw_audit=integrity))
    return 0 if all(row["status"] == "PASS" for row in reports.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
