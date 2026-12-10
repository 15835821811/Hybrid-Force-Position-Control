"""Run registered Stage 2 cases with process isolation and a global step budget."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import asdict
import os
from pathlib import Path
from time import time

from .adapter import METHODS, Stage2Adapter
from .scenes import baseline, blind_scenarios, formal_scenarios, precision_scene, registration, settings


DEFAULT = baseline.PROJECT_ROOT / "output/dual_robust_capture_stage2"
STEP_CAP = 2_500_000
PER_RUN = 13_000
WALL_CAP_S = 4 * 60 * 60


def run_case(job):
    scenario, method, directory, deadline = job
    directory.mkdir(parents=True, exist_ok=False)
    with (directory / "worker.log").open("w", encoding="utf-8") as stream:
        with redirect_stdout(stream), redirect_stderr(stream):
            return baseline.evaluate_candidate(
                baseline.Plan(), "nominal", "post20",
                dict(id=directory.name, max_steps=PER_RUN, timeout_s=min(720., max(.001, deadline - time()))),
                directory, fusion=settings(), adapter_factory=Stage2Adapter,
                config_overrides=scenario.config(method), scene_transform=precision_scene,
            )


def result_receipt(path):
    envelope = baseline.load_json(path)
    row = envelope["result"]
    if envelope["sha256"] != baseline.digest(row):
        raise ValueError(f"Result receipt hash mismatch: {path}")
    return row


def load_run(path):
    result = result_receipt(path)
    folder = path.parent / "runs/capture"
    cfg = baseline.load_json(folder / "config.json")
    index = folder / "raw/index.json"
    model = folder / "model.xml"
    if baseline.sha(index) != result["raw_index_sha256"] or baseline.sha(model) != cfg["model_id"]:
        raise ValueError(f"Run record identity mismatch: {folder}")
    return result, cfg, model.read_text(encoding="utf-8"), baseline.read(index.parent)


def compile_ledger(root):
    entries = []
    earliest = time()
    for path in sorted(root.rglob("result.json")):
        row = result_receipt(path)
        relative = path.relative_to(root).as_posix()
        entries.append(dict(path=relative, id=row["id"], status=row["status"], steps=row["steps"],
                            wall_s=row["timing"]["total_s"]))
        earliest = min(earliest, path.stat().st_mtime - row["timing"]["total_s"])
    for path in sorted(root.glob("replays/*/replay.json")):
        row = baseline.load_json(path)
        entries.append(dict(path=path.relative_to(root).as_posix(), id=row["id"], status=row["status"],
                            steps=row["steps"], wall_s=row["wall_s"]))
    previous = root / "run_ledger.json"
    if previous.exists():
        earliest = min(earliest, baseline.load_json(previous)["started_unix_s"])
    return dict(started_unix_s=earliest, step_cap=STEP_CAP, wall_cap_s=WALL_CAP_S,
                wall_s=time() - earliest, steps=sum(row["steps"] for row in entries), entries=entries)


def execute(root, phase, workers, *, cases=None, methods=None, label="development"):
    for name in baseline.THREAD_VARS:
        os.environ[name] = "1"
    baseline.environment()
    root.mkdir(parents=True, exist_ok=True)
    ledger = compile_ledger(root)
    deadline = ledger["started_unix_s"] + WALL_CAP_S
    if phase == "blind":
        scenarios = blind_scenarios()
        methods = ("R0", "R3") if methods is None else methods
    else:
        scenarios = formal_scenarios()
        methods = tuple(METHODS) if methods is None else methods
    if cases is not None:
        unknown = set(cases) - {case.label for case in scenarios}
        if unknown:
            raise ValueError(f"Unknown cases: {sorted(unknown)}")
        scenarios = [case for case in scenarios if case.label in cases]
    folder = root / ("development" if phase == "dev" else phase)
    if phase == "dev":
        folder /= label
    else:
        registry = registration()
        protocol = dict(code_sha256=baseline.code_identity(), controller=asdict(settings()),
                        environment=baseline.environment(), registered=registry)
        frozen = root / "frozen_protocol.json"
        if frozen.exists() and baseline.digest(baseline.load_json(frozen)) != baseline.digest(protocol):
            raise ValueError("The formal protocol belongs to a different source or configuration")
        if not frozen.exists():
            baseline.write_atomic(frozen, protocol)
        blind_manifest = dict(sampler="NumPy PCG64", seed=registry["blind_seed"], cases=registry["blind"])
        baseline.write_atomic(root / "blind_test_manifest.json", blind_manifest)
    jobs = []
    for scenario in scenarios:
        for method in methods:
            directory = folder / f"{scenario.label}_{method}"
            if directory.exists():
                if not (directory / "result.json").exists():
                    raise RuntimeError(f"Incomplete evidence directory: {directory}")
                continue
            jobs.append((scenario, method, directory, deadline))
    if ledger["steps"] + PER_RUN * len(jobs) > STEP_CAP or time() >= deadline:
        raise RuntimeError("The requested runs cannot fit the remaining Stage 2 budget")
    if not jobs:
        return
    baseline.write_atomic(root / "run_ledger.json", ledger)
    with ProcessPoolExecutor(max_workers=workers) as executor:
        pending = {executor.submit(run_case, job): job for job in jobs}
        for future in as_completed(pending):
            result = future.result()
            print(f"{result['id']} {result['status']} {result['steps']} steps "
                  f"{result['timing']['total_s']:.1f} s", flush=True)
            if result.get("error"):
                print(result["exception_traceback"], flush=True)
            baseline.write_atomic(root / "run_ledger.json", compile_ledger(root))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("dev", "formal", "blind"))
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--cases", nargs="+")
    parser.add_argument("--methods", nargs="+", choices=tuple(METHODS))
    parser.add_argument("--label", default="development")
    args = parser.parse_args()
    execute(args.output.resolve(), args.phase, args.workers, cases=args.cases, methods=args.methods, label=args.label)


if __name__ == "__main__":
    main()
