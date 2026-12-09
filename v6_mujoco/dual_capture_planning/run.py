"""Reproducible dual-arm capture planning study with frozen physical qualification."""

import argparse
import os
from pathlib import Path
from dataclasses import asdict
from subprocess import check_output

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[variable] = "1"

from v6_mujoco.dual_opt_capture import evaluate as physical

physical.legacy()

from v6_mujoco.dual_opt_capture.run import own_file
from .model_check import check_model
from .readback import load_run
from .scenarios import Scenario
from .simulation import simulate
from .trajectory import CaptureReference


ROOT = physical.PROJECT_ROOT
OUTPUT = ROOT / "output/dual_capture_planning"
PROTOCOL = ROOT / "configs/dual_capture_planning/campaign.json"
BASELINE = OUTPUT / "p0_reproduction"


def frozen_baseline(directory):
    audit = physical.load_json(directory / "p0_audit.json")
    general = physical.load_json(directory / "comparison.json")
    if audit["status"] != "PASS" or physical.sha(directory / "comparison.json") != audit["inputs_sha256"]["reproduction"]:
        raise ValueError("A verified P0 reproduction is required")
    source = next(item["summary"] for item in general["braking_attempts"]
                  if item["summary"]["id"] == audit["baseline_run"])
    return directory / "runs" / source["id"], source["plan"]


def revision():
    return check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()


def equivalence(p0, directory):
    import numpy as np

    baseline, controller = frozen_baseline(p0)
    if (directory / "analysis.json").is_file():
        candidate = physical.load_json(directory / "analysis.json")
    else:
        reference = asdict(CaptureReference())
        job = dict(id="reference_equivalence", scenario=asdict(Scenario()), controller=controller,
                   reference=reference, step_cap=13000, timeout_s=720., source_git=revision(),
                   environment=physical.environment(), role="reference-equivalence")
        if (directory / "job.json").exists():
            raise ValueError("An interrupted reference trial remains archived; choose a fresh output directory")
        physical.write_atomic(directory / "job.json", job)
        candidate = simulate(directory, job)
    result = dict(status="FAIL", trajectory=candidate["status"], steps=candidate["steps"],
                  diagnostic=candidate["analysis_error"])
    if candidate["physical_pass"] and not candidate["analysis_error"]:
        old, _, _, a = load_run(baseline)
        new, _, _, b = load_run(directory)
        errors = {key: float(np.max(abs(a[key]-b[key]))) for key in ("qpos", "qvel", "ctrl_nm")
                  if a[key].shape == b[key].shape}
        result.update(maximum_trace_errors_si=errors,
                      reference_matches_gates=old["events"] == new["events"],
                      source_p0=old["id"], raw_index_sha256=new["raw_index_sha256"])
        if len(errors) == 3 and max(errors.values()) < 1.e-10 and result["reference_matches_gates"]:
            result["status"] = "PASS"
    physical.write_atomic(directory / "equivalence.json", result)
    print(result)
    return result["status"] == "PASS"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=BASELINE)
    sub = parser.add_subparsers(dest="command", required=True)
    model = sub.add_parser("model-check", help="Recheck the floating dynamics on P0")
    model.add_argument("--output", type=Path, default=BASELINE / "model_checks.json")
    ref = sub.add_parser("equivalence", help="Replay the P0 reference through the planning interface")
    ref.add_argument("--output", type=Path, default=OUTPUT / "reference_regression")
    recheck = sub.add_parser("recheck-nominal", help="Check stored independent qualifications without integrating")
    recheck.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    recheck.add_argument("--reference-check", type=Path, default=OUTPUT / "reference_regression")
    for name in ("nominal", "validation"):
        campaign = sub.add_parser(name, help=f"Run the registered {name} campaign")
        study = OUTPUT / "campaign"
        if name == "validation":
            campaign.add_argument("--from-study", type=Path, default=study)
            study = study / "heldout"
        campaign.add_argument("--study", type=Path, default=study)
        campaign.add_argument("--reference-check", type=Path, default=OUTPUT / "reference_regression")
        campaign.add_argument("--config", type=Path, default=PROTOCOL)
        campaign.add_argument("--workers", type=int, default=6, choices=range(1, 13), metavar="1–12")
    args = parser.parse_args()
    if args.command == "recheck-nominal":
        from .benchmark import recheck_qualification

        with own_file(args.study / "campaign.lock"):
            result = recheck_qualification(args.study, args.reference_check)
        for method, row in result["verification"].items():
            print(method, "PASS" if row["repeat_pass"] else "FAIL")
        return 0 if all(row["repeat_pass"] for row in result["verification"].values()) else 1
    if args.command in ("nominal", "validation"):
        from .benchmark import Campaign

        _, controller = frozen_baseline(args.baseline)
        proof = physical.load_json(args.reference_check / "equivalence.json")
        anchor = physical.load_json(args.reference_check / "analysis.json")
        if proof["status"] != "PASS" or proof["raw_index_sha256"] != anchor["raw_index_sha256"]:
            raise ValueError("Complete the independent reference equivalence first")
        with own_file(args.study / "campaign.lock"):
            campaign = Campaign(args.study, physical.load_json(args.config), controller,
                                anchor, revision(), args.workers)
            if args.command == "nominal":
                result = campaign.nominal()
                return 0 if all(row["repeat_pass"] for row in result["verification"].values()) else 1
            campaign.validation(args.from_study)
            return 0
    if args.command == "model-check":
        source, _ = frozen_baseline(args.baseline)
        report = check_model(source)
        physical.write_atomic(args.output, report)
        print(report["status"])
        return 0 if report["status"] == "PASS" else 1
    with own_file(args.output / "trial.lock"):
        return 0 if equivalence(args.baseline, args.output) else 1


if __name__ == "__main__":
    raise SystemExit(main())
