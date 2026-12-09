"""Compare a fresh frozen optimal-sync study to the immutable P0 archive."""

import argparse
import hashlib
import json
from math import isclose
from pathlib import Path


FROZEN_COMMIT = "7654797f5dd051eaade6d20aebb86966914d801e"
ARCHIVE = Path("output/dual_opt_capture/optimal_sync_detumbling")
REPRODUCTION = Path("output/dual_capture_planning/p0_reproduction")


def read(path):
    data = path.read_bytes()
    return json.loads(data), hashlib.sha256(data).hexdigest()


def compare(reference, reproduction, replay, progress):
    expected = next(item["summary"] for item in reference["braking_attempts"]
                    if item["summary"]["physical_pass"] and item["summary"]["active"]["acted"])
    observed = next(item["summary"] for item in reproduction["braking_attempts"]
                    if item["summary"]["physical_pass"] and item["summary"]["active"]["acted"])
    checks = {}

    def exact(name, old, new):
        checks[name] = dict(expected=old, observed=new, pass_=old == new)

    def close(name, old, new):
        checks[name] = dict(expected=old, observed=new, difference=new - old,
                            pass_=isclose(old, new, rel_tol=1e-6, abs_tol=1e-10))

    exact("terminal_shape_rad", expected["plan"]["shape_offsets_rad"],
          observed["plan"]["shape_offsets_rad"])
    exact("integrated_steps", expected["steps"], observed["steps"])
    exact("full_status", "PASS", observed["status"])
    for key in ("qualified_capture", "qualified_relative"):
        exact(key, True, observed["qualification"][key])
    for side, old, new in zip(("left", "right"), expected["events"], observed["events"]):
        for name in ("first_contact_s", "actual_latch_s", "confirmation_samples", "confirmation_positive"):
            exact(side + "_" + name, old[name], new[name])
        close(side + "_pre_latch_normal_impulse_Ns", old["pre_latch_normal_impulse_Ns"],
              new["pre_latch_normal_impulse_Ns"])
    for name in ("B_omega_rad_s", "B_R_rad", "L", "S_integral_Js"):
        close(name, expected["metrics"][name], observed["metrics"][name])
    for name in ("K_relative_at_lock_J", "stable_from_task_s", "relative_energy_integral_hold_Js"):
        close(name, expected["post_lock"][name], observed["post_lock"][name])
    for method in ("common", "coordinated"):
        old, new = reference["pressure"][method], reproduction["pressure"][method]
        exact(method + "_delay10_stop", old["stop_status"], new["stop_status"])
        exact(method + "_delay10_steps", old["steps"], new["steps"])
        exact(method + "_delay10_locks", 0, len(new["qualification"]["latches"]))
    exact("fresh_study_stage", "verified", progress["stage"])
    exact("independent_replay", "PASS", replay["status"])
    exact("replayed_steps", observed["steps"], replay["steps"])
    exact("replayed_events", [{k: event[k] for k in ("port", "time_s")}
                              for event in observed["qualification"]["latches"]],
          replay["fixed_input"]["activated_ports"])
    return dict(status="PASS" if all(check["pass_"] for check in checks.values()) else "FAIL",
                frozen_commit=FROZEN_COMMIT, checks=checks, baseline_run=observed["id"],
                steps=progress["used_steps"], archive_historical_steps=progress["historical_steps"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=ARCHIVE)
    parser.add_argument("--study", type=Path, default=REPRODUCTION)
    options = parser.parse_args()
    reference, reference_sha = read(options.archive / "comparison.json")
    reproduction, reproduction_sha = read(options.study / "comparison.json")
    replay, replay_sha = read(options.study / "independent_replay.json")
    progress, progress_sha = read(options.study / "progress.json")
    audit = compare(reference, reproduction, replay, progress)
    audit["inputs_sha256"] = dict(reference=reference_sha, reproduction=reproduction_sha,
                                   independent_replay=replay_sha, study_ledger=progress_sha)
    payload = json.dumps(audit, indent=2, allow_nan=False) + "\n"
    destination = options.study / "p0_audit.json"
    temporary = destination.with_suffix(".pending")
    temporary.write_text(payload, encoding="utf-8")
    temporary.replace(destination)
    print(f"P0 {audit['status']}: {len(audit['checks'])} comparisons; {audit['steps']} new steps")
    if audit["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
