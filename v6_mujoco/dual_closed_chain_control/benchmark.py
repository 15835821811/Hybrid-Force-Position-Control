"""Frozen controls, bounded trial records, and independent replay."""

from dataclasses import replace
from pathlib import Path
import subprocess
from time import sleep
from contextlib import contextmanager
from unittest.mock import patch

import numpy as np

from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.plan import Plan
from v6_mujoco.dual_opt_capture.run import own_file
from v6_mujoco.dual_opt_capture import synchronized
from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter, OptimalSettings

from .adapter import PostCaptureAdapter
from .replay import capture_refusal, packet_schedule, phase_dynamics
from .scenarios import registered_case
from .tasks import METHODS


BASE = "7654797f5dd051eaade6d20aebb86966914d801e"
ARCHIVE = physical.PROJECT_ROOT / "output/dual_opt_capture/optimal_sync_detumbling"
OUTPUT = physical.PROJECT_ROOT / "output/dual_closed_chain_control"
FROZEN_RUNS = {"D0": "shape_full_1-f5ee898d3e", "D1": "coordinated_1-a7b3651180"}
METHOD_NAMES = (*FROZEN_RUNS, *METHODS)
STEP_CAP = 1_000_000
PREFIX_FIELDS = (
    "time_s", "qpos", "qvel", "ctrl_nm", "proposed_ctrl_nm", "actuator_torque_nm",
    "qacc_left_rad_s2", "joint_ddq_rad_s2", "eq_active", "precontact", "contact_normal_N",
    "rho_left", "rho_ports", "load_local", "capture_si", "actual_confirmation_ready",
    "phase", "latch_requested", "latch_approved", "latch_applied",
)


def frozen_settings(method):
    settings = OptimalSettings(**physical.load_json(ARCHIVE / "selected_plan.json")["controller"])
    return replace(settings, detumble=method == "D1")


def adapter_for(config, settings, method, *, paired=True):
    if paired:
        return PostCaptureAdapter(Plan(), config, settings, METHODS.get(method))
    if method in FROZEN_RUNS:
        return OptimalAdapter(Plan(), config, settings)
    raise ValueError("Use the registered Git checkpoint to replay a development controller")


def commit():
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=physical.PROJECT_ROOT,
                                   text=True).strip()


@contextmanager
def ledger_lock(root):
    root.mkdir(parents=True, exist_ok=True)
    # The frozen helper uses a nonblocking OS lock. Retry lock acquisition only.
    for _ in range(200):
        lock = own_file(root / ".ledger.lock")
        try:
            lock.__enter__()
        except OSError as error:
            if getattr(error, "errno", None) not in (11, 13, 36):
                raise
            sleep(.02)
        else:
            try:
                yield
            finally:
                lock.__exit__(None, None, None)
            return
    raise TimeoutError("The research ledger is busy")


def reserve(root, key, kind, steps, identity):
    path = root / "ledger.json"
    with ledger_lock(root):
        ledger = (physical.load_json(path) if path.exists()
                  else dict(step_cap=STEP_CAP, frozen_commit=BASE, jobs={}))
        jobs = ledger["jobs"]
        if key in jobs:
            raise FileExistsError(f"Existing evidence for {key}; use a distinct trial name")
        charged = sum(row.get("steps", row["reserved_steps"]) for row in jobs.values())
        if charged + steps > ledger["step_cap"]:
            raise RuntimeError(f"Physical-step budget exhausted: {charged} of {ledger['step_cap']}")
        jobs[key] = dict(kind=kind, status="RESERVED", reserved_steps=steps, **identity)
        physical.write_atomic(path, ledger)


def settle(root, key, steps, status):
    path = root / "ledger.json"
    with ledger_lock(root):
        ledger = physical.load_json(path)
        row = ledger["jobs"][key]
        if row["status"] != "RESERVED" or not 0 <= steps <= row["reserved_steps"]:
            raise ValueError(f"Invalid step settlement for {key}")
        row.update(steps=steps, status=status)
        physical.write_atomic(path, ledger)


def trial_directory(root, trial):
    if len(trial) > 60 or not trial or not all(c.isascii() and (c.isalnum() or c in "_-") for c in trial):
        raise ValueError("Use a trial identifier of up to 60 letters, digits, underscores or hyphens")
    return root / "trials" / trial


def evaluate(root, trial, method, case, horizon):
    directory = trial_directory(root, trial)
    settings = frozen_settings(method)
    identity = dict(method=method, case=case, horizon=horizon, git_commit=commit(), paired_adapter=True,
                    code_sha256=physical.code_identity(), environment=physical.environment())
    steps = physical.HORIZONS[horizon][1]
    time_limit_s = {"short": 360., "post20": 900., "post60": 1800.}[horizon]
    reserve(root, trial, "closed_loop", steps, identity)
    directory.mkdir(parents=True, exist_ok=False)
    physical.write_atomic(directory / "registration.json", dict(
        trial=trial, frozen_commit=BASE, timeout_s=time_limit_s, **identity))
    def factory(_plan, config, cfg):
        return adapter_for(config, cfg, method)

    with patch.object(synchronized, "OptimalAdapter", factory), patch.object(physical, "case_config", registered_case):
        result = physical.evaluate_candidate(
            Plan(), case, horizon, dict(id=trial, max_steps=steps, timeout_s=time_limit_s),
            directory, fusion=settings)
    settle(root, trial, result["steps"], result["status"])
    return result


def compare_trace(candidate, reference, *, all_samples=False):
    """Exact plant/readback equality through the row that activates the second weld."""
    c, r = (np.flatnonzero(t["latch_applied"] >= 0) for t in (candidate, reference))
    if not all_samples and (len(c) != 2 or not np.array_equal(c, r)):
        raise ValueError("The two trajectories did not activate both welds at the same indices")
    stop = len(candidate["time_s"]) if all_samples else c[-1] + 1
    if all_samples and stop != len(reference["time_s"]):
        raise ValueError("Full replay length changed")
    for key in PREFIX_FIELDS:
        np.testing.assert_array_equal(candidate[key][:stop], reference[key][:stop], err_msg=key)
    return dict(status="PASS", compared_samples=int(stop), latch_rows=c.tolist(), fields=PREFIX_FIELDS)


def compare_trials(root, trial, reference):
    from tools.dual_capture_fusion_report import load_trial

    directory, reference_dir = (trial_directory(root, name) for name in (trial, reference))
    candidate, _, _, trace = load_trial(directory / "result.json")
    other, _, _, baseline = load_trial(reference_dir / "result.json")
    if candidate["case"] != other["case"]:
        raise ValueError("Pair the same registered truth and measurement case")
    complete = np.count_nonzero(trace["latch_applied"] >= 0) == 2
    all_samples = not complete and np.count_nonzero(baseline["latch_applied"] >= 0) < 2
    evidence = compare_trace(trace, baseline, all_samples=all_samples)
    evidence.update(reference=reference, candidate_sha256=candidate["raw_index_sha256"],
                    reference_sha256=other["raw_index_sha256"], both_locked=complete)
    physical.write_atomic(directory / "paired_prefix.json", evidence)
    return evidence


def replay(root, trial, *, check_frozen=False, attempt=1, phase_audit=False):
    from tools import symmetric_dual_replay as referee
    from tools.dual_capture_fusion_report import load_trial

    directory = trial_directory(root, trial)
    registration = physical.load_json(directory / "registration.json")
    method = registration["method"]
    result, folder, config, trace = load_trial(directory / "result.json")
    adapter = adapter_for(config, OptimalSettings(**result["plan"]), method,
                          paired=registration.get("paired_adapter", False))
    if attempt < 1:
        raise ValueError("Replay attempt must be positive")
    suffix = "" if attempt == 1 else f"_{attempt:02d}"
    path = directory / f"independent_replay{suffix}.json"
    budget = result["steps"]
    key = trial + "-replay" + suffix
    reserve(root, key, "replay", budget, dict(source_sha256=result["raw_index_sha256"],
                                             code_sha256=physical.code_identity(), git_commit=commit()))
    original_step = physical.mujoco.mj_step
    steps = 0

    def counted_step(model, data, nstep=1):
        nonlocal steps
        if steps + nstep > budget:
            raise RuntimeError("Replay exceeded the registered physical-step count")
        steps += nstep
        return original_step(model, data, nstep)

    def forbid_step(*args, **kwargs):
        raise RuntimeError("Public-packet replay must not integrate")

    def replay_plant(content, *args, **kwargs):
        return adapter.truth_plant(content)

    xml = (folder / "model.xml").read_text(encoding="utf-8")
    evidence = dict(status="FAIL", trial=trial, source_sha256=result["raw_index_sha256"])
    try:
        with patch.object(referee, "Plant", replay_plant), patch.object(
                physical.mujoco, "mj_step", counted_step):
            if result["stop_status"] == "UNCONFIRMED_ACTUAL_CONTACT":
                fixed = capture_refusal(adapter.truth_plant(xml), trace, result)
                dynamics = None
            elif phase_audit:
                fixed, dynamics = phase_dynamics(adapter.truth_plant(xml), trace)
            else:
                fixed, dynamics = referee.fixed_input(xml, config, trace)
        with patch.object(referee, "Policy", adapter.policy_factory), patch.object(
                physical.mujoco, "mj_step", forbid_step):
            if "post_lock_measurement" in config:
                policy = adapter.policy_factory(xml, config["home_left_joints_rad"], config)
                public = packet_schedule(policy, config, trace)
            else:
                public = referee.control_time(xml, config, trace)
        if steps != budget:
            raise ValueError("Replayed step count differs from the original")
        evidence.update(fixed_input=fixed, dynamics=dynamics, public_packet=public)
        if check_frozen:
            frozen = ARCHIVE / "runs" / FROZEN_RUNS[method] / "result.json"
            archived, _, _, reference = load_trial(frozen)
            evidence["frozen_readback"] = dict(
                archive=archived["id"], **compare_trace(trace, reference, all_samples=True))
        evidence["status"] = ("DYNAMICS_TOLERANCE_EXCEEDED"
                              if phase_audit and dynamics and dynamics["status"] != "PASS" else "PASS")
    except Exception as error:
        evidence["error"] = repr(error)
        raise
    finally:
        evidence["steps"] = steps
        physical.write_atomic(path, evidence)
        settle(root, key, steps, evidence["status"])
    return evidence
