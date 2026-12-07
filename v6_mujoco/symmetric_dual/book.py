"""Append-only, independent budget for development and original-input replay."""

from collections import Counter
from contextlib import contextmanager
import os
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

import mujoco

from v6_mujoco.full_chain.book import git, load, sha, write
from v6_mujoco.model import PROJECT_ROOT


ROOT = PROJECT_ROOT
OUT = ROOT / "output/dual_arm_symmetric_no_wheel_v2"
CUBE_OUT = OUT / "cube_side_midpoints"
DUAL_BASE = "f5a76781600c5ae2ab339b4bbc79786bd7bac302"
SINGLE_BASE = "718d55128a6b10447105179d6efb7a405061269b"
HISTORICAL_MATRIX = ROOT / "output/g1_r2_engineering_closure/acceptance/after/master_acceptance_matrix.json"
LIMITS = dict(formal_attempts=12, integration_steps=3_000_000)
RESERVE = dict(formal_attempts=5, integration_steps=360_000, scope="C, D, E/pose, relative comparison, and F replays")


def register(output=OUT, registration=None):
    output.mkdir(parents=True, exist_ok=True)
    path = output / "registration.json"
    if path.exists():
        if registration is not None and load(path) != registration:
            raise ValueError("Operation registration differs from the existing ledger")
        return
    if registration is None:
        historical = load(HISTORICAL_MATRIX)
        assert len(historical["items"]) == 27
        registration = dict(baseline_commits=dict(single=SINGLE_BASE, dual=DUAL_BASE), limits=LIMITS,
                            reserved=RESERVE, historical_accounting=dict(single=[6,796775],dual=[13,467228]),
                            original_plan_sha256=sha(ROOT/"MASTER_EXECUTION_PLAN.md"),
                            original_27_items_sha256=sha(HISTORICAL_MATRIX))
    write(path, registration)


def current(output=OUT):
    registration = load(output/"registration.json")
    items = [load(p/"result.json") for p in sorted((output/"operations").glob("*"))]
    by_kind = Counter()
    for item in items:
        by_kind[item["kind"]] += item["steps"]
    used = dict(formal_attempts=sum(r["kind"]=="formal" for r in items), integration_steps=sum(by_kind.values()))
    return dict(registration=registration, used=used, steps_by_kind=dict(by_kind),
                remaining={k:v-used[k] for k,v in registration["limits"].items()}, operations=items)


def replace_result(path, value):
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".new-") as temporary:
        staged = Path(temporary)/path.name
        write(staged, value)
        os.replace(staged, path)


@contextmanager
def operation(name, kind, *, reserved_trials=0, reserved_steps=0, output=OUT, registration=None):
    register(output, registration)
    ledger = current(output)
    before = ledger["used"]
    limits = ledger["registration"]["limits"]
    if not name.replace("_", "").isalnum():
        raise ValueError("Use a distinct letter, digit, or underscore operation identifier")
    if kind == "formal" and before["formal_attempts"] >= limits["formal_attempts"]-reserved_trials:
        raise RuntimeError("Formal trial budget or reserved qualification allocation exhausted")
    dest = output/"operations"/name
    dest.mkdir(parents=True, exist_ok=False)
    write(dest/"registration.json", dict(name=name, kind=kind, pid=os.getpid(), source_commit=git(ROOT,"rev-parse","HEAD")))
    start = time.perf_counter()
    original_step = mujoco.mj_step
    steps = 0
    error = None

    def step(model, data, nstep=1):
        nonlocal steps
        if before["integration_steps"]+steps+nstep > limits["integration_steps"]-reserved_steps:
            raise RuntimeError("Integration budget or reserved qualification allocation exhausted")
        steps += nstep
        return original_step(model, data, nstep)

    try:
        with patch.object(mujoco, "mj_step", step):
            yield
    except BaseException as exc:
        error = repr(exc)
        raise
    finally:
        write(dest/"result.json", dict(name=name, kind=kind, steps=steps, elapsed_wall_s=time.perf_counter()-start,
                                       error=error))
        replace_result(output/"run_ledger.json", current(output))
