"""Append-only accounting for the new single-arm experiment family."""

import contextlib
import json
import os
import sys
import time
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import mujoco

from tools.g1_online_common import environment, git, sha, write


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "output/full_chain_v2"
BASE = "a5a9a0376533ae984f72c102578e63491fece2d3"
HIST = ROOT.parent / "g1-r2-engineering-closure" / "output/g1_r2_engineering_closure"
MASTER_SHA = "faff486e10f5d07f949717cd9c19b02b20ab6e7ba14de8fe883acfdbab631880"
LIMITS = dict(formal_attempts=20, integration_steps=5_000_000, wall_s=86_400.)


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def initialize():
    OUT.mkdir(parents=True, exist_ok=True)
    if (OUT / "registration.json").is_file():
        return
    assert sha(ROOT / "MASTER_EXECUTION_PLAN.md") == MASTER_SHA
    assert git(ROOT, "branch", "--show-current") == "codex/single-arm-full-chain-v2"
    old = load(HIST / "run_ledger.json")
    assert (old["cumulative_formal_attempts"], old["cumulative_integration_steps"]) == (5,430470)
    write(OUT / "registration.json", dict(
        base=BASE, limits=LIMITS, environment=environment(), master_sha256=MASTER_SHA,
        original_ledger_sha256=sha(HIST / "run_ledger.json"),
        original_matrix_sha256=sha(HIST / "acceptance/after/master_acceptance_matrix.json"),
        plan_sha256=sha(ROOT / "FULL_CHAIN_DEVELOPMENT_PLAN_V2.md")))


def receipts():
    directory = OUT / "operations"
    items = []
    if not directory.exists():
        return items
    for operation_dir in sorted(directory.iterdir()):
        result_file = operation_dir / "result.json"
        item = load(result_file)
        reconciliation = operation_dir / "step_reconciliation.json"
        if reconciliation.is_file():
            correction = load(reconciliation)
            counts = correction["steps"]
            if (correction["original_receipt_sha256"] != sha(result_file)
                    or sum(counts.values()) != sum(item["steps"].values())
                    or any(count < 0 for count in counts.values())):
                raise ValueError(f"Invalid step reconciliation for {item['name']}")
            item["reported_steps"] = item["steps"]
            item["steps"] = counts
        items.append(item)
    return items


def totals(items):
    steps = Counter()
    for row in items:
        steps.update(row["steps"])
    return dict(steps=dict(steps), integration_steps=sum(steps.values()),
                formal_attempts=sum(r["kind"] == "formal" for r in items),
                wall_s=sum(r["wall_s"] for r in items), cpu_s=sum(r["cpu_s"] for r in items))


def export_ledger():
    items = receipts()
    summary = totals(items)
    payload = dict(registration=load(OUT / "registration.json"), used=summary,
                   remaining={k: v-summary[k] for k,v in LIMITS.items()}, operations=items)
    tmp = OUT / "run_ledger.pending.json"
    write(tmp, payload)
    os.replace(tmp, OUT / "run_ledger.json")
    return payload


class BudgetExhausted(RuntimeError):
    pass


@contextlib.contextmanager
def operation(name, kind):
    initialize()
    prior = totals(receipts())
    if kind == "formal" and prior["formal_attempts"] >= LIMITS["formal_attempts"]:
        raise BudgetExhausted("registered single-arm formal attempts exhausted")
    if prior["wall_s"] >= LIMITS["wall_s"]:
        raise BudgetExhausted("registered experiment wall budget exhausted")
    dest = OUT / "operations" / name
    dest.mkdir(parents=True, exist_ok=False)
    write(dest / "registration.json", dict(pid=os.getpid(), command=sys.argv, name=name,
          kind=kind, remaining_steps=LIMITS["integration_steps"]-prior["integration_steps"], started_epoch=time.time()))
    started, cpu = time.perf_counter(), time.process_time()
    counts = Counter()
    plant = {"model": None}
    actual_step = mujoco.mj_step
    error = None

    def step(model, data, nstep=1):
        if (prior["integration_steps"] + sum(counts.values()) + nstep > LIMITS["integration_steps"] or
                prior["wall_s"] + time.perf_counter() - started > LIMITS["wall_s"]):
            raise BudgetExhausted("registered single-arm integration or wall budget exhausted")
        label = kind
        if kind in {"formal", "replay"}:
            registered_model = plant["model"]
            if registered_model is None:
                registered_model = plant.get("plant_model")  # Legacy pilot factory binding.
            label = kind if model is registered_model else "prediction"
        counts[label] += nstep
        return actual_step(model, data, nstep)

    try:
        with patch.object(mujoco, "mj_step", step):
            yield plant
    except BaseException as exc:
        error = repr(exc)
        raise
    finally:
        write(dest / "result.json", dict(name=name, kind=kind, steps=counts, exit_code=int(error is not None),
              error=error, wall_s=time.perf_counter()-started, cpu_s=time.process_time()-cpu))
        export_ledger()
