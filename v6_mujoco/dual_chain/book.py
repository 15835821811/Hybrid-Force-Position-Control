"""Independent experiment registration and integration counters for the dual model."""

from contextlib import contextmanager
from collections import Counter
import os
from pathlib import Path
import sys
import tempfile
import time
from unittest.mock import patch

import mujoco

from v6_mujoco.full_chain.book import git, load, sha, write


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "output/dual_arm_v1"
PARENT = "f3175b06a50ee7b3c25b47bbda7bb035f78438ed"
LIMITS = {"formal_attempts": 16, "integration_steps": 4_000_000, "wall_s": 57_600.}


def register():
    original = ROOT / "output/full_chain_v2/runs/R01_V2_03_acceleration_governed/qualification.json"
    single = load(original)
    if not single["qualified"] or single["safety"]["status"] != "PASS":
        raise RuntimeError("Dual branch requires a qualified nominal single-arm trajectory")
    OUT.mkdir(parents=True, exist_ok=True)
    registration = OUT / "registration.json"
    if registration.exists():
        if load(registration)["single_nominal_receipt_sha256"] != sha(original):
            raise RuntimeError("Single-arm provenance changed")
        return
    write(registration, dict(parent=PARENT, single_nominal_receipt_sha256=sha(original),
                             limits=LIMITS, scope="Independent dual-arm development"))


def summary():
    items = [load(p/"result.json") for p in sorted((OUT/"operations").iterdir())]
    counts = Counter()
    for item in items:
        counts.update(item["steps"])
    used = dict(formal_attempts=sum(x["kind"]=="formal" for x in items), integration_steps=sum(counts.values()),
                wall_s=sum(x["wall_s"] for x in items), steps=dict(counts))
    return dict(registration=load(OUT/"registration.json"), used=used,
                remaining={key:value-used[key] for key,value in LIMITS.items()}, operations=items)


def export_ledger():
    payload = summary()
    with tempfile.TemporaryDirectory(prefix=".ledger-", dir=OUT) as scratch:
        pending = Path(scratch)/"run_ledger.json"
        write(pending,payload)
        os.replace(pending,OUT/"run_ledger.json")
    return payload


@contextmanager
def operation(name, kind):
    register()
    directory = OUT/"operations"
    directory.mkdir(exist_ok=True)
    previous = summary()["used"]
    if kind=="formal" and previous["formal_attempts"]>=LIMITS["formal_attempts"]:
        raise RuntimeError("Dual formal budget exhausted")
    if any(previous[k]>=LIMITS[k] for k in ("integration_steps","wall_s")):
        raise RuntimeError("Dual integration or experiment-time budget exhausted")
    receipt = directory/name
    receipt.mkdir()
    write(receipt/"registration.json", dict(name=name, kind=kind, command=sys.argv,
         commit=git(ROOT,"rev-parse","HEAD"), pid=os.getpid(), started_epoch=time.time()))
    before = time.perf_counter()
    mj_step = mujoco.mj_step
    calls = 0
    error = None

    def counted(m,d,nstep=1):
        nonlocal calls
        if (previous["integration_steps"]+calls+nstep>LIMITS["integration_steps"] or
                previous["wall_s"]+time.perf_counter()-before>=LIMITS["wall_s"]):
            raise RuntimeError("Dual integration or experiment-time budget exhausted")
        calls += nstep
        return mj_step(m,d,nstep)

    try:
        with patch.object(mujoco,"mj_step",counted):
            yield
    except BaseException as exc:
        error = repr(exc)
        raise
    finally:
        write(receipt/"result.json",dict(name=name,kind=kind,steps={kind:calls},error=error,
              wall_s=time.perf_counter()-before))
        export_ledger()
