"""Verified inputs and append-only continuation of the G1 integration ledger."""

import contextlib
import gzip
import hashlib
import json
import os
import sys
import time
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import mujoco

from tools.g1_online_common import environment, git, load, sha, write
from tools.g1_online_common import MASTER_ATTACHMENT, MASTER_HASH, PRIOR, SCENE_SHA


ROOT = Path(__file__).resolve().parents[1]
BASE_ROOT = ROOT.parent / "g1-online-physical-interface"
BASE = "fbb6d332eedcd8615d2914920ced0130ac73fd4c"
R2 = BASE_ROOT / "output/g1_online_physical_interface"
OUT = ROOT / "output/g1_r2_engineering_closure"
BRIEF = MASTER_ATTACHMENT.parent / "CODEX_G1_R2_ENGINEERING_CLOSURE_AND_NOMINAL_RECOVERY.md"
BRIEF_SHA = "53dbc315cadb3bd4ef37447673437bc881cbb93a86ac76835e7ce71539ce4c9e"
SCENE = ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
G1_ADMISSION = ROOT.parent / "g1-interface-sync/output/g1_interface_sync/G1_EXECUTION_BRIEF.md"
S02 = R2 / "engines/S02/runs/S02_E0_C2"
R01 = R2 / "engines/N209/runs/N209_R01"
H1 = PRIOR / "engines/N209/runs/N209_R04"
RESERVE = 500_000


def packets(path):
    with gzip.open(path, "rt", encoding="utf-8") as stream:
        yield from map(json.loads, stream)


def digest_arrays(*arrays):
    import numpy as np
    digest = hashlib.sha256()
    for a in arrays:
        x = np.asarray(a)
        digest.update(repr((x.dtype.str, x.shape)).encode("ascii"))
        digest.update(x.tobytes(order="C"))
    return digest.hexdigest()


def evidence(p):
    p = Path(p)
    return dict(path=(p.relative_to(ROOT) if p.is_relative_to(ROOT) else p).as_posix(), sha256=sha(p))


def register():
    assert git(ROOT, "rev-parse", "HEAD") == git(BASE_ROOT, "rev-parse", "HEAD") == BASE
    assert not git(BASE_ROOT, "status", "--porcelain")
    assert sha(ROOT / "MASTER_EXECUTION_PLAN.md") == sha(MASTER_ATTACHMENT) == MASTER_HASH
    assert sha(SCENE) == SCENE_SHA and sha(BRIEF) == BRIEF_SHA
    baseline = load(R2 / "experiment_manifest.json")
    complete = load(R2 / "completion_audit.json")
    assert complete["manifest_sha256"] == sha(R2 / "experiment_manifest.json")
    common = Path(git(ROOT, "rev-parse", "--path-format=absolute", "--git-common-dir"))
    actual_lfs = {}
    for rel, digest in baseline["evidence_sha256"].items():
        source = R2 / rel
        assert sha(source) == digest, source
        if source.suffix in {".npz", ".gz"}:
            assert sha(common / "lfs/objects" / digest[:2] / digest[2:4] / digest) == digest
            committed = git(BASE_ROOT, "show", f"{BASE}:output/g1_online_physical_interface/{rel}")
            assert f"oid sha256:{digest}" in committed
            actual_lfs[rel] = digest
    for rel, digest in baseline["tool_sha256"].items():
        assert sha(ROOT / rel) == sha(BASE_ROOT / rel) == digest, rel
    frozen = load(R2 / "implementation_identity.json")
    assert sha(R2 / "implementation_identity.json") == baseline["frozen_identity"]["sha256"]
    for rel, digest in frozen["files_sha256"].items():
        assert sha(ROOT / rel) == sha(BASE_ROOT / rel) == digest, rel
    assert frozen["environment"] == environment()
    r1 = load(PRIOR / "run_ledger.json")
    r2 = load(R2 / "run_ledger.json")
    charged = sum(sum(r["steps"].values()) for r in r2["operations"])
    formal = sum(r["kind"] == "formal" for r in r2["operations"])
    assert r1["total_physics_steps"] + charged == r2["cumulative_steps"] == 406745
    assert r1["formal_attempts"] + formal == r2["cumulative_formal_attempts"] == 5
    assert r2["remaining_steps"] == 593255 and r2["remaining_formal"] == 1
    before = OUT / "acceptance/before"
    before.mkdir(parents=True, exist_ok=False)
    source_matrix = R2 / "acceptance/after/master_acceptance_matrix.json"
    matrix = load(source_matrix)
    assert Counter(r["status"] for r in matrix["items"]) == dict(PASS=1, PARTIAL=20, FAIL=2, NOT_EVALUATED=4)
    matrix["snapshot"] = "before_R2_engineering_closure"
    matrix["prior_matrix_sha256"] = sha(source_matrix)
    write(before / "master_acceptance_matrix.json", matrix)
    write(OUT / "registration.json", dict(
        base=BASE, branch=git(ROOT, "branch", "--show-current"), prompt=evidence(BRIEF),
        master=evidence(MASTER_ATTACHMENT), g1_admission=evidence(G1_ADMISSION), scene=evidence(SCENE),
        carried_ledger=evidence(R2 / "run_ledger.json"), verified_R2_files=len(baseline["evidence_sha256"]),
        verified_R2_lfs=actual_lfs, environment=environment(), starts_epoch=time.time(),
        R2_scientific_identity=frozen["id"], conditionally_reserved_steps=RESERVE,
        previous_steps=406745, previous_formal=5, remaining_steps=593255, remaining_formal=1,
        cumulative_cpu_allowance_s=r2["initial_round_balance"]["cpu_s"]-r2["additional_cpu_s"],
        cumulative_elapsed_allowance_s=r2["initial_round_balance"]["wall_s"]-r2["additional_elapsed_s"],
        historical_attempts_retained=True))
    print(f"Base and {len(actual_lfs)} LFS objects verified; reserved {RESERVE} integration steps", flush=True)


def receipts():
    return [load(p / "result.json") for p in sorted((OUT / "operations").iterdir())]


@contextlib.contextmanager
def operation(name, kind, *, allowance=None):
    reg = load(OUT / "registration.json")
    directory = OUT / "operations"
    directory.mkdir(exist_ok=True)
    prior = receipts()
    b = reg["remaining_steps"]-sum(sum(r["steps"].values()) for r in prior)
    if kind in {"diagnostic", "prefix_replay"}:
        b -= RESERVE
    if allowance is not None:
        b = min(allowance, b)
    assert b >= 0
    if kind == "formal":
        assert not any(r["kind"] == "formal" for r in prior)
    op = directory / name
    op.mkdir()
    write(op / "registration.json", dict(kind=kind, name=name, command=sys.argv, pid=os.getpid(),
          integration_step_ceiling=b, start_epoch=time.time()))
    counter = Counter()
    handle = {"plant_model": None}
    original = mujoco.mj_step
    cpu0, wall0 = time.process_time(), time.perf_counter()
    cpu_used = sum(r["cpu_s"] for r in prior)

    def step(m, d, nstep=1):
        if (sum(counter.values())+nstep > b or
            time.process_time()-cpu0+cpu_used > reg["cumulative_cpu_allowance_s"] or
            time.time()-reg["starts_epoch"] > reg["cumulative_elapsed_allowance_s"]):
            raise RuntimeError("Recorded integration budget exhausted")
        category = kind
        if kind in {"formal", "replay", "prefix_replay"}:
            category = ("formal" if kind == "formal" else "actuator") if m is handle["plant_model"] else "prediction"
        counter[category] += nstep
        return original(m, d, nstep)

    error = None
    try:
        with patch.object(mujoco, "mj_step", step):
            yield handle
    except BaseException as exc:
        error = repr(exc)
        raise
    finally:
        write(op / "result.json", dict(name=name, kind=kind, steps=dict(counter), error=error,
              exit_code=int(error is not None), cpu_s=time.process_time()-cpu0, wall_s=time.perf_counter()-wall0))


if __name__ == "__main__":
    register()
