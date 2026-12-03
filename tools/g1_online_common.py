"""G1 online round inputs, historic accounting and append-only receipts."""

import contextlib
import hashlib
import json
import os
import platform
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np
import scipy

from tools.g1_candidate_acceptance import MASTER_ATTACHMENT, MASTER_HASH, load, sha
from v6_mujoco.mission_audit.common import plain


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output/g1_online_physical_interface"
PRIOR_ROOT = ROOT.parent / "g1-weld-candidate"
PRIOR = PRIOR_ROOT / "output/g1_weld_candidate"
BRIEF = MASTER_ATTACHMENT.parent / "CODEX_G1_ONLINE_PHYSICAL_INTERFACE_PROMPT.md"
BRIEF_SHA = "8e7979bb8668eb9d085c76f578e51f5138098eec0977119cb135d1d8860ffb76"
BASE = "75f0e28a8ce7e60e7f5729fad6d1f45734e22bda"
SCENE = ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
SCENE_SHA = "1f8b96f1717ac8209112956aefa48415bcaed1474245efb20fddd1fb85106725"
ORDER = ("S02_E0_C2", "N209_R01", "N209_R04")


def write(path, value):
    with Path(path).open("x", encoding="utf-8", newline="\n") as f:
        json.dump(plain(value), f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def git(root, *args):
    return subprocess.check_output(["git", "-C", str(root), *args]).decode("utf-8").strip()


def historical(name):
    engine = "S02" if name == "S02_E0_C2" else "N209"
    return PRIOR / "engines" / engine / "runs" / name


def config(name):
    cfg = load(historical(name) / "config.json")
    cfg["mission"]["online_physical_interface"] = True
    return cfg


def environment():
    packages = dict(python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__,
                    scipy=scipy.__version__)
    assert packages == dict(python="3.10.19", mujoco="3.3.2", numpy="1.26.4", scipy="1.11.2"), packages
    threads = {k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")}
    assert set(threads.values()) == {"1"}, threads
    return dict(packages=packages, threads=threads, executable=sys.executable)


def register():
    checkout = git(ROOT, "rev-parse", "HEAD")
    assert checkout == git(PRIOR_ROOT, "rev-parse", "HEAD") == BASE
    assert sha(ROOT / "MASTER_EXECUTION_PLAN.md") == sha(MASTER_ATTACHMENT) == MASTER_HASH
    assert sha(BRIEF) == BRIEF_SHA
    assert sha(SCENE) == SCENE_SHA
    archived = load(PRIOR / "experiment_manifest.json")
    receipts = [load(p) for p in (PRIOR / "operations").glob("*/result.json")]
    steps = sum(sum(r["steps"].values()) for r in receipts)
    previous = load(PRIOR / "run_ledger.json")
    assert steps == previous["total_physics_steps"] == 293417
    assert sum(r["kind"] == "formal" for r in receipts) == previous["formal_attempts"] == 3
    common = Path(git(ROOT, "rev-parse", "--path-format=absolute", "--git-common-dir"))
    lfs = 0
    for filename, digest in archived["evidence_sha256"].items():
        path = PRIOR / filename
        assert sha(path) == digest, path
        if path.suffix in (".gz", ".npz"):
            assert sha(common / "lfs/objects" / digest[:2] / digest[2:4] / digest) == digest, path
            lfs += 1
    for path, digest in archived["tools_sha256"].items():
        assert sha(PRIOR_ROOT / path) == digest, path
    geometry = load(PRIOR / "model_diff.json")
    assert geometry["M1_sha256"] == sha(SCENE)
    for filename, digest in geometry["xml"]["mesh_files"].items():
        assert sha(ROOT / filename) == digest
    assert not geometry["xml"]["xml_includes"]
    before = OUT / "acceptance/before"
    before.mkdir(parents=True, exist_ok=False)
    matrix = load(PRIOR / "acceptance/after/master_acceptance_matrix.json")
    matrix["snapshot"] = "before_online_round"
    matrix["prior_matrix_sha256"] = sha(PRIOR / "acceptance/after/master_acceptance_matrix.json")
    for row in matrix["items"]:
        row["physics_model_id"] = archived["model_ids"]["M1"]
        row["controller_id"] = archived["active_execution_versions"]
        row["frame_contract_id"] = sha(PRIOR / "frame_contract.md")
        row["verifier_version"] = "R1 archival split check"
    write(before / "master_acceptance_matrix.json", matrix)
    write(OUT / "registration.json", dict(
        baseline_commit=checkout, branch=git(ROOT, "branch", "--show-current"),
        physics_model_id=archived["model_ids"]["M1"], scene_sha256=SCENE_SHA, master_sha256=MASTER_HASH,
        prompt_sha256=BRIEF_SHA, preregistration_sha256=sha(OUT / "EXPERIMENT_PLAN.md"),
        before_matrix_sha256=sha(before / "master_acceptance_matrix.json"),
        verified_R1_evidence=len(archived["evidence_sha256"]), verified_lfs_objects=lfs,
        previous_steps=steps, previous_attempts=3, started_epoch=time.time(), limits=previous["remaining"],
        case_config_sha256={name: sha(historical(name) / "config.json") for name in ORDER},
        environment=environment()))


def ledger():
    receipts = sorted((OUT / "operations").glob("*/result.json"))
    return [load(p) for p in receipts]


@contextlib.contextmanager
def operation(name, kind):
    reg = load(OUT / "registration.json")
    root = OUT / "operations"
    root.mkdir(exist_ok=True)
    assert all((p / "result.json").exists() for p in root.iterdir()), "Inspect the registered process before resuming"
    previous = ledger()
    limits = reg["limits"]
    steps = sum(sum(r["steps"].values()) for r in previous)
    used_cpu = sum(r["cpu_s"] for r in previous)
    if kind == "formal" and sum(r["kind"] == kind for r in previous) >= limits["formal_attempts"]:
        raise RuntimeError("Formal attempts exhausted")
    if kind == "diagnostic" and sum(r["kind"] == kind for r in previous) >= limits["static_local_diagnostics"]:
        raise RuntimeError("Diagnostic operation limit exhausted")
    dest = root / name
    dest.mkdir(exist_ok=False)
    cpu, wall = time.process_time(), time.perf_counter()
    command = list(sys.argv)
    write(dest / "registration.json", dict(name=name, kind=kind, command=command, pid=os.getpid(), start_epoch=time.time()))
    count = {}
    live = {"plant_model": None}
    step = mujoco.mj_step

    def budgeted_step(model, data, nstep=1):
        if (steps + sum(count.values()) + nstep > limits["physics_steps"] or
                used_cpu + time.process_time() - cpu > limits["cpu_s"] or
                time.time() - reg["started_epoch"] > limits["wall_s"]):
            raise RuntimeError("G1 cumulative experiment budget exhausted")
        category = kind
        if kind in ("formal", "replay"):
            category = ("formal" if kind == "formal" else "actuator") if model is live["plant_model"] else "prediction"
        count[category] = count.get(category, 0) + nstep
        return step(model, data, nstep)

    error = None
    try:
        with patch.object(mujoco, "mj_step", budgeted_step):
            yield live
    except BaseException as exc:
        error = repr(exc)
        raise
    finally:
        write(dest / "result.json", dict(name=name, kind=kind, command=command, steps=count, error=error,
              exit_code=int(error is not None), cpu_s=time.process_time() - cpu, wall_s=time.perf_counter() - wall))


def identity():
    files = list((ROOT / "v6_mujoco").rglob("*.py"))
    files += [ROOT / "tools" / name for name in ("g1_online_run.py", "g1_online_truth.py", "g1_online_common.py",
              "g1_candidate_common.py", "g1_candidate_run.py", "g1_candidate_model.py", "g1_index_compatibility.py",
              "run_s03r0.ps1")]
    files += [SCENE, ROOT / "MASTER_EXECUTION_PLAN.md", OUT / "EXPERIMENT_PLAN.md"]
    files += list((ROOT / "models").glob("*.xml"))
    files += [ROOT / p for p in load(PRIOR / "model_diff.json")["xml"]["mesh_files"]]
    files += [p for p in (ROOT / "configs").rglob("*") if p.suffix in {".yaml", ".json", ".yml"}]
    hashes = {p.relative_to(ROOT).as_posix(): sha(p) for p in sorted(set(files))}
    return {"files_sha256": hashes, "id": hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()}
