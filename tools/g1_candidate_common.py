"""Frozen inputs and physical-step accounting for the G1 geometry experiment."""

import contextlib
import hashlib
import importlib.metadata
import json
import os
import platform
import subprocess
import time
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np

from tools.g1_candidate_acceptance import CASES, G0, G1, MASTER_ATTACHMENT, MASTER_HASH, OUT, ROOT, load, save, sha
from v6_mujoco.adaptive_capture import plant as plant_module
from v6_mujoco.geometry_capture import design
from v6_mujoco.mission_audit.common import plain


M0 = ROOT / "models/flexiv_rizon4s_n206_tool_scene.xml"
M1 = ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
NEW_SITE = "postgrasp_physical_latch_site"
OLD_SITE = "postgrasp_tool_interface"
TARGET_SITE = "target_grasp_site"
BASELINE = "623b1c93664587e2b070d8128735de0af538a515"
G0_COMMIT = "26bd05e52f2601e142575357b8b3d6ad685096bf"
LIMITS = {"physics_steps": 1_000_000, "formal_attempts": 6, "static_local_diagnostics": 20,
          "implementation_versions": 2, "implementation_retries": 1, "cpu_s": 21600, "wall_s": 21600}
ORIGINAL_PLANT = plant_module.Plant


def write(path, value):
    save(path, plain(value))


def atomic(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(plain(value), ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    os.replace(temp, path)


def run_config(name):
    return load(CASES[name] / "config.json")


def plant(cfg, model=M1):
    """Select a model only during the private plant's existing construction."""
    truth = plant_module.TruthConfig(**cfg["truth_evaluation_only"])
    with patch.object(design, "NEW_MODEL", model):
        return ORIGINAL_PLANT(truth, cfg["dt"], cfg["mission"]["solver_tolerance"])


def integration_state(model, data):
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    result = np.empty(mujoco.mj_stateSize(model, spec))
    mujoco.mj_getState(model, data, result, spec)
    return result


def source_map():
    paths = list((ROOT / "v6_mujoco").rglob("*.py"))
    paths += [p for p in (ROOT / "configs").rglob("*") if p.suffix in {".yaml", ".json", ".yml"}]
    paths += list((ROOT / "models").glob("*.xml"))
    paths += list((ROOT / "assets/meshes").rglob("*.stl"))
    paths += list((ROOT / "tools").glob("g1_candidate*.py"))
    return {p.relative_to(ROOT).as_posix(): sha(p) for p in sorted(paths)}


def digest_map(files):
    return hashlib.sha256(json.dumps(files, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def source_identity():
    files = source_map()
    candidate = M1.relative_to(ROOT).as_posix()
    shared = {p: h for p, h in files.items() if p != candidate}
    configs = {name: sha(folder / "config.json") for name, folder in CASES.items()}
    return {"files": files, "implementation_sha256": digest_map(files), "effective_config_sha256": configs,
            "models": {"M0": digest_map({**shared, "physical_model": shared[M0.relative_to(ROOT).as_posix()]}),
                       "M1": digest_map({**shared, "physical_model": files[candidate]})}}


def env():
    packages = {n: importlib.metadata.version(n) for n in ("mujoco", "numpy", "scipy", "PyYAML")}
    result = {"python": platform.python_version(), "platform": platform.platform(), "packages": packages,
              "threads": {n: os.environ.get(n) for n in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")}}
    assert result["python"] == "3.10.19", result
    assert packages == {"mujoco": "3.3.2", "numpy": "1.26.4", "scipy": "1.11.2", "PyYAML": "6.0.1"}, result
    assert all(n == "1" for n in result["threads"].values()), result
    return result


def register():
    appendix = load(OUT / "acceptance/before/master_acceptance_matrix.json")
    assert sha(MASTER_ATTACHMENT) == sha(ROOT / "MASTER_EXECUTION_PLAN.md") == appendix["plan_sha256"] == MASTER_HASH
    assert len(appendix["items"]) == 27
    actual_head = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"]).decode().strip()
    assert actual_head == BASELINE
    previous_g0 = subprocess.check_output(["git", "-C", str(G0.parents[3]), "rev-parse", "HEAD"]).decode().strip()
    assert previous_g0 == G0_COMMIT
    g0_manifest = load(G0 / "integrity_manifest.json")
    g1_manifest = load(G1 / "experiment_manifest.json")
    for directory, manifest in ((G0, g0_manifest["files"]), (G1, g1_manifest["files_sha256"])):
        for name, expected in manifest.items():
            assert sha(directory / name) == expected, (directory, name)
    g0_provenance = load(G0 / "input_inventory.json")
    old_worktree = ROOT.parent / "g1-interface-sync"
    for name, expected in g0_provenance["files"].items():
        assert sha(old_worktree / name) == expected, name
        file = ROOT / name
        with file.open("rb") as f:
            lfs_pointer = f.read(43).startswith(b"version https://git-lfs.github.com/spec")
        if not lfs_pointer:
            assert sha(file) == expected, name
    assert load(G0 / "qualification.json")["recommended_route"] == "B"
    assert load(G1 / "qualification.json")["status"] == "NOT_ADMITTED"
    assert g0_provenance["B00"]["alias_of"] == "S02_E0_C2" and not g0_provenance["B00"]["independent_sample"]
    configs = {}
    for name, folder in CASES.items():
        cfg = run_config(name)
        configs[name] = {"history_path": folder.relative_to(ROOT).as_posix(), "sha256": sha(folder / "config.json"),
                         "seed": cfg["sensors"]["seed"], "source_key": cfg["source_key"],
                         "model_configuration": cfg["truth_evaluation_only"]}
    write(OUT / "registration.json", {"baseline_commit": actual_head, "G0_completion_commit": previous_g0,
          "G0_evidence_archive_commit": g1_manifest["G0_archive_commit"], "master_sha256": MASTER_HASH,
          "preregistration_sha256": sha(OUT / "EXPERIMENT_PLAN.md"),
          "before_matrix_sha256": sha(OUT / "acceptance/before/master_acceptance_matrix.json"),
          "configs": configs, "original_hashes_verified": len(g0_provenance["files"]),
          "G0_files_verified": len(g0_manifest["files"]), "G1_files_verified": len(g1_manifest["files_sha256"]),
          "environment": env(), "limits": LIMITS, "started_epoch": time.time()})


@contextlib.contextmanager
def operation(name, kind, command, *, static=False):
    """Reserve an append-only operation and count all integrating mj_step calls."""
    root = OUT / "operations"
    root.mkdir(exist_ok=True)
    previous = [load(p) for p in sorted(root.glob("*/result.json"))]
    if any(not (p / "result.json").exists() for p in root.iterdir()):
        raise RuntimeError("Unfinished operation requires authoritative process/receipt inspection")
    if kind == "formal" and sum(x["kind"] == kind for x in previous) >= LIMITS["formal_attempts"]:
        raise RuntimeError("Formal attempt budget exhausted")
    if static and sum(r["static_local"] for r in previous) >= LIMITS["static_local_diagnostics"]:
        raise RuntimeError("Static and local budget exhausted")
    before = sum(sum(x["steps"].values()) for x in previous)
    before_cpu = sum(x["cpu_s"] for x in previous)
    started_epoch = load(OUT / "registration.json")["started_epoch"]
    dest = root / name
    dest.mkdir(exist_ok=False)
    start, cpu = time.perf_counter(), time.process_time()
    counts = {}
    instance = {"kind": kind, "plant_model": None}
    write(dest / "registration.json", {"name": name, "kind": kind, "command": command,
         "start_epoch": time.time(), "pid": os.getpid(), "static_local": static})
    step = mujoco.mj_step

    def counted(model, data, nstep=1):
        if (before + sum(counts.values()) + nstep > LIMITS["physics_steps"]
                or before_cpu + time.process_time() - cpu >= LIMITS["cpu_s"]
                or time.time() - started_epoch >= LIMITS["wall_s"]):
            raise RuntimeError("G1 registered physical step or time limit reached")
        category = instance["kind"] if instance["plant_model"] is model or instance["kind"] not in {"formal", "decision", "dual"} else "prediction"
        if category == "dual":
            category = "actuator"
        counts[category] = counts.get(category, 0) + nstep
        return step(model, data, nstep)

    exit_code = 0
    error = None
    try:
        with patch.object(mujoco, "mj_step", counted):
            yield instance
    except BaseException as ex:
        exit_code = 1
        error = repr(ex)
        raise
    finally:
        write(dest / "result.json", {"name": name, "kind": kind, "command": command, "static_local": static,
                                    "exit_code": exit_code, "error": error, "steps": counts,
                                    "cpu_s": time.process_time() - cpu, "wall_s": time.perf_counter() - start})
