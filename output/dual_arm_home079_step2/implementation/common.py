"""Home079 Step 2 identities, read-only archive verification, and JSON journal utilities."""
from __future__ import annotations

import __future__
import hashlib
from importlib.abc import MetaPathFinder
from importlib.machinery import PathFinder, SourceFileLoader
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0,str(ROOT))
STEP1 = "119f2d20da120a775c5e808446c74f2f946af1ab"
BASE = "7fcdfcc3597a5e2c83b438dcbd98846cd9912619"
BRANCH = "codex/dual-arm-home079-step2-loadfix-ablation-robust"
FAMILY_REL = Path("output/dual_arm_symmetric_no_wheel_v2")
STEP1_PROJECT = Path(os.getenv("HOME079_STEP2_STEP1_PROJECT",ROOT.parent/"dual-arm-home079-step1-diag-rel60"))
BASE_PROJECT = Path(os.getenv("HOME079_STEP1_BASE_PROJECT",ROOT.parent/"dual-arm-home079-rerun"))
STEP1_OUT = STEP1_PROJECT/FAMILY_REL/"home079_step1_diag_rel60"
ARCHIVE = BASE_PROJECT/FAMILY_REL/"home079_rerun"
SCENE = ROOT/"models/flexiv_rizon4s_symmetric_cubes_single_arm_home.xml"
LAYOUT = ROOT/FAMILY_REL/"single_arm_home/layout.json"
PYTHON = r"C:\Users\admin\.conda\envs\rltoorch\python.exe"
CORE = ("common.py","cases.py","controller.py","execute.py")
DT = .002
MAX_STEPS = 1_200_000
WALL_LIMIT = 8*3600
PHASE_LIMITS = dict(phase2a=6, phase2b=5, phase2c=19)

class AnnotationLoader(SourceFileLoader):
    def get_code(self, fullname):
        file = self.get_filename(fullname)
        return compile(self.get_data(file),file,"exec",flags=__future__.annotations.compiler_flag,
                       dont_inherit=True)

class AnnotationFinder(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname not in ("v6_mujoco.symmetric_dual.policy","v6_mujoco.symmetric_dual.sensing"):
            return None
        spec = PathFinder.find_spec(fullname,path)
        assert spec and ROOT in Path(spec.origin).resolve().parents
        spec.loader = AnnotationLoader(fullname,spec.origin)
        return spec

if sys.version_info < (3,10):
    sys.meta_path.insert(0,AnnotationFinder())

import mujoco
import numpy as np
import scipy
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.common import digest_map, plain, save_new, verify_implementation
from v6_mujoco.symmetric_dual.book import load, sha

def git(*args, cwd=ROOT):
    return subprocess.check_output(["git","-c","core.quotepath=false",*args],cwd=cwd,
                                   env={**os.environ,"GIT_OPTIONAL_LOCKS":"0"},
                                   encoding="utf-8",text=True).strip()

def payload_sha(payload):
    return hashlib.sha256(json.dumps(plain(payload),ensure_ascii=False,allow_nan=False,sort_keys=True,
                                     separators=(",",":")).encode("utf-8")).hexdigest()

def replace_json(path,payload):
    path = Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    draft = path.with_suffix(".pending")
    save_new(draft,payload)
    draft.replace(path)

def env():
    limits = {k:os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS")}
    versions = dict(mujoco=mujoco.__version__,numpy=np.__version__,scipy=scipy.__version__)
    assert os.path.normcase(sys.executable)==os.path.normcase(PYTHON),sys.executable
    assert set(limits.values())=={"1"} and versions==dict(mujoco="3.3.2",numpy="1.26.4",scipy="1.11.2")
    return dict(executable=sys.executable,python=sys.version.split()[0],threads=limits,**versions)

def frozen():
    existing = ["v6_mujoco","tools","models","configs","assets/meshes",
                (FAMILY_REL/"cube_side_midpoints/model_manifest.json").as_posix(),
                (FAMILY_REL/"single_arm_home/layout.json").as_posix()]
    subprocess.run(["git","diff","--quiet",STEP1,"--",*existing],cwd=ROOT,check=True)
    names = git("ls-tree","-r","--name-only",STEP1,"--",*existing).splitlines()
    files = {n:sha(ROOT/n) for n in names}
    code = {f"implementation/{name}":sha(HERE/name) for name in CORE}
    return dict(repository_files=len(files), repository_sha256=digest_map(files),
                step2_files=code, step2_composite_sha256=digest_map(code),
                existing_observer_implementation_sha256=verify_implementation()["composite_sha256"])

def archive_check():
    """Read the two authoritative historical worktrees and verify the actual LFS content."""
    path = STEP1_OUT/"reproduce/finalize_step1.py"
    out = subprocess.check_output(
        [sys.executable,"-B",str(path),"--verify"],cwd=STEP1_PROJECT,text=True,encoding="utf-8",
        env={**os.environ,"HOME079_STEP1_BASE_PROJECT":str(BASE_PROJECT),"PYTHONIOENCODING":"utf-8"},
    )
    assert "PASS" in out and git("rev-parse","HEAD",cwd=STEP1_PROJECT)==STEP1
    assert git("rev-parse","HEAD",cwd=BASE_PROJECT)==BASE
    doc = load(STEP1_OUT/"completion_audit.json")
    return dict(step1_commit=STEP1,baseline_commit=BASE,historical_files=doc["verified_baseline_files"],
                historical_sha256=doc["archive_sha256_before_and_after"],
                step1_files=doc["artifact_count_excluding_completion_audit"]+1,
                step1_completion_audit_sha256=sha(STEP1_OUT/"completion_audit.json"))

def check_wall(reg):
    if time.time()>=reg["end_epoch"]:
        raise RuntimeError("WALL_BUDGET_EXHAUSTED")

def registered():
    reg = load(OUT/"registration.json")
    check_wall(reg)
    assert reg["plan_sha256"]==sha(OUT/"EXPERIMENT_PLAN.md")
    assert reg["blind_manifest_sha256"]==sha(OUT/"blind_test_manifest.json")
    assert reg["frozen"]==frozen() and reg["environment"]==env()
    return reg

def sample_at(t, value):
    tick = int(round(value/DT))
    assert tick < len(t) and abs(t[tick]-value)<1e-8
    return tick
