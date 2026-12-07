"""Shared paths, archival checks, and figure settings for the home079 Step 1 audit."""
import os
from pathlib import Path
import subprocess
import sys

PROJECT = Path.cwd().resolve()
sys.path.insert(0, str(PROJECT))

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.common import digest_map, plain, save_new, verify_implementation
from v6_mujoco.symmetric_dual.book import load, sha
from v6_mujoco.symmetric_dual.contract import TIMESTEP
from v6_mujoco.symmetric_dual.home_layout import HOME_SCENE, load_home_plant

BASE_COMMIT = "7fcdfcc3597a5e2c83b438dcbd98846cd9912619"
RUN_SOURCE = "b568bf744747acea11f0ebd2682d2c844c95a55d"
BRANCH = os.getenv("HOME079_STEP1_BRANCH", "codex/dual-arm-home079-step1-diag-rel60")
FAMILY_REL = Path("output/dual_arm_symmetric_no_wheel_v2")
BASELINE_REL = FAMILY_REL / "home079_rerun"
BASE_PROJECT = Path(os.getenv("HOME079_STEP1_BASE_PROJECT", str(PROJECT.parent / "dual-arm-home079-rerun"))).resolve()
BASELINE = BASE_PROJECT / BASELINE_REL
OUT = PROJECT / FAMILY_REL / "home079_step1_diag_rel60"
TRIALS = {
    "C01": "C01_home079_nominal60",
    "D01": "D01_home079_public60",
    "R01": "R01_home079_relative20",
    "E01": "E01_home079_relhold60",
}
REPLAY = BASELINE / "operations/F01_home079_public_replay"
FIXED_WINDOW = (24.012, 84.012)
BASELINE_RECEIPT = OUT / "diagnostics/baseline_integrity.json"

def git(*args, cwd=PROJECT):
    return subprocess.check_output(
        ["git", "-c", "core.quotepath=false", *args],
        cwd=cwd, env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"}, text=True, encoding="utf-8",
    ).strip()

def baseline_inventory():
    assert git("rev-parse", "HEAD", cwd=BASE_PROJECT) == BASE_COMMIT
    assert git("rev-parse", "codex/dual-arm-home079-rerun", cwd=BASE_PROJECT) == BASE_COMMIT
    pathspecs = [
        BASELINE_REL.as_posix(),
        (FAMILY_REL / "qualification.json").as_posix(),
        (FAMILY_REL / "run_ledger.json").as_posix(),
        (FAMILY_REL / "single_arm_home/layout.json").as_posix(),
        "output/g1_r2_engineering_closure/acceptance/after/master_acceptance_matrix.json",
    ]
    # Hash checkout bytes including LFS content. Require the tracked path set and verify LFS OIDs.
    tracked = git("ls-tree", "-r", "--name-only", BASE_COMMIT, "--", *pathspecs, cwd=BASE_PROJECT)
    tracked = set(tracked.splitlines())
    present = {
        p.relative_to(BASE_PROJECT).as_posix() for p in BASELINE.rglob("*") if p.is_file()
    } | set(pathspecs[1:])
    assert tracked == present, (tracked - present, present - tracked)
    subprocess.run(
        ["git", "diff", "--quiet", BASE_COMMIT, "--", *pathspecs], check=True,
        cwd=BASE_PROJECT, env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"},
    )
    files = {name: sha(BASE_PROJECT / name) for name in sorted(tracked)}
    lfs = git("lfs", "ls-files", "--long", "--include=" + BASELINE_REL.as_posix() + "/**", cwd=BASE_PROJECT)
    for line in lfs.splitlines():
        oid, flag, name = line.split(" ", 2)
        assert flag == "*" and files[name] == oid, name
    return dict(files=files, composite_sha256=digest_map(files), file_count=len(files),
                verified_lfs_objects=len(lfs.splitlines()))

def source_identity():
    # Reuse the repository's frozen observer check and digest convention.
    observer = verify_implementation()["composite_sha256"]
    pathspecs = ["v6_mujoco", "tools", "models", "configs", "assets/meshes",
                 (FAMILY_REL / "cube_side_midpoints/model_manifest.json").as_posix(),
                 (FAMILY_REL / "single_arm_home/layout.json").as_posix()]
    paths = git("ls-tree", "-r", "--name-only", BASE_COMMIT, "--", *pathspecs).splitlines()
    subprocess.run(["git", "diff", "--quiet", BASE_COMMIT, "--", *pathspecs], check=True, cwd=PROJECT)
    files = {name: sha(PROJECT / name) for name in paths}
    return dict(composite_sha256=digest_map(files), file_count=len(files),
                verified_observer_implementation_sha256=observer)

def snapshot_baseline(start_epoch):
    assert git("rev-parse", "HEAD") == BASE_COMMIT and git("branch", "--show-current") == BRANCH
    result = dict(baseline_commit=BASE_COMMIT, new_branch=BRANCH,
                  started_epoch=start_epoch, deadline_epoch=start_epoch + 7200,
                  archive=baseline_inventory(), frozen_source=source_identity())
    save_new(BASELINE_RECEIPT, result)
    return result

def artifact(case):
    folder = (OUT if case == "E01" else BASELINE) / "runs" / TRIALS[case]
    q = load(folder / "qualification.json")
    config = load(folder / "config.json")
    stop = load(folder / "stop.json")
    assert stop["latches"] == q["latches"] and stop["status"] == q["status"]
    assert sha(folder / "raw/index.json") == q["raw_index_sha256"]
    assert sha(folder / "model.xml") == config["model_id"] == sha(HOME_SCENE)
    if case != "E01":
        assert config["source_git"] == RUN_SOURCE
    trace = read(folder / "raw")
    t = trace["time_s"]
    assert t[0] == 0.0 and t[-1] == stop["time_s"]
    assert (trace["command_executed"].sum() == q["physical_steps"] == len(t) - 1
            and not trace["command_executed"][-1])
    np.testing.assert_allclose(t, np.arange(len(t)) * TIMESTEP, rtol=0, atol=5e-10)
    return folder, q, config, trace

def frame(t, time):
    i = int(round(time / TIMESTEP))
    if i >= len(t) or not np.isclose(t[i], time, atol=5e-10, rtol=0):
        raise ValueError(f"Missing exact requested grid sample: {time}")
    return i

def frames(t, start, end):
    return slice(frame(t, start), frame(t, end) + 1)

def quat_matrix(quat):
    return Rotation.from_quat(quat[..., [1, 2, 3, 0]]).as_matrix()

def matvec(mat, vector):
    return np.einsum("...ij,...j->...i", mat, vector)

def base_rotation_path(R):
    step = Rotation.from_matrix(R[1:] @ R[:-1].transpose(0, 2, 1)).as_rotvec()
    signed = np.vstack((np.zeros(3), np.cumsum(step, axis=0)))
    axes_path = np.vstack((np.zeros(3), np.cumsum(np.abs(step), axis=0)))
    path = np.r_[0, np.cumsum(np.linalg.norm(step, axis=1))]
    return signed, axes_path, path

def figure_style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
        "font.size": 9.5, "axes.labelsize": 9.5, "axes.titlesize": 10.5,
        "xtick.labelsize": 9, "ytick.labelsize": 9, "legend.fontsize": 8.4,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": "#e1e4e9", "grid.linewidth": .55,
        "axes.axisbelow": True, "mathtext.fontset": "stix", "savefig.dpi": 300,
    })
    return plt

def save_figure(fig, name):
    path = OUT / "figures" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=300, facecolor="white")

def npz_evidence(name, **values):
    path = OUT / "diagnostics" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as f:
        np.savez_compressed(f, **values)
    return dict(path=path.relative_to(OUT).as_posix(), sha256=sha(path),
                arrays={key: list(np.shape(value)) for key, value in values.items()})
