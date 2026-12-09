"""Isolate the existing lock's effect on the second port at the same pose."""

import argparse
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_capture_planning.impact_dynamics import predict
from v6_mujoco.dual_capture_planning.kinematics import balance_residual
from v6_mujoco.dual_capture_planning.readback import AnalysisState, load_run
from v6_mujoco.dual_capture_planning.simulation import adapter_for_case
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.synchronized import OptimalSettings
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix


def orientation_fd(plant, data):
    direction = np.random.default_rng(61813).normal(size=plant.model.nv)
    epsilon = 1.e-6
    frames = []
    for sign in (-1., 1.):
        scratch = mujoco.MjData(plant.model)
        scratch.qpos[:] = data.qpos
        mujoco.mj_integratePos(plant.model, scratch.qpos, direction, sign*epsilon)
        mujoco.mj_kinematics(plant.model, scratch)
        frames.append(scratch.site_xmat[np.r_[plant.tool, plant.goal]].reshape(4, 3, 3))
    angular = Rotation.from_matrix(frames[1] @ np.transpose(frames[0], (0, 2, 1))).as_rotvec()/(2.*epsilon)
    analytic = np.array([p.relative_J[3:] @ direction for p in interfaces(plant, data)])
    return float(np.max(abs(angular[:2]-angular[2:]-analytic)))


def run_assay(path):
    result, cfg, xml, trace = load_run(path)
    latches = result["qualification"]["latches"]
    close = latches[1]
    tick = round(close["time_s"]/physical.DT)
    plant = adapter_for_case(cfg, OptimalSettings(**result["plan"]), None).truth_plant(xml)
    isolated = AnalysisState(plant)
    center = isolated.sample(trace, 0).subtree_com[0].copy()
    data = isolated.sample(trace, tick-1)
    locked = data.eq_active[plant.welds].astype(bool)
    if locked.sum() != 1 or locked[close["port"]]:
        raise ValueError("Expected a real single-lock state before the second weld")
    report = predict(plant, data, mass_matrix(plant.model, data), [close["port"]], locked, center)
    active, free = report["direction_mass_kg"][0], report["free_direction_mass_kg"][0]
    return dict(source_id=result["id"], raw_index_sha256=result["raw_index_sha256"],
                active_port=latches[0]["port"], closing_port=close["port"],
                first_lock_s=latches[0]["time_s"], second_lock_s=close["time_s"],
                evaluation_sample_s=data.time, second_port_mass_with_lock_kg=active,
                second_port_mass_with_no_lock_at_same_pose_kg=free, active_free_mass_ratio=active/free,
                second_port_relative_twist_W=report["relative_twist_W"][0],
                pure_analysis_balance_residual=float(np.max(abs(balance_residual(plant, data)))),
                relative_rotation_jacobian_fd_error=orientation_fd(plant, data),
                second_lock_energy_J=trace["K_relative_J"][tick],
                energy_after_one_step_J=trace["K_relative_J"][tick+1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    parser.add_argument("--reference-check", type=Path, default=OUTPUT / "reference_regression")
    options = parser.parse_args()
    data = physical.load_json(options.study / "nominal.json")
    rows = [row for row in data["candidates"] if row["qualified"]]
    observations = {}
    for row in rows:
        source = options.reference_check if row["role"] == "reference-equivalence" else options.study / "runs" / row["id"]
        observations[row["id"]] = run_assay(source)
    for row in data["verification"].values():
        if row["id"] not in observations:
            observations[row["id"]] = run_assay(options.study / "runs" / row["id"])
    ratios = [row["active_free_mass_ratio"] for row in observations.values()]
    errors = [row["relative_rotation_jacobian_fd_error"] for row in observations.values()]
    report = dict(samples=observations, total=len(observations),
                  active_free_mass_ratio_range=[min(ratios), max(ratios)],
                  rotation_jacobian_fd_max=max(errors), physical_steps=0)
    physical.write_atomic(options.study / "second_lock_geometry.json", report)
    print(f"{len(ratios)} states; mass ratio {min(ratios):.4f} to {max(ratios):.4f}")
    return 0 if max(errors) < 1.e-7 else 1


if __name__ == "__main__":
    raise SystemExit(main())
