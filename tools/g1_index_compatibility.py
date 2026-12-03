"""Resolve the active equality tool site for the existing moment-balance audit."""

import argparse
import hashlib
from unittest.mock import patch

import mujoco
import numpy as np

from tools.g1_candidate_common import M0, M1, OUT, operation, plant, run_config, sha, write, load
from tools.g1_candidate_model import NEW_SITE, OLD_SITE, TARGET_SITE
from tools.g1_candidate_run import execute_run, run_folder, verify
from v6_mujoco.collision import build_collision_pairs
from v6_mujoco.geometry_capture import observer
from v6_mujoco.model import site_id


BASE_OBSERVE = observer.inherited_observe


def observe_with_bound_site(model, data, reference, pairs, H0=None):
    row = BASE_OBSERVE(model, data, reference, pairs, H0)
    if not data.eq_active[0] or int(model.eq_objtype[0]) != int(mujoco.mjtObj.mjOBJ_SITE):
        return row
    old_tool = site_id(model, OLD_SITE)
    tool = int(model.eq_obj1id[0])
    if tool == old_tool:
        return row
    assert tool == site_id(model, NEW_SITE)
    assert int(model.eq_obj2id[0]) == site_id(model, TARGET_SITE)
    assert model.site_bodyid[tool] == model.site_bodyid[old_tool]
    # The observation's old tool point and orientation were computed with
    # mj_forward at this same state. Transport the actual constraint site
    # from that rigid-body datum without changing any measured wrench.
    temp = np.empty(9)
    mujoco.mju_quat2Mat(temp, model.site_quat[old_tool])
    R_W_tool_body = row["tool_rotation_world"] @ temp.reshape(3, 3).T
    p_tool = row["tool_position_world_m"] + R_W_tool_body @ (model.site_pos[tool] - model.site_pos[old_tool])
    force_W = row["target_grasp_rotation_world"] @ np.asarray(row["force_grasp_n"])
    expected_couple = np.cross(row["target_grasp_position_world_m"] - p_tool, force_W)
    row["soft_site_geometric_couple_world_nm"] = expected_couple
    row["action_reaction_moment_geometry_error_nm"] = float(
        np.linalg.norm(row["net_interface_moment_world_nm"] - expected_couple))
    return row


def read_snapshot(p, trace, index):
    m, d = p.model, p.data
    mujoco.mj_setState(m, d, trace["integration_state"][index], mujoco.mjtState.mjSTATE_INTEGRATION)
    from v6_mujoco.end_to_end_capture.adapter import pads
    m.geom_contype[pads(m)], m.geom_conaffinity[pads(m)] = trace["interface_geom_masks"][index]
    return m, d


def compare_snapshot(name, model, folder, only_index):
    p = plant(run_config(name), model)
    with np.load(folder / "trace.npz", allow_pickle=False) as archive:
        trace = {k: archive[k] for k in ("integration_state", "interface_geom_masks", "time_s",
                                        "action_reaction_moment_geometry_error_nm", "load_fraction")}
    entries = []
    for i in (0, -1):
        m, d = read_snapshot(p, trace, i)
        args = (m, d, observer.ZERO_REFERENCE, build_collision_pairs(m))
        original = BASE_OBSERVE(*args)
        corrected = observe_with_bound_site(*args)
        differences = sorted(k for k in original if not np.array_equal(original[k], corrected[k]))
        force, moment = original["action_reaction_force_error_n"], original["action_reaction_moment_geometry_error_nm"]
        assert abs(moment - trace["action_reaction_moment_geometry_error_nm"][i]) < 5e-12
        assert abs(original["load_fraction"] - trace["load_fraction"][i]) < 5e-12
        if i == -1 and only_index:
            assert differences == ["action_reaction_moment_geometry_error_nm", "soft_site_geometric_couple_world_nm"]
            assert corrected["action_reaction_moment_geometry_error_nm"] < 1e-8 < moment
        else:
            assert not differences, differences
        entries.append({"time_s": float(d.time), "changed_observer_fields": differences,
                        "legacy_moment_error_Nm": moment, "bound_site_moment_error_Nm": corrected["action_reaction_moment_geometry_error_nm"],
                        "force_balance_error_N": force, "rho_before_and_after": [original["load_fraction"], corrected["load_fraction"]],
                        "raw_wrench_safety_gate": "FAIL" if original["load_fraction"] > 1 else "PASS"})
    return entries


def qualify():
    identity = verify()
    with operation("07_bound_site_index_audit", "static", "python -m tools.g1_index_compatibility verify-index", static=True):
        results = {name: compare_snapshot(name, M1, run_folder(name), True)
                   for name in ("S02_E0_C2", "N209_R01")}
        baseline = compare_snapshot("S02_E0_C2", M0,
            OUT.parents[2] / "g1-interface-sync/output/fpmfc/system_capture/S02/runs/E0_C2", False)
        code = sha(__file__)
        write(OUT / "bound_site_index_audit.json", {
            "status": "PASS", "baseline_observer_equal": baseline, "candidate_formal_stop_state_comparison": results,
            "index": "mjModel.eq_obj1id of the active site weld",
            "retained_threshold_Nm": 1e-8, "implementation_v1_sha256": identity["implementation_sha256"],
            "implementation_v2_sha256": hashlib.sha256((identity["implementation_sha256"] + code).encode()).hexdigest(),
            "adapter_sha256": code, "model_id": identity["models"]["M1"], "physical_steps": 0})


def h1():
    check = load(OUT / "bound_site_index_audit.json")
    assert check["status"] == "PASS" and check["adapter_sha256"] == sha(__file__)
    with patch.object(observer, "inherited_observe", observe_with_bound_site):
        result = execute_run("N209_R04")
    write(run_folder("N209_R04") / "index_compatibility_identity.json", {
        "implementation_v2_sha256": check["implementation_v2_sha256"], "adapter_sha256": check["adapter_sha256"],
        "plant_model_id": check["model_id"], "recorded_status": result["status"],
        "physical_wrench_and_safety_limits_unchanged": True})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["verify-index", "run-h1"])
    choice = parser.parse_args().command
    qualify() if choice == "verify-index" else h1()
