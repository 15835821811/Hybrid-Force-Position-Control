"""Geometry registration, compiled-model audit and pre-latch equivalence."""

import argparse
import json
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.g1_candidate_common import (
    CASES, G0, G1, M0, M1, NEW_SITE, OLD_SITE, OUT, ROOT, TARGET_SITE, env,
    integration_state, load, operation, plant, register, run_config, sha, source_identity, write,
)
from v6_mujoco.adaptive_capture.runner import jsonable
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.end_to_end_capture.adapter import latch_id
from v6_mujoco.geometry_capture.audit import set_body_free
from v6_mujoco.model import body_id, default_model_spec, geom_id, site_id
from v6_mujoco.mission_audit.physics import point_jacobian, transform
from v6_mujoco.postgrasp.physics import joint_slices


PAD = "gripper_contact_pad"
PLATE = "target_contact_plate"
TOOL = "n206_rigid_tool"
TARGET = "tumbling_target"
TOL = 1e-8
MATING = transform(np.zeros(3), np.diag([1., -1., -1.]))


def pose(p, q):
    return transform(p, Rotation.from_quat(np.roll(q, -1)).as_matrix())


def xyz(x):
    return " ".join(format(float(v), ".17g") for v in x)


def errors(T):
    return float(np.linalg.norm(T[:3, 3])), float(Rotation.from_matrix(T[:3, :3]).magnitude())


def site_local(m, name):
    i = site_id(m, name)
    return pose(m.site_pos[i], m.site_quat[i])


def geom_local(m, name):
    i = geom_id(m, name)
    return pose(m.geom_pos[i], m.geom_quat[i])


def site_world(m, d, name):
    i = site_id(m, name)
    return transform(d.site_xpos[i], d.site_xmat[i].reshape(3, 3))


def body_world(m, d, name):
    i = body_id(m, name)
    return transform(d.xpos[i], d.xmat[i].reshape(3, 3))


def face(m, name, positive):
    i = geom_id(m, name)
    h = m.geom_size[i, 1 if positive else 2]
    sign = 1 if positive else -1
    axes = np.eye(3) if positive else MATING[:3, :3]
    return geom_local(m, name) @ transform([0., 0., sign * h], axes)


def faces_world(m, d):
    E = body_world(m, d, TOOL) @ face(m, PAD, True)
    G = body_world(m, d, TARGET) @ face(m, PLATE, False)
    return E, G


def ideal_assembly(m, d, shift=None):
    if shift is not None:
        set_body_free(m, d, "base_free_joint", shift @ body_world(m, d, "base_link_0"))
        mujoco.mj_forward(m, d)
    E, _ = faces_world(m, d)
    set_body_free(m, d, "target_free_joint", E @ np.linalg.inv(face(m, PLATE, False) @ MATING))
    mujoco.mj_forward(m, d)
    return faces_world(m, d)


def derive_and_write_candidate():
    original = plant(run_config("S02_E0_C2"), M0)
    m, d = original.model, original.data
    local_face = face(m, PAD, True)
    local_old = site_local(m, OLD_SITE)
    local_target = face(m, PLATE, False)
    local_g = site_local(m, TARGET_SITE)
    target_residual = errors(np.linalg.solve(local_g, local_target @ MATING))
    assert max(target_residual) <= TOL, "TARGET_SITE_2_REQUIRES_SEPARATE_CHANGE"
    face_W, target_W = ideal_assembly(m, d)
    E0 = site_world(m, d, OLD_SITE)
    G0_W = site_world(m, d, TARGET_SITE)
    residual = np.linalg.solve(G0_W, E0)
    p, r = errors(residual)
    prior = load(G1 / "latch_consistency.json")
    assert abs(p - prior["conflicting_translation_m"]) < 1e-12
    assert abs(r - prior["conflicting_rotation_rad"]) < 1e-12
    assert p > TOL and r > TOL
    frames = {
        "T_WF_algebraic_assembly": site_world(m, d, "flange_site"),
        "T_WE_face": face_W, "T_WG_face_outward": target_W, "T_WG_site2": G0_W,
        "T_WE_model_and_old_site1": E0, "T_tool_E_face": local_face, "T_tool_E_model": local_old,
        "T_O_G_face": local_target, "T_O_G_site2": local_g, "T_G_face_E_face_mating": MATING,
    }
    write(OUT / "geometry_counterexample.json", {
        "status": "FAIL", "reason_code": "M0_OLD_SITES_MISALIGN_AT_PHYSICAL_MATING", "scope": "independent static assembly",
        "baseline_model_sha256": sha(M0), "transforms_parent_from_child": frames,
        "T_G_site2_E_old_at_physical_mating": residual, "translation_xyz_in_G_site2_m": residual[:3, 3],
        "translation_xyz_in_W_m": E0[:3, 3] - G0_W[:3, 3],
        "rotation_vector_in_G_site2_rad": Rotation.from_matrix(residual[:3, :3]).as_rotvec(),
        "rotation_vector_in_W_rad": Rotation.from_matrix(E0[:3, :3] @ G0_W[:3, :3].T).as_rotvec(),
        "translation_norm_m": p, "rotation_norm_rad": r, "target_site_residual_m_rad": target_residual,
        "provenance": "compiled pad cylinder, plate box and old named sites; no trajectory fit",
    })
    old = M0.read_bytes().decode("utf-8")
    local_quat_xyzw = Rotation.from_matrix(local_face[:3, :3]).as_quat()
    new_site = f'<site name="{NEW_SITE}" pos="{xyz(local_face[:3, 3])}" quat="{xyz(np.roll(local_quat_xyzw, 1))}" type="sphere" size="0.001" rgba="0 0 0 0" />'
    pad_line, = [line for line in old.splitlines(keepends=True) if f'name="{PAD}"' in line]
    indent = pad_line[:len(pad_line) - len(pad_line.lstrip())]
    line_ending = "\r\n" if pad_line.endswith("\r\n") else "\n"
    text = old.replace(pad_line, pad_line + indent + new_site + line_ending, 1)
    old_binding = f'site1="{OLD_SITE}" site2="{TARGET_SITE}"'
    assert text.count(old_binding) == 1
    text = text.replace(old_binding, f'site1="{NEW_SITE}" site2="{TARGET_SITE}"')
    with M1.open("xb") as f:
        f.write(text.encode("utf-8"))
    return frames


def fields(section):
    return {key: getattr(section, key) for key in dir(section)
            if not key.startswith("_") and isinstance(getattr(section, key), (int, float, bytes, np.ndarray))}


def xml_diff():
    reference = ET.fromstring(M0.read_bytes())
    candidate = ET.fromstring(M1.read_bytes())
    body = candidate.find(f'.//body[@name="{TOOL}"]')
    site = body.find(f'./site[@name="{NEW_SITE}"]')
    assert site is not None
    body.remove(site)
    weld = candidate.find('.//weld[@name="postgrasp_latch"]')
    assert weld.get("site1") == NEW_SITE
    weld.set("site1", OLD_SITE)
    assert ET.canonicalize(ET.tostring(candidate, encoding="unicode"), strip_text=True) == ET.canonicalize(
        ET.tostring(reference, encoding="unicode"), strip_text=True)
    assert not reference.findall(".//include"), "M0 includes require separate provenance resolution"
    mesh_files = [str((ROOT / "assets/meshes" / mesh.attrib["file"]).relative_to(ROOT).as_posix())
                  for mesh in reference.findall("./asset/mesh")]
    return {"authorized_edits": ["new site on the existing rigid tool", "postgrasp_latch.site1 binding"],
            "xml_includes": [], "mesh_files": {p: sha(ROOT / p) for p in mesh_files}}


def audit_compiled(old, new):
    named = dict(BODY="nbody", JOINT="njnt", GEOM="ngeom", MESH="nmesh", TENDON="ntendon", SITE="nsite",
                 EQUALITY="neq", ACTUATOR="nu", SENSOR="nsensor", PAIR="npair", CAMERA="ncam", KEY="nkey")
    for label, count in named.items():
        kind = getattr(mujoco.mjtObj, "mjOBJ_" + label)
        left = [mujoco.mj_id2name(old, kind, i) for i in range(getattr(old, count))]
        right = [mujoco.mj_id2name(new, kind, i) for i in range(getattr(new, count))]
        assert right == left + ([NEW_SITE] if label == "SITE" else []), label
    equal = []
    actual_changes = {}
    metadata = {"names", "names_map", "nnames", "nnames_map", "signature", "nbuffer"}
    changed_body = body_id(old, TOOL)
    old_eq = latch_id(old)
    for key, left in fields(old).items():
        right = getattr(new, key)
        if key.startswith("site_") and isinstance(left, np.ndarray):
            assert np.array_equal(left, right[:-1]), key
        elif key in {"nsite", "body_sitenum", "eq_obj1id"}:
            if key == "nsite":
                assert right == left + 1
            else:
                expected = left.copy()
                if key == "body_sitenum":
                    expected[changed_body] += 1
                else:
                    expected[old_eq] = site_id(new, NEW_SITE)
                assert np.array_equal(expected, right), key
        elif key.startswith("name_") or key in metadata:
            if not np.array_equal(left, right):
                actual_changes[key] = "compiled string/index storage or model-buffer size for the added site"
            continue
        else:
            assert np.array_equal(left, right), key
        if np.array_equal(left, right):
            equal.append(key)
        else:
            actual_changes[key] = "authorized site or site1 storage"
    for section in ("opt", "stat"):
        for key, left in fields(getattr(old, section)).items():
            assert np.array_equal(left, getattr(getattr(new, section), key)), f"{section}.{key}"
            equal.append(f"{section}.{key}")
    return {"equal_fields": sorted(equal), "changed_fields": actual_changes,
            "existing_named_indices_identical": True, "new_site_index": site_id(new, NEW_SITE),
            "site2_index": int(new.eq_obj2id[latch_id(new)]), "dims_nq_nv_nu": [new.nq, new.nv, new.nu]}


def alignment_test():
    tests = []
    for i, name in enumerate(CASES):
        current = plant(run_config(name))
        m, d = current.model, current.data
        spec = default_model_spec()
        qj, vj = spec.joint_addresses(m)
        # Small deterministic perturbation about the validated home posture.
        if i:
            delta = np.zeros(m.nv)
            delta[vj] = np.sin(np.arange(7) + i) * (i * .008)
            mujoco.mj_integratePos(m, d.qpos, delta, 1.)
        mujoco.mj_forward(m, d)
        R = Rotation.from_rotvec(np.asarray([.13, -.17, .26]) * i).as_matrix()
        E, G = ideal_assembly(m, d, transform(np.asarray([.37, -.29, .11]) * i, R))
        old = site_world(m, d, OLD_SITE)
        new = site_world(m, d, NEW_SITE)
        target = site_world(m, d, TARGET_SITE)
        re = errors(np.linalg.solve(target, new))
        assert max(re) <= TOL
        assert max(errors(np.linalg.solve(E, new))) <= TOL
        assert max(errors(np.linalg.solve(G @ MATING, target))) <= TOL
        assert float(E[:3, 2] @ G[:3, 2]) < -1 + TOL
        tests.append({"config": name, "max_site_residual_m_rad": re,
                      "M0_residual_m_rad": errors(np.linalg.solve(target, old)),
                      "applied_whole_world_transform": transform(np.asarray([.37, -.29, .11]) * i, R),
                      "joint_positions_rad": d.qpos[qj], "T_WE_independent_geom": E, "T_WG_face": G,
                      "T_Wnew_site": new, "T_Wsite2": target})
    return tests


def finish_static(frames):
    typed_diff = xml_diff()
    compiled = {}
    for name in CASES:
        cfg = run_config(name)
        compiled[name] = audit_compiled(plant(cfg, M0).model, plant(cfg, M1).model)
    tests = alignment_test()
    write(OUT / "interface_alignment_tests.json", {"status": "PASS", "tolerance_m_rad": [TOL, TOL],
                                                  "physics_steps": 0, "tests": tests})
    identity = source_identity()
    write(OUT / "model_diff.json", {"status": "PASS", "M0_xml": M0.relative_to(ROOT).as_posix(),
          "M1_xml": M1.relative_to(ROOT).as_posix(), "M0_sha256": sha(M0), "M1_sha256": sha(M1),
          "model_ids": identity["models"], "compiled": compiled, "xml": typed_diff})
    frames["T_tool_new_site1"] = site_local(plant(run_config("S02_E0_C2")).model, NEW_SITE)
    with (OUT / "frame_contract.md").open("x", encoding="utf-8") as out:
        out.write("# G1 候选坐标契约\n\n")
        out.write("变换 T_AB 将 B 系映射至 A 系。W 为世界惯性系，B 为基座刚体原点，T 为真实目标质心及刚体轴，O 为目标几何原点。F 为法兰，工具刚体承载旧控制接口 E_model 和 M1 新锁紧站点。E_face 以冻结圆柱垫几何独立求取，G_face 以目标接触板几何独立求取。\n\n")
        out.write("G_face 的外法向与 E_face 相反，配合变换为 Rx(π)。目标侧 site2 位于 G_face 的配合坐标系。MuJoCo 四元数为 wxyz，SciPy 输入输出重排为 xyzw。位移用 m、角度用 rad，twist 按 [v,ω] 顺序在 W 表达，并运输到各自固定点。\n\n")
        out.write("相对速度以 T 和 B 的一致点速度扣除基座旋转运输项，再左乘 R_WB.T。末端—目标回归另以实体面和锁紧两侧站点计算。\n\n")
        out.write("以下矩阵取冻结几何的静态装配。\n\n```json\n")
        out.write(json.dumps(jsonable(frames), indent=2) + "\n```\n")
    print("M0 counterexample reproduced. M1 alignment and compiled model checks passed.")


def prepare():
    register()
    with operation("01_static_geometry", "static", "python -m tools.g1_candidate_model prepare", static=True):
        finish_static(derive_and_write_candidate())


def compare_unlocked():
    all_runs = {}
    with operation("03_unlatch_equivalence", "unlatched", "python -m tools.g1_candidate_model equivalence"):
        for name in CASES:
            cfg = run_config(name)
            sim0, sim1 = plant(cfg, M0), plant(cfg)
            m0, d0 = sim0.model, sim0.data
            m1, d1 = sim1.model, sim1.data
            assert np.array_equal(integration_state(m0, d0), integration_state(m1, d1))
            sensor0, sensor1 = SensorFrontend(cfg["sensors"]), SensorFrontend(cfg["sensors"])
            with np.load(G0 / "runs" / name / "audit_trace.npz", allow_pickle=False) as trace:
                z = {k: trace[k] for k in ("time_s", "eq_active", "applied_ctrl_nm", "qpos", "qvel")}
            latch_row, = np.flatnonzero(np.any(np.diff(z["eq_active"], axis=0), axis=1)) + 1
            state_max = np.zeros(3)
            old_count = m0.nsite
            fields_unlocked = ("qpos", "qvel", "qacc", "ctrl", "actuator_force", "qfrc_actuator", "qfrc_passive",
                               "qfrc_constraint", "eq_active", "sensordata", "geom_xpos", "geom_xmat")
            for i in range(latch_row + 1):
                assert d0.time == d1.time
                for key in fields_unlocked:
                    assert np.array_equal(getattr(d0, key), getattr(d1, key)), (name, i, key)
                for key in ("site_xpos", "site_xmat"):
                    assert np.array_equal(getattr(d0, key), getattr(d1, key)[:old_count]), (name, i, key)
                assert d0.ncon == d1.ncon and np.array_equal(d0.contact.geom, d1.contact.geom)
                assert np.array_equal(d0.contact.dist, d1.contact.dist)
                if i < latch_row:
                    assert not np.any(d0.eq_active)
                    assert jsonable(sensor0.sample(m0, d0)) == jsonable(sensor1.sample(m1, d1)), (name, i, "packet")
                state_max = np.maximum(state_max, [max(abs(d0.qpos - z["qpos"][i])),
                    max(abs(d0.qvel - z["qvel"][i])), abs(d0.time - z["time_s"][i])])
                if i < latch_row:
                    sim0.step(z["applied_ctrl_nm"][i])
                    sim1.step(z["applied_ctrl_nm"][i])
            assert np.all(state_max < [1e-10, 1e-9, 1e-10]), (name, state_max)
            assert np.array_equal(integration_state(m0, d0), integration_state(m1, d1))
            all_runs[name] = {"status": "PASS", "common_prefix_s": float(d0.time),
                              "physics_steps": 2 * latch_row, "preactivation_state_samples": latch_row + 1,
                              "identical_public_packets": latch_row, "max_M0_vs_archive_qpos_qvel_time": state_max,
                              "exact_M0_M1_fields": list(fields_unlocked) + ["old_named_site_poses", "contacts", "packets",
                                                                             "full_initial_and_final_integration_state"]}
            print(f"{name} exact pre-latch dynamics and packets over {latch_row} steps.", flush=True)
    write(OUT / "unlatch_equivalence.json", {"status": "PASS", "runs": all_runs,
                                           "input": "actual applied 500 Hz input from G0 replay archive"})


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument("command", choices=["prepare", "verify-static", "equivalence"])
    args = parser.parse_args()
    env()
    if args.command == "prepare":
        prepare()
    elif args.command == "verify-static":
        with operation("02_static_audit_revision", "static", "python -m tools.g1_candidate_model verify-static", static=True):
            finish_static(load(OUT / "geometry_counterexample.json")["transforms_parent_from_child"])
    else:
        compare_unlocked()


if __name__ == "__main__":
    main()
