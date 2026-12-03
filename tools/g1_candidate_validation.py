"""Independent G1.5 checks and bounded t0 mating diagnostics."""

import ast
import copy
import inspect

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.g1_candidate_common import CASES, G0, M0, OUT, env, load, operation, plant, run_config, sha, write
from tools.g1_candidate_model import MATING, NEW_SITE, TARGET, TARGET_SITE, TOL, TOOL, body_world, errors, faces_world, ideal_assembly, site_world
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.collision import signed_distance
from v6_mujoco.mission_audit.metrics import capture_summary, momentum_window
from v6_mujoco.mission_audit.physics import Observer, point_jacobian, relative_motion, transform, transport_velocity
from v6_mujoco.model import body_id, default_model_spec, geom_id
from v6_mujoco.postgrasp.physics import joint_slices
from v6_mujoco.system_capture.adapters import packet_from_legacy
from v6_mujoco.system_capture.contracts import plain
from v6_mujoco.system_capture.estimation.runner import controller as ca_controller
from v6_mujoco.system_capture.estimation.runner import snapshot


def assert_near(left, right, tol=1e-12):
    np.testing.assert_allclose(left, right, atol=tol, rtol=0)


def matrix_tests(sim):
    m, d = sim.model, sim.data
    E, G = ideal_assembly(m, d)
    F = site_world(m, d, "flange_site")
    T_FE = np.linalg.solve(F, E)
    assert_near(F @ T_FE, E)
    assert_near(T_FE @ np.linalg.inv(T_FE), np.eye(4))
    assert_near(E, G @ MATING)
    assert_near(E[:3, 2] @ G[:3, 2], -1)
    Q = Rotation.from_rotvec([0.13, 0.33, -0.17]).as_matrix()
    transform_W = transform([.3, -.5, .7], Q)
    for angle in (1e-10, .23, np.pi - 1e-9):
        D = E @ transform([.002, -.001, .003], Rotation.from_rotvec([angle, 0., 0.]).as_matrix())
        assert_near(np.linalg.solve(transform_W @ E, transform_W @ D), np.linalg.solve(E, D))
        assert_near(errors(np.linalg.solve(E, D))[1], angle)
    tool = body_id(m, TOOL)
    Jf = point_jacobian(m, d, tool, F[:3, 3])
    Je = point_jacobian(m, d, tool, E[:3, 3])
    x = E[:3, 3] - F[:3, 3]
    assert_near(Je[:3].T, Jf[:3].T + np.cross(Jf[3:].T, x))
    _, base = default_model_spec().base_slices(m)
    _, joints = default_model_spec().joint_addresses(m)
    H = np.empty((m.nv, m.nv))
    mujoco.mj_fullM(m, H, d.qM)
    Hbb = H[base, base]
    Hbj = H[base, :][:, joints]
    drift_h = np.array([.01, .02, -.03, .04, .05, -.06])
    dq = np.sin(np.arange(1., 8.)) * .2
    v = np.zeros(m.nv)
    v[joints] = dq
    v[base] = np.linalg.solve(Hbb, drift_h - Hbj @ dq)
    Jg = Je[:, joints] - Je[:, base] @ np.linalg.solve(Hbb, Hbj)
    predicted = Jg @ dq + Je[:, base] @ np.linalg.solve(Hbb, drift_h)
    perturbed = []
    for sign in (-1, 1):
        scratch = copy.copy(d)
        mujoco.mj_integratePos(m, scratch.qpos, v, sign * 2e-6)
        mujoco.mj_forward(m, scratch)
        perturbed.append(faces_world(m, scratch)[0])
    minus, plus = perturbed
    actual = np.r_[(plus[:3, 3] - minus[:3, 3]) / 4e-6,
                   Rotation.from_matrix(plus[:3, :3] @ minus[:3, :3].T).as_rotvec() / 4e-6]
    assert_near(actual, predicted, 1e-7)
    t = body_world(m, d, TARGET)
    base_T = body_world(m, d, "base_link_0")
    w = np.asarray([.011, -.009, .007])
    vb = np.asarray([.017, -.015, .012])
    vT = transport_velocity(vb, w, t[:3, 3] - base_T[:3, 3])
    vG = transport_velocity(vT, w, G[:3, 3] - t[:3, 3])
    vE = transport_velocity(vb, w, E[:3, 3] - base_T[:3, 3])
    assert_near(np.r_[vE - vG, w - w], np.zeros(6))
    rel = relative_motion(base_T[:3, 3], base_T[:3, :3], vb, w, t[:3, 3], t[:3, :3], vT, w)
    assert_near(np.r_[rel["v_rel_B"], rel["w_rel_B"]], np.zeros(6))
    assert np.linalg.norm(rel["v_naive_B"]) > 1e-5
    for xyz in ([.03, .01, -.01], [-.02, .05, .03]):
        r = np.asarray(xyz)
        eps = 1e-5
        expected = (Rotation.from_rotvec(w * eps).apply(r) - Rotation.from_rotvec(-w * eps).apply(r)) / (2 * eps)
        assert_near(transport_velocity(vT, w, r) - vT, expected, 1e-10)
    return [
        {"id": 1, "check": "SE(3) inverse and composition"},
        {"id": 2, "check": "opposing physical normals and correct mating transform"},
        {"id": 3, "check": "translation and SO(3) invariance at small, finite and near-pi angles"},
        {"id": 4, "check": "tool face velocity shift via named flange point"},
        {"id": 5, "check": "floating-base affine generalized Jacobian vs finite difference",
         "max_error": np.max(np.abs(actual - predicted)), "tolerance": 1e-7},
        {"id": 6, "check": "matched physical interface twist under common rigid motion"},
        {"id": 7, "check": "base-frame transport cancels common rotation"},
        {"id": 8, "check": "two different rotating target-point offsets vs finite difference"},
    ]


def packet_isolation():
    import v6_mujoco.adaptive_capture.known_model as known
    import v6_mujoco.feasible_capture.controller_adapter as feasible
    import v6_mujoco.system_capture.estimation.controller as estimation

    for module in (known, feasible, estimation):
        tree = ast.parse(inspect.getsource(module))
        for entry in ast.walk(tree):
            if isinstance(entry, ast.ImportFrom):
                assert entry.module is None or not entry.module.endswith("plant"), (module.__name__, entry.module)
            if isinstance(entry, ast.Import):
                assert all(not n.name.endswith("plant") for n in entry.names), module.__name__
    cfg = run_config("S02_E0_C2")
    m0, m1 = plant(cfg, M0), plant(cfg)
    _, tv = joint_slices(m1.model, "target_free_joint")
    m1.data.qvel[tv] += [.075, .025, -.075, .09, -.07, .02]  # Isolated diagnostic t0 only.
    assert np.linalg.norm(m1.data.qvel[tv] - m0.data.qvel[tv]) > .01
    one = SensorFrontend(cfg["sensors"]).sample(m0.model, m0.data)
    pack = packet_from_legacy(one)
    assert set(vars(one)) == {"time", "base_pose", "base_velocity", "joint_position", "joint_velocity",
                             "actuator_torque", "wrench_target_at_grasp_world", "contact", "poses"}
    old, new = ca_controller(cfg), ca_controller(cfg)
    assert plain(old.update(pack, True)) == plain(new.update(pack, True))
    from v6_mujoco.system_capture.estimation.replay import deterministic
    assert deterministic(snapshot(old)) == deterministic(snapshot(new))
    return {"id": 9, "check": "named public fields, online source imports and same-packet deterministic CA18 probe"}


def window_test():
    t = np.arange(21) * .002
    vectors = {prefix + key: np.zeros((21, 3)) for prefix in ("capture_", "face_")
               for key in ("ep_W", "eR_G", "ev_W", "ew_W")}
    endpoint = {"time_s": .04, "qpos_jump": 0., "qvel_jump": 0.,
                "pre_activation_capture_si": np.zeros(4), "pre_activation_face_si": np.zeros(4)}
    assert capture_summary(dict(vectors, time_s=t), .04, [endpoint])["physical_pad_face"]["status"] == "PASS"
    gap = {key: np.delete(a, 9, axis=0) for key, a in vectors.items()}
    assert capture_summary(dict(gap, time_s=np.delete(t, 9)), .04, [endpoint])["status"] == "NOT_EVALUATED"
    short = {key: a[1:] for key, a in vectors.items()}
    assert capture_summary(dict(short, time_s=t[1:]), .04, [endpoint])["status"] == "NOT_EVALUATED"
    vectors["face_ev_W"][7, 0] = .00101
    assert capture_summary(dict(vectors, time_s=t), .04, [endpoint])["physical_pad_face"]["status"] == "FAIL"
    return {"id": 10, "check": "simultaneous 21 endpoints, 38 ms gap and one-sample violation"}


def distance_counterexample(name, data, observer, row):
    i = int(np.argmin(row["collision_margins_m"]))
    pair = observer.pairs[i]
    result = {"pair": pair.name, "distance_m": row["collision_distances_m"][i],
              "limit_m": observer.pair_limits[i], "stop_time_s": row["time_s"]}
    if pair.name != "gripper_contact_pad__tumbling_target_geom":
        return dict(result, explained=False)
    m = observer.m
    scratch = copy.copy(data)
    mujoco.mj_forward(m, scratch)
    cylinder = geom_id(m, "gripper_contact_pad")
    box = geom_id(m, "tumbling_target_geom")
    axis = scratch.geom_xmat[cylinder].reshape(3, 3)[:, 2]
    normal = -axis
    box_max = (normal @ scratch.geom_xpos[box]
               + abs(scratch.geom_xmat[box].reshape(3, 3).T @ normal) @ m.geom_size[box])
    pad_min = normal @ scratch.geom_xpos[cylinder] - m.geom_size[cylinder, 1]
    old = plant(run_config(name), M0)
    old.data.qpos[:] = scratch.qpos
    old.data.qvel[:] = scratch.qvel
    mujoco.mj_forward(old.model, old.data)
    old_pair = next(p for p in Observer(old.model).pairs if p.name == pair.name)
    old_distance = signed_distance(old.model, old.data, old_pair)
    gap = pad_min - box_max
    return dict(result, M0_distance_at_same_pose_m=old_distance, separating_axis_world=normal,
                independent_support_gap_m=gap,
                explained=bool(gap >= result["limit_m"] and abs(old_distance - result["distance_m"]) < 1e-12))


def local_diagnostic(name):
    cfg = run_config(name)
    p = plant(cfg)
    m, d = p.model, p.data
    _, base = default_model_spec().base_slices(m)
    _, target = joint_slices(m, "target_free_joint")
    witness = G0 / "runs" / name / "audit_trace.npz"
    with np.load(witness, allow_pickle=False) as z:
        i, = np.flatnonzero(np.any(np.diff(z["eq_active"], axis=0), axis=1)) + 1
        d.qpos[:] = z["qpos"][i]
    mujoco.mj_forward(m, d)
    E, G = ideal_assembly(m, d)
    B, O = body_world(m, d, "base_link_0"), body_world(m, d, TARGET)
    w, vb = np.array([.009, -.013, .021]), np.array([.02, -.01, .01])
    d.qvel[:] = 0.
    d.qvel[base] = np.r_[vb, B[:3, :3].T @ w]
    d.qvel[target] = np.r_[transport_velocity(vb, w, O[:3, 3] - B[:3, 3]), O[:3, :3].T @ w]
    mujoco.mj_forward(m, d)
    observer = Observer(m)
    before = observer.observe(d)
    assert np.min(before["collision_margins_m"]) >= -1e-10
    assert before["unintended_contact_count"] == 0
    assert np.linalg.norm(before["face_ev_W"]) < TOL
    assert max(errors(np.linalg.solve(G @ MATING, E))) < TOL
    p.latch()
    after = observer.observe(d, before["H_C_W"])
    assert_near(before["qpos"], after["qpos"], 0.)
    assert_near(before["qvel"], after["qvel"], 0.)
    assert np.array_equal(after["eq_active"].astype(bool), [True])
    rows = [after]
    stop = None
    for _ in range(5):
        p.step(np.zeros(7))
        row = observer.observe(d, before["H_C_W"])
        rows.append(row)
        if (row["rho_load"] > 1 or row["unintended_contact_count"] or row["external_force_max"] != 0.):
            stop = {"explained": False, "reason": "load, unexpected contact or external force", "stop_time_s": row["time_s"]}
            break
        if np.min(row["collision_margins_m"]) < 0.:
            stop = distance_counterexample(name, d, observer, row)
            break
    result = {k: np.array([r[k] for r in rows]) for k in rows[0]}
    folder = OUT / "local_diagnostics"
    folder.mkdir(exist_ok=True)
    np.savez_compressed(folder / (name + ".npz"), **result)
    return {"scope": "constructed t0 diagnostic; no capture attempt", "physics_steps": len(rows) - 1, "config": name,
            "previous_robot_posture_source": witness.as_posix(), "contact_geometry_only_registration": True,
            "actuation_nm": [0.] * 7, "same_time_qpos_qvel_change": [0., 0.],
            "initial_P_H": [before["P_W"], before["H_C_W"]], "positions_and_twists_match": True,
            "peak_load_fraction": max(r["rho_load"] for r in rows), "momentum_10ms": momentum_window(result, .01),
            "initial_weld_power_W": after["weld_power_W"], "initial_time_s": before["time_s"],
            "stop": stop, "raw_prefix_sha256": sha(folder / (name + ".npz"))}


def main():
    env()
    for name in ("model_diff", "interface_alignment_tests", "unlatch_equivalence"):
        assert load(OUT / (name + ".json"))["status"] == "PASS", name
    with operation("06_kinematics_and_local_with_stop_evidence", "local", "python -m tools.g1_candidate_validation", static=True):
        tests = matrix_tests(plant(run_config("S02_E0_C2")))
        tests += [packet_isolation(), window_test()]
        locals_ = [local_diagnostic(name) for name in CASES]
        clean_local = all(r["stop"] is None or r["stop"]["explained"] for r in locals_)
        tests.append({"id": 11, "check": "physical mating residual and activation continuity", "cases": locals_})
        write(OUT / "kinematics_validation.json", {"status": "PASS" if clean_local else "FAIL",
              "tests": [dict(x, status="PASS" if x["id"] != 11 or clean_local else "FAIL") for x in tests]})
        assert clean_local, locals_
    print("G1.5 checks passed. Any early local stops and unchanged distance decisions are retained.")


if __name__ == "__main__":
    main()
