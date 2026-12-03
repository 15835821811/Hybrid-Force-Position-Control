"""Independent point, uncertainty, continuity and captured-window regressions."""

from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.g1_online_common import OUT, ORDER, PRIOR, config, load, operation, sha, write
from v6_mujoco.adaptive_capture.known_model import compile_known
from v6_mujoco.adaptive_capture.physical_interface import (
    ConfirmationWindow, PhysicalInterface, transport_covariance, transport_point, transport_wrench,
)
from v6_mujoco.geometry_capture.reference import Reference
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.metrics import capture_values, window_indices
from v6_mujoco.model import geom_id, site_id
from v6_mujoco.postgrasp.physics import body_jacobian


def same(a, b, tol=1e-12):
    np.testing.assert_allclose(a, b, atol=tol, rtol=0)


def world_pose(d, sid):
    return d.site_xpos[sid].copy(), d.site_xmat[sid].reshape(3, 3).copy()


def independent_geometry(m, d):
    """Read the physical ends of the cylinder and box, with independent point Jacobians."""
    results = []
    for name, direction, radius_index in (("gripper_contact_pad", 1, 1), ("target_contact_plate", -1, 2)):
        geom = geom_id(m, name)
        R = d.geom_xmat[geom].reshape(3, 3)
        p = d.geom_xpos[geom] + direction * R[:, 2] * m.geom_size[geom, radius_index]
        jv, jw = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jv, jw, p, int(m.geom_bodyid[geom]))
        results.append((p, R, jv @ d.qvel, jw @ d.qvel))
    return results


def binding_and_kinematics(m, d, frame):
    flange = site_id(m, "flange_site")
    # All free and joint velocities are excited, with a nontrivial common world pose.
    q = d.qpos.copy()
    v = np.linspace(-.041, .059, m.nv)
    mujoco.mj_integratePos(m, q, v, .37)
    d.qpos[:], d.qvel[:] = q, v
    mujoco.mj_forward(m, d)
    pF, RF = world_pose(d, flange)
    (pC, RC, vC, wC), (pG, Rmate, vG, wG) = independent_geometry(m, d)
    same(pF + RF @ frame.flange_to_contact_position, pC)
    same(RF @ frame.flange_to_contact_rotation, RC)
    same(pC - RC @ frame.flange_to_contact_rotation.T @ frame.flange_to_contact_position, pF)
    same(RC @ frame.flange_to_contact_rotation.T, RF)
    # Face normal of plate points away from the pad mating normal.
    same(frame.target_to_face_rotation[:, 2], -frame.target_to_mate_rotation[:, 2])
    body = int(m.site_bodyid[frame.target])
    pT, RT = d.xpos[body].copy(), d.xmat[body].reshape(3, 3).copy()
    pD, RD = frame.target_pose(pT, RT)
    same(pD, pG)
    same(RD, Rmate)
    Q = Rotation.from_rotvec([.3, -.7, .2]).as_matrix()
    x = np.array([.7, -.12, .19])
    common_p, common_R = frame.target_pose(x+Q@pT, Q@RT)
    same(common_p, x+Q@pD)
    same(common_R, Q@RD)
    from v6_mujoco.adaptive_capture.contracts import skew
    JF = body_jacobian(m, d, int(m.site_bodyid[flange]), pF)
    JC = body_jacobian(m, d, int(m.site_bodyid[frame.tool]), pC)
    same(JC[:3], JF[:3] - skew(pC-pF) @ JF[3:])
    for sid, u in ((frame.tool, np.r_[vC, wC]), (frame.target, np.r_[vG, wG])):
        obj = np.empty(6)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, sid, obj, 0)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        same(np.r_[obj[3:], obj[:3]], u)
        same(np.vstack((jp, jr)) @ v, u)
    return dict(tool_offset_F_m=frame.flange_to_contact_position, target_face_offset_O_m=frame.target_to_face_position,
                R_FC=frame.flange_to_contact_rotation, R_OG=frame.target_to_face_rotation, R_GC_star=np.diag([1,-1,-1]))


def mapped_jets():
    r, p = np.array([.07, -.23, .12]), np.array([.7, .1, -.15])
    v, acc = np.array([.1, -.3, .2]), np.array([.05, .07, -.03])
    w, alpha = np.array([.3, -.17, .22]), np.array([-.3, .17, -.22]) * .4
    same(transport_point(v, w, acc, alpha, np.zeros(3)), (v, acc))
    same(transport_point(v, w*0, acc, alpha*0, r), (v, acc))
    for sign in (-1, 1):
        u, a = transport_point(v, sign*w, acc, alpha, r)
        same(transport_point(u, sign*w, a, alpha, -r), (v, acc))
        def pos(t):
            return p+t*v+.5*t*t*acc+Rotation.from_rotvec(sign*t*w+.5*t*t*alpha).apply(r)
        h = 2e-4
        same((pos(h)-pos(-h))/(2*h), u, 2e-9)
        same((pos(h)+pos(-h)-2*pos(0))/h**2, a, 1e-8)
        wrench = np.array([1., -2., 3., .11, -.3, .04])
        same(wrench@np.r_[v, sign*w], transport_wrench(wrench, r)@np.r_[u, sign*w])

    def values(x):
        rx = Rotation.from_rotvec(x[3:6]).apply(r)
        ux, ax = transport_point(v+x[6:9], w+x[9:12], acc+x[12:15], alpha+x[15:], rx)
        return np.r_[p+x[:3]+rx, x[3:6], ux, w+x[9:12], ax, alpha+x[15:]]
    I = np.eye(18)*1e-6
    J = np.column_stack([(values(x)-values(-x))/2e-6 for x in I])
    rng = np.random.default_rng(713)
    B = rng.normal(size=(18, 18))
    P = B@B.T*1e-6
    same(transport_covariance(P,r,w,alpha), J@P@J.T, 2e-14)
    same(transport_covariance(P[:12,:12],r,w), (J@P@J.T)[:12,:12], 2e-14)
    assert np.linalg.norm(transport_covariance(P,r,w,alpha)-transport_covariance(np.diag(np.diag(P)),r,w,alpha)) > 1e-5
    return float(np.linalg.norm(J@P@J.T-transport_covariance(P,r,w,alpha)))


def reference_checks(cfg, m, d, frame):
    from v6_mujoco.system_capture.estimation.runner import controller
    c = controller(cfg).legacy
    _, bv = c.spec.base_slices(m)
    drift = np.zeros(m.nv)
    drift[bv] = [.01, -.012, .016, .011, .021, -.012]
    J_C = body_jacobian(m, d, int(m.site_bodyid[frame.tool]), d.site_xpos[frame.tool])
    d.qvel[:] = drift
    mujoco.mj_forward(m, d)
    same(J_C @ drift, np.concatenate(independent_geometry(m,d)[0][2:]))
    assert np.linalg.norm(J_C@drift) > 1e-3
    assert c.hqp.task_site == c.interface.tool
    nominal = Reference(m, d, physical_interface=frame)
    end = nominal.target.sample(8.)
    r = nominal.sample(8.)
    p, R = frame.target_pose(end.center_position_world_m, end.center_rotation_world)
    same(r.position_world_m, p)
    same(r.rotation_world, R)
    for t in (2., 7.96, 7.999):
        h = 1e-5
        lo, at, hi = [nominal.sample(t+delta) for delta in (-h, 0, h)]
        same((hi.position_world_m-lo.position_world_m)/(2*h), at.linear_velocity_world_m_s, 5e-9)
        same((hi.linear_velocity_world_m_s-lo.linear_velocity_world_m_s)/(2*h), at.linear_acceleration_world_m_s2, 5e-9)
        same(Rotation.from_matrix(hi.rotation_world@lo.rotation_world.T).as_rotvec()/(2*h), at.angular_velocity_world_rad_s, 5e-9)
        same((hi.angular_velocity_world_rad_s-lo.angular_velocity_world_rad_s)/(2*h), at.angular_acceleration_world_rad_s2, 5e-9)
    near = nominal.sample(8.-1e-7)
    same(near.linear_acceleration_world_m_s2,r.linear_acceleration_world_m_s2,1e-6)
    same(near.angular_acceleration_world_rad_s2,r.angular_acceleration_world_rad_s2,1e-6)
    c.reference.progress = 8.
    e = SimpleNamespace(p=np.array([.4,.3,.2]), R=Rotation.from_rotvec([.1,.2,-.3]).as_matrix(), v=np.array([.1,-.2,.3]),
                        w=np.array([.2,-.4,.1]), a=np.array([-.1,.2,.1]), alpha=np.array([.1,.2,-.2]))
    c.reference.raw = c.reference.shaped = e
    for enabled in (True, False):
        # Exercise the existing shaped-mean acceleration and the raw CA18 case.
        c.reference.cfg = dict(c.reference.cfg, shape_reference=enabled)
        c.reference.target_a = e.a.copy()
        c.reference.target_alpha = e.alpha.copy()
        ref = c.reference.sample(8.)
        p, R = c.interface.target_pose(e.p,e.R)
        u, a = transport_point(e.v,e.w,e.a,e.alpha,p-e.p)
        same(ref.position_world_m,p)
        same(ref.rotation_world,R)
        same(ref.linear_velocity_world_m_s,u)
        same(ref.linear_acceleration_world_m_s2,a)
        same(ref.angular_acceleration_world_rad_s2,e.alpha)
    return dict(free_base_twist_C_W=J_C@drift, terminal_reference_si=p)


def history():
    result = {}
    for name in ORDER:
        folder = PRIOR / "audited_runs" / name
        case = load(folder / "metrics.json")
        end = case["capture"]["latch_time_s"]
        source = folder / "audit_trace.npz"
        with np.load(source, allow_pickle=False) as z:
            time = z["time_s"]
            ids, complete = window_indices(time, end-.04, end)
            assert complete
            rows = {}
            for key in ("model_interface", "physical_pad_face", "bound_weld_site"):
                if key == "bound_weld_site":
                    vals = np.column_stack([np.linalg.norm(z["new_"+c], axis=1) for c in ("ep_W","eR_G","ev_W","ew_W")])
                else:
                    vals = capture_values(z, face=key == "physical_pad_face")
                peaks = vals[ids].max(axis=0)
                gate = ConfirmationWindow(.002,.04)
                qualifies = [gate.update(time[i], bool(np.all(vals[i]<=CAPTURE_LIMITS))) for i in ids]
                rows[key] = dict(status="PASS" if qualifies[-1] else "FAIL", maxima_si=peaks,
                                 worst_time_s=time[ids[np.argmax(vals[ids],axis=0)]], continuous_samples=len(ids))
            same(rows["bound_weld_site"]["maxima_si"], rows["physical_pad_face"]["maxima_si"])
            result[name] = dict(latch_time_s=end, source_sha256=sha(source), **rows)
    assert [result[name]["physical_pad_face"]["status"] for name in ORDER] == ["FAIL", "FAIL", "PASS"]
    return result


def boundaries():
    gate = ConfirmationWindow(.001, .04)
    passed = [gate.update(k*.001, True) for k in range(42)]
    assert passed[39:] == [False, True, True]
    gate = ConfirmationWindow(.002,.04)
    missing = [gate.update(k*.002, True) for k in range(21) if k != 15]
    assert not any(missing)
    gate = ConfirmationWindow(.002,.04)
    violation = [gate.update(k*.002, k != 19) for k in range(21)]
    assert not any(violation)
    return dict(ms39_40_41=passed[39:], single_overlimit_rejected=True, missing_sample_rejected=True)


def main():
    with operation("05_reference_and_guard", "diagnostic"):
        cfg = config(ORDER[0])
        m,d = compile_known(cfg["prior"], cfg["mission"]["solver_tolerance"], physical_interface=True)
        frame = PhysicalInterface.from_model(m,d)
        bound = binding_and_kinematics(m,d,frame)
        jets = mapped_jets()
        ref = reference_checks(cfg,m,d,frame)
        mins = boundaries()
        hist = history()
        write(OUT/"reference_mapping_tests.json",dict(status="PASS", geometry=bound, covariance_fd_residual=jets,
              reference=ref, window=mins, integrations=0))
        write(OUT/"guard_alignment_audit.json",dict(status="PASS", historical_R1_independent_physical_timestamp_windows=hist,
              scope="independent physical truth, not a claim that H1's online uncertainty window would pass on R1 packets",
              pre_activation_endpoints_verified_by_prior_actuator_replay=True))
    print("PASS physical reference and capture window", flush=True)


if __name__ == "__main__":
    main()
