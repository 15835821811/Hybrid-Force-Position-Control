"""Independent SI/world-frame observables. No controller or legacy observer calls.

Only a private copy is forwarded. The running plant's qpos, qvel, warmstart,
forces and model parameters are never written by this module.
"""
from __future__ import annotations

import copy
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


def transport_velocity(v, w, r):
    return np.asarray(v) + np.cross(w, r)


def transform(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def relative_motion(p_B, R_B, v_B, w_B, p_T, R_T, v_T, w_T):
    r = np.asarray(p_T)-p_B
    return dict(T_BT=transform(R_B.T@r, R_B.T@R_T),
                v_rel_B=R_B.T@(np.asarray(v_T)-v_B-np.cross(w_B, r)),
                w_rel_B=R_B.T@(np.asarray(w_T)-w_B),
                v_naive_B=R_B.T@(np.asarray(v_T)-v_B))


def body_decomposition(masses, positions, velocities, omegas, inertias_world, armature_energy=0.0):
    """Orthogonal rigid-motion projection; valid also before/under soft weld.

    K_relative includes all internal body motion and explicit joint armature
    energy. It is NOT asserted to equal a 7x7 reduced-joint quadratic form when
    the target has independent compliant DOFs.
    """
    masses, positions, velocities, omegas, inertia = map(np.asarray,
        (masses, positions, velocities, omegas, inertias_world))
    if masses.ndim != 1 or np.any(masses < 0) or not np.sum(masses) > 0:
        raise ValueError('positive physical mass required')
    if not all(np.all(np.isfinite(a)) for a in (masses, positions, velocities, omegas, inertia)):
        raise ValueError('nonfinite body data')
    mass = float(masses.sum())
    center = np.sum(masses[:, None]*positions, axis=0)/mass
    radii = positions-center
    P = np.sum(masses[:, None]*velocities, axis=0)
    spin = np.einsum('nij,nj->ni', inertia, omegas)
    H = np.sum(spin+np.cross(radii, masses[:, None]*velocities), axis=0)
    locked = np.sum(inertia + masses[:, None, None]*(
        np.sum(radii*radii, axis=1)[:, None, None]*np.eye(3)-radii[:, :, None]*radii[:, None, :]), axis=0)
    w = np.linalg.solve(locked, H)
    vcom = P/mass
    dv = velocities-vcom-np.cross(w, radii)
    dw = omegas-w
    kbody = .5*float(np.sum(masses*np.sum(velocities**2, axis=1)) + np.sum(omegas*spin))
    krel = .5*float(np.sum(masses*np.sum(dv**2, axis=1)) + np.einsum('ni,nij,nj->', dw, inertia, dw)) + armature_energy
    ktrans, krot = float(P@P/(2*mass)), float(.5*H@w)
    total = kbody+armature_energy
    return dict(mass_kg=mass, center_W=center, P_W=P, H_C_W=H, I_locked_W=locked,
                omega_locked_W=w, K_translation_J=ktrans, K_locked_J=krot,
                K_relative_J=float(krel), K_body_J=kbody, K_armature_J=float(armature_energy),
                K_total_J=float(total), decomposition_residual_J=float(total-ktrans-krot-krel))


def object_id(model, kind, name):
    i = mujoco.mj_name2id(model, kind, name)
    if i < 0:
        raise ValueError('Missing named object '+name)
    return i


def point_jacobian(m, d, body, point):
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, jp, jr, point, body)
    return np.vstack((jp, jr))


def constraint_jacobian(m, d):
    if not mujoco.mj_isSparse(m):
        return np.asarray(d.efc_J).reshape(d.nefc, m.nv)
    J = np.zeros((d.nefc, m.nv))
    for r in range(d.nefc):
        start, n = d.efc_J_rowadr[r], d.efc_J_rownnz[r]
        J[r, d.efc_J_colind[start:start+n]] = d.efc_J[start:start+n]
    return J


class Observer:
    """Caches identifiers only; no mutable state is shared with the plant."""
    def __init__(self, m, collision_audit=True):
        self.m = m
        self.sites = {n: object_id(m, mujoco.mjtObj.mjOBJ_SITE, n) for n in
                      ['flange_site', 'postgrasp_tool_interface', 'target_grasp_site']}
        self.base = object_id(m, mujoco.mjtObj.mjOBJ_BODY, 'base_link_0')
        self.target = object_id(m, mujoco.mjtObj.mjOBJ_BODY, 'tumbling_target')
        self.latch = object_id(m, mujoco.mjtObj.mjOBJ_EQUALITY, 'postgrasp_latch')
        self.pad = object_id(m, mujoco.mjtObj.mjOBJ_GEOM, 'gripper_contact_pad')
        self.plate = object_id(m, mujoco.mjtObj.mjOBJ_GEOM, 'target_contact_plate')
        ids = [object_id(m, mujoco.mjtObj.mjOBJ_JOINT, f'joint{i}') for i in range(1, 8)]
        self.qj, self.vj = m.jnt_qposadr[ids].copy(), m.jnt_dofadr[ids].copy()
        self.joint_ranges = m.jnt_range[ids].copy()
        target_joint = object_id(m, mujoco.mjtObj.mjOBJ_JOINT, 'target_free_joint')
        self.tv = np.arange(m.jnt_dofadr[target_joint], m.jnt_dofadr[target_joint]+6)
        # Dynamic body-tree membership, not all positive masses in the scene.
        self.bodies = np.array([i for i in range(1, m.nbody) if m.body_rootid[i] in
                                (self.base, self.target) and m.body_mass[i] > 0], dtype=int)
        self.mass = m.body_mass[self.bodies].copy()
        self.collision_audit = collision_audit
        self.pairs = ()
        self.pair_limits = np.array([])
        if collision_audit:
            from v6_mujoco.collision import build_collision_pairs
            from v6_mujoco.geometry_capture.design import extra_pairs, config
            original = build_collision_pairs(m)
            extra = extra_pairs(m)
            cfg = config()
            self.pairs = original+extra
            self.pair_limits = np.array([.04]*len(original)+[
                (-.002 if p.category == 'intended_surface' else
                 (.04 if p.category == 'tool_robot' else cfg['new_collision_margin_m']))
                -cfg['numerical_penetration_tolerance_m'] for p in extra])

    def frame(self, d, name):
        i = self.sites[name]
        p, R = d.site_xpos[i].copy(), d.site_xmat[i].reshape(3, 3).copy()
        J = point_jacobian(self.m, d, int(self.m.site_bodyid[i]), p)
        return p, R, J@d.qvel, J

    def dynamics(self, real, ctrl):
        """One-sided force sample for an actually executed constant-input interval.

        Call after a step before the next input/event. This preserves the left
        force limit at switching instants rather than trapezoiding across a
        different torque or newly activated weld.
        """
        m = self.m
        d = copy.copy(real)
        d.ctrl[:] = ctrl
        mujoco.mj_forward(m, d)
        g = self.sites['target_grasp_site']
        pg, Rg = d.site_xpos[g], d.site_xmat[g].reshape(3, 3)
        Jg = point_jacobian(m, d, self.target, pg)
        J = constraint_jacobian(m, d)
        eq_rows = np.flatnonzero((d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & (d.efc_id == self.latch))
        eq_force = J[eq_rows].T@d.efc_force[eq_rows] if len(eq_rows) else np.zeros(m.nv)
        wrench = np.linalg.solve(Jg[:, self.tv].T, d.qfrc_constraint[self.tv])
        wrench_G = np.r_[Rg.T@wrench[:3], Rg.T@wrench[3:]]
        peak, penetration, unintended = 0., 0., 0
        for i in range(d.ncon):
            c=d.contact[i]
            if {int(c.geom1),int(c.geom2)} == {self.pad,self.plate}:
                force=np.zeros(6);mujoco.mj_contactForce(m,d,i,force)
                peak=max(peak,float(np.linalg.norm(force[:3])))
                penetration=max(penetration,-float(c.dist))
            else:
                unintended+=1
        row = dict(time_s=float(d.time), joint_ddq_rad_s2=d.qacc[self.vj].copy(),
            actuator_torque_nm=d.actuator_force.copy(), joint_power_W=d.qvel[self.vj]*d.actuator_force,
            actuator_power_W=float(d.qfrc_actuator@d.qvel), passive_power_W=float(d.qfrc_passive@d.qvel),
            constraint_power_W=float(d.qfrc_constraint@d.qvel), weld_power_W=float(eq_force@d.qvel),
            wrench_G=wrench_G, rho_load=float(np.linalg.norm(wrench_G[:3])/50+np.linalg.norm(wrench_G[3:])/2),
            eq_active=np.array(d.eq_active,dtype=np.int32),contact_peak_force_N=peak,
            contact_penetration_m=penetration,unintended_contact_count=unintended,
            external_force_max=float(max(np.max(abs(d.qfrc_applied)), np.max(abs(d.xfrc_applied)))),
            solver_warnings=np.array([w.number for w in d.warning]))
        if not all(np.all(np.isfinite(v)) for v in row.values()):
            raise RuntimeError('Nonfinite interval force observation')
        return row

    def observe(self, real, H0=None, ctrl=None):
        m = self.m
        d = copy.copy(real)
        if ctrl is not None:
            d.ctrl[:] = ctrl
        mujoco.mj_forward(m, d)
        frames = [self.frame(d, n) for n in ('flange_site', 'postgrasp_tool_interface', 'target_grasp_site')]
        (pf, Rf, vf, _), (pe, Re, ve, _), (pg, Rg, vg, Jg) = frames
        pb, Rb = d.xpos[self.base].copy(), d.xmat[self.base].reshape(3, 3).copy()
        pt, Rt = d.xipos[self.target].copy(), d.xmat[self.target].reshape(3, 3).copy()
        vb = point_jacobian(m, d, self.base, pb)@d.qvel
        vt = point_jacobian(m, d, self.target, pt)@d.qvel
        face_R = d.geom_xmat[self.pad].reshape(3, 3)
        face_p = d.geom_xpos[self.pad]+face_R[:, 2]*m.geom_size[self.pad, 1]
        face_v = transport_velocity(vf[:3], vf[3:], face_p-pf)
        bodies = self.bodies
        V = np.array([point_jacobian(m, d, int(b), d.xipos[b])@d.qvel for b in bodies])
        R = d.ximat[bodies].reshape(-1, 3, 3)
        I = np.einsum('nij,nj,nkj->nik', R, m.body_inertia[bodies], R)
        armature = float(.5*np.sum(m.dof_armature*d.qvel**2))
        energy = body_decomposition(self.mass, d.xipos[bodies], V[:, :3], V[:, 3:], I, armature)
        M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, M, d.qM)
        kinetic_engine = float(.5*d.qvel@M@d.qvel)
        w_pred = np.linalg.solve(energy['I_locked_W'], energy['H_C_W'] if H0 is None else H0)
        inertia_eigenvalues = np.linalg.eigvalsh(energy['I_locked_W'])
        if np.min(inertia_eigenvalues) <= 0:
            raise RuntimeError('Nonpositive locked inertia')
        body_residual_v = V[:, :3]-energy['P_W']/energy['mass_kg']-np.cross(
            energy['omega_locked_W'], d.xipos[bodies]-energy['center_W'])
        body_residual_w = V[:, 3:]-energy['omega_locked_W']
        rel = relative_motion(pb, Rb, vb[:3], vb[3:], pt, Rt, vt[:3], vt[3:])
        J = constraint_jacobian(m, d)
        erows = np.flatnonzero((d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & (d.efc_id == self.latch))
        eq_force = J[erows].T@d.efc_force[erows] if len(erows) else np.zeros(m.nv)
        eq_power = float(eq_force@d.qvel)
        # All target-free generalized constraint load is interface load here;
        # contact rows are independently counted and unexpected contacts flag it.
        wrench_W = np.linalg.solve(Jg[:, self.tv].T, d.qfrc_constraint[self.tv])
        wrench_G = np.r_[Rg.T@wrench_W[:3], Rg.T@wrench_W[3:]]
        load = float(np.linalg.norm(wrench_G[:3])/50 + np.linalg.norm(wrench_G[3:])/2)
        intended, unintended, peak, penetration = 0, 0, 0., 0.
        for i in range(d.ncon):
            c = d.contact[i]
            if {int(c.geom1), int(c.geom2)} == {self.pad, self.plate}:
                intended += 1
                force = np.zeros(6); mujoco.mj_contactForce(m, d, i, force)
                peak = max(peak, float(np.linalg.norm(force[:3])))
                penetration = max(penetration, -float(c.dist))
            else:
                unintended += 1
        if self.collision_audit:
            from v6_mujoco.collision import signed_distance
            distances = np.array([signed_distance(m, d, p) for p in self.pairs])
            margins = distances-self.pair_limits
        else:
            distances, margins = np.zeros(0), np.zeros(0)
        # Equalities' net generalized force along a global rigid rotation is
        # the true net constraint torque about C (soft-site couple included).
        Z = np.zeros((m.nv, 6))
        center = energy['center_W']
        for jname, body in [('base_free_joint', self.base), ('target_free_joint', self.target)]:
            jid = object_id(m, mujoco.mjtObj.mjOBJ_JOINT, jname)
            k = int(m.jnt_dofadr[jid]); r = d.xpos[body]-center
            Z[k:k+3, :3] = np.eye(3)
            # columns e_i x r; free-joint angular coordinates are body-local.
            Z[k:k+3, 3:] = np.cross(np.eye(3), r).T
            Z[k+3:k+6, 3:] = d.xmat[body].reshape(3, 3).T
        row = dict(time_s=float(d.time), qpos=real.qpos.copy(), qvel=real.qvel.copy(),
            ctrl_nm=d.ctrl.copy(), joint_q_rad=d.qpos[self.qj].copy(), joint_dq_rad_s=d.qvel[self.vj].copy(),
            joint_ddq_rad_s2=d.qacc[self.vj].copy(), actuator_torque_nm=d.actuator_force.copy(),
            joint_power_W=d.qvel[self.vj]*d.actuator_force, T_WF=transform(pf, Rf),
            T_WE=transform(pe, Re), T_WG=transform(pg, Rg), T_WB=transform(pb, Rb), T_WT=transform(pt, Rt),
            T_Wtarget_body=transform(d.xpos[self.target].copy(), Rt),
            twist_target_body_W=point_jacobian(m, d, self.target, d.xpos[self.target])@d.qvel,
            T_Wface=transform(face_p, face_R), twist_F_W=vf, twist_E_W=ve, twist_G_W=vg,
            twist_B_W=vb, twist_T_W=vt, T_BT=rel['T_BT'], v_rel_B=rel['v_rel_B'],
            w_rel_B=rel['w_rel_B'], v_naive_B=rel['v_naive_B'],
            capture_ep_W=pe-pg, capture_eR_G=Rotation.from_matrix(Rg.T@Re).as_rotvec(),
            capture_ev_W=ve[:3]-vg[:3], capture_ew_W=ve[3:]-vg[3:],
            face_ep_W=face_p-pg, face_eR_G=Rotation.from_matrix(Rg.T@face_R).as_rotvec(),
            face_ev_W=face_v-vg[:3], face_ew_W=vf[3:]-vg[3:],
            target_transport_W=np.cross(vt[3:], pg-pt),
            base_transport_W=np.cross(vb[3:], pt-pb),
            target_transport_identity_error=float(np.linalg.norm(vg[:3]-transport_velocity(vt[:3], vt[3:], pg-pt))),
            omega_prediction_H0_W=w_pred, corotation_B_residual_W=vb[3:]-w_pred,
            corotation_T_residual_W=vt[3:]-w_pred,
            body_rigid_projection_velocity_residuals_W=body_residual_v,
            body_rigid_projection_omega_residuals_W=body_residual_w,
            I_locked_eigenvalues=inertia_eigenvalues,
            I_locked_condition_number=float(np.max(inertia_eigenvalues)/np.min(inertia_eigenvalues)),
            kinetic_engine_J=kinetic_engine,
            kinetic_engine_body_residual_J=kinetic_engine-energy['K_total_J'],
            actuator_power_W=float(d.qfrc_actuator@d.qvel), passive_power_W=float(d.qfrc_passive@d.qvel),
            constraint_power_W=float(d.qfrc_constraint@d.qvel), weld_power_W=eq_power,
            generalized_constraint_rigid_wrench_W=Z.T@d.qfrc_constraint,
            generalized_weld_rigid_wrench_W=Z.T@eq_force,
            wrench_G=wrench_G, rho_load=load,
            eq_active=np.array(d.eq_active, dtype=np.int32),
            pad_masks=np.array([m.geom_contype[[self.pad, self.plate]], m.geom_conaffinity[[self.pad, self.plate]]]),
            weld_position_residual=d.efc_pos[erows].copy() if len(erows) else np.zeros(6),
            weld_velocity_residual=J[erows]@d.qvel if len(erows) else np.zeros(6),
            contact_count=intended, unintended_contact_count=unintended, contact_peak_force_N=peak,
            contact_penetration_m=penetration, collision_distances_m=distances,
            collision_margins_m=margins, external_force_max=float(max(np.max(abs(d.qfrc_applied)), np.max(abs(d.xfrc_applied)))),
            solver_warnings=np.array([w.number for w in d.warning]))
        row.update(energy)
        if not all(np.all(np.isfinite(v)) for v in row.values()):
            raise RuntimeError('Nonfinite physical observation')
        return row

    def model_contract(self, data):
        m = self.m
        row = self.observe(data)
        invF = np.linalg.inv(row['T_WF'])
        return dict(nq=m.nq, nv=m.nv, nu=m.nu, timestep_s=float(m.opt.timestep),
            integrator=int(m.opt.integrator), solver_tolerance=float(m.opt.tolerance),
            gravity=m.opt.gravity.copy(), base_mass_kg=float(m.body_mass[self.base]),
            physical_mass_kg=float(self.mass.sum()),
            actuator_joints=[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, int(j)) for j in m.actuator_trnid[:, 0]],
            physical_bodies=[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(b)) for b in self.bodies],
            excluded_bodies=[dict(name=mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b), mass=float(m.body_mass[b]),
                                 mocap_id=int(m.body_mocapid[b])) for b in range(1, m.nbody) if b not in self.bodies],
            actual_body_mass=m.body_mass.copy(), actual_body_inertia=m.body_inertia.copy(),
            actual_body_ipos=m.body_ipos.copy(), actual_body_iquat=m.body_iquat.copy(),
            dof_armature=m.dof_armature.copy(), dof_damping=m.dof_damping.copy(),
            T_FE_model=invF@row['T_WE'], T_FE_face=invF@row['T_Wface'],
            E_model_to_face=np.linalg.inv(row['T_WE'])@row['T_Wface'],
            target_COM_to_G_body=m.site_pos[self.sites['target_grasp_site']]-m.body_ipos[self.target],
            target_body_to_G_rotation=Rotation.from_quat(np.roll(m.site_quat[self.sites['target_grasp_site']], -1)).as_matrix(),
            joint_position_limits_rad=self.joint_ranges, joint_torque_limits_nm=m.actuator_forcerange.copy(),
            collision_pairs=[dict(name=p.name, category=p.category, minimum_m=float(limit)) for p,limit in zip(self.pairs,self.pair_limits)],
            equality_solref=m.eq_solref.copy(), equality_solimp=m.eq_solimp.copy(),
            geometry_policy='Preserve archived pair-specific boundaries; new blanket 40 mm claim is NOT inferred',
            new_model_or_hardware_claim=False)
