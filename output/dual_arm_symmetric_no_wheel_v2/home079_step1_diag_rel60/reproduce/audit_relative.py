"""Compare both modes at the registered 60 s window and recompute rigid co-rotation."""
from audit_common import (
    FIXED_WINDOW, OUT, artifact, base_rotation_path, figure_style, frame, frames, load,
    load_home_plant, matvec, mujoco, np, npz_evidence, quat_matrix, Rotation, save_figure,
    save_new, sha,
)
from v6_mujoco.mission_audit.metrics import relative_window
from v6_mujoco.symmetric_dual.contract import (
    ABSOLUTE_POSE, ABSOLUTE_RATE, ACTUAL_LOAD, H_DRIFT, JOINT_ACCELERATION_LIMIT, P_DRIFT, TIMESTEP,
)

COLORS = ("#0072B2", "#D55E00")

def maxnorm(a):
    return float(np.max(np.linalg.norm(a,axis=1)))

def rmsnorm(a):
    return float(np.sqrt(np.mean(np.sum(a*a,axis=1))))

def differences(trace, p):
    t = trace["time_s"]
    index = frames(t,*FIXED_WINDOW)
    k = index.start
    q,v = trace["qpos"],trace["qvel"]
    Rb,Rt = quat_matrix(q[:,p.bq[3:]]),quat_matrix(q[:,p.tq[3:]])
    Rbw = Rb.transpose(0,2,1)
    r_offset = matvec(Rt,p.model.body_ipos[p.target])
    Pb = q[:,p.bq[:3]]
    Pt = q[:,p.tq[:3]] + r_offset
    wb,wt = matvec(Rb,v[:,p.bv[3:]]),matvec(Rt,v[:,p.tv[3:]])
    vb,vt = v[:,p.bv[:3]],v[:,p.tv[:3]] + np.cross(wt,r_offset)
    r = Pt-Pb
    naive = matvec(Rbw,vt-vb)
    transport = matvec(Rbw,np.cross(wb,r))
    v_rel = naive-transport
    w_rel = matvec(Rbw,wt-wb)
    Rbt = Rbw @ Rt
    pbt = matvec(Rbw,r)
    position_delta = pbt-pbt[k]
    attitude_delta = Rotation.from_matrix(Rbt @ Rbt[k].T).as_rotvec()
    attitude_delta_W = Rotation.from_matrix(Rt @ Rt[k].T).as_rotvec()
    np.testing.assert_allclose(Rt,trace["target_orientation_W"],rtol=0,atol=1e-12)
    np.testing.assert_allclose(v_rel,trace["v_rel_B"],rtol=0,atol=1e-12)
    np.testing.assert_allclose(w_rel,trace["w_rel_B"],rtol=0,atol=1e-12)
    np.testing.assert_allclose(pbt,trace["T_BT"][:,:3,3],rtol=0,atol=1e-12)
    np.testing.assert_allclose(Rbt,trace["T_BT"][:,:3,:3],rtol=0,atol=1e-12)
    np.testing.assert_allclose(np.c_[vb,wb],trace["twist_B_W"],rtol=0,atol=1e-12)
    np.testing.assert_allclose(np.c_[vt,wt],trace["twist_T_W"],rtol=0,atol=1e-12)
    signed, absolute, path = base_rotation_path(Rb)
    joints = trace["joint_q_rad"]
    q0 = joints[k]
    actuator_utilization = np.max(abs(trace["actuator_torque_nm"])/p.torque)
    velocity_utilization = np.max(abs(trace["joint_dq_rad_s"])/p.speed)
    assert np.all(trace["eq_active"][index])
    assert len(t[index])==30001
    ref = np.eye(4)
    ref[:3,:3],ref[:3,3] = Rbt[k],pbt[k]
    return dict(time_s=t, base_R_WB=Rb, base_omega_W_rad_s=wb,target_omega_W_rad_s=wt,
        target_world_attitude_rotvec_from_24_012_rad=attitude_delta_W, target_relative_linear_B_m_s=v_rel,
        target_relative_angular_B_rad_s=w_rel, target_relative_transport_B_m_s=transport,
        target_relative_naive_B_m_s=naive, target_relative_position_drift_B_m=position_delta,
        target_relative_attitude_rotvec_drift_B_rad=attitude_delta, T_BT_reference=ref,
        joint_speed_rad_s=trace["joint_dq_rad_s"],joint_drift_from_24_012_rad=joints-q0,
        maximum_joint_excursion_from_t0_rad=np.max(abs(joints-joints[0]),axis=1),
        base_rot_path_rad=path,base_rot_signed_W_rad=signed,base_rot_abs_W_rad=absolute,
        window_start_index=k, window_end_index=index.stop-1,actuator_full_limit_fraction=float(actuator_utilization),
        joint_velocity_full_limit_fraction=float(velocity_utilization),
        actual_rho_LR=np.maximum(trace["rho_ports"],trace["rho_left"]))

def locked_inertia_at_ref(p,q):
    p.data.qpos[:] = q
    mujoco.mj_kinematics(p.model,p.data)
    ids = np.flatnonzero((p.model.body_mass>0) & np.isin(p.model.body_rootid,[p.base,p.target]))
    masses = p.model.body_mass[ids]
    pos = p.data.xipos[ids]
    R = p.data.ximat[ids].reshape(-1,3,3)
    radii = pos-np.average(pos,axis=0,weights=masses)
    central = (R*p.model.body_inertia[ids,None,:]) @ R.transpose(0,2,1)
    parallel_axis = masses[:,None,None]*(np.sum(radii*radii,axis=1)[:,None,None]*np.eye(3)
                                          - radii[:,:,None]*radii[:,None,:])
    return np.sum(central+parallel_axis,axis=0)

def corotation(trace,d,receipt,p):
    t = trace["time_s"]
    ii = frames(t,*FIXED_WINDOW)
    ref = receipt["joint_reference"]
    k = frame(t,ref["time_s"])
    assert k == ref["sample"] and k<ii.start
    np.testing.assert_array_equal(trace["joint_q_rad"][k],ref["q_star_rad"])
    R = d["base_R_WB"]
    I = locked_inertia_at_ref(p,trace["qpos"][k])
    np.testing.assert_allclose(I,trace["I_locked_W"][k],rtol=0,atol=1e-12)
    I_B = R[k].T @ I @ R[k]
    H0 = trace["H_C_W"][0]
    H_B = matvec(R.transpose(0,2,1),H0)
    theory = matvec(R,np.linalg.solve(I_B,H_B.T).T)
    error_B = d["base_omega_W_rad_s"]-theory
    error_T = d["target_omega_W_rad_s"]-theory
    assert np.all(np.isfinite(theory))
    doc = dict(q_star_definition="Configuration frozen by the existing controller; full compliant assembly geometry "
                                  "at that same replay-identified tick, expressed in B.",
               q_star=ref, q_star_full_qpos=trace["qpos"][k], I_locked_at_q_star_B_kg_m2=I_B,
               H_C_initial_W_kg_m2_s=H0,
               mode="Frozen I_L in B; rotate into W with measured base attitude at each tick.",
               omega_c_W_at_window_start_rad_s=theory[ii.start],
               omega_c_W_at_window_end_rad_s=theory[ii.stop-1],
               omega_base_W_at_window_start_rad_s=d["base_omega_W_rad_s"][ii.start],
               omega_target_W_at_window_start_rad_s=d["target_omega_W_rad_s"][ii.start],
               omega_base_W_peak_rad_s=maxnorm(d["base_omega_W_rad_s"][ii]),
               omega_target_W_peak_rad_s=maxnorm(d["target_omega_W_rad_s"][ii]),
               maximum_residual_B_T_rad_s=[maxnorm(error_B[ii]),maxnorm(error_T[ii])],
               rms_residual_B_T_rad_s=[rmsnorm(error_B[ii]),rmsnorm(error_T[ii])],
               maximum_abs_components_of_base_residual_W_rad_s=np.max(abs(error_B[ii]),axis=0),
               maximum_abs_components_of_target_residual_W_rad_s=np.max(abs(error_T[ii]),axis=0),
               locked_inertia_readback_max_kg_m2=float(np.max(abs(I-trace["I_locked_W"][k]))),
               threshold="NOT_REGISTERED_DIAGNOSTIC_ONLY")
    return doc,dict(theory_omega_c_W_rad_s=theory,base_residual_to_theory_W_rad_s=error_B,
                    target_residual_to_theory_W_rad_s=error_T)

def summary(d,tr,q,p):
    t = d["time_s"]
    i = frames(t,*FIXED_WINDOW)
    k,l = i.start,i.stop-1
    q_change = d["joint_drift_from_24_012_rad"][i]
    dq = d["joint_speed_rad_s"][i]
    dx,dth = d["target_relative_position_drift_B_m"][i],d["target_relative_attitude_rotvec_drift_B_rad"][i]
    joints = [dict(joint=p.model.joint(int(jid)).name,joint_id=j+1,
                   peak_abs_rate_rad_s=float(np.max(abs(dq[:,j]))), signed_end_rate_rad_s=float(dq[-1,j]),
                   signed_end_drift_rad=float(q_change[-1,j]),peak_abs_drift_rad=float(np.max(abs(q_change[:,j]))),
                   travel_range_rad=float(np.ptp(tr["joint_q_rad"][i,j])))
              for j,jid in enumerate(p.joints)]
    return dict(
        window_s=list(FIXED_WINDOW),samples=i.stop-i.start,observed_time_s=[float(t[k]),float(t[l])],
        relative_reference_sample=k,T_BT_reference=d["T_BT_reference"],joints=joints,
        target_world_peak_speed_rad_s=maxnorm(d["target_omega_W_rad_s"][i]),
        target_world_peak_attitude_drift_from_24_012_rad=maxnorm(d["target_world_attitude_rotvec_from_24_012_rad"][i]),
        base_world_peak_speed_rad_s=maxnorm(d["base_omega_W_rad_s"][i]),
        relative_linear_peak_m_s=maxnorm(d["target_relative_linear_B_m_s"][i]),
        relative_angular_peak_rad_s=maxnorm(d["target_relative_angular_B_rad_s"][i]),
        relative_transport_peak_m_s=maxnorm(d["target_relative_transport_B_m_s"][i]),
        relative_naive_linear_peak_m_s=maxnorm(d["target_relative_naive_B_m_s"][i]),
        position_drift_peak_m=maxnorm(dx),attitude_drift_peak_rad=maxnorm(dth),
        position_drift_endpoint_B_m=dx[-1],attitude_drift_endpoint_vector_B_rad=dth[-1],
        position_drift_abs_components_peak_B_m=np.max(abs(dx),axis=0),
        attitude_drift_abs_components_peak_B_rad=np.max(abs(dth),axis=0),
        base_rotation_60s_path_rad=float(d["base_rot_path_rad"][l]-d["base_rot_path_rad"][k]),
        base_rotation_full_path_rad=float(d["base_rot_path_rad"][-1]),
        base_rotation_60s_signed_components_W_rad=d["base_rot_signed_W_rad"][l]-d["base_rot_signed_W_rad"][k],
        max_joint_speed_60s_rad_s=float(np.max(abs(dq))),max_joint_drift_60s_rad=float(np.max(abs(q_change))),
        max_joint_excursion_from_t0_rad=float(np.max(d["maximum_joint_excursion_from_t0_rad"])),
        peak_actual_L_R_interface_rho_60s=np.max(d["actual_rho_LR"][i],axis=0),
        peak_actual_L_R_interface_rho_full=np.max(d["actual_rho_LR"],axis=0),
        second_latch_predicted_L_R=q["latches"][1]["predicted"]["rho"],
        min_nonplanned_clearance_margin_full_m=q["minimum_nonplanned_clearance_margin_m"],
        max_joint_accel_full_rad_s2=q["max_acceleration_rad_s2"],
        max_actuator_limit_fraction=d["actuator_full_limit_fraction"],
        max_joint_velocity_limit_fraction=d["joint_velocity_full_limit_fraction"],
        momentum_drift_full=q["momentum_drift"])

def draw(data):
    plt = figure_style()
    fig, ax = plt.subplots(5,2,figsize=(11.6,12.8),sharex=True,layout="constrained")
    metrics = [
      ("target_omega_W_rad_s",1e3,r"Target angular speed in W (mrad s$^{-1}$)",.02),
      ("target_world_attitude_rotvec_from_24_012_rad",180/np.pi,"Target attitude drift in W (deg)",.002),
      ("target_relative_linear_B_m_s",1e3,r"Relative linear speed in B (mm s$^{-1}$)",.001),
      ("target_relative_angular_B_rad_s",1e3,r"Relative angular speed in B (mrad s$^{-1}$)",.001),
      ("target_relative_position_drift_B_m",1e3,"Relative position drift in B (mm)",.001),
      ("target_relative_attitude_rotvec_drift_B_rad",180/np.pi,"Relative attitude drift in B (deg)",.0001),
      ("base_rot_path_rad",180/np.pi,"Cumulative base rotation (deg)",None),
      ("maximum_joint_excursion_from_t0_rad",180/np.pi,"Max joint displacement from 0 s (deg)",None),
      ("actual_rho_LR",1.,"Left actual interface utilization",.001),
      ("actual_rho_LR",1.,"Right actual interface utilization",.001),
    ]
    for j,(axis,(key,unit,label,log_switch)) in enumerate(zip(ax.ravel(),metrics)):
        for c,(case,d) in enumerate(data.items()):
            y = d[key]
            if key=="actual_rho_LR":
                y = y[:,j%2]
            elif y.ndim==2:
                y = np.linalg.norm(y,axis=1)
            axis.plot(d["time_s"],unit*y,color=COLORS[c],ls="-" if c==0 else "--",lw=1.25,
                      label="C01 inertial" if case=="C01" else "E01 co-rotating")
        if log_switch:
            axis.set_yscale("symlog",linthresh=log_switch,linscale=.7)
        axis.axvspan(FIXED_WINDOW[0],FIXED_WINDOW[1],color="#9BABBE",alpha=.13,linewidth=0)
        if j>=8:
            axis.axhline(ACTUAL_LOAD,ls=":",color="#777777",lw=.75)
            axis.set_ylim(-.00005,1.45)
        axis.set(xlim=(0,FIXED_WINDOW[1]),ylabel=label)
        axis.text(0.,1.008,f"({chr(97+j)})",transform=axis.transAxes,va="bottom",fontweight="bold")
    inset = ax[3,1].inset_axes([.40,.15,.56,.53])
    for j,d in enumerate(data.values()):
        i = frames(d["time_s"],*FIXED_WINDOW)
        drift = np.rad2deg(np.max(abs(d["joint_drift_from_24_012_rad"][i]),axis=1))
        inset.plot(d["time_s"][i],drift,color=COLORS[j],ls="-" if j==0 else "--",lw=1.0)
    inset.set_yscale("symlog",linthresh=.0001,linscale=.65)
    inset.set(xlim=FIXED_WINDOW,xticks=(24,44,64,84),ylabel="Hold drift (deg)")
    inset.yaxis.label.set_fontsize(7)
    inset.tick_params(labelsize=7)
    for axis in ax[-1]:
        axis.set_xlabel("Time (s)")
    ax[0,0].legend(loc="upper right",ncol=2,frameon=False)
    save_figure(fig,"dual_mode_60s_comparison.png")

def main():
    p = load_home_plant()
    data, rows, runs = {}, {}, {}
    for case in ("C01","E01"):
        folder,q,cfg,tr = artifact(case)
        data[case] = differences(tr,p)
        rows[case] = summary(data[case],tr,q,p)
        runs[case] = dict(trial=folder.name,raw_index_sha256=q["raw_index_sha256"],
                          config_sha256=sha(folder/"config.json"), qualification_sha256=sha(folder/"qualification.json"))
        assert rows[case]["max_joint_accel_full_rad_s2"] <= JOINT_ACCELERATION_LIMIT+1e-8
        assert rows[case]["min_nonplanned_clearance_margin_full_m"]>=0.
        assert np.max(rows[case]["peak_actual_L_R_interface_rho_full"])<=ACTUAL_LOAD
        assert rows[case]["max_actuator_limit_fraction"]<=1.+1e-9
        assert rows[case]["max_joint_velocity_limit_fraction"]<=1.+1e-9
        assert q["momentum_drift"]["P_W"] <= P_DRIFT and q["momentum_drift"]["H_C_W"] <= H_DRIFT
        if case=="C01":
            assert q["qualified_absolute"] and q["absolute"]["fixed_pose_pass"]
            assert q["absolute"]["full_60s_window_pass"]
            rows[case]["archived_inertial_gate60"] = q["absolute"]
        else:
            assert q["qualified_relative"] and q["relative"]["joint_reference_pass"]
            rows[case]["frozen_relative_gates"] = q["relative"]
            rows[case]["diagnostic_G5_60_bounds"] = relative_window(tr,*FIXED_WINDOW,long=True)
            assert rows[case]["diagnostic_G5_60_bounds"]["status"]=="PASS"
            blocks = (folder,q,cfg,tr)
    folder,q,cfg,tr = blocks
    receipts = {k:load(folder/f"replay/{k}.json") for k in ("replay_actuator","replay_control_time","closed_dynamics")}
    for name, receipt in receipts.items():
        assert receipt["status"]=="PASS" and receipt["raw_index_sha256"]==q["raw_index_sha256"]
        runs["E01"][name+"_sha256"] = sha(folder/f"replay/{name}.json")
    _,rq,rcfg,rz = artifact("R01")
    config_effects = {k:[rcfg[k],v] for k,v in cfg.items() if rcfg[k]!=v}
    runtime_change = config_effects.pop("source_git",None)
    assert config_effects=={"window":["relative20","relative60"]} and set(cfg)==set(rcfg)
    n = len(rz["time_s"])
    prefix = {k:float(np.max(abs(rz[k].astype(float)-tr[k][:n].astype(float))))
              for k in ("qpos","qvel","time_s","eq_active")}
    prefix["nonterminal_command_nm"] = float(np.max(abs(rz["ctrl_nm"][:-1]-tr["ctrl_nm"][:n-1])))
    assert all(v==0. for v in prefix.values()),prefix
    assert rq["latches"]==q["latches"]
    co, co_curves = corotation(tr,data["E01"],receipts["replay_control_time"],p)
    data["E01"].update(co_curves)
    draw(data)
    curves = {f"{case}_{k}":x for case,d in data.items() for k,x in d.items() if isinstance(x,np.ndarray)}
    linked = npz_evidence("dual_mode60_timeseries.npz",**curves)
    doc = dict(status="PASS", windows_fixed_s=list(FIXED_WINDOW), runs=runs, windows=rows,
               relative_kinematics="v_rel_B = R_WB^T (v_T-v_B - omega_B cross (p_T-p_B)); "
                                   "omega_rel_B = R_WB^T (omega_T-omega_B). Target velocity is at its COM.",
               attitude="World and relative attitude drift use the actual 24.012 s orientation in each mode. "
                        "C01 registered absolute gate retains its archived, earlier fixed reference.",
               absolute_limits=dict(R_rate_W_rad_s=ABSOLUTE_RATE,fixed_reference_error_rad=ABSOLUTE_POSE),
               corotation=co, raw_configuration_difference=config_effects, source_git_metadata_difference=runtime_change,
               archived_R01_prefix_maximum_difference=prefix, prefix_state_samples=n, prefix_command_samples=n-1,
               theoretical_duration_claim="Sixty-second numerical comparison. Co-rotating mode has no "
                                          "inertial-pointing travel demand; unlimited verified time is not claimed.",
               replay=receipts, time_series=linked)
    save_new(OUT/"diagnostics/relative_hold60_audit.json",doc)
    print("60 s comparison audit PASS",rows["E01"]["relative_linear_peak_m_s"],
          rows["E01"]["relative_angular_peak_rad_s"], co["maximum_residual_B_T_rad_s"],flush=True)

if __name__=="__main__":
    import argparse

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--figure-only", action="store_true")
    if cli.parse_args().figure_only:
        with np.load(OUT/"diagnostics/dual_mode60_timeseries.npz",allow_pickle=False) as arrays:
            data = {case:{key[len(case)+1:]:arrays[key] for key in arrays.files
                          if key.startswith(case+"_")} for case in ("C01","E01")}
        draw(data)
    else:
        main()
