"""A1. Recover latch-2 wrenches and attribute the frozen-state weld reaction."""
from dataclasses import replace

from audit_common import (
    OUT, REPLAY, artifact, figure_style, frame, frames, load, load_home_plant, matvec,
    mujoco, np, quat_matrix, Rotation, save_figure, save_new, sha,
)
from v6_mujoco.adaptive_capture.contracts import PoseObservation, SensorPacket
from v6_mujoco.dual_chain.control import bounded_acceleration
from v6_mujoco.dual_chain.dynamics import (
    closed_response, interfaces, mass_matrix, port_loads,
)
from v6_mujoco.feasible_capture.estimator_adapter import TimedEstimator
from v6_mujoco.mission_audit.physics import constraint_jacobian
from v6_mujoco.symmetric_dual.contract import ACTUAL_LOAD, CAPTURE_LIMITS, PREDICTED_LOAD

KEYS = ("background", "right_weld_pose", "right_weld_speed", "left_weld_coupling",
        "activation_command_step", "transport_delay", "other_estimation")
CATEGORY = {"background": ["background"],
            "1_left_closed_chain": ["left_weld_coupling"],
            "2_right_kinematic_residual": ["right_weld_pose", "right_weld_speed"],
            "3_sensing_and_command_step": ["activation_command_step", "transport_delay", "other_estimation"]}
COLORS = ("#0072B2", "#D55E00", "#009E73")

def utilization(w):
    return np.linalg.norm(w[..., :3], axis=-1)/50 + np.linalg.norm(w[..., 3:], axis=-1)/2

def norm_max(values, axis=-1):
    return np.max(np.linalg.norm(values,axis=axis),axis=0)

def to_local(R, w):
    return np.r_[R.T @ w[:3], R.T @ w[3:]]

def transport_force(w, source_pos, dest_pos):
    out = w.copy()
    out[...,3:] += np.cross(source_pos-dest_pos,w[..., :3])
    return out

def trapz(y,t):
    return np.sum((y[1:]+y[:-1])*.5*np.diff(t).reshape((-1,)+(1,)*(y.ndim-1)),axis=0)

def target_state(trace, plant, i, estimate=None):
    q, v = trace["qpos"][i].copy(), trace["qvel"][i].copy()
    if estimate is not None:
        p,R,s,w = estimate
        q[plant.tq] = np.r_[p,np.roll(Rotation.from_matrix(R).as_quat(),1)]
        v[plant.tv] = np.r_[s, R.T @ w]
    return q,v

def stored_estimate(trace,i):
    return tuple(trace[key][i] for key in ("estimate_position_W","estimate_orientation_W",
                                           "estimate_velocity_W","estimate_omega_W"))

class FrozenState:
    """Only evaluate the constraint equations at an archived state and time."""
    def __init__(self):
        self.plant = load_home_plant()
        self.m,self.d = self.plant.model,self.plant.data
        pads = self.plant.pads
        self.geom_masks = self.m.geom_contype[pads].copy(), self.m.geom_conaffinity[pads].copy()

    def evaluate(self,t,q,v,command,welds):
        d,m,p = self.d,self.m,self.plant
        d.time,d.qpos[:],d.qvel[:],d.ctrl[:] = t,q,v,command
        d.qacc_warmstart[:] = 0.
        d.eq_active[p.welds] = welds
        m.geom_contype[p.pads] = np.where(welds,0,self.geom_masks[0])
        m.geom_conaffinity[p.pads] = np.where(welds,0,self.geom_masks[1])
        mujoco.mj_forward(m,d)
        ports = interfaces(p,d)
        return ports,port_loads(p,d,ports)

    def refused_preview(self,t,q,v,command,welds):
        self.evaluate(t,q,v,command,welds)
        response = closed_response(self.plant,self.d,mass_matrix(self.m,self.d))[0]
        projected = bounded_acceleration(self.plant,self.d,response,command)
        if projected is None:
            return None
        return self.evaluate(t,q,v,projected,welds)[1]["wrench_local"]

    def physical_decomposition(self,t,q,v,before,after):
        # Just after the right pad is disabled, only 12 bilateral equality rows remain.
        p,m,d = self.plant,self.m,self.d
        ports, loads_before = self.evaluate(t,q,v,before,[True,True])
        J = constraint_jacobian(m,d).copy()
        eq = d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        assert np.all(eq) and d.nefc == 12
        right = d.efc_id == p.welds[1]
        assert int(right.sum()) == 6
        M = mass_matrix(m,d)
        A = J @ np.linalg.solve(M,J.T) + np.diag(d.efc_R)
        A_right = A[np.ix_(right,right)]
        acceleration_free = np.linalg.solve(M,d.qfrc_actuator+d.qfrc_passive-d.qfrc_bias)
        background_rhs = -J @ acceleration_free
        stiffness,damping,impedance,_ = d.efc_KBIP.reshape(-1,4).T
        position_rhs = -stiffness*impedance*(d.efc_pos-d.efc_margin)
        speed_rhs = -damping*d.efc_vel
        np.testing.assert_allclose(position_rhs+speed_rhs,d.efc_aref,rtol=0,atol=1e-11)
        joint_right = J[right, :][:,p.tv]
        port = ports[1]

        def right_wrench(reaction):
            return to_local(port.target_R,np.linalg.solve(port.target_J[:,p.tv].T,joint_right.T@reaction))

        off = [right_wrench(np.linalg.solve(A_right,term[right]))
               for term in (background_rhs,position_rhs,speed_rhs)]
        paired = np.linalg.solve(A, background_rhs+position_rhs+speed_rhs)
        equation_readback = float(np.max(abs(paired-d.efc_force)))
        assert equation_readback < 1e-8
        prev = right_wrench(paired[right])
        np.testing.assert_allclose(prev,loads_before["wrench_local"][1],rtol=0,atol=1e-8)
        coupling = prev-sum(off)
        _,actual = self.evaluate(t,q,v,after,[True,True])
        current = actual["wrench_local"][1]
        return dict(background=off[0],right_weld_pose=off[1],right_weld_speed=off[2],
                    left_weld_coupling=coupling,activation_command_step=current-prev), {
            "right_only_before_command_N_Nm": sum(off), "right_paired_before_command_N_Nm": prev,
            "right_paired_after_command_N_Nm": current,
            "left_paired_before_command_N_Nm": loads_before["wrench_local"][0],
            "left_paired_after_command_N_Nm": actual["wrench_local"][0],
            "regularized_equality_force_readback_max": equation_readback,
            "right_reaction_response_condition_number": float(np.linalg.cond(A_right)),
        }

def estimator_delay_control(trace, cfg, indices):
    """Redeliver the same recorded pose packets at their source timestamps on the fixed D01 trace."""
    time = trace["time_s"]
    delivered, immediate = {}, {}
    for i in np.flatnonzero(trace["sensor_pose_present"]):
        stamp = float(trace["sensor_pose_stamp_s"][i])
        z = PoseObservation(stamp,trace["sensor_pose_position_W"][i],
                            trace["sensor_pose_rotation_W"][i],trace["sensor_pose_covariance"][i])
        delivered[int(i)] = (z,)
        immediate[frame(time,stamp)] = (z,)
    elapsed = time[list(delivered)]-trace["sensor_pose_stamp_s"][list(delivered)]
    source_stamp = trace["sensor_pose_stamp_s"][list(delivered)]
    np.testing.assert_allclose(elapsed,cfg["sensors"]["delay_s"],rtol=0,atol=1e-10)
    np.testing.assert_allclose(np.diff(source_stamp),cfg["sensors"]["pose_period_s"],rtol=0,atol=1e-10)
    original, zero_delay = (TimedEstimator(cfg["estimator"]) for _ in range(2))
    states = {}
    error = np.zeros(4)
    for i in range(indices.stop):
        packet = SensorPacket(float(time[i]),trace["sensor_base_pose"][i],trace["sensor_base_velocity"][i],
                              trace["sensor_joint_q"][i],trace["sensor_joint_dq"][i],trace["sensor_torque"][i],
                              trace["sensor_wrench_W"][i].sum(axis=0),bool(np.any(trace["sensor_contact"][i])),
                              delivered.get(i,()))
        a = original.update(packet)
        b = zero_delay.update(replace(packet,poses=immediate.get(i,())))
        if i >= indices.start:
            assert a.valid and b.valid and a.measurement_time == trace["estimate_measurement_time_s"][i]
            recent = (a.p,a.R,a.v,a.w)
            error = np.maximum(error,[np.max(abs(x-y)) for x,y in zip(recent,stored_estimate(trace,i))])
            states[i] = (b.p.copy(),b.R.copy(),b.v.copy(),b.w.copy())
    assert max(error) < 1e-10, error
    return states, dict(original_estimate_readback_max_by_position_rotation_matrix_linear_angular=error,
                        transport_delay_span_s=[float(elapsed.min()),float(elapsed.max())],
                        pose_period_s=cfg["sensors"]["pose_period_s"],
                        full_trace_packets=len(delivered))

def signed_load_contributions(parts, total):
    # Radial projection for each norm makes this an exact signed accounting at the evaluated wrench.
    unit = np.r_[total[:3]/(50*np.linalg.norm(total[:3])),total[3:]/(2*np.linalg.norm(total[3:]))]
    ref = float(utilization(total))
    pieces = {}
    np.testing.assert_allclose(sum(parts.values()),total,rtol=0,atol=1e-8)
    for name,wrench in parts.items():
        projection = float(unit @ wrench)
        pieces[name] = dict(wrench_N_Nm=wrench, signed_rho=projection,
                            signed_percent=100*projection/ref, term_utilization_norm=float(utilization(wrench)))
    grouped = {}
    for name,items in CATEGORY.items():
        rho = sum(pieces[key]["signed_rho"] for key in items if key in pieces)
        grouped[name] = dict(signed_rho=rho,signed_percent=100*rho/ref)
    np.testing.assert_allclose(sum(k["signed_rho"] for k in grouped.values()),ref,rtol=0,atol=1e-8)
    return dict(total_rho=ref,total_right_wrench_N_Nm=total,
                term_detail=pieces,grouped=grouped,
                closure_error_N_Nm=sum(parts.values())-total)


def audit_case(case):
    folder, verdict, cfg, tr = artifact(case)
    t = tr["time_s"]
    events = verdict["latches"]
    k = frame(t,events[1]["time_s"])
    at = float(t[k])
    assert tr["latch_applied"][k]==1 and tr["sensor_latched"][k].tolist()==[True,False]
    use = frames(t,at-.5,at+.5)
    span = np.arange(use.start,use.stop)
    n0 = k-use.start
    pre = slice(n0-20,n0+1)
    assert len(span) == 501 and len(span[pre]) == 21
    f = FrozenState()
    events_by_frame = {frame(t,e["time_s"]): {"accepted": True, **e} for e in events}
    events_by_frame.update({frame(t,e["time_s"]): {"accepted": False, **e}
                            for e in load(folder/"refused_latches.json")})
    assert sorted(i for i in events_by_frame if i in span) == list(span[tr["latch_requested"][span]>=0])
    delivered_states, timing = ({}, {}) if case == "C01" else estimator_delay_control(tr,cfg,use)
    signal = {name: [] for name in (
        "estimated_same_topology_local", "estimated_same_truth_datum_local", "actual_pre_update_local",
        "actual_post_update_local", "right_error_pre_W", "actual_pre_world", "actual_post_world",
        "actual_internal_world", "goal_position_W", "estimate_error_W", "no_transport_delay_delta_local",
        "transport_only_sample_age_s", "estimated_lag_along_motion_s",
    )}
    preview = []
    prediction_fit, truth_fit, captures_fit = 0.,0.,0.
    predicted_second = None
    for i in span:
        qp,vp = target_state(tr,f.plant,i)
        estimated = stored_estimate(tr,i)
        qe,ve = target_state(tr,f.plant,i,estimated)
        u0,u1 = tr["ctrl_nm"][i-1],tr["ctrl_nm"][i]
        pre_ports,pre_load = f.evaluate(t[i],qp,vp,u0,tr["sensor_latched"][i])
        p_right = pre_ports[1]
        right_error = np.r_[p_right.p_error,p_right.r_error,p_right.relative_twist]
        captures_fit = max(captures_fit,np.max(abs(np.stack([p.values() for p in pre_ports])-tr["capture_si"][i])))
        p1,l1 = f.evaluate(t[i],qp,vp,u1,tr["eq_active"][i])
        truth_fit = max(truth_fit,np.max(abs(l1["wrench_local"]-tr["load_local"][i])),
                        np.max(abs(pre_load["rho"]-tr["rho_left"][i])))
        pe,le = f.evaluate(t[i],qe,ve,u1,tr["eq_active"][i])
        world = tr["twist_T_W"][i]
        target_R = tr["target_orientation_W"][i]
        errors = np.r_[estimated[0]-qp[f.plant.tq[:3]],
                       Rotation.from_matrix(estimated[1] @ target_R.T).as_rotvec(),
                       estimated[2]-world[:3],estimated[3]-world[3:]]
        aligned = np.array([
            to_local(actual.target_R,transport_force(w,est.target_p,actual.target_p))
            for actual,est,w in zip(p1,pe,le["wrench_W"])
        ])
        if delivered_states:
            qz,vz = target_state(tr,f.plant,i,delivered_states[i])
            _,zero = f.evaluate(t[i],qz,vz,u1,tr["eq_active"][i])
            delay_change = le["wrench_local"]-zero["wrench_local"]
        else:
            delay_change = np.zeros((2,6))
        lag = -np.r_[errors[:3] @ world[:3]/(world[:3] @ world[:3]),
                     errors[3:6] @ world[3:]/(world[3:] @ world[3:])]
        row = dict(estimated_same_topology_local=le["wrench_local"], estimated_same_truth_datum_local=aligned,
                   actual_pre_update_local=pre_load["wrench_local"], actual_post_update_local=tr["load_local"][i],
                   right_error_pre_W=right_error, actual_pre_world=pre_load["wrench_W"],
                   actual_post_world=l1["wrench_W"], actual_internal_world=tr["internal_wrench_W"][i],
                   goal_position_W=np.array([p.target_p for p in p1]), estimate_error_W=errors,
                   no_transport_delay_delta_local=delay_change,
                   transport_only_sample_age_s=float(t[i]-tr["estimate_measurement_time_s"][i]),
                   estimated_lag_along_motion_s=lag)
        for name,v in row.items():
            signal[name].append(v)
        if i not in events_by_frame:
            continue

        event = events_by_frame[i]
        pred = event.get("predicted",event.get("prediction"))
        expected_rho = pred.get("rho")
        wrench = None
        if expected_rho is not None:
            if event["accepted"]:
                wrench = le["wrench_local"]
            else:
                welds = tr["sensor_latched"][i].copy()
                welds[event["port"]] = True
                wrench = f.refused_preview(t[i],qe,ve,u1,welds)
            if wrench is not None:
                mismatch = float(np.max(abs(utilization(wrench) - expected_rho)))
                prediction_fit = max(prediction_fit,mismatch)
                assert mismatch < 1e-4,(case,i,pred,utilization(wrench))
            if event["accepted"]:
                assert wrench is not None and mismatch < 1e-8
        if i==k:
            predicted_second = wrench
        preview.append(dict(time_s=float(t[i]), offset_s=float(t[i]-at), port=event["port"],
                            accepted=event["accepted"], reason=pred["reason"], archived_rho=expected_rho,
                            reconstructed_wrench_target_port_local_N_Nm=wrench))

    signal = {name: np.array(v) for name,v in signal.items()}
    actual = signal["actual_post_update_local"]
    estimator = signal["estimated_same_topology_local"]
    aligned = signal["estimated_same_truth_datum_local"]
    delta = aligned-actual
    assert truth_fit < 1e-8 and captures_fit < 1e-10,(truth_fit,captures_fit)
    previous_now = tr["ctrl_nm"][k-1:k+1]
    qa,va = target_state(tr,f.plant,k)
    parts, bridge = f.physical_decomposition(t[k],qa,va,*previous_now)
    true_bridge = signed_load_contributions(parts,actual[n0,1])
    d_delay = signal["no_transport_delay_delta_local"][n0,1]
    d_total = predicted_second[1]-actual[n0,1]
    part_est = dict(parts,transport_delay=d_delay,other_estimation=d_total-d_delay)
    pred_bridge = signed_load_contributions(part_est,predicted_second[1])
    qnext,vnext = target_state(tr,f.plant,k+1)
    _, switched_old = f.evaluate(t[k+1],qnext,vnext,tr["ctrl_nm"][k],tr["eq_active"][k+1])
    first_balance_w = actual[n0+1]
    control_effect_w = first_balance_w-switched_old["wrench_local"]
    window_true_errors = np.linalg.norm(signal["right_error_pre_W"][pre].reshape(21,4,3),axis=-1)
    assert np.all(tr["precontact"][span[pre],1]) and np.all(window_true_errors <= CAPTURE_LIMITS)
    contact = signal["actual_pre_world"][pre,1]
    impact_W = np.stack((signal["actual_post_world"][n0,1],signal["actual_pre_world"][n0+1,1]))
    port_center_W = signal["goal_position_W"][n0,1]
    contact_at_ref = transport_force(contact,signal["goal_position_W"][pre,1],port_center_W)
    impact_at_ref = transport_force(impact_W,signal["goal_position_W"][n0:n0+2,1],port_center_W)
    preview_reconstruction_unavailable = sum(p["archived_rho"] is not None and
                                             p["reconstructed_wrench_target_port_local_N_Nm"] is None for p in preview)
    return dict(
        source=folder.name, sensing=cfg["sensing"], raw_index_sha256=verdict["raw_index_sha256"],
        model_id=cfg["model_id"], qualification_sha256=sha(folder/"qualification.json"),
        archive_stop_sha256=sha(folder/"stop.json"), refusals_sha256=sha(folder/"refused_latches.json"),
        latch2_s=at, interval_s=[float(t[span[0]]),float(t[span[-1]])], samples=len(span),
        latch2_predicted_rho=events[1]["predicted"]["rho"], latch2_actual_rho=events[1]["actual"]["rho"],
        predicted_event_headroom=PREDICTED_LOAD-max(events[1]["predicted"]["rho"]),
        actual_event_headroom=ACTUAL_LOAD-max(events[1]["actual"]["rho"]),
        right_actual_peak_in_window_rho=float(max(utilization(actual)[:,1])),
        right_same_mode_estimate_peak_in_window_rho=float(max(utilization(estimator)[:,1])),
        raw_port_rho_readback_error=float(np.max(abs(utilization(actual)-tr["rho_ports"][span]))),
        truth_wrench_readback_max=truth_fit, precontact_capture_readback_max=captures_fit,
        max_resolved_preview_rho_readback_error=prediction_fit,
        preview_reconstruction_unavailable_count=preview_reconstruction_unavailable,
        max_same_datum_residual_norm_by_port_F_N_M_Nm=np.stack(
             [norm_max(delta[:,:,:3]),norm_max(delta[:,:,3:])],axis=1),
        second_latch_same_datum_residual_W_in_true_port_frame_N_Nm=delta[n0],
        second_latch_same_label_rho_estimate_minus_truth=utilization(estimator[n0])-utilization(actual[n0]),
        left_existing_weld=dict(pre_truth_wrench_local_N_Nm=signal["actual_pre_update_local"][n0,0],
            post_truth_wrench_local_N_Nm=actual[n0,0],
            pre_rho=float(tr["rho_left"][k,0]),post_rho=float(tr["rho_ports"][k,0]),
            post_internal_world_N_Nm=signal["actual_internal_world"][n0],
            post_internal_right_fraction_proxy=float(utilization(signal["actual_internal_world"][n0,1])),
            post_grasp_nullspace_residual_max=float(np.max(abs(tr["grasp"][k] @ signal["actual_internal_world"][n0].ravel())))),
        right_precontact40ms=dict(samples=21, absolute_interval_s=[float(t[span[pre][0]]),at],
            maximum_capture_norm_by_translation_rotation_linear_angular_SI=np.max(window_true_errors,axis=0),
            at_event_error_W_m_rad_m_s_rad_s=signal["right_error_pre_W"][n0],
            at_event_error_norms_SI=window_true_errors[-1],
            peak_normal_force_N=float(np.max(tr["contact_normal_N"][span[pre],1])),
            peak_penetration_m=float(np.max(tr["contact_penetration_m"][span[pre],1])),
            peak_port_force_N=float(norm_max(contact[:,:3])),
            contact_impulse_W_at_fixed_event_port_Ns_Nms=trapz(contact_at_ref,t[span[pre]]),
            first_weld_2ms_impulse_W_at_fixed_event_port_Ns_Nms=trapz(impact_at_ref,t[k:k+2]),
            same_time_state_reset_observed=False,
            latter_impulse_quadrature="right limit at latch to left limit at next archived sample"),
        estimation_and_switch=dict(estimator_timing=timing, effective_measurement_age_at_latch_s=signal["transport_only_sample_age_s"][n0],
            effective_measurement_age_span_s=[float(signal["transport_only_sample_age_s"].min()),
                                              float(signal["transport_only_sample_age_s"].max())],
            apparent_estimate_lag_projected_onto_motion_at_latch_s=signal["estimated_lag_along_motion_s"][n0],
            estimate_error_at_latch_W=signal["estimate_error_W"][n0],
            no_transport_delay_same_frame_delta_rho=float(utilization(predicted_second[1])-
                                                          utilization(predicted_second[1]-d_delay)),
            activation_ctrl_jump_norm_Nm=float(np.linalg.norm(tr["ctrl_nm"][k]-tr["ctrl_nm"][k-1])),
            first_load_balance_ctrl_jump_norm_Nm=float(np.linalg.norm(tr["ctrl_nm"][k+1]-tr["ctrl_nm"][k])),
            activation_held_input_delta_rho=float(utilization(actual[n0,1])-utilization(bridge["right_paired_before_command_N_Nm"])),
            first_load_balance_input_only_delta_rho=utilization(first_balance_w)-utilization(switched_old["wrench_local"]),
            first_load_balance_input_only_delta_wrench_N_Nm=control_effect_w,
            first_load_balance_t_s=float(t[k+1]),
            phase_left_at_and_after=tr["policy_phase"][k-1:k+2],
            phase_applied_at_latch=int(tr["phase"][k])),
        attribution_actual=true_bridge, attribution_predicted=pred_bridge, regularized_solve=bridge,
        full_rate=dict(time_s=t[span], time_from_latch2_s=t[span]-at, truth_rho_post=tr["rho_ports"][span],
                       truth_rho_pre=tr["rho_left"][span], estimated_rho=utilization(estimator),
                       estimated_vs_truth_same_datum_local_N_Nm=delta,
                       right_contact_normal_pre_N=tr["contact_normal_N"][span,1],
                       right_contact_penetration_pre_m=tr["contact_penetration_m"][span,1],
                       commanded_torque_post_Nm=tr["ctrl_nm"][span],
                       weld_mask_pre=tr["sensor_latched"][span], weld_mask_post=tr["eq_active"][span],
                       policy_phase=tr["policy_phase"][span], latch_requested=tr["latch_requested"][span],
                       **signal), requested_preview_samples=preview)


def plot(rows):
    plt = figure_style()
    fig, axes = plt.subplots(4,2,figsize=(11.5, 11.3),layout="constrained")
    for k,(case,row) in enumerate(rows.items()):
        ax = axes[0,k]
        d = row["full_rate"]
        x = 1e3*d["time_from_latch2_s"]
        for p, label in enumerate(("Left","Right")):
            ax.plot(x,d["truth_rho_post"][:,p],color=COLORS[p],lw=1.25,label=f"{label} actual")
            ax.plot(x,d["estimated_rho"][:,p],color=COLORS[p],lw=.9,ls="--",label=f"{label} reconstructed")
        accepted = [p for p in row["requested_preview_samples"] if p["accepted"] and p["port"]==1][0]
        ax.plot(0,accepted["archived_rho"][1],marker="o",mfc="white",mec=COLORS[1],ms=5,ls="",
                label="Accepted preview")
        ax.axhline(.8,color="#777777",lw=.75,ls="--")
        ax.axhline(1.,color="#444444",lw=.75,ls=":")
        ax.set(xlim=(-500,500), ylim=(-.02,1.32), ylabel=f"{case} utilization")
        ax.legend(loc="upper right",ncol=2,frameon=False,columnspacing=.7,handlelength=1.8)
        style = "-" if k==0 else "--"
        close = (x>=-60.1)&(x<=100.1)
        for j,label in enumerate("xyz"):
            w = d["actual_post_update_local"][close,1]
            axes[1,0].plot(x[close],w[:,j],color=COLORS[j],ls=style,lw=1.1,label=label if k==0 else None)
            axes[1,1].plot(x[close],w[:,j+3],color=COLORS[j],ls=style,lw=1.1,label=label if k==0 else None)
        axes[3,0].plot(x[close],d["right_contact_normal_pre_N"][close],color=COLORS[k],
                       ls=style,lw=1.2,label=case)
        axes[3,0].set(xlim=(-60,10),ylim=(-.016,.44))
    d = rows["D01"]["full_rate"]
    x = 1e3*d["time_from_latch2_s"]
    close = (x>=-60.1)&(x<=100.1)
    for j,label in enumerate("xyz"):
        residual = d["estimated_vs_truth_same_datum_local_N_Nm"][close,1]
        axes[2,0].plot(x[close],residual[:,j],color=COLORS[j],lw=1.1,label=label)
        axes[2,1].plot(x[close],1e3*residual[:,j+3],color=COLORS[j],lw=1.1,label=label)
    mechanisms = list(CATEGORY)
    y = np.arange(len(mechanisms))
    for k,(case,row) in enumerate(rows.items()):
        rho = [row["attribution_predicted"]["grouped"][name]["signed_rho"] for name in mechanisms]
        axes[3,1].barh(y + (k-.5)*.29,rho,height=.27,color=COLORS[k],label=case)
    axes[3,1].set_yticks(y,["Background","Left weld coupling","Right pose / speed","Sensing / input step"])
    axes[3,1].invert_yaxis()
    axes[3,1].axvline(0,color="#333333",lw=.7)
    axes[3,1].set_xlabel("Signed contribution to predicted utilization")
    axes[3,1].legend(loc="lower right",frameon=False)
    for a in axes[1:3].ravel():
        a.set_xlim(-60,100)
        a.legend(loc="upper right",ncol=3,frameon=False,handlelength=1.2)
    axes[1,0].set_ylabel("Right actual force (N)")
    axes[1,1].set_ylabel("Right actual moment (N m)")
    axes[2,0].set_ylabel("D01 right force residual (N)")
    axes[2,1].set_ylabel("D01 right moment residual (mN m)")
    axes[3,0].set_ylabel("Right pad contact normal (N)")
    axes[3,0].legend(loc="upper right",frameon=False)
    for j,a in enumerate(axes.ravel()):
        a.text(0.,1.01,f"({chr(97+j)})",transform=a.transAxes,va="bottom",fontweight="bold")
        if j!=7:
            a.axvline(0,color="#777777",lw=.75,ls=":")
            a.axvspan(-40,0,color="#999999",alpha=.10,linewidth=0)
            a.set_xlabel("Time from second latch (ms)")
    save_figure(fig,"second_latch_load_breakdown.png")

def main():
    from unittest.mock import patch

    def forbid_steps(*args, **kwargs):
        raise RuntimeError("Phase A must perform zero integration steps.")

    with patch.object(mujoco,"mj_step",forbid_steps):
        rows = {case: audit_case(case) for case in ("C01","D01")}
    receipts = {}
    for key in ("replay_actuator","replay_control_time","closed_dynamics"):
        path = REPLAY/f"{key}.json"
        receipt = load(path)
        assert (receipt["status"]=="PASS" and receipt["trial"]==rows["D01"]["source"] and
                receipt["model_id"]==rows["D01"]["model_id"] and
                receipt["raw_index_sha256"]==rows["D01"]["raw_index_sha256"])
        entry = dict(path=path.relative_to(REPLAY.parent.parent).as_posix(),sha256=sha(path),receipt=receipt)
        receipts[key] = entry
    assert all(err==0. for err in receipts["replay_actuator"]["receipt"]["maximum_error"].values())
    assert receipts["replay_control_time"]["receipt"]["maximum_estimate_element_difference"]==0.
    c,d=rows.values()
    c_data,d_data = (x["full_rate"] for x in (c,d))
    diff = d_data["truth_rho_post"]-c_data["truth_rho_post"]
    compare = dict(D_minus_C_latch_time_s=d["latch2_s"]-c["latch2_s"],
                   D_minus_C_event_predicted_rho=np.asarray(d["latch2_predicted_rho"])-c["latch2_predicted_rho"],
                   D_minus_C_event_actual_rho=np.asarray(d["latch2_actual_rho"])-c["latch2_actual_rho"],
                   event_aligned_D_minus_C_actual_rho=diff,
                   event_aligned_D_minus_C_estimated_rho=d_data["estimated_rho"]-c_data["estimated_rho"],
                   event_aligned_D_minus_C_actual_local_N_Nm=d_data["actual_post_update_local"]-
                                                              c_data["actual_post_update_local"])
    plot(rows)
    doc = dict(status="PASS_READ_ONLY_WITH_MODEL_BASED_ATTRIBUTION", integration_steps=0, runs=rows,
               paired_comparison=compare, F01_archived_replay=receipts,
               thresholds=dict(predicted=PREDICTED_LOAD,actual=ACTUAL_LOAD,capture_SI=CAPTURE_LIMITS),
               wrench_convention="Target-side wrench at each target port, Fxyz (N), Mxyz (N m). "
                   "True/estimated own port frames for native rho. Same-datum residual uses the true "
                   "port axes and applies M += (p_est-p_true) x F before subtracting.",
               archived_prediction_scope="The historical controller makes a hypothetical weld prediction only "
                   "on latch requests. The D01 value 0.79340 is right-port utilization at the accepted second "
                   "latch. Rejected events may exceed 0.80 and the first latch uses its own preview.",
               reconstruction="Between request frames, the continuous estimate evaluates the archived estimated "
                   "state, archived applied u, and realized weld/contact topology at the same timestamp. "
                   "It is a frozen-state reconstruction, not a logged online latch preview. Request-frame "
                   "previews also evaluate the candidate weld and reuse original acceleration projection on refusals.",
               attribution_method="A=J M^-1 J^T+R at physical latch, lambda=A^-1 (a_ref-J a_free). "
                   "Right-only background and local right weld stabilization are summed first. The left "
                   "constraint reaction is full bilateral solve minus this right-only solve at previous input. "
                   "Then replace previous input by the applied activation command. For the preview, add estimator "
                   "difference at the same command, resolving the change due to 2 ms delivery by re-delivering the "
                   "same archived pose packets at their source timestamps. Finally project each wrench onto "
                   "the final force and moment directions divided by 50 N and 2 N m respectively. Negative "
                   "values oppose the final load; shares add to 100% including independent background. "
                   "Order is stated because the coupling includes interactions.",
               attribution_scope="Conditional physical decomposition at one archived state. D01-C01 includes "
                   "measurement noise and prior trajectory/decision variation as well as delay. "
                   "Timestamp-advanced estimator contrast leaves trajectory, command, noise, and wrench stream "
                   "fixed. Neither it nor the right-only local solve estimates their full closed-loop effects.")
    save_new(OUT/"diagnostics/second_latch_load_audit.json",doc)
    for case,row in rows.items():
        print(case, row["latch2_predicted_rho"], row["latch2_actual_rho"], flush=True)
        print("  signed A1:",row["attribution_predicted"]["grouped"], flush=True)
        print("  preview max error/missing:",row["max_resolved_preview_rho_readback_error"],
              row["preview_reconstruction_unavailable_count"], flush=True)

if __name__ == "__main__":
    import argparse

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--figure-only", action="store_true")
    if cli.parse_args().figure_only:
        rows = load(OUT/"diagnostics/second_latch_load_audit.json")["runs"]
        for row in rows.values():
            row["full_rate"] = {key:np.asarray(v) for key,v in row["full_rate"].items()}
        plot(rows)
    else:
        main()
