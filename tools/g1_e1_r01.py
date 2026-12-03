"""Rebuild R01's guard timing and identify the rejected forecast constraints."""

from unittest.mock import patch

import mujoco
import numpy as np
from scipy.optimize import linprog

from tools.g1_e1_common import OUT, R01, R2, digest_arrays, evidence, load, operation, packets, write
from tools.g1_online_replay import load_trace
from v6_mujoco.adaptive_capture.contracts import StateEstimate
from v6_mujoco.adaptive_capture.known_model import set_measured
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.feasible_capture import progress_governor as pg
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.metrics import capture_values
from v6_mujoco.postgrasp_campaign.engine import integration_state


def elapsed_run(times, flags, dt):
    best, start, prior = None, None, None
    for t,good in zip(times,flags):
        if not good:
            start=prior=None
            continue
        if start is None or abs(t-prior-dt)>1e-9:
            start=t
        prior=t
        duration=t-start
        if best is None or duration > best["duration_s"]+1e-12:
            best=dict(window_s=[start,t],duration_s=duration,samples=int(round(duration/dt))+1)
    return best


def estimate_at(z,i):
    t=z["time_s"][i]
    return StateEstimate(t,t-z["measurement_age_s"][i],z["estimated_p"][i],z["estimated_R"][i],
        z["estimated_v"][i],z["estimated_w"][i],z["estimate_covariance"][i],bool(z["estimate_valid"][i]),z["innovation"][i])


def timeline(c,cfg,events,raw,z,a):
    time=z["time_s"]
    dt=cfg["dt"]
    phase_codes=z["phase_code"]
    start=int(np.flatnonzero(phase_codes==3)[0])
    begin=max(0,start-10)
    rows = []
    tasks=load(R01/"tasks.json")
    assert len(raw)==len(time)==len(a["time_s"])
    np.testing.assert_allclose(time,a["time_s"],atol=1e-12,rtol=0)
    truth=capture_values(a,face=True)
    joint_pass=[]
    full=[]
    for i in range(begin,len(time)):
        src=raw[i]
        p=packet_from_dict(src["packet"])
        assert abs(p.time-time[i])<1e-10
        e=estimate_at(z,i)
        final=i==len(time)-1
        current_phase=phase_codes[i]
        gate_called=current_phase==3 or (final and z["progress_s"][i]>=7.8 and e.valid)
        v,m=None,None
        term=None
        checks=None
        accepted=False
        reasons=[]
        if gate_called:
            c.tasks=[r for r in tasks if r["time"]<p.time-1e-10]
            set_measured(c.model,c.data,p,e)
            accepted=c.gate(p,e)
            gate=c.last_gate
            v,m=np.asarray(gate["values"]),np.asarray(gate["margins"])
            np.testing.assert_allclose(v,z["estimated_capture_values"][i],atol=1e-12,rtol=0)
            np.testing.assert_allclose(m,z["estimated_capture_margins"][i],atol=1e-12,rtol=0)
            checks=(v+m<=CAPTURE_LIMITS).tolist()
            reasons=[name for name,ok in (
                ("estimate_invalid",e.valid),("contact_not_active",p.contact),("pre_capture_load",gate["rho"]<.8),
                ("position",checks[0]),("rotation",checks[1]),("linear_speed",checks[2]),("angular_speed",checks[3]),
                ("geometry",gate.get("geometry_ok") is not False),
                ("last_actual_HQP",gate.get("reference_feasible") is not False)) if not ok]
            term=dict(**gate,all_four=all(checks),estimate_timestamp_s=e.time,measurement_timestamp_s=e.measurement_time)
        else:
            reasons=["capture_phase_not_entered"]
        confirmed=c.confirm_capture(p.time,accepted)
        saved=z["capture_confirmation_start_s"][i]
        stamp=c.confirm_start
        assert abs(saved-(stamp if stamp is not None else -1.))<1e-10
        assert not confirmed and not src["latch"]
        span=None if stamp is None else p.time-stamp
        true_ok=truth[i]<=CAPTURE_LIMITS
        row=dict(step=i,time_s=p.time,phase=("ABORT" if final else "CAPTURE_WINDOW" if gate_called else "RELATIVE_APPROACH"),
            independent_true_W_norms_si=truth[i],true_four_pass=true_ok,estimate_gate=term,estimated_plus_margin_pass=checks,
            estimator_valid=e.valid,public_contact=p.contact,actual_contact_count=a["contact_count"][i],actual_rho=a["rho_load"][i],
            active_full_capture_conditions=accepted,confirmation_start_s=stamp,confirmation_elapsed_s=span,
            false_conditions=reasons,public_actuator_readback_nm=p.actuator_torque,
            executed_this_step=not final,applied_tau_nm=None if final else a["applied_ctrl_nm"][i],
            terminal_carried_command_nm=src["torque"] if final else None,
            terminal_new_command=None,public_decision=src["decision"],first_stop=events[-1] if final else None)
        if not final:
            np.testing.assert_array_equal(src["torque"],a["applied_ctrl_nm"][i])
        rows.append(row)
        joint_pass.append((true_ok,checks if checks is not None else [False]*4))
        full.append(accepted)
    window=np.array([r["time_s"] for r in rows])
    tflags,oflags=np.asarray(joint_pass,dtype=bool).transpose(1,0,2)
    t0=next(r["confirmation_start_s"] for r in rows if r["confirmation_start_s"] is not None)
    return dict(rows=rows, four_gate_labels=["translation_m","rotation_rad","linear_speed_m_s","angular_speed_rad_s"],
        windows=dict(true_per_gate=[elapsed_run(window,tflags[:,i],dt) for i in range(4)],
                     true_four=elapsed_run(window,np.all(tflags,axis=1),dt),
                     online_per_gate=[elapsed_run(window,oflags[:,i],dt) for i in range(4)],
                     online_four=elapsed_run(window,np.all(oflags,axis=1),dt),
                     full_conditions_executing=elapsed_run(window[:-1],full[:-1],dt),
                     full_conditions_with_terminal_observation=elapsed_run(window,full,dt)),
        first_public_contact_s=next(r["time_s"] for r in rows if r["public_contact"]),
        first_actual_contact_s=next(r["time_s"] for r in rows if r["actual_contact_count"]>0),
        earliest_possible_clock_maturity_if_eligible_s=t0+cfg["mission"]["capture_confirmation_s"],
        original_stage_scope="gate precedes the same-tick task predictor and uses the last available actual HQP",
        no_certificate_to_extend=True)


def seed(c,cfg,z,states,last_actual_hqp):
    s=states[-1]
    c.qref,c.vel,c.start=(np.asarray(s[k]) for k in ("qref","velocity","start_velocity"))
    c.hqp.previous_velocity=np.asarray(last_actual_hqp["previous_velocity"])
    c.hqp._commit_velocity(np.asarray(last_actual_hqp["result"]["joint_velocity"]))
    ref=c.reference
    ref.progress,ref.rate,ref.accel,ref.jerk=8*s["s"],8*s["s_dot_filter"],8*s["s_ddot_filter"],z["reference_jerk"][-1]
    ref.z2=ref.rate+ref.tau*ref.accel
    ref.z1=ref.tau**2*ref.jerk+2*ref.z2-ref.rate
    assert ref.rate==ref.z1==ref.z2==1. and ref.accel==ref.jerk==0.
    assert not cfg["mission"]["shape_reference"]
    return dict(qref=c.qref,qvel_latest_c= c.vel,start_velocity=c.start,
        previous_hqp_velocity=c.hqp.previous_velocity,previous_hqp_acceleration=c.hqp.previous_acceleration,
        ref_history=dict(progress=ref.progress,rate=ref.rate,accel=ref.accel,jerk=ref.jerk,z1=ref.z1,z2=ref.z2,tau=ref.tau))


def row_names(rec,h):
    labels=[(x["pair"],"m/s") for x in rec["geometry"]]
    labels += [(f"{n} velocity envelope","rad/s") for n in h.spec.joint_names]
    return labels


def row_check(matrix, lower, upper, point, labels):
    q=matrix@point
    delta=np.minimum(q-lower,upper-q)
    i=int(delta.argmin())
    side="lower" if q[i]-lower[i]<=upper[i]-q[i] else "upper"
    return dict(row=i,name=labels[i][0],unit=labels[i][1],side=side,
                required=lower[i] if side=="lower" else upper[i],achieved=q[i],slack=delta[i])


def solver_witness(h,m,d,ref,solve,matrices,key):
    state=integration_state(m,d)
    result=solve(h,m,d,ref)
    rec=h.last_record
    Q=rec["qps"][0]
    A,lo,hi,x=(Q[n] for n in ("A","l","u","x"))
    labels=row_names(rec,h)
    assert len(A)==len(labels)
    diag=row_check(A,lo,hi,x,labels)
    secondary=rec["secondary"]
    J=secondary["J"]
    tol=h.config.feasibility_tolerance
    jtol=np.repeat([h.fpmfc_config.level1_position_tolerance_m_s,
                    h.fpmfc_config.level1_angular_tolerance_rad_s],3)
    bx=J@secondary["primary"]
    sta=np.vstack((A,J))
    stl,stu=np.r_[lo,bx-jtol],np.r_[hi,bx+jtol]
    jlabels=[(f"primary {axis} task retention", unit) for unit in ("m/s","rad/s") for axis in ("x","y","z")]
    if result.secondary_feasible:
        candidate=rec["qps"][-1]["x"] if len(rec["qps"])==2 else secondary["x"]
    else:
        candidate=x
    limiting=diag if result.secondary_status=="SECONDARY_TASK_DEGRADED" else row_check(sta,stl,stu,candidate,labels+jlabels)
    np.testing.assert_allclose(limiting["slack"],result.minimum_constraint_slack,atol=1e-13,rtol=0.)
    cov=h.margin_estimate.covariance
    matrices.update({key+"_"+n:y for n,y in dict(A=A,l=lo,u=hi,H=Q["H"],g=Q["g"],primary=x,
        retention_J=J,secondary_tested=candidate,integration_state=state,forecast_P=cov).items()})
    witness=dict(time_s=rec["time"],primary_feasible=result.primary_feasible,secondary_feasible=result.secondary_feasible,
        success=result.success,primary_solver_status=result.primary_status,secondary_solver_status=result.secondary_status,
        primary_iterations=result.primary_iterations,primary_worst_row=diag,reported_minimum_row=limiting,
        primary_matrix_sha256=digest_arrays(A,lo,hi,Q["H"],Q["g"]),solver_output_sha256=digest_arrays(x,candidate),
        initial_integration_sha256=digest_arrays(state),P_sha256=digest_arrays(cov),warmstart_sha256=digest_arrays(d.qacc_warmstart),
        margins=[dict(name=g["pair"],distance_m=g["distance"],margin_m=g["margin_m"],drift_m_s=g["drift"],rhs_m_s=g["rhs"])
                 for g in rec["geometry"]],bound_conflicts=h.last_bound_conflicts.copy())
    if not result.success or any(h.last_bound_conflicts):
        vmin,vmax=rec["raw_lower"],rec["raw_upper"]
        bad=np.flatnonzero(vmin>vmax)
        finite_l,finite_u=np.isfinite(lo),np.isfinite(hi)
        lp=linprog(np.zeros(7),A_ub=np.vstack((-A[finite_l],A[finite_u])),
                   b_ub=np.r_[-lo[finite_l]+tol,hi[finite_u]+tol],bounds=[(None,None)]*7,method="highs")
        pair_bounds=[dict(name=labels[i][0],required_m_s=lo[i],box_support_m_s=A[i]@np.where(A[i]>=0,vmax,vmin),
                           deficit_m_s=lo[i]-A[i]@np.where(A[i]>=0,vmax,vmin)) for i in range(len(rec["geometry"]))]
        contacts=[]
        for i in range(d.ncon):
            f=np.zeros(6)
            mujoco.mj_contactForce(m,d,i,f)
            contact=d.contact[i]
            contacts.append(dict(distance_m=contact.dist,local_wrench=f,force_N=np.linalg.norm(f[:3]),
                geom_ids=[int(contact.geom1),int(contact.geom2)]))
        witness.update(feasibility_tolerance=tol,lp_status=lp.status,lp_feasible=lp.success,
            raw_empty_joint_intervals=[dict(joint=h.spec.joint_names[i],lower_rad_s=vmin[i],upper_rad_s=vmax[i]) for i in bad],
            largest_clearance_deficits=sorted(pair_bounds,key=lambda v:v["deficit_m_s"],reverse=True)[:5],
            velocity_bounds_raw_rad_s=np.stack((vmin,vmax)),contact_count=d.ncon,equality_active=d.eq_active.copy(),
            diagnostic_contact_load_at_failed_sample=contacts,
            position_residual_m=result.position_error_m,linear_residual_m_s=result.primary_linear_velocity_residual_m_s,
            angular_residual_rad_s=result.primary_angular_velocity_residual_rad_s)
    return result,witness


def rollout(c,p,e,fraction,tag,matrices):
    solves=[]
    solve=pg.task_solve
    def probe(h,m,d,ref):
        result,row=solver_witness(h,m,d,ref,solve,matrices,tag+f"_{len(solves):02d}")
        solves.append(row)
        return result
    with patch.object(pg,"task_solve",probe):
        result=c.predictor.predict(p,e,fraction)
    minimum=min(solves,key=lambda x:x["reported_minimum_row"]["slack"])
    assert minimum["reported_minimum_row"]["slack"]==result["min_linear_constraint_slack_mixed_units"]
    return dict(summary=result,first_failed=solves[-1],reported_minimum=minimum,solves=solves)


def main():
    cfg=load(R01/"config.json")
    z=load_trace(R01/"trace.npz")
    replay=R2/"audited_runs/N209_R01"
    a=load_trace(replay/"audit_trace.npz")
    raw=list(packets(R01/"packets.jsonl.gz"))
    events=load(R01/"events.json")
    want=events[-1]["reason"]
    assert events[-1]["state"]=="NO_VERIFIED_CONTROL"
    matrices={}
    with operation("03_r01_guard_and_six_local_rollouts","diagnostic",allowance=600):
        c=FeasibleController(cfg["prior"],cfg["mission"])
        timing=timeline(c,cfg,events,raw,z,a)
        stored=load(R01/"control_states.json")
        initialized=seed(c,cfg,z,stored,load(R01/"hqp_diagnostics.json")[-1])
        p=packet_from_dict(raw[-1]["packet"])
        # The original isolated script used the initialized free-process
        # value. Recover the actual filter mode and mean from all public calls.
        process_transitions=[]
        for row in raw:
            packet=packet_from_dict(row["packet"])
            before=c.state_filter.contact
            e=c.state_filter.update(packet)
            if c.state_filter.contact!=before:
                process_transitions.append(dict(time_s=packet.time,contact=c.state_filter.contact))
        s=stored[-1]
        for key in ("p","R","v","w","covariance","innovation"):
            np.testing.assert_array_equal(getattr(e,key),s["estimate"][key])
        assert c.state_filter.contact and e.valid
        c.reference.estimate=e
        c.state_filter.contact=False
        old=rollout(c,p,e,want["candidates"][0]["fraction"],"prior_free_mode",matrices)
        c.state_filter.contact=True
        results=[]
        for j,recorded in enumerate(want["candidates"]):
            corrected=rollout(c,p,e,recorded["fraction"],f"contact_mode_{j}",matrices)
            for key,value in recorded.items():
                found=corrected["summary"][key]
                if isinstance(value,float):
                    np.testing.assert_allclose(found,value,atol=1e-10,rtol=0)
                else:
                    assert found==value,(key,found,value)
            results.append(corrected)
        new=results[0]
        first_divergence=next((dict(task_offset=j,time_s=x["time_s"],old_state=x["initial_integration_sha256"],
            restored_state=y["initial_integration_sha256"],old_covariance=x["P_sha256"],restored_covariance=y["P_sha256"],
            old_QP=x["primary_matrix_sha256"],restored_QP=y["primary_matrix_sha256"])
            for j,(x,y) in enumerate(zip(old["solves"],new["solves"])) if x["P_sha256"]!=y["P_sha256"]),None)
        prior_diff=old["summary"]["min_linear_constraint_slack_mixed_units"]-new["summary"]["min_linear_constraint_slack_mixed_units"]
        assert abs(prior_diff-.00595081)<1e-8,prior_diff
        file=OUT/"r01_failed_candidate_matrices.npz"
        np.savez_compressed(file,**matrices)
        write(OUT/"r01_capture_transition_diagnosis.json",dict(
            status="PASS",scientific_status="NO_VERIFIED_CONTROL",capture=timing,
            isolated_seed=initialized,forced_contact_mode_used_only_to_reproduce_archived_bad_seed=True,
            causal_public_filter_mode_transitions=process_transitions,
            candidate_scope=dict(knob="demand = fraction * max_rate for the existing progress filter",
                forecast_start_s=p.time,horizon_s=cfg["mission"]["n209"]["horizon_s"],kinetic_and_control_configuration_changed=False),
            forecasts=results,comparison=dict(archived_failed_reconstruction=evidence(R2/"operations/14_r01_first_rejection/result.json"),
                original_bad_seed=old,any_accepted=False,exact_stop_recovered=True,
                restored_required_state="TimedEstimator.contact reconstructed from legal packet chronology",
                contact_process_multiplier=cfg["mission"]["contact_process_multiplier"],first_divergence=first_divergence,
                slack_difference=prior_diff,abs_slack_difference=abs(prior_diff),
                relative_slack_difference=abs(prior_diff/new["summary"]["min_linear_constraint_slack_mixed_units"]),
                archived_result=want["candidates"][0],matrices=evidence(file),comparison_abs_tol=1e-10,
                source_packet=evidence(R01/"packets.jsonl.gz"),source_states=evidence(R01/"control_states.json"),
                source_trace=evidence(R01/"trace.npz"),source_actuator_audit=evidence(replay/"audit_trace.npz"))))
    print(f"R01: {len(results)} archived forecasts reproduced. Min slack difference explained: {prior_diff:.9g}",flush=True)


if __name__=="__main__":
    main()
