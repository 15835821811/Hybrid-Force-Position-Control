"""Independently replay actuator inputs, public proposals, and ordered stop events."""

import argparse
import gzip
import json
import traceback

import numpy as np
from scipy.spatial.transform import Rotation

from tools import g1_online_truth as truth
from tools.g1_online_common import OUT, ORDER, load, operation, sha, write
from tools.g1_online_run import S02_CASE, S02Context, folder, plant_factory, verify
from tools.g1_online_termination import VERSION, reconstruct
from tools.g1_physics_audit import CandidateObserver, executed_inputs, force_window, phase_acceleration
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.feasible_capture.benchmark import clean_diagnostics, compare_tree
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController, NoVerifiedControl
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.metrics import (
    capture_summary, capture_values, energy_summary, latch_neighbourhood, relative_window, safety_summary, window_indices,
)
from v6_mujoco.mission_audit.pipeline import event_check, stack
from v6_mujoco.system_capture.contracts import decode,plain
from v6_mujoco.system_capture.replay import compare
from v6_mujoco.system_capture.scheduler import ClockSpec
from v6_mujoco.system_capture.estimation import replay as s02_replay
from v6_mujoco.system_capture.estimation.persistence import records, validate
from v6_mujoco.system_capture.estimation.runner import snapshot


def load_trace(path):
    with np.load(path,allow_pickle=False) as trace:
        return {k:trace[k] for k in trace.files}


def actuator(name, dest, z, cfg):
    source=folder(name)
    times=z["time_s"]
    inputs,stream=executed_inputs(name,source,z)
    activations=load(source/"activation_events.json")
    assert len(activations)<=1
    latched_at=activations[0]["time_s"] if activations else None
    event_index=int(np.argmin(abs(times-latched_at))) if activations else -1
    errors=np.zeros(3)
    events,rows,intervals=[],[],[]
    H0=None
    with operation("actuator_"+name,"replay") as counter:
        from v6_mujoco.adaptive_capture.plant import TruthConfig
        real=plant_factory(name,counter)(TruthConfig(**cfg["truth_evaluation_only"]),cfg["dt"],cfg["mission"]["solver_tolerance"])
        m,d=real.model,real.data
        observer=CandidateObserver(m)
        model=observer.model_contract(d)
        for i,t in enumerate(times):
            tau=inputs[min(i,len(inputs)-1)] if len(inputs) else np.zeros(7)
            if i==event_index and name!=S02_CASE:
                events.append(event_check(real,observer,tau))
            masks=np.stack((m.geom_contype[pads(m)],m.geom_conaffinity[pads(m)]))
            errors=np.maximum(errors,[max(abs(d.qpos-z["qpos"][i])),max(abs(d.qvel-z["qvel"][i])),abs(d.time-t)])
            assert np.all(errors<[1e-10,1e-9,1e-10]),(i,t,errors)
            assert np.array_equal(masks,z["interface_geom_masks"][i]) and np.array_equal(d.eq_active,z["eq_active"][i]),(i,t)
            if i==event_index:
                assert abs(t-latched_at)<1e-10
                event=activations[0]
                for key,value in (("qpos",d.qpos),("qvel",d.qvel)):
                    np.testing.assert_array_equal(event[key+"_before"],value)
                    np.testing.assert_array_equal(event[key+"_after"],value)
                if name==S02_CASE:
                    events.append(event_check(real,observer,tau))
                assert events[-1]["qpos_jump"]==events[-1]["qvel_jump"]==0.
            row=observer.observe(d,H0,ctrl=tau)
            if H0 is None:
                H0=row["H_C_W"].copy()
            rows.append(row)
            if i<len(inputs):
                real.step(inputs[i])
                intervals.append(observer.dynamics(d,tau))
        real.assert_frozen()
    a=stack(rows)
    if len(inputs):
        a["applied_ctrl_nm"]=np.vstack((inputs,inputs[-1]))
    else:
        a["applied_ctrl_nm"]=np.zeros((1,7))
    if intervals:
        for key,value in stack(intervals).items():
            a["interval_end_"+key]=value
    # Independently reconstruct raw online norms from estimated target and tool
    # point transform, with online and truth retained as separate numeric arrays.
    g=observer.sites["target_grasp_site"]
    p=z["estimated_p"]+np.einsum("nij,j->ni",z["estimated_R"],m.site_pos[g])
    R=z["estimated_R"]@Rotation.from_quat(np.roll(m.site_quat[g],-1)).as_matrix()
    u=z["estimated_v"]+np.cross(z["estimated_w"],p-z["estimated_p"])
    uc=a["twist_F_W"][:,:3]+np.cross(a["twist_F_W"][:,3:],a["T_Wface"][:,:3,3]-a["T_WF"][:,:3,3])
    est=np.column_stack((np.linalg.norm(p-a["T_Wface"][:,:3,3],axis=1),
        Rotation.from_matrix(np.einsum("nji,njk->nik",a["T_Wface"][:,:3,:3],R)).magnitude(),
        np.linalg.norm(u-uc,axis=1),np.linalg.norm(z["estimated_w"]-a["twist_F_W"][:,3:],axis=1)))
    a["estimated_physical_geometry_values_si"]=est
    a["online_gate_values_si"]=z["estimated_capture_values"]
    a["online_gate_margins_si"]=z["estimated_capture_margins"]
    a["online_confirmation_start_s"]=z["capture_confirmation_start_s"]
    a["phase_code"]=z["phase_code"]
    a["estimate_valid"]=z["estimate_valid"]
    a["estimate_measurement_age_s"]=z["measurement_age_s"]
    vals=capture_values(a,face=True)
    np.testing.assert_allclose(vals,z["physical_capture_values_si"],atol=1e-12,rtol=0.)
    np.savez_compressed(dest/"audit_trace.npz",**a)
    write(dest/"actuator_replay.json",dict(status="PASS",qpos_qvel_time_max_errors=errors,physical_steps=len(inputs),
              activation_events=events,masks_and_equality_match=True,t0_only=True,controller_calls=0,
              source_input=stream,source_trace_sha256=sha(source/"trace.npz"),audit_trace_sha256=sha(dest/"audit_trace.npz")))
    return a,model,events


def n209_stop(z,cfg,packet_rows,decisions,events,model):
    initial={k:array[0] for k,array in z.items()}
    latch_time=None
    safety_events=[]
    cause=None
    origin=None
    for i,(command,result) in enumerate(zip(packet_rows,decisions)):
        t=z["time_s"][i]
        assert abs(command["packet"]["time"]-t)<1e-10
        np.testing.assert_array_equal(command["torque"],z["ctrl_nm"][i])
        observation={k:array[i] for k,array in z.items()}
        status="RUNNING"
        if result["decision"]!="CONTROL" or result["brake_abort"]:
            status=result["decision"] if result["decision"]!="CONTROL" else "NO_VERIFIED_CONTROL"
            origin, cause="controller", result["reason"]
        if result["latch"]:
            assert latch_time is None
            latch_time=t
            requests=[e for e in events if e["state"]=="LATCH_REQUEST"]
            assert len(requests)==1 and abs(requests[0]["time"]-t)<1e-10
            actual=truth.capture(observation)
            assert actual==requests[0]["true_capture"]
            if not actual:
                status,origin,cause="FALSE_CAPTURE","capture_truth","estimated approval fails independent actual gate"
        assert bool(z["eq_active"][i,0])==(latch_time is not None)
        if result["task_failed"] and status=="RUNNING":
            status,origin,cause="HQP_FAILED","current_task",result["task"]
        code,detail=truth.safety(observation,initial,model)
        if code:
            safety_events.append(dict(time=t,state="ACTUAL_SAFETY_VIOLATION",category=code,detail=detail))
            if status=="RUNNING":
                status,origin,cause=code,"plant_safety",detail
        mission=cfg["mission"]
        if status=="RUNNING" and latch_time is None and t>=mission["approach_deadline_s"]-1e-9:
            status,origin,cause="APPROACH_TIMEOUT","clock",result["gate"]
        if status=="RUNNING" and latch_time is not None and t>=latch_time+mission["post_duration_s"]-1e-9:
            status,origin,cause="COMPLETED","clock",None
        if status!="RUNNING":
            assert i==len(packet_rows)-1 and events[-1]["state"]==status
            assert abs(events[-1]["time"]-t)<1e-10
            reason_ok,delta=compare_tree(s02_replay.deterministic(clean_diagnostics(cause)),
                                        s02_replay.deterministic(events[-1]["reason"]))
            assert reason_ok and delta<1e-10, (cause,events[-1]["reason"])
            break
    else:
        raise ValueError("Missing reconstructable terminal event")
    ok,err=compare_tree(clean_diagnostics(safety_events),[e for e in events if e["state"]=="ACTUAL_SAFETY_VIOLATION"])
    assert ok and err<1e-10
    assert len(packet_rows)==len(z["time_s"])
    return dict(verifier_version="N209_TERMINATION_EVENT_CHAIN_R2",first_trigger=status,cause=cause,
                time_s=t,step_index=i,origin=origin,public_decision=result["decision"],terminal_input_applied=False,
                terminal_integration_completed=False,prior_latch_time_s=latch_time,safety_events=safety_events)


def n209_decisions(z,cfg,source,model):
    expected=load(source/"control_states.json")
    tick=cfg["mission"]["servo_s"]
    by_tick={round(x["time"]/tick):x for x in expected}
    stride=round(cfg["mission"]["task_s"]/tick)
    ctrl=FeasibleController(cfg["prior"],cfg["mission"])
    torque_error,state_error=0.,0.
    results=[]
    with gzip.open(source/"packets.jsonl.gz","rt",encoding="utf-8") as f:
        packet_rows=[json.loads(line) for line in f]
    for i,row in enumerate(packet_rows):
        p=packet_from_dict(row["packet"])
        decision="CONTROL"
        latch=False
        try:
            tau,latch=ctrl.update(p,i%stride==0)
            torque_error=max(torque_error,float(max(abs(tau-row["torque"]))))
        except NoVerifiedControl as exc:
            decision=str(exc)
        assert decision==row["decision"] and latch==row["latch"],(i,decision)
        saved=by_tick.get(i)
        if saved is not None:
            actual=clean_diagnostics(dict(time=p.time,estimate=ctrl.estimate,raw_target=getattr(ctrl.reference,"raw",ctrl.estimate),
                 reference_target=ctrl.reference.estimate,reference=ctrl.latest_reference,gate=ctrl.last_gate,qref=ctrl.qref,
                 velocity=ctrl.vel,start_velocity=ctrl.start,s=ctrl.reference.progress/8,s_dot_filter=ctrl.reference.rate/8,
                 s_ddot_filter=ctrl.reference.accel/8,phase=ctrl.phase,pi_est=ctrl.estimator.pi,
                 pi_ctrl=ctrl.information_gate.model_pi))
            assert set(actual)==set(saved)
            ok,err=compare_tree(actual,saved)
            assert ok,(i,err)
            state_error=max(state_error,err)
        task=ctrl.tasks[-1] if ctrl.tasks and abs(ctrl.tasks[-1]["time"]-p.time)<1e-8 else None
        # Runner uses the returned phase on braking rejection and a separate
        # exception path for an unverified progress prediction.
        brake_abort=bool(ctrl.abort_reason and decision=="CONTROL")
        reason=ctrl.abort_reason
        if decision!="CONTROL" and ctrl.predictor is not None:
            reason=ctrl.predictor.log[-1]
        results.append(dict(decision=decision,latch=latch,brake_abort=brake_abort,reason=reason,
                    task_failed=bool(task and (not task["success"] or any(task["bound_conflicts"]))),
                    task=task,gate=dict(ctrl.last_gate)))
    assert max(torque_error,state_error)<1e-10
    term=n209_stop(z,cfg,packet_rows,results,load(source/"events.json"),model)
    return dict(status="PASS",torque_max_difference=torque_error,snapshot_max_difference=state_error,
                packets=len(results),termination=term,verification_scope="public packets only until separate truth-event reconstruction")


def decisions(name,dest,z,cfg):
    source=folder(name)
    with operation("decisions_"+name,"replay") as counter:
        from v6_mujoco.adaptive_capture.plant import TruthConfig
        model=plant_factory(name,counter)(TruthConfig(**cfg["truth_evaluation_only"]),cfg["dt"],cfg["mission"]["solver_tolerance"]).model
        if name==S02_CASE:
            done=load(source/"completion.json")
            if done["status"]=="IMPLEMENTATION_ERROR":
                result=s02_exception_prefix(cfg,source,done)
                write(dest/"decision_termination_replay.json",result)
                return result
            native=s02_replay.replay_one(name,"decision",S02Context())
            assert native["proposals_and_snapshots_match"] and native["max_intermediate_error"]<1e-10
            checked=validate(source/"raw")
            assert checked["passed"] and checked["completed_steps"]==len(z["time_s"])-1
            term=reconstruct(iter(records(source/"raw")),cfg,load(source/"tasks.json"),model,truth.safety,truth.capture)
            done=load(source/"completion.json")
            assert term["first_trigger"]==done["status"] and abs(term["time_s"]-done["end_time_s"])<1e-10
            term["verifier_version"]=VERSION
            result=dict(status="PASS",packets=native["packets"],snapshot_max_difference=native["max_intermediate_error"],
                        original_layer_mixed_status="PASS" if native["passed"] else "FAIL",termination=term,
                        raw_validation=checked)
        else:
            result=n209_decisions(z,cfg,source,model)
        write(dest/"decision_termination_replay.json",result)
    return result


def s02_exception_prefix(cfg,source,done):
    rows=list(records(source/"raw"))
    checked=validate(source/"raw")
    boundary,packet,original=rows[-3:]
    assert [r["kind"] for r in (boundary,packet,original)]==["step_completed","packet_received","exception"]
    assert boundary["time"]==packet["time"]==original["time"]==done["end_time_s"]
    assert original["reason"]==done["reason"] and packet["step"]==checked["completed_steps"]
    assert "system_capture\\contracts.py" in original["reason"] or "system_capture/contracts.py" in original["reason"]
    controller=S02Context().controller(cfg,replay=True)
    clock=ClockSpec(cfg["dt"],cfg["mission"]["servo_s"],cfg["mission"]["task_s"])
    snapshots=0
    delta=0.
    fresh=None
    for r in rows[1:-2]:
        if r["kind"]=="packet_received":
            p=decode(r["packet"])
            fresh=controller.update(p,clock.task_tick(p.t_control))
        elif r["kind"]=="proposal":
            ok,d=compare(plain(fresh),plain(decode(r["proposal"])))
            assert ok,(r["time"],d)
            ok,d2=compare(s02_replay.deterministic(snapshot(controller)),s02_replay.deterministic(r["snapshot"]))
            assert ok,(r["time"],d2)
            delta=max(delta,d,d2)
            snapshots+=1
    assert snapshots==checked["completed_steps"]
    p=decode(packet["packet"])
    try:
        unapplied=controller.update(p,clock.task_tick(p.t_control))
        replay_outcome=dict(status="NOT_REPRODUCED",returned_proposal=plain(unapplied))
    except Exception:
        error=traceback.format_exc()
        signature=original["reason"].splitlines()[-1]
        replay_outcome=dict(status="REPRODUCED" if error.splitlines()[-1]==signature else "DIFFERENT_EXCEPTION",exception=error)
    term=dict(verifier_version="S02_EXCEPTION_PREFIX_R2",time_s=original["time"],step_index=packet["step"],
              first_trigger="IMPLEMENTATION_ERROR",origin="S02 snapshot serialization",
              cause=original["reason"].splitlines()[-1],public_decision=None,
              last_completed_sequence=boundary["sequence"],packet_sequence=packet["sequence"],
              exception_sequence=original["sequence"],terminal_input_applied=False,terminal_integration_completed=False,
              recorded_chain="PASS",deterministic_exception_replay=replay_outcome)
    return dict(status="PASS" if replay_outcome["status"]=="REPRODUCED" else "PARTIAL",packets=snapshots+1,
                public_proposals_and_snapshots_prefix="PASS",original_terminal_reason_sha256=sha(source/"completion.json"),
                snapshot_max_difference=delta,termination=term,raw_validation=checked)


def window_detail(a,latch_time,events):
    t=a["time_s"]
    result=capture_summary(a,latch_time,events)
    values=capture_values(a,True)
    site=np.column_stack([np.linalg.norm(a["new_"+k],axis=1) for k in ("ep_W","eR_G","ev_W","ew_W")])
    legacy=capture_values(a)
    if latch_time is not None:
        ids,complete=window_indices(t,latch_time-.04,latch_time)
        assert complete and events
        result["status"]=result["physical_pad_face"]["status"]
        result["pre_activation_endpoint_source"]="独立执行器重放的同刻锁紧事件与原始状态"
        result["online_at_latch"]={k:a[k][ids[-1]] for k in ("online_gate_values_si","online_gate_margins_si","online_confirmation_start_s")}
        valid=np.abs(a["estimated_physical_geometry_values_si"][ids]-a["online_gate_values_si"][ids])
        result["online_norm_recomputation_max_error_si"]=valid.max(axis=0)
        np.testing.assert_allclose(valid,np.zeros_like(valid),atol=1e-12,rtol=0.)
    else:
        # Retain the best sampled comparison window within the actual capture
        # phase for diagnostic use. An unactivated endpoint has no qualification.
        p=np.flatnonzero(a["phase_code"]==3)
        windows=[slice(i-20,i+1) for i in p if i>=20 and np.all(a["phase_code"][i-20:i+1]==3)]
        if not windows:
            result["diagnostic_window"]="NOT_EVALUATED_NO_40MS_CAPTURE_PHASE"
            return result
        ids=np.arange(len(t))[min(windows,key=lambda w:np.max(values[w]/CAPTURE_LIMITS))]
        result["diagnostic_window_s"]=[t[ids[0]],t[ids[-1]]]
    for label,data in (("physical_pad_face",values),("bound_site",site),("legacy_interface",legacy)):
        peaks=data[ids].max(axis=0)
        summary=dict(max_40ms_si=peaks,worst_time_s=t[ids[np.argmax(data[ids],axis=0)]],
                     sample_count=len(ids),exceeds=peaks>CAPTURE_LIMITS)
        if latch_time is None:
            result[label]=dict(status="NOT_EVALUATED",diagnostic=summary)
        else:
            result[label]=dict(result.get(label,{}),**summary,status="PASS" if np.all(peaks<=CAPTURE_LIMITS) else "FAIL")
    return result


def loads(a,name,z,latch_time):
    t=a["time_s"]
    right=a["rho_load"]
    left=a.get("interval_end_rho_load",np.empty(0))
    peak_i=int(np.argmax(right))
    j=int(np.argmax(left)) if len(left) else None
    side="right"
    input_i=peak_i
    if j is not None and left[j]>right[peak_i]:
        side="left"
        peak_i=j+1
        input_i=j
        w=a["interval_end_wrench_G"][j]
        val=left[j]
    else:
        w=a["wrench_G"][peak_i]
        val=right[peak_i]
    loaded=np.flatnonzero(a["contact_count"]>0)
    first=float(t[loaded[0]]) if len(loaded) else None
    ratio=w/np.r_[np.full(3,50),np.full(3,2)]
    return dict(status="FAIL" if val>1. else "PASS",scope="actual prefix at the frozen target datum",
        rho=float(val),peak_time_s=t[peak_i],side=side,W_G_N_Nm=w,
        dominant_component=("Fx","Fy","Fz","Mx","My","Mz")[int(abs(ratio).argmax())],
        applied_control_nm=a["applied_ctrl_nm"][input_i],first_contact_s=first,
        first_contact_window=force_window(a,first,first+.02) if first is not None else {"status":"NOT_EVALUATED"},
        latch_window=force_window(a,latch_time-.01,latch_time+.01) if latch_time is not None else {"status":"NOT_EVALUATED"},
        terminal_held_input_rho=a["rho_load"][-1],runner_terminal_rho=z["load_fraction"][-1],
        runner_terminal_ctrl_nm=z["ctrl_nm"][-1],terminal_no_integration=True)


def summarize(name,dest,a,z,model,events,decision):
    run=load(folder(name)/"metrics.json")
    latch_time=events[0]["time_s"] if events else None
    load_result=loads(a,name,z,latch_time)
    window=window_detail(a,latch_time,events)
    post20={"status":"NOT_EVALUATED","coverage_s":max(0.,float(a["time_s"][-1]-latch_time)) if latch_time is not None else 0.}
    if latch_time is not None:
        delta=a["time_s"][-1]-latch_time
        post20=dict(relative_window(a,latch_time+18.,latch_time+20.),coverage_s=delta)
        ids=a["time_s"]>=latch_time-1e-9
        post20["actual_prefix_max_relative_v_mm_s"]=1000*np.max(np.linalg.norm(a["v_rel_B"][ids],axis=1))
        post20["actual_prefix_max_relative_w_deg_s"]=np.rad2deg(np.max(np.linalg.norm(a["w_rel_B"][ids],axis=1)))
        post20["actual_prefix_max_joint_velocity_rad_s"]=np.max(abs(a["joint_dq_rad_s"][ids]))
    state=verify()
    momenta={key:float(np.max(np.linalg.norm(a[key]-a[key][0],axis=1))) for key in ("P_W","H_C_W")}
    diag=dict(a,capture_ep_W=a["face_ep_W"],capture_eR_G=a["face_eR_G"])
    gate=safety_summary(diag,model)
    stop=decision["termination"]
    online_safety=run["actual_safety_violations"]
    transition=latch_neighbourhood(a,latch_time,events)
    ok=(window["status"]=="PASS" and load_result["status"]=="PASS" and gate["checked_safety_subset"]=="PASS"
        and post20["status"]=="PASS" and transition["status"]=="PASS" and run["status"]=="COMPLETED" and not online_safety)
    result=dict(run=name,status=run["status"],end_time_s=run["end_time_s"],actual_latch_time_s=latch_time,
        applied_steps=len(a["time_s"])-1,scope="R2 from original home initialization",physics_model_id=state["physics_model_id"],
        controller_id=state["id"],frame_contract_id=state["frame_contract_sha256"],verifier_version=stop["verifier_version"],
        actual_safety_events=online_safety,load=load_result,capture=window,post20=post20,termination=stop,
        transition=transition,independent_safety=gate,momentum_max_drift=momenta,energy=energy_summary(a),
        acceleration=phase_acceleration(a,latch_time,load_result["first_contact_s"]),
        independent_actuator_replay="PASS",public_decision_and_termination_replay=decision["status"],nominal_G1_6_all_pass=ok)
    write(dest/"qualification.json",result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name",choices=ORDER)
    name=parser.parse_args().name
    verify()
    source=folder(name)
    dest=OUT/"audited_runs"/name
    cfg=load(source/"config.json")
    assert cfg["mission"]["online_physical_interface"]
    z=load_trace(source/"trace.npz")
    dest.mkdir(parents=True,exist_ok=True)
    if (dest/"actuator_replay.json").exists():
        existing=load(dest/"actuator_replay.json")
        assert existing["status"]=="PASS" and sha(dest/"audit_trace.npz")==existing["audit_trace_sha256"]
        a=load_trace(dest/"audit_trace.npz")
        events=existing["activation_events"]
        from tools.g1_candidate_common import plant
        real=plant(cfg)
        model=CandidateObserver(real.model).model_contract(real.data)
    else:
        a,model,events=actuator(name,dest,z,cfg)
    decision=load(dest/"decision_termination_replay.json") if (dest/"decision_termination_replay.json").exists() else decisions(name,dest,z,cfg)
    result=summarize(name,dest,a,z,model,events,decision)
    print(dict(name=name,status=result["status"],capture=result["capture"]["status"],
               actual_peak_rho=result["load"]["rho"],after20=result["post20"]["status"],
               decision_replay=decision["status"]),flush=True)


if __name__=="__main__":
    main()
