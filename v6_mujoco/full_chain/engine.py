"""Same-model, from-home trials with separate public commands and physical stops."""

import traceback
from contextlib import ExitStack
from copy import copy

import mujoco
import numpy as np

from tools.g1_candidate_common import plant, integration_state
from tools.g1_index_compatibility import observe_with_bound_site
from tools.g1_online_truth import observe as safety_observe
from tools.g1_physics_audit import CandidateObserver
from v6_mujoco.adaptive_capture.contracts import PoseObservation, SensorPacket
from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.feasible_capture.controller_adapter import NoVerifiedControl
from v6_mujoco.geometry_capture import observer as geometry_observer
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.mission_audit.metrics import capture_summary, energy_summary, relative_window, safety_summary
from v6_mujoco.mission_audit.pipeline import event_check

from .book import BudgetExhausted, OUT, operation, sha, write
from .controller import FullChainController
from .journal import Journal
from .safety import SafetyCheck
from unittest.mock import patch


def packet_fields(packet):
    if len(packet.poses)>1:
        raise ValueError("registered sampled frontend delivered multiple poses in one servo tick")
    pose=packet.poses[0] if packet.poses else None
    # Missing observations are represented by a presence bit and NaNs only in
    # the raw record. The decoded public packet has no observation in that case.
    return dict(packet_base_pose=packet.base_pose,packet_base_velocity=packet.base_velocity,
        packet_joint_position=packet.joint_position,packet_joint_velocity=packet.joint_velocity,
        packet_actuator_torque=packet.actuator_torque,packet_wrench=packet.wrench_target_at_grasp_world,
        packet_contact=packet.contact,packet_has_pose=pose is not None,
        packet_pose_stamp=pose.stamp if pose else np.nan,packet_pose_p=pose.position if pose else np.full(3,np.nan),
        packet_pose_R=pose.rotation if pose else np.full((3,3),np.nan),
        packet_pose_cov=pose.covariance if pose else np.full((6,6),np.nan))


def decode_packet(trace,i):
    pose=(PoseObservation(float(trace["packet_pose_stamp"][i]),trace["packet_pose_p"][i].copy(),
                          trace["packet_pose_R"][i].copy(),trace["packet_pose_cov"][i].copy()),) if trace["packet_has_pose"][i] else ()
    return SensorPacket(float(trace["time_s"][i]),*[trace["packet_"+k][i].copy() for k in (
        "base_pose","base_velocity","joint_position","joint_velocity","actuator_torque","wrench")],
        bool(trace["packet_contact"][i]),pose)


def stop_event(physical, task_failed, proposal_invalid, latch, verified_contact, timed_out, finished):
    reason,detail=physical
    if reason:
        return reason,detail
    if proposal_invalid:
        return proposal_invalid,None
    if task_failed:
        return "HQP_FAILED",None
    if latch and not verified_contact:
        return "FALSE_CAPTURE","independent contact and physical 40 ms window"
    if timed_out:
        return "APPROACH_TIMEOUT",None
    if finished:
        return "COMPLETED",None
    return "RUNNING",None


def sample_state(observ,physical,app,packet,proposal,cmd_mask,latch,truth_ready):
    gate=app.last_gate
    return dict(**observ, **packet_fields(packet), integration_state=integration_state(physical.model,physical.data),
        stage=int(app.stage), proposed_tau_nm=proposal, has_proposal=cmd_mask, latch_request=latch,
        truth_capture_confirmation=truth_ready, confirmation_start_s=app.confirm_start if app.confirm_start is not None else np.nan,
        gate_values_si=np.asarray(gate.get("values",[np.nan]*4)),gate_margins_si=np.asarray(gate.get("margins",[np.nan]*4)),
        hold_q_reference_rad=app.hold_q if app.hold_q is not None else np.full(7,np.nan),
        target_estimate_valid=app.estimate.valid if app.estimate is not None else False,
        reference_joint_rad=app.qref, reference_joint_speed_rad_s=app.vel)


def check_proposal(real, app, command, latch, safety, initial):
    """Independently reject a command before changing live actuator or latch state."""
    preview = copy(real)
    preview.data = copy(real.data)
    preview.data.ctrl[:] = command
    if not latch:
        return safety.evaluate(preview.data, safety_observe(preview, app), initial)

    m = real.model
    pad_ids = pads(m)
    contact_type = m.geom_contype[pad_ids].copy()
    contact_affinity = m.geom_conaffinity[pad_ids].copy()
    try:
        preview.latch()
        return safety.evaluate(preview.data, safety_observe(preview, app), initial)
    finally:
        m.geom_contype[pad_ids] = contact_type
        m.geom_conaffinity[pad_ids] = contact_affinity


def analyze(a,event_list,status,cfg,contract):
    events=[e for e in event_list if e["type"]=="LATCH_APPLIED"]
    latch_time=events[0]["time_s"] if events else None
    cap=capture_summary(a,latch_time,events)
    executed=a["command_executed"]
    exec_count=int(np.count_nonzero(executed))
    held=[row for row in event_list if row["type"]=="HOLD_STARTED"]
    post=None
    if latch_time is not None:
        end=latch_time+cfg["mission"]["post_duration_s"]
        post=relative_window(a,end-2.,end,long=cfg["mission"]["post_duration_s"]==60.)
        if held and post["coverage_complete"]:
            use=(a["time_s"]>=end-2.-1e-9)&(a["time_s"]<=end+1e-9)
            q=a["joint_q_rad"][use]
            ref=np.asarray(held[0]["fixed_q_rad"])
            drift=float(np.max(abs(q-ref)))
            from v6_mujoco.mission_audit.common import G5
            suffix="60" if cfg["mission"]["post_duration_s"]==60. else "20"
            post["maximum_joint_deviation_from_fixed_HOLD_q_rad"]=drift
            post["checks"]["fixed_HOLD_joint_drift"]=drift<=G5[f"joint_drift_{suffix}_rad"]
            if not post["checks"]["fixed_HOLD_joint_drift"]:
                post["status"]="FAIL"
    phys=dict(a,capture_ep_W=a["face_ep_W"],capture_eR_G=a["face_eR_G"])
    interval_fields={key for key in a if key.startswith("interval_end_")}
    for key in interval_fields:
        if exec_count:
            phys[key]=a[key][executed]
        else:
            del phys[key]
    dt=cfg["dt"]
    acc=safety_summary(phys,contract)
    momentum={key:float(np.max(np.linalg.norm(a[key]-a[key][0],axis=1))) for key in ("P_W","H_C_W")}
    contact=np.flatnonzero(a["contact_count"]>0)
    strict = "joint_acceleration_design_rad_s2" in cfg["mission"]["full_chain"]
    if strict:
        acc["acceleration_scope"]="Independent sampled 4 rad/s² limit on both sides of each applied interval"
    safety_status=acc["status" if strict else "checked_safety_subset"]
    peak=int(np.argmax(a["rho_load"]))
    load_fraction,load_time,wrench=a["rho_load"][peak],a["time_s"][peak],a["wrench_G"][peak]
    if "interval_end_rho_load" in phys:
        end_peak=int(np.argmax(phys["interval_end_rho_load"]))
        if phys["interval_end_rho_load"][end_peak]>load_fraction:
            load_fraction=phys["interval_end_rho_load"][end_peak]
            load_time=phys["interval_end_time_s"][end_peak]
            wrench=phys["interval_end_wrench_G"][end_peak]
    qualify=(status=="COMPLETED" and cap.get("physical_pad_face",{}).get("status")=="PASS" and
        post is not None and post["status"]=="PASS" and load_fraction<=1 and
        safety_status=="PASS" and bool(held))
    return dict(status=status,qualified=qualify,end_time_s=float(a["time_s"][-1]),
        plant_steps=exec_count,first_contact_s=float(a["time_s"][contact[0]]) if len(contact) else None,
        latch_time_s=latch_time,capture=cap,post=post,load_fraction_peak=load_fraction,
        load_peak_time_s=float(load_time),load_peak_wrench_G=wrench,
        safety=acc,momentum_maximum_drift=momentum,dt=dt,stages=event_list,
        energy=energy_summary(phys) if exec_count==len(a["time_s"])-1 else None)


def trial(name,cfg,controller_factory=FullChainController):
    dest=OUT/"runs"/name
    mission=cfg["mission"]
    dt=cfg["dt"]
    with operation(name,"formal") as counter, ExitStack() as stack:
        dest.mkdir(parents=True,exist_ok=False)
        write(dest/"config.json",cfg)
        stack.enter_context(patch.object(geometry_observer,"inherited_observe",observe_with_bound_site))
        real=plant(cfg)
        m,d=real.model,real.data
        counter["model"]=m
        app=controller_factory(cfg["prior"],mission)
        front=SensorFrontend(cfg["sensors"])
        observ=CandidateObserver(m)
        strict="joint_acceleration_design_rad_s2" in mission["full_chain"]
        safety=SafetyCheck(m,enforce_joint_acceleration=strict)
        pad_row=next(i for i,p in enumerate(observ.pairs) if p.name==safety.pair.name)
        clock=ConfirmationWindow(dt,mission["capture_confirmation_s"])
        journal=Journal(dest/"raw")
        initial=safety_observe(real,app)
        contract=observ.model_contract(d)
        stride=round(mission["task_s"]/dt)
        H0=None
        stop="RUNNING"
        detail=None
        events=[]
        stage=None
        physical_latch=None
        try:
            for i in range(round((mission["approach_deadline_s"]+mission["post_duration_s"])/dt)+1):
                t=float(d.time)
                packet=front.sample(m,d)
                tau=np.full(m.nu,np.nan)
                request=False
                issued=True
                reason=None
                try:
                    tau,request=app.update(packet,i%stride==0)
                except NoVerifiedControl as ex:
                    issued=False
                    reason=str(ex)
                obs=safety_observe(real,app)
                true_ready=clock.update(t,bool(np.all(obs["physical_capture_values_si"]<=CAPTURE_LIMITS) and packet.contact))
                task=app.tasks[-1] if app.tasks and abs(app.tasks[-1]["time"]-t)<1e-9 else None
                task_failed=bool(task and (not task["success"] or any(task["bound_conflicts"])))
                probe,native,certified=safety.evaluate(d,obs,initial)
                if issued and (not np.all(np.isfinite(tau)) or np.any(abs(tau)>app.spec.torque_limits_nm+1e-8)):
                    reason="INVALID_ACTUATOR_PROPOSAL"
                stop,detail=stop_event(probe,task_failed,reason,request,true_ready,
                    physical_latch is None and t>=mission["approach_deadline_s"]-1e-9,
                    physical_latch is not None and t-physical_latch>=mission["post_duration_s"]-1e-9)
                outgoing=stop=="RUNNING"
                if stage!=app.stage:
                    stage=app.stage
                    events.append(dict(type="STAGE",stage=stage.name,time_s=t))
                    if app.hold_q is not None:
                        events.append(dict(type="HOLD_STARTED",time_s=t,fixed_q_rad=app.hold_q))
                if outgoing:
                    proposal_safety,proposal_native,proposal_certified=check_proposal(real,app,tau,request,safety,initial)
                    if proposal_safety[0]:
                        stop,detail=proposal_safety
                        outgoing=False
                    else:
                        if request:
                            event=event_check(real,observ,ctrl=tau)
                            event["type"]="LATCH_APPLIED"
                            events.append(event)
                            physical_latch=t
                        d.ctrl[:]=tau
                        native,certified=proposal_native,proposal_certified
                physical=observ.observe(d,H0)
                if np.isfinite(certified):
                    physical["collision_distances_m"][pad_row]=certified
                    physical["collision_margins_m"][pad_row]=certified-observ.pair_limits[pad_row]
                if H0 is None:
                    H0=physical["H_C_W"].copy()
                row=sample_state(physical,real,app,packet,tau,issued,request,true_ready)
                row["pad_shell_distance_native_m"]=native
                row["pad_shell_distance_certified_m"]=certified
                if outgoing:
                    real.step(tau)
                row.update({"interval_end_"+key:value for key,value in observ.dynamics(d,d.ctrl).items()})
                row["command_executed"]=outgoing
                journal.append(row)
                if i%500==0 or stop!="RUNNING":
                    print(dict(t=round(t,3),stage=app.stage.name,rho=round(physical["rho_load"],6),status=stop),flush=True)
                if stop!="RUNNING":
                    break
            real.assert_frozen()
        except BudgetExhausted as exc:
            stop,detail="INCOMPLETE_BUDGET",str(exc)
        except Exception:
            stop,detail="IMPLEMENTATION_ERROR",traceback.format_exc()
        a=journal.close()
        write(dest/"stop.json",dict(status=stop,reason=detail,time_s=float(d.time),events=events))
        write(dest/"tasks.json",app.tasks)
        write(dest/"progress_predictions.json",app.predictor.log)
        write(dest/"brake_predictions.json",app.governor.log)
        if not a:
            raise RuntimeError(detail or stop)
        result=analyze(a,events,stop,cfg,contract)
        result["reason"]=detail
        result["raw_index_sha256"]=sha(dest/"raw/index.json")
        write(dest/"qualification.json",result)
        if stop=="IMPLEMENTATION_ERROR":
            raise RuntimeError(detail)
    return result
