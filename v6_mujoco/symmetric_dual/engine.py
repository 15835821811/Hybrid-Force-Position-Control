"""Run the complete symmetric cube scene from its registered initial state."""

import traceback

import mujoco
import numpy as np

from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.dual_chain.dynamics import interfaces, port_loads
from v6_mujoco.dual_chain.engine import Truth, preview_latch
from v6_mujoco.full_chain.journal import Journal
from v6_mujoco.mission_audit.physics import constraint_jacobian

from .book import CUBE_OUT, OUT, RESERVE, ROOT, git, load, operation, sha, write
from .contract import (ACTUAL_LOAD,CAPTURE_LIMITS,CONFIRMATION,LOAD_POSITION_LIMIT,LOAD_ROTATION_LIMIT,
                       TIMESTEP,WINDOWS)
from .evaluate import evaluate
from .home_layout import HOME_OUT, HOME_SCENE, open_at_home
from .model import SCENE, Plant
from .policy import Decision, Phase, Policy
from .sensing import Frontend


def load_frozen_scene():
    manifest = load(CUBE_OUT/"model_manifest.json")
    assert sha(SCENE)==manifest["model_id"]
    for path, expected in manifest["mirrored_mesh_sha256"].items():
        assert sha(ROOT/"assets/meshes"/path)==expected
    return SCENE.read_bytes().decode("utf-8"),manifest


def powers(m,d):
    constraint = (constraint_jacobian(m,d)@d.qvel)*d.efc_force
    weld = d.efc_type==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    return np.array([d.qfrc_actuator@d.qvel,d.qfrc_passive@d.qvel,constraint[weld].sum(),constraint[~weld].sum()])


def safety(observer, d, ports, loads, clearance, pads, energy, initial):
    reason = observer.safety(d,loads,clearance,pads,energy,initial)
    active = d.eq_active[observer.plant.welds].astype(bool)
    if reason is None and any(active[i] and (np.linalg.norm(port.p_error)>LOAD_POSITION_LIMIT
                             or np.linalg.norm(port.r_error)>LOAD_ROTATION_LIMIT) for i,port in enumerate(ports)):
        return "CLOSED_PORT_POSE_LIMIT"
    return reason


def run(name,cfg,*,development=True,run_output=CUBE_OUT,ledger_output=OUT,registration=None,
        minimum_end_s=0.,positive_confirmation=False,extra_record=None,scene_transform=None):
    xml,manifest = load_frozen_scene()
    if "home_layout_sha256" in cfg:
        layout = HOME_OUT/"layout.json"
        assert sha(layout)==cfg["home_layout_sha256"] and sha(HOME_SCENE)==load(layout)["model_id"]
        xml = HOME_SCENE.read_bytes().decode("utf-8")
        if scene_transform is not None:
            xml = scene_transform(xml)
        plant = open_at_home(xml, cfg["target_linear_velocity_W_m_s"], cfg["target_omega_body_rad_s"])
        home = plant.data.qpos[plant.qj[:7]].copy()
    else:
        home = manifest["left_start_joints_rad"]
        if scene_transform is not None:
            xml = scene_transform(xml)
        plant = Plant(xml,home,cfg["target_omega_body_rad_s"],linear_velocity_W=cfg.get("target_linear_velocity_W_m_s"))
    m,d = plant.model,plant.data
    assert m.opt.timestep==TIMESTEP
    policy = Policy(xml,home,cfg)
    frontend = Frontend(cfg["sensors"],public=cfg["sensing"]=="public")
    observe = Truth(plant)
    initial = observe.observe(d,split_momentum=True)
    clocks = [ConfirmationWindow(m.opt.timestep,CONFIRMATION) for _ in range(2)]
    folder = run_output/"runs"/name
    stage_codes = {phase.name:int(phase) for phase in Phase}
    assert not folder.exists()

    reserved_trials = (4 if cfg.get("motion_case")=="spatial" else RESERVE["formal_attempts"]) if development else 0
    reserved_steps = RESERVE["integration_steps"] if development else 0
    with operation(name,"formal",reserved_trials=reserved_trials,reserved_steps=reserved_steps,
                   output=ledger_output,registration=registration):
        folder.mkdir(parents=True)
        (folder/"model.xml").write_bytes(xml.encode("utf-8"))
        write(folder/"config.json",dict(**cfg,model_id=plant.model_id,source_git=git(ROOT,"rev-parse","HEAD"),
            dt_s=m.opt.timestep,home_left_joints_rad=home,clearance_pair_names=[p.name for p in plant.collision_pairs],
            phase_codes=stage_codes,mujoco_version=mujoco.__version__))
        journal = Journal(folder/"raw",chunk_size=512)
        latches,refusals = [],[]
        both_since = None
        status = "RUNNING"
        error = None
        try:
            while status=="RUNNING":
                mujoco.mj_forward(m,d)
                time = float(d.time)
                before = interfaces(plant,d)
                loads_left = port_loads(plant,d,before)
                energy = observe.observe(d,split_momentum=True)
                clearance = plant.clearance(d)
                gaps = observe.gaps(d,before)
                capture = np.array([p.values() for p in before])
                power_left = powers(m,d)
                acceleration_left = d.qacc[plant.vj].copy()
                packet = frontend.sample(plant,loads_left)
                actual_ready = [clock.update(time,bool(loads_left["contacts"][i] and loads_left["normal_N"][i]<=2.
                    and (not positive_confirmation or loads_left["normal_N"][i]>0.)
                    and loads_left["rho"][i]<=ACTUAL_LOAD and np.all(capture[i]<=CAPTURE_LIMITS)))
                    for i,clock in enumerate(clocks)]
                reason = safety(observe,d,before,loads_left,clearance,gaps,energy,initial)
                completed = (both_since is not None and time>=minimum_end_s-1e-9
                             and time-both_since >= WINDOWS[cfg["window"]][1]-1e-9)
                deadline = both_since is None and time>=cfg["capture_deadline_s"]-1e-9
                decided = False
                decision = Decision(policy.last_phase)
                if reason:
                    status = reason
                elif completed or deadline:
                    status = "COMPLETED" if completed else "CAPTURE_TIMEOUT"
                else:
                    decided = True
                    decision = policy.decide(packet)
                    if decision.reason:
                        status = decision.reason

                applied = -1
                stage = decision.phase
                if decision.request>=0:
                    port = decision.request
                    if decision.approved<0:
                        refusals.append(dict(time_s=time,port=port,reason="PREDICTED",prediction=decision.proof))
                    elif not actual_ready[port]:
                        refusals.append(dict(time_s=time,port=port,reason="UNCONFIRMED_ACTUAL_CONTACT",errors=capture[port]))
                        status = "UNCONFIRMED_ACTUAL_CONTACT"
                    else:
                        enabled,proof = preview_latch(plant,d,port,decision.command,project=False,rho_limit=ACTUAL_LOAD)
                        if enabled is None:
                            status = "ACTUAL_LATCH_SAFETY_REFUSED"
                            refusals.append(dict(time_s=time,port=port,reason=status,actual=proof))
                        else:
                            plant.latch(port)
                            applied = port
                            latches.append(dict(time_s=time,port=port,predicted=decision.proof,actual=proof,
                                confirmation_start_s=policy.app.confirmation[port].start,
                                actual_confirmation_start_s=clocks[port].start))
                            stage = Phase.FIRST_LATCH
                            if len(latches)==2:
                                both_since,stage = time,Phase.DUAL_LATCH
                            print(f"t={time:.3f} {stage.name} port={port}",flush=True)

                loads_right = loads_left
                power_right = power_left
                second_forward = status=="RUNNING"
                if second_forward:
                    d.ctrl[:] = decision.command
                    mujoco.mj_forward(m,d)
                    right = interfaces(plant,d)
                    loads_right = port_loads(plant,d,right)
                    power_right = powers(m,d)
                    reason = safety(observe,d,right,loads_right,clearance,gaps,energy,initial)
                    if reason:
                        status = reason

                outgoing = status=="RUNNING"
                row = dict(time_s=time,qpos=d.qpos,qvel=d.qvel,ctrl_nm=d.ctrl,
                    proposed_ctrl_nm=np.full(m.nu,np.nan) if decision.command is None else decision.command,
                    actuator_torque_nm=d.actuator_force,qacc_left_rad_s2=acceleration_left,joint_ddq_rad_s2=d.qacc[plant.vj],
                    joint_q_rad=d.qpos[plant.qj],joint_dq_rad_s=d.qvel[plant.vj],
                    eq_active=d.eq_active,precontact=loads_left["contacts"],contact_normal_N=loads_left["normal_N"],
                    contact_penetration_m=loads_left["penetration_m"],rho_left=loads_left["rho"],rho_ports=loads_right["rho"],
                    rho_load=max(loads_right["rho"]),load_local=loads_right["wrench_local"],
                    internal_wrench_W=loads_right["internal_wrench_W"],grasp=loads_right["grasp"],
                    clearance_m=clearance,clearance_margin_m=clearance-observe.minimum_clearance,pad_shell_gap_m=gaps,
                    capture_si=capture,observed_capture_si=policy.measured_capture,observation_margin_si=policy.capture_margins,
                    actual_confirmation_ready=actual_ready,power_left_W=power_left,power_right_W=power_right,
                    phase=int(stage),policy_phase=int(decision.phase),control_decided=decided,command_executed=outgoing,
                    second_forward=second_forward,latch_requested=decision.request,latch_approved=decision.approved,latch_applied=applied,
                    target_orientation_W=d.xmat[plant.target].reshape(3,3),arm_shape_angle_actual_rad=policy.app.arm_angles.observe(d),
                    fixed_reference_active=policy.reference is not None,
                    fixed_reference_W=np.full((3,3),np.nan) if policy.reference is None else policy.reference,
                    **packet.record(),**policy.prediction.estimate_record(),**energy)
                if extra_record is not None:
                    row.update(extra_record(policy, plant, loads_left, decided))
                journal.append(row)
                if round(time/m.opt.timestep)%1000==0 or not outgoing:
                    print(f"t={time:.3f}, {stage.name}, rho={max(loads_right['rho']):.5f}, {status}",flush=True)
                if outgoing:
                    plant.step(decision.command)
        except Exception:
            error = traceback.format_exc()
            status = "IMPLEMENTATION_ERROR"
            raise
        finally:
            write(folder/"stop.json",dict(status=status,detail=error,time_s=float(d.time),latches=latches))
            write(folder/"refused_latches.json",refusals)
            trace = journal.close()
        assessment = evaluate(trace,status,latches,cfg,policy.reference,policy.reference_time,policy.app.q_hold)
        write(folder/"qualification.json",dict(**assessment,raw_index_sha256=sha(folder/"raw/index.json")))
    return assessment
