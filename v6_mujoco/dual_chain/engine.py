"""Continuous from-initial-state dual capture, independent stops, and raw evidence."""

from copy import copy
import traceback

import mujoco
import numpy as np

from v6_mujoco.collision import CollisionPair, signed_distance
from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.full_chain.journal import Journal
from v6_mujoco.full_chain.safety import cylinder_front_interval
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS, G5
from v6_mujoco.mission_audit.physics import body_decomposition, point_jacobian, relative_motion
from v6_mujoco.mission_audit.metrics import relative_window

from .allocation import WORLD_RATE_LIMIT, allocate
from .book import OUT, ROOT, git, operation, sha, write
from .control import DualController, bounded_acceleration
from .dynamics import closed_response, interfaces, mass_matrix, port_loads
from .measurement import DualFrontend, PublicPrediction
from .model import DualPlant, id_of, symmetric_xml


class Truth:
    def __init__(self, plant, wheel_limit=None):
        m = plant.model
        self.plant = plant
        self.wheel_limit = wheel_limit
        self.bodies = np.array([i for i in range(1,m.nbody) if m.body_mass[i]>0 and
                                m.body_rootid[i] in (plant.base,plant.target)], dtype=int)
        self.groups = np.array([0 if i==plant.base else 3 if i==plant.target
                                else 1 if m.body(i).name.startswith("left_")
                                else 2 if m.body(i).name.startswith("right_") else 4 for i in self.bodies])
        shell = id_of(m,"GEOM","tumbling_target_geom")
        self.pad_pairs = [CollisionPair(f"pad_shell_{i}",k,shell,"pad_shell") for i,k in enumerate(plant.pads)]
        self.minimum_clearance = np.array([.001 if p.category=="target" else .04 for p in plant.collision_pairs])

    def observe(self, d, *, split_momentum=False):
        plant,m = self.plant,self.plant.model
        ids = self.bodies
        masses = m.body_mass[ids]
        V = np.array([point_jacobian(m,d,int(i),d.xipos[i])@d.qvel for i in ids])
        R = d.ximat[ids].reshape(-1,3,3)
        I = np.einsum("nij,nj,nkj->nik",R,m.body_inertia[ids],R)
        armature = float(.5*np.sum(m.dof_armature*d.qvel**2))
        energy = body_decomposition(masses,d.xipos[ids],V[:,:3],V[:,3:],I,armature)
        spin = np.einsum("nij,nj->ni",I,V[:,3:])
        orbital_velocity = V[:,:3]
        groups = 5
        components = {}
        if split_momentum:
            assert np.all(self.groups<4)
            groups = 4
            orbital_velocity = orbital_velocity-energy["P_W"]/energy["mass_kg"]
        orbital = np.cross(d.xipos[ids]-energy["center_W"],masses[:,None]*orbital_velocity)
        grouped = np.array([(spin+orbital)[self.groups==i].sum(axis=0) for i in range(groups)])
        if split_momentum:
            components = dict(H_group_spin_W=np.array([spin[self.groups==i].sum(axis=0) for i in range(groups)]),
                              H_group_orbital_C_W=np.array([orbital[self.groups==i].sum(axis=0) for i in range(groups)]))
        assert np.max(abs(grouped.sum(axis=0)-energy["H_C_W"]))<1e-10
        base,target = plant.base,plant.target
        pB, pT = d.xpos[base],d.xipos[target]
        vB = point_jacobian(m,d,base,pB)@d.qvel
        vT = point_jacobian(m,d,target,pT)@d.qvel
        rel = relative_motion(pB,d.xmat[base].reshape(3,3),vB[:3],vB[3:],
                              pT,d.xmat[target].reshape(3,3),vT[:3],vT[3:])
        omega = energy["omega_locked_W"]
        return dict(**energy,**rel,**components,H_group_C_W=grouped,twist_B_W=vB,twist_T_W=vT,
                    corotation_B_residual_W=vB[3:]-omega,corotation_T_residual_W=vT[3:]-omega)

    def gaps(self, d, observations):
        m = self.plant.model
        gap = []
        for pair, observation in zip(self.pad_pairs, observations):
            certificate = cylinder_front_interval(m,d,pair,-observation.target_R[:,2])
            gap.append(signed_distance(m,d,pair) if certificate is None else certificate[0])
        return np.array(gap)

    def safety(self, d, load, clearances, pads, energy, initial):
        plant = self.plant
        if not all(np.all(np.isfinite(value)) for value in (d.qpos,d.qvel,d.qacc,d.ctrl,load["rho"],clearances,pads)):
            return "NONFINITE"
        if np.any(d.qfrc_applied) or np.any(d.xfrc_applied) or any(w.number for w in d.warning):
            return "EXTERNAL_FORCE_OR_SOLVER_WARNING"
        if np.any(abs(d.qacc[plant.vj])>4.+1e-8):
            return "JOINT_ACCELERATION_LIMIT"
        q = d.qpos[plant.qj]
        if (np.any(q<plant.range[:,0]-1e-8) or np.any(q>plant.range[:,1]+1e-8)
                or np.any(abs(d.qvel[plant.vj])>plant.speed+1e-8)
                or np.any(abs(d.actuator_force)>plant.torque+1e-8)):
            return "JOINT_OR_ACTUATOR_LIMIT"
        margins = clearances-self.minimum_clearance
        if np.min(margins)<-1e-9:
            return "UNINTENDED_CLEARANCE:"+plant.collision_pairs[int(np.argmin(margins))].name
        if (np.min(pads)<-.002-1e-9 or np.max(load["penetration_m"])>.002 or load["unintended_contact_count"]):
            return "CONTACT_GEOMETRY_FAILURE"
        if np.max(load["rho"])>1. or np.max(load["individual_contact_force_N"])>20.:
            return "INTERFACE_LOAD_LIMIT"
        if self.wheel_limit is not None and np.any(abs(d.qvel[plant.wj])>self.wheel_limit+1e-8):
            return "WHEEL_SPEED_LIMIT"
        for key, bound in (("P_W",1e-4),("H_C_W",1e-5)):
            if np.linalg.norm(energy[key]-initial[key])>bound:
                return key+"_DRIFT_LIMIT"
        return None


def preview_latch(plant, data, port, nominal, *, project=True, rho_limit=.8):
    """One-state wrench and acceleration prediction before activating the port."""
    d,m = copy(data),plant.model
    pad = plant.pads[port]
    masks = int(m.geom_contype[pad]),int(m.geom_conaffinity[pad])
    try:
        d.eq_active[plant.welds[port]] = True
        m.geom_contype[pad] = m.geom_conaffinity[pad] = 0
        d.ctrl[:] = nominal
        mujoco.mj_forward(m,d)
        command = nominal
        if project:
            A,*_ = closed_response(plant,d,mass_matrix(m,d))
            command = bounded_acceleration(plant,d,A,nominal)
        if command is None:
            return None, dict(reason="ACCELERATION_UNREACHABLE")
        d.ctrl[:] = command
        mujoco.mj_forward(m,d)
        load = port_loads(plant,d,interfaces(plant,d))
        peak = float(np.max(abs(d.qacc[plant.vj])))
        safe = np.max(load["rho"])<=rho_limit and peak<=4.
        report = dict(reason=None if safe else "PREDICTED_ACTIVATION_LOAD_OR_ACCELERATION", rho=load["rho"],
                      maximum_acceleration_rad_s2=peak)
        return (command if safe else None),report
    finally:
        m.geom_contype[pad],m.geom_conaffinity[pad] = masks


def absolute_result(trace, since, final_status, cfg):
    t = trace["time_s"]
    target = np.linalg.norm(trace["twist_T_W"][:,3:],axis=1)
    base = np.linalg.norm(trace["twist_B_W"][:,3:],axis=1)
    eligible = (t>=since-1e-9)&(target<=WORLD_RATE_LIMIT)
    wheels = cfg["mode"]=="wheels"
    if wheels:
        eligible &= (base<=WORLD_RATE_LIMIT)&(np.max(abs(trace["joint_dq_rad_s"]),axis=1)<=G5["joint_speed_rad_s"])
    ids = np.flatnonzero(eligible)
    intervals = np.split(ids,np.flatnonzero(np.diff(ids)>1)+1) if len(ids) else []
    dwell = max((float(t[i[-1]]-t[i[0]]) for i in intervals),default=0.)
    hold = (t>=t[-1]-2.-1e-9)
    H = trace["H_C_W"][0]
    storage = trace["H_group_C_W"][-1,4]
    evidence = dict(absolute_control_start_s=since,world_angular_limit_rad_s=WORLD_RATE_LIMIT,
                    minimum_required_dwell_s=10.,maximum_continuous_dwell_s=dwell,
                    target_omega_norm_start_rad_s=float(target[np.searchsorted(t,since-1e-9)]),
                    target_omega_norm_last_2s_rad_s=float(np.max(target[hold])),
                    base_omega_norm_last_2s_rad_s=float(np.max(base[hold])),
                    H_C_W_initial=H,H_C_W_final=trace["H_C_W"][-1],
                    H_groups_final_W=trace["H_group_C_W"][-1],
                    terminal_world_rate_pass=bool(eligible[-1]))
    if wheels:
        evidence.update(maximum_wheel_speed_rad_s=np.max(abs(trace["base_wheels_rad_s"]),axis=0),
                        H_wheels_C_W_final=storage,storage_projection_fraction=float(storage@H/(H@H)),
                        wheel_speed_limit_rad_s=cfg["wheel_speed_limit_rad_s"])
    evidence["status"] = "PASS" if final_status=="COMPLETED" and eligible[-1] and dwell>=10. else "FAIL"
    return evidence


def evaluate(trace, status, latches, cfg, hold, absolute_since):
    t = trace["time_s"]
    window = None
    if len(latches)==2:
        end = latches[-1]["time_s"]+cfg["post_s"] if absolute_since is None else absolute_since
        window = relative_window(trace,end-2.,end,long=absolute_since is None and cfg["post_s"]==60.)
    capture = []
    for item in latches:
        s, port = item["time_s"], item["port"]
        keep = (t>=s-.04-1e-9)&(t<=s+1e-9)
        contacts = trace["precontact"][keep,port]
        capture.append(dict(port=port,window_s=[s-.04,s],samples=int(keep.sum()),
            contact_at_all_samples=bool(np.all(contacts)),maximum_values_si=np.max(trace["capture_si"][keep,port],axis=0),
            state_continuity=True))
    momentum = {key:float(np.max(np.linalg.norm(trace[key]-trace[key][0],axis=1))) for key in ("P_W","H_C_W")}
    fixed_q_deviation = None
    if window and window["coverage_complete"] and hold is not None:
        start,end = window["window_s"]
        use = (t>=start-1e-9)&(t<=end+1e-9)
        fixed_q_deviation = float(np.max(abs(trace["joint_q_rad"][use]-hold)))
    qualified = (status=="COMPLETED" and all(x["contact_at_all_samples"] and x["samples"]==21 and
                 np.all(x["maximum_values_si"]<=CAPTURE_LIMITS) for x in capture)
                 and len(capture)==2 and window["status"]=="PASS"
                 and fixed_q_deviation is not None and fixed_q_deviation<=np.deg2rad(.1))
    absolute = None if absolute_since is None else absolute_result(trace,absolute_since,status,cfg)
    qualified_absolute = bool(qualified and absolute and absolute["status"]=="PASS")
    if qualified_absolute and cfg["mode"]=="wheels":
        final_relative = relative_window(trace,t[-1]-2.,t[-1],long=cfg["post_s"]==60.)
        absolute["final_relative"] = final_relative
        qualified_absolute = final_relative["status"]=="PASS"
    return dict(status=status,qualified=qualified,end_time_s=float(t[-1]),latches=latches,capture=capture,
                post=window,physical_steps=int(np.count_nonzero(trace["command_executed"])),
                maximum_rho_by_port=np.max(trace["rho_ports"],axis=0),
                maximum_acceleration_rad_s2=float(max(np.max(abs(trace["joint_ddq_rad_s2"])),
                                                     np.max(abs(trace["qacc_left_rad_s2"])))),
                momentum_drift=momentum,fixed_hold_deviation_rad=fixed_q_deviation,
                absolute=absolute,qualified_absolute=qualified_absolute)


def run(name,cfg):
    folder = OUT/"runs"/name
    with operation(name,"formal"):
        folder.mkdir(parents=True,exist_ok=False)
        xml = symmetric_xml(cfg["gap_m"],wheel_inertia=cfg.get("wheel_inertia_kg_m2"),wheel_mass=cfg.get("wheel_mass_kg"))
        plant = DualPlant(xml,cfg["target_omega_body_rad_s"])
        m,d = plant.model,plant.data
        public = cfg.get("sensing_mode") == "public"
        frontend=DualFrontend(cfg["sensors"]) if public else None
        prediction=PublicPrediction(xml,cfg["estimator"]) if public else None
        control_plant=prediction.model if public else plant
        control_truth=Truth(control_plant) if public else None
        (folder/"model.xml").write_bytes(xml.encode("utf-8"))
        write(folder/"config.json",dict(**cfg,model_id=plant.model_id,source_git=git(ROOT,"rev-parse","HEAD"),
             dt=m.opt.timestep,sensing="TIMESTAMPED_PUBLIC_EKF" if public else "IDEAL_PUBLIC_DEVELOPMENT",mass_kg=m.body_mass,
             actuator_dofs=plant.vdrive,clearance_pairs=[p.name for p in plant.collision_pairs]))
        app = DualController(control_plant,cfg["gap_m"],shape_enabled=cfg["shape_enabled"],
                             force_enabled=cfg.get("force_enabled",True),shape_coordinate=cfg.get("shape_coordinate","posture"))
        truth_window = [ConfirmationWindow(m.opt.timestep,.04) for _ in range(2)]
        wheel_limit = cfg.get("wheel_speed_limit_rad_s")
        check = Truth(plant,wheel_limit)
        journal = Journal(folder/"raw")
        initial = check.observe(d)
        latches, refusals = [], []
        both_since = None
        absolute_since = None
        absolute_position_B = None
        status = "RUNNING"
        error = None
        try:
            while status=="RUNNING":
                mujoco.mj_forward(m,d)
                before = interfaces(plant,d)
                loads = port_loads(plant,d,before)
                energy = check.observe(d)
                clearance = plant.clearance(d)
                gaps = check.gaps(d,before)
                capture = np.array([p.values() for p in before])
                contacts = loads["contacts"]
                left_acceleration = d.qacc[plant.vj].copy()
                truth_ready=[clock.update(d.time, bool(contacts[i] and np.all(capture[i]<=CAPTURE_LIMITS)))
                             for i,clock in enumerate(truth_window)]
                packet=None
                control=(d,before,loads)
                control_energy=energy
                margins=None
                if public:
                    packet=frontend.sample(plant)
                    control=prediction.update(packet)
                    if control is not None:
                        control_energy=control_truth.observe(control[0])
                        margins=prediction.bounds(control[1])
                reason = check.safety(d,loads,clearance,gaps,energy,initial)
                active = d.eq_active[plant.welds].astype(bool)
                if reason is None and np.any((capture[active,0]>.0005)|(capture[active,1]>np.deg2rad(.1))):
                    reason = "CLOSED_PORT_POSE_LIMIT"
                if (cfg["mode"]!="relative" and both_since is not None and absolute_since is None and
                        control is not None and app.q_hold is not None and
                        d.time-both_since>=cfg["relative_before_absolute_s"]-1e-9):
                    absolute_since = float(d.time)
                    if wheel_limit is not None and cfg.get("wheel_hold_translation",False):
                        absolute_position_B = control_energy["T_BT"][:3,3].copy()
                    print(f"t={d.time:.3f} absolute control with {m.nu} internal actuators",flush=True)
                finish_base = both_since if cfg["mode"]=="relative" else absolute_since
                finished = finish_base is not None and d.time-finish_base>=cfg["post_s"]-1e-9
                timed_out = both_since is None and d.time>=cfg["capture_deadline_s"]-1e-9
                no_absolute = (cfg["mode"]!="relative" and both_since is not None and absolute_since is None and
                               d.time-both_since>=20.-1e-9)
                command = None
                if reason:
                    status = reason
                elif finished or timed_out:
                    status = "COMPLETED" if finished else "CAPTURE_TIMEOUT"
                elif no_absolute:
                    status = "ABSOLUTE_ADMISSION_TIMEOUT"
                elif control is None:
                    if d.time>.030:
                        status="ESTIMATE_UNRELIABLE"
                    else:
                        command=np.zeros(m.nu)
                else:
                    observed,observed_ports,observed_loads=control
                    M = mass_matrix(control_plant.model,observed)
                    response = closed_response(control_plant,observed,M)
                    if absolute_since is None:
                        command = app.command(copy(observed),observed_ports,observed_loads,M,response[0],control_energy,both_since)
                    else:
                        command = allocate(control_plant,observed,observed_ports,observed_loads,response,app.q_hold,wheel_limit,absolute_position_B)
                    if command is None:
                        status = "PREDICTED_ACCELERATION_INFEASIBLE"
                if status=="RUNNING":
                    request = None if control is None else app.nominal_weld_request(*control,margins=margins)
                    if request is not None:
                        candidate, proof = preview_latch(control_plant,control[0],request,command)
                        if candidate is None:
                            refusals.append(dict(time_s=float(d.time),port=request,**proof))
                        elif not truth_ready[request]:
                            status = "UNCONFIRMED_ACTUAL_CONTACT"
                        else:
                            actual, actual_preview = (preview_latch(plant,d,request,candidate,project=False)
                                                      if public else (candidate,proof))
                            if actual is None:
                                status="ACTUAL_LATCH_SAFETY_REFUSED"
                                refusals.append(dict(time_s=float(d.time),port=request,actual=actual_preview))
                            else:
                                plant.latch(request)
                                command = candidate
                                latches.append(dict(time_s=float(d.time),port=request,preview=proof,actual_preview=actual_preview,
                                                   confirmation_start_s=app.confirmation[request].start))
                                print(f"t={d.time:.3f} dual port {request} latched",flush=True)
                                if len(latches)==2:
                                    both_since = float(d.time)
                if status=="RUNNING":
                    d.ctrl[:] = command
                    mujoco.mj_forward(m,d)
                    p = interfaces(plant,d)
                    loads = port_loads(plant,d,p)
                    reason = check.safety(d,loads,clearance,gaps,energy,initial)
                    if reason:
                        status = reason
                outgoing = status=="RUNNING"
                row = dict(time_s=float(d.time), qpos=d.qpos, qvel=d.qvel, ctrl_nm=d.ctrl,
                    qacc_left_rad_s2=left_acceleration, joint_q_rad=d.qpos[plant.qj],
                    joint_dq_rad_s=d.qvel[plant.vj],joint_ddq_rad_s2=d.qacc[plant.vj],
                    actuator_torque_nm=d.actuator_force,eq_active=d.eq_active,
                    pad_masks=np.stack((m.geom_contype[plant.pads],m.geom_conaffinity[plant.pads])),
                    capture_si=capture,precontact=contacts,rho_ports=loads["rho"],rho_load=max(loads["rho"]),
                    load_local=loads["wrench_local"],internal_wrench_W=loads["internal_wrench_W"],grasp=loads["grasp"],
                    generalized_task_rank=app.last_rank,clearance_m=clearance,pad_shell_gap_m=gaps,
                    base_wheels_rad_s=d.qvel[plant.wj],held=app.q_hold is not None,
                    absolute_control=absolute_since is not None,command_executed=outgoing,**energy)
                if public:
                    e=prediction.latest
                    pose=packet.telemetry.poses[0] if packet.telemetry.poses else None
                    row.update(estimate_valid=e.valid,estimate_measurement_time_s=e.measurement_time,
                               estimate_position_W=e.p,estimate_orientation_W=e.R,estimate_velocity_W=e.v,
                               estimate_omega_W=e.w,estimate_covariance=e.covariance,sensor_pose_present=pose is not None,
                               sensor_pose_time_s=pose.stamp if pose else np.nan,
                               sensor_position_W=pose.position if pose else np.full(3,np.nan),
                               sensor_orientation_W=pose.rotation if pose else np.full((3,3),np.nan),
                               measured_wrench_W=packet.port_wrench_W,measured_contact=packet.port_contact)
                if app.arm_angles is not None:
                    row.update(arm_shape_angle_actual_rad=app.arm_angles.observe(d),
                               arm_shape_angle_reference_rad=app.arm_angles.geometry_reference)
                journal.append(row)
                if round(d.time/m.opt.timestep)%500==0 or not outgoing:
                    print(f"t={d.time:.3f}, welds={len(latches)}, rho={max(loads['rho']):.5f}, {status}",flush=True)
                if outgoing:
                    plant.step(command)
        except Exception:
            error = traceback.format_exc()
            status = "IMPLEMENTATION_ERROR"
        trace = journal.close()
        write(folder/"stop.json",dict(status=status,detail=error,time_s=float(d.time),latches=latches))
        write(folder/"refused_latches.json",refusals)
        if not trace or error:
            raise RuntimeError(error or status)
        result = evaluate(trace,status,latches,cfg,app.q_hold,absolute_since)
        write(folder/"qualification.json",dict(**result,raw_index_sha256=sha(folder/"raw/index.json"),
              absolute_position_reference_B_m=absolute_position_B))
    return result
