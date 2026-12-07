"""Evaluate physical logs in pre-registered windows, independently of policy state."""

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.mission_audit.common import CAPTURE_LIMITS, G5
from v6_mujoco.mission_audit.metrics import relative_window, window_indices

from .contract import ABSOLUTE_POSE, ABSOLUTE_RATE, CONFIRMATION, TIMESTEP, WINDOWS


def absolute_window(trace, window, second_latch, reference):
    time = trace["time_s"]
    rate = np.linalg.norm(trace["twist_T_W"][:,3:],axis=1)
    base_rate = np.linalg.norm(trace["twist_B_W"][:,3:],axis=1)
    welded = np.all(trace["eq_active"],axis=1)
    permitted = welded & (time>=second_latch-1e-9) & (rate<=ABSOLUTE_RATE)
    ids = np.flatnonzero(permitted)
    groups = np.split(ids,np.flatnonzero(np.diff(ids)>1)+1) if len(ids) else []
    intervals = [[float(time[g[0]]),float(time[g[-1]])] for g in groups]
    i, complete = window_indices(time,*window)
    same_reference = reference is not None
    attitude = None if not same_reference else np.linalg.norm(
        Rotation.from_matrix(trace["target_orientation_W"]@reference.T).as_rotvec(), axis=1)
    longest = max((b-a for a,b in intervals),default=0.)
    return dict(window_s=window,coverage_complete=complete,intervals_below_rate_limit_s=intervals,
        convergence_from_second_latch_s=None if not intervals else intervals[0][0]-second_latch,
        longest_contiguous_rate_hold_s=longest, status="PASS" if complete and np.all(permitted[i]) else "FAIL",
        max_target_speed_rad_s=float(np.max(rate[i])) if complete else None,
        max_base_speed_rad_s=float(np.max(base_rate[i])) if complete else None,
        max_drift_from_fixed_reference_rad=float(np.max(attitude[i])) if complete and same_reference else None,
        fixed_pose_pass=bool(complete and same_reference and np.all(attitude[i]<=ABSOLUTE_POSE)),
        full_60s_window_pass=bool(complete and window[1]-window[0]>=60.-1e-9 and np.all(permitted[i])))


def energy_account(trace):
    time = trace["time_s"]
    work = np.sum(.5*(trace["power_right_W"][:-1]+trace["power_left_W"][1:])*np.diff(time)[:,None],axis=0)
    kinetic = trace["K_total_J"]
    delta = kinetic[-1]-kinetic[0]
    return dict(kinetic_initial_J=float(kinetic[0]),kinetic_final_J=float(kinetic[-1]),kinetic_change_J=float(delta),
                actuator_work_J=float(work[0]),internal_passive_work_J=float(work[1]),
                latch_work_J=float(work[2]),other_contact_and_limit_work_J=float(work[3]),
                balance_residual_J=float(delta-work.sum()),
                largest_decomposition_residual_J=float(np.max(abs(trace["decomposition_residual_J"]))))


def evaluate(trace,status,latches,cfg,reference,reference_time,q_hold):
    time = trace["time_s"]
    expected_samples = round(CONFIRMATION/TIMESTEP)+1
    capture = []
    for event in latches:
        moment,port = event["time_s"],event["port"]
        use = (time>=moment-CONFIRMATION-1e-9)&(time<=moment+1e-9)
        gates = np.max(trace["capture_si"][use,port],axis=0)
        contact = bool(np.all(trace["precontact"][use,port]))
        n = int(use.sum())
        capture.append(dict(port=port,window_s=[moment-CONFIRMATION,moment],samples=n,
            contact_at_all_samples=contact,maximum_values_si=gates,
            qualified=bool(n==expected_samples and contact and np.all(gates<=CAPTURE_LIMITS))))
    dual = len(capture)==2 and all(p["qualified"] for p in capture)
    absolute = relative = None
    if len(latches)==2:
        second = latches[-1]["time_s"]
        window = [second+t for t in WINDOWS[cfg["window"]]]
        if cfg["mode"]=="absolute":
            absolute = absolute_window(trace,window,second,reference)
        else:
            relative = relative_window(trace,*window)
            use,complete = window_indices(time,*window)
            error = None if not complete or q_hold is None else float(np.max(abs(trace["joint_q_rad"][use]-q_hold)))
            relative["max_error_from_frozen_joints_rad"] = error
            relative["joint_reference_pass"] = error is not None and error<=G5["joint_drift_20_rad"]
    completed = status=="COMPLETED"
    momentum = {key: float(np.max(np.linalg.norm(trace[key]-trace[key][0],axis=1))) for key in ("P_W","H_C_W")}
    return dict(status=status,mode=cfg["mode"],window_kind=cfg["window"],sensing=cfg["sensing"],
        physical_steps=int(trace["command_executed"].sum()),end_time_s=float(time[-1]),latches=latches,capture=capture,
        qualified_capture=bool(dual),absolute=absolute,relative=relative,
        qualified_absolute=bool(completed and dual and absolute and absolute["status"]=="PASS"),
        qualified_relative=bool(completed and dual and relative and relative["status"]=="PASS" and relative["joint_reference_pass"]),
        fixed_attitude_reference_W=reference,fixed_attitude_reference_time_s=reference_time,
        max_rho=np.maximum(np.max(trace["rho_ports"],axis=0),np.max(trace["rho_left"],axis=0)),
        minimum_nonplanned_clearance_margin_m=float(np.min(trace["clearance_margin_m"])),
        max_acceleration_rad_s2=float(max(np.max(abs(trace["joint_ddq_rad_s2"])),np.max(abs(trace["qacc_left_rad_s2"])))),
        H_C_initial_W=trace["H_C_W"][0],H_C_final_W=trace["H_C_W"][-1],
        momentum_drift=momentum_spread(momentum,trace),
        H_group_initial_W=trace["H_group_C_W"][0],H_group_final_W=trace["H_group_C_W"][-1],
        H_group_spin_final_W=trace["H_group_spin_W"][-1],H_group_orbital_final_W=trace["H_group_orbital_C_W"][-1],
        H_labels=["base","left_arm","right_arm","target"],energy=energy_account(trace))


def momentum_spread(maximum,trace):
    result = dict(maximum)
    for key,delta in maximum.items():
        start = float(np.linalg.norm(trace[key][0]))
        result[key+"_relative"] = None if start==0. else delta/start
    return result
