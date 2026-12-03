"""Reconstruct the first rejected R01 forecast without integrating a new plant."""

import gzip
import json

import numpy as np
from scipy.optimize import linprog

from tools.g1_online_common import OUT, load, operation, sha, write
from tools.g1_online_run import R01_CASE, folder, verify
from v6_mujoco.adaptive_capture.contracts import StateEstimate
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController


def main():
    verify()
    name=R01_CASE
    src=folder(name)
    cfg=load(src/"config.json")
    stop=load(src/"metrics.json")
    assert stop["status"]=="NO_VERIFIED_CONTROL" and stop["latch_time_s"] is None
    states=load(src/"control_states.json")
    rec=load(src/"hqp_diagnostics.json")[-1]
    s=states[-1]
    t=s["time"]
    assert t==stop["end_time_s"] and abs(rec["time"]+cfg["mission"]["task_s"]-t)<1e-9
    with gzip.open(src/"packets.jsonl.gz","rt",encoding="utf-8") as f:
        last=None
        for last in f:
            pass
        packet=packet_from_dict(json.loads(last)["packet"])
    assert packet.time==t
    with np.load(src/"trace.npz",allow_pickle=False) as z:
        jerk=z["reference_jerk"][-1]
        begin=z["capture_confirmation_start_s"][-1]
        omega=z["estimated_w"][-1]
    e=s["estimate"]
    e=StateEstimate(e["time"],e["measurement_time"],*(np.asarray(e[k]) for k in ("p","R","v","w","covariance")),
                    e["valid"],np.asarray(e["innovation"]))
    np.testing.assert_array_equal(e.w,omega)
    c=FeasibleController(cfg["prior"],cfg["mission"])
    c.qref,c.vel,c.start=(np.asarray(s[k]) for k in ("qref","velocity","start_velocity"))
    c.hqp.previous_velocity=np.asarray(rec["previous_velocity"])
    c.hqp._commit_velocity(np.asarray(rec["result"]["joint_velocity"]))
    ref=c.reference
    ref.estimate=e
    ref.progress,ref.rate,ref.accel,ref.jerk=s["s"]*8,s["s_dot_filter"]*8,s["s_ddot_filter"]*8,jerk
    ref.z2=ref.rate+ref.tau*ref.accel
    ref.z1=ref.tau**2*ref.jerk+2*ref.z2-ref.rate
    with operation("14_r01_first_rejection","diagnostic"):
        forecast=c.predictor.predict(packet,e,stop["reason"]["candidates"][0]["fraction"])
        wanted=stop["reason"]["candidates"][0]
        for key in ("reason","verified","steps"):
            assert forecast[key]==wanted[key],(forecast,wanted)
        for key in ("min_linear_constraint_slack_mixed_units","max_tracking_error_m","max_rho"):
            np.testing.assert_allclose(forecast[key],wanted[key],atol=5e-10,rtol=0.)
        h=c.predictor.qp
        data=h.last_record
        Q=data["qps"][0]
        v=Q["x"]
        A,lo,hi=Q["A"],Q["l"],Q["u"]
        slack=np.minimum(A@v-lo,hi-A@v)
        # Verify only linear inequalities at this particular finite-stage QP.
        # This yields no feasible-set claim about different trajectories.
        low_valid,up_valid=np.isfinite(lo),np.isfinite(hi)
        tol=h.config.feasibility_tolerance
        constraint_matrix=np.vstack((-A[low_valid],A[up_valid]))
        constraint_rhs=np.r_[-lo[low_valid]+tol,hi[up_valid]+tol]
        lp=linprog(np.zeros(7),A_ub=constraint_matrix,b_ub=constraint_rhs,bounds=[(None,None)]*7,method="highs")
        lp_slack=float(min(constraint_rhs-constraint_matrix@lp.x)) if lp.success else None
        result=dict(status="PASS",scope="COUNTERFACTUAL_DIAGNOSTIC; isolated first progress candidate on R2 final public packet",
            forecast=forecast,first_failed_predicted_time_s=data["time"],actual_stop_time_s=t,
            previous_physical_command_nm=packet.actuator_torque,online_confirmation_start_s=begin,
            elapsed_confirmation_s=float(t-begin) if begin>=0 else None,proposed_latch=False,
            successful_integrations_in_forecast=forecast["steps"],bound_conflicts=h.last_bound_conflicts,
            velocity_lower_rad_s=data["raw_lower"],velocity_upper_rad_s=data["raw_upper"],
            minimum_primary_slack=float(min(slack)),minimum_primary_slack_row=int(np.argmin(slack)),
            primary_status=data["result"]["primary_status"],secondary_status=data["result"]["secondary_status"],
            geometry=[{k:g[k] for k in ("pair","distance","drift","rhs","d_min_m")} for g in data["geometry"]],
            independent_linear_feasibility=dict(status_code=lp.status,message=lp.message,feasible=lp.success,
                slack_at_feasible_solution=lp_slack,original_feasibility_tolerance=tol),
            raw_trace_sha256=sha(src/"trace.npz"),source_control_states_sha256=sha(src/"control_states.json"),
            source_hqp_sha256=sha(src/"hqp_diagnostics.json"))
        write(OUT/"r01_first_prediction_rejection.json",result)
    print(f"R01 forecast rejected at {data['time']:.6f} s, QP {data['result']['primary_status']}, LP status {lp.status}",flush=True)


if __name__=="__main__":
    main()
