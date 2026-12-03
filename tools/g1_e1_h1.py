"""Separate the H1 request state from the recorded state eight milliseconds later."""

import argparse
import mujoco
import numpy as np

from tools.g1_candidate_common import plant
from tools.g1_index_compatibility import read_snapshot
from tools.g1_e1_common import H1, OUT, PRIOR, R2, digest_arrays, evidence, load, operation, packets, write
from tools.g1_online_truth import physical_values
from v6_mujoco.adaptive_capture.controller import DAMPING
from v6_mujoco.adaptive_capture.governor import BrakeGovernor, put_inertia
from v6_mujoco.adaptive_capture.known_model import prediction_state
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.model import body_id, default_model_spec, site_id
from v6_mujoco.postgrasp.physics import (
    body_jacobian, constraint_jacobian, equality_rows, interface_observation, joint_slices,
)
from v6_mujoco.postgrasp_campaign.engine import integration_state
from tools.g1_e1_r01 import estimate_at


TOOL="postgrasp_physical_latch_site"
TARGET="target_grasp_site"
EQ="postgrasp_latch"


def loads(m,d):
    """All reported wrenches share the frozen target grasp point and axes."""
    b=body_id(m,"tumbling_target")
    g=site_id(m,TARGET)
    shift=d.site_xpos[g].copy()
    rot=d.site_xmat[g].reshape(3,3).copy()
    _,v=joint_slices(m,"target_free_joint")
    J=body_jacobian(m,d,b,shift)[:,v]
    def wrench(Q):
        force,moment=np.linalg.solve(J.T,Q).reshape(2,3)
        return np.r_[rot.T@force,rot.T@moment]
    eq_active=bool(d.eq_active[0])
    full=wrench(d.qfrc_constraint[v])
    eq=np.zeros(6)
    weld_info=None
    if eq_active:
        rows=equality_rows(m,d,EQ)
        eq=wrench(constraint_jacobian(m,d)[rows,v].T@d.efc_force[rows])
        weld_info=interface_observation(m,d,EQ,TOOL,TARGET)
        np.testing.assert_allclose(eq,np.r_[weld_info["force_grasp_n"],weld_info["moment_grasp_nm"]],atol=1e-12,rtol=0)
    rho=float(np.linalg.norm(full[:3])/50+np.linalg.norm(full[3:])/2)
    pose,twist,_=physical_values(m,d)
    peak_component=int(np.argmax(abs(full/np.r_[np.full(3,50.),np.full(3,2.)])))
    return dict(time_s=d.time,ctrl_nm=d.ctrl.copy(),eq_active=eq_active,pad_plate_masks=np.stack(
                (m.geom_contype[pads(m)],m.geom_conaffinity[pads(m)])),contact_count=int(d.ncon),
                target_mass_kg=m.body_mass[b],target_com_m=m.body_ipos[b],target_principal_inertia_kg_m2=m.body_inertia[b],
                grasp_point_W_m=shift,grasp_axes_R_WG=rot,relative_pose_speed_si=pose,relative_twist_W=twist,
                weld_W_G_N_Nm=eq,contact_W_G_N_Nm=full-eq,total_W_G_N_Nm=full,
                qfrc_passive_generalized=d.qfrc_passive.copy(),target_passive_equivalent_W_G=wrench(d.qfrc_passive[v]),
                target_actuator_direct_W_G=wrench(d.qfrc_actuator[v]),rho=rho,
                force_contribution_to_rho=np.linalg.norm(full[:3])/50,moment_contribution_to_rho=np.linalg.norm(full[3:])/2,
                dominant_component=("Fx","Fy","Fz","Mx","My","Mz")[peak_component],
                wrench_convention="target, frozen target_grasp_site, [F_N,M_Nm]",
                weld_power_W=None if weld_info is None else weld_info["constraint_power_w"])


def compare_input(m,seed,tau, stop_pred=True):
    d=mujoco.MjData(m)
    mujoco.mj_setState(m,d,seed,mujoco.mjtState.mjSTATE_INTEGRATION)
    np.testing.assert_array_equal(integration_state(m,d),seed)
    d.ctrl[:]=tau
    mujoco.mj_forward(m,d)
    initial=loads(m,d)
    threshold=.8 if stop_pred else 1.
    spec=default_model_spec()
    _,vj=spec.joint_addresses(m)
    ok=(initial["rho"]<=threshold and initial["relative_pose_speed_si"][0]<=.0004 and
        initial["relative_pose_speed_si"][1]<=np.deg2rad(.08) and np.all(abs(d.qvel[vj])<=spec.velocity_limits_rad_s))
    following=None
    if ok:
        mujoco.mj_step(m,d)
        mujoco.mj_forward(m,d)
        following=loads(m,d)
    return dict(initial=initial,one_step=following,integrations=int(ok),stop_if_exceeds_published_brake_limits=True)


def main():
    cfg=load(H1/"config.json")
    archive=load(R2/"transition_load_diagnostics.json")
    old_record=load(PRIOR/"brake_diagnostics.json")
    previous=archive["H1_R2_same_public_snapshots"]["calls"]
    raw=list(packets(H1/"packets.jsonl.gz"))
    actual=load(PRIOR/"audited_runs/N209_R04/metrics.json")
    name=H1/"trace.npz"
    cases=[]
    with np.load(name,allow_pickle=False) as f:
        z={k:f[k] for k in ("time_s","estimated_p","estimated_R","estimated_v","estimated_w",
               "estimate_covariance","estimate_valid","innovation","measurement_age_s","integration_state","interface_geom_masks")}
    with np.load(PRIOR/"audited_runs/N209_R04/audit_trace.npz",allow_pickle=False) as f:
        actual_times,actual_rho,actual_ctrl=f["time_s"],f["rho_load"],f["applied_ctrl_nm"]
    with operation("06_h1_exact_ensemble_members","diagnostic",allowance=6):
        brake=BrakeGovernor(cfg["prior"],DAMPING,cfg["mission"]["solver_tolerance"],physical_interface=True)
        pi=np.asarray(old_record["M1_record"]["model_pi"])
        put_inertia(brake.models[0][0],pi)
        real=plant(cfg)
        spec=default_model_spec()
        _,vj=spec.joint_addresses(brake.models[0][0])
        for key,case in (("historical_latch_request",previous[0]),("historical_latch_plus_8ms",previous[-1])):
            t=case["time_s"]
            i=int(np.argmin(abs(z["time_s"]-t)))
            assert abs(z["time_s"][i]-t)<1e-10 and abs(actual_times[i]-t)<1e-10
            p=packet_from_dict(raw[i]["packet"])
            e=estimate_at(z,i)
            members=[]
            for index in sorted({0,*[v["peak_sample"]["model_index"] for v in case["predictions"]]}):
                m,_=brake.models[index]
                d=prediction_state(m,p,e,latched=True)
                state=integration_state(m,d)
                held=compare_input(m,state,p.actuator_torque)
                result=[]
                for pred in case["predictions"]:
                    torque=np.clip(-pred["alpha"]*DAMPING*d.qvel[vj],-spec.torque_limits_nm,spec.torque_limits_nm)
                    braked=compare_input(m,state,torque)
                    a=braked["initial"]
                    peak=pred["peak_sample"]
                    assert peak["step"]==0
                    peak_matches=index==peak["model_index"]
                    if peak_matches:
                        np.testing.assert_allclose(a["rho"],pred["peak_rho"],atol=1e-12,rtol=0)
                        np.testing.assert_allclose(a["total_W_G_N_Nm"],np.r_[peak["force_G_N"],peak["moment_G_Nm"]],atol=1e-12,rtol=0)
                    result.append(dict(alpha=pred["alpha"],is_archived_peak_member=peak_matches,candidate=braked,
                        accepted_by_original_sampled_prediction=pred["safe_in_sampled_models"],
                        rho_shift_from_changing_only_torque=a["rho"]-held["initial"]["rho"],
                        wrench_change_from_command_only=a["total_W_G_N_Nm"]-held["initial"]["total_W_G_N_Nm"]))
                members.append(dict(model_index=index,fresh_public_integration_sha256=digest_arrays(state),
                                    public_previous_command=held,predictions=result))
            M,D=read_snapshot(real,z,i)
            D.ctrl[:]=actual_ctrl[i]
            mujoco.mj_forward(M,D)
            fact=loads(M,D)
            np.testing.assert_allclose(fact["rho"],actual_rho[i],atol=1e-12,rtol=0)
            cases.append(dict(label=key,time_s=t,seconds_after_original_request=t-previous[0]["time_s"],
                estimation_source="R1 public packet and recorded causal estimate; center and archived peak member as needed",
                ensemble_members=members,
                R1_actual_actuator_replay=fact,scope="COUNTERFACTUAL_DIAGNOSTIC without a new H1 plant run"))
        onset,later=cases
        onset_predictions=onset["ensemble_members"][0]["predictions"]
        assert onset_predictions[0]["candidate"]["initial"]["rho"]>1.
        assert all(x["candidate"]["integrations"]==0 for x in onset_predictions)
        write(OUT/"h1_latch_request_diagnosis.json",dict(
            status="COMPLETE",scope="Exact frozen-model start-state and single-command diagnostic",
            thresholds=dict(actual_plant_rho=1.,frozen_brake_rho=.8,position_m=.0004,rotation_deg=.08),
            target_wrench_datum=TARGET,points=cases,history_old_prediction=old_record,
            R1_first_contact_s=actual["latch_transition"]["first_contact_s"],R1_actual_prefix_peak_rho=actual["safety"]["max_load_fraction"],
            uncertainty=dict(counterfactual_rho_is_not_actual_H1_load=True,changing_pose_velocity_and_estimate_between_starts=True,
                independent_additive_partition_of_actuation_and_passive_weld_coupling="not identified by a torque-only substitution",
                ensemble_scope="first-member onset already rejects; later accepted ensemble retained in R2 archive"),
            input_trace=evidence(name),public_source=evidence(H1/"packets.jsonl.gz"),
            archived_corrected_results=evidence(R2/"transition_load_diagnostics.json")))
    print("H1: preserved onset rejection and separately confirmed the later public-state result",flush=True)


def explain_fixed_state(m,d):
    ids=equality_rows(m,d,EQ)
    assert len(ids)==d.nefc==6 and d.ncon==0
    J=constraint_jacobian(m,d)[ids]
    M=np.zeros((m.nv,m.nv))
    mujoco.mj_fullM(m,M,d.qM)
    effective=J@np.linalg.solve(M,J.T)+np.diag(d.efc_R[ids])
    k,b,impedance,_=d.efc_KBIP[ids].T
    spring=-k*impedance*(d.efc_pos[ids]-d.efc_margin[ids])
    damping=-b*d.efc_vel[ids]
    np.testing.assert_allclose(spring+damping,d.efc_aref[ids],atol=1e-12,rtol=0)
    force_inputs=dict(actuation=d.qfrc_actuator,passive=d.qfrc_passive,bias=-d.qfrc_bias)
    np.testing.assert_allclose(sum(force_inputs.values()),d.qfrc_smooth,atol=1e-12,rtol=0)
    rhs=dict(spring=spring,damping=damping,
             **{key:-J@np.linalg.solve(M,g) for key,g in force_inputs.items()})
    factors={key:np.linalg.solve(effective,a) for key,a in rhs.items()}
    total=sum(factors.values())
    np.testing.assert_allclose(total,d.efc_force[ids],atol=1e-9,rtol=0)
    target=site_id(m,TARGET)
    g=d.site_xpos[target]
    axes=d.site_xmat[target].reshape(3,3)
    _,vt=joint_slices(m,"target_free_joint")
    Jg=body_jacobian(m,d,int(m.site_bodyid[target]),g)[:,vt]
    def wrench(x):
        f,Moment=np.linalg.solve(Jg.T,J[:,vt].T@x).reshape(2,3)
        return np.r_[axes.T@f,axes.T@Moment]
    values={key:wrench(value) for key,value in factors.items()}
    return dict(constraint_position_residual=d.efc_pos[ids],constraint_velocity_residual=d.efc_vel[ids],
        spring_reference_acceleration=spring,damping_reference_acceleration=damping,
        target_W_G_contributions=values,total_W_G=sum(values.values()),solved_weld_row_load=d.efc_force[ids],
        equilibrium_equality_max_residual=float(max(abs(total-d.efc_force[ids]))),
        scope="fixed equality-only sample; wrench contributions add as vectors in the same target datum")


def components():
    cfg=load(H1/"config.json")
    src=OUT/"h1_latch_request_diagnosis.json"
    diag=load(src)
    logged=load(PRIOR/"brake_diagnostics.json")
    raw=list(packets(H1/"packets.jsonl.gz"))
    time=np.asarray([r["packet"]["time"] for r in raw])
    keys=("time_s","estimated_p","estimated_R","estimated_v","estimated_w","estimate_covariance","estimate_valid","innovation","measurement_age_s")
    with np.load(H1/"trace.npz",allow_pickle=False) as z:
        trace={k:z[k] for k in keys}
    results=[]
    with operation("09_h1_fixed_state_weld_partition","diagnostic",allowance=0):
        brake=BrakeGovernor(cfg["prior"],DAMPING,cfg["mission"]["solver_tolerance"],physical_interface=True)
        put_inertia(brake.models[0][0],np.asarray(logged["M1_record"]["model_pi"]))
        for point in diag["points"]:
            t=point["time_s"]
            i=int(np.argmin(abs(time-t)))
            p,e=packet_from_dict(raw[i]["packet"]),estimate_at(trace,i)
            assert abs(t-p.time)<1e-10
            for row in point["ensemble_members"]:
                index=row["model_index"]
                m,_=brake.models[index]
                expected=row["predictions"][0]["candidate"]["initial"]
                d=prediction_state(m,p,e,latched=True)
                d.ctrl[:]=expected["ctrl_nm"]
                mujoco.mj_forward(m,d)
                parts=explain_fixed_state(m,d)
                np.testing.assert_allclose(parts["total_W_G"],expected["total_W_G_N_Nm"],rtol=0,atol=1e-9)
                results.append(dict(time_s=t,label=point["label"],model_index=index,rho=expected["rho"],**parts))
        write(OUT/"h1_weld_fixed_state_partition.json",dict(status="PASS",rows=results,source=evidence(src),
            scope="zero-step linear equilibrium of each fixed active equality system",
            limit="force and moment vectors add at fixed state; norms and different states are not additive"))
    print("H1 equality-only fixed-state force partition agrees with MuJoCo",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--components",action="store_true")
    components() if parser.parse_args().components else main()
