"""Check the active signed-distance derivative against frozen primitive geometry."""

import argparse
import copy

import mujoco
import numpy as np
from scipy.optimize import linprog

from tools.g1_e1_common import OUT, R01, evidence, load, operation, write
from v6_mujoco.collision import signed_distance
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController
from v6_mujoco.geometry_capture.design import planning_minimum
from v6_mujoco.geometry_capture.planning import full_distance_gradient
from v6_mujoco.model import site_id
from v6_mujoco.postgrasp.physics import joint_slices


NAME="gripper_contact_pad__tumbling_target_geom"


def supporting_plane(m,d,pair):
    a,b=pair.geom_a,pair.geom_b
    assert m.geom_type[a]==mujoco.mjtGeom.mjGEOM_CYLINDER and m.geom_type[b]==mujoco.mjtGeom.mjGEOM_BOX
    Ra=d.geom_xmat[a].reshape(3,3)
    Rb=d.geom_xmat[b].reshape(3,3)
    # The outward plate normal is the negative z axis of the bound site.
    plate_n=-d.site_xmat[site_id(m,"target_grasp_site")].reshape(3,3)[:,2]
    j=int(np.argmax(abs(Rb.T@plate_n)))
    n=Rb[:,j]*np.sign(Rb[:,j]@plate_n)
    assert np.linalg.norm(plate_n-n)<1e-12
    axis=Ra[:,2]
    plane=d.geom_xpos[b]+m.geom_size[b,j]*n
    tangential=n-(axis@n)*axis
    edge=d.geom_xpos[a]-axis*np.sign(axis@n)*m.geom_size[a,1]
    if np.linalg.norm(tangential)>1e-12:
        edge=edge-m.geom_size[a,0]*tangential/np.linalg.norm(tangential)
    margin=m.geom_size[b]-abs((edge-d.geom_xpos[b])@Rb)
    return float((edge-plane)@n), float(np.min(np.delete(margin,j))), n


def plane_gradient(m,d,pair,eps):
    grad=np.empty(m.nv)
    clearance=[]
    for i,v in enumerate(np.eye(m.nv)):
        values=[]
        for direction in (-1,1):
            probe=copy.copy(d)
            mujoco.mj_integratePos(m,probe.qpos,v,direction*eps)
            mujoco.mj_kinematics(m,probe)
            distance,edge,_=supporting_plane(m,probe,pair)
            values.append(distance)
            clearance.append(edge)
        grad[i]=(values[1]-values[0])/(2*eps)
    return grad,min(clearance)


def local_lp(A,lo,hi,tol):
    a,b=np.isfinite(lo),np.isfinite(hi)
    mat=np.vstack((-A[a],A[b]))
    rhs=np.r_[-lo[a]+tol,hi[b]+tol]
    result=linprog(np.zeros(7),A_ub=mat,b_ub=rhs,bounds=[(None,None)]*7,method="highs")
    return dict(feasible=result.success,status=result.status,row_slack=None if result.x is None else min(rhs-mat@result.x))


def inspect_state(c,z,key,rec):
    m,h=c.predictor.m,c.predictor.qp
    pair=next(p for p in h.pairs if p.name==NAME)
    d=mujoco.MjData(m)
    mujoco.mj_setState(m,d,z[key+"_integration_state"],mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(m,d)
    mapping,_=h.reaction_velocity_map(d)
    drift=d.qvel-mapping@d.qvel[h.dof_ids]
    P=z[key+"_forecast_P"]
    A,lo,hi=(z[key+"_"+term] for term in ("A","l","u"))
    i=next(i for i,g in enumerate(rec["margins"]) if g["name"]==NAME)
    delta,extent,n=supporting_plane(m,d,pair)
    same=full_distance_gradient(m,d,pair)
    np.testing.assert_allclose(A[i],same@mapping,rtol=0,atol=1e-12)
    ref_epsilons=(1e-7,1e-6,2e-6,1e-5)
    samples=[]
    for eps in ref_epsilons:
        smooth,edge=plane_gradient(m,d,pair,eps)
        native=full_distance_gradient(m,d,pair,eps)
        samples.append(dict(epsilon=eps,native_control_gradient=native@mapping,
             support_plane_control_gradient=smooth@mapping,native_derivative_on_measured_motion_m_s=native@d.qvel,
             analytic_face_derivative_on_measured_motion_m_s=smooth@d.qvel,
             native_row_drift_m_s=native@drift,support_plane_drift_m_s=smooth@drift,
             min_witness_clearance_from_target_face_edges_m=edge))
    g,edge=plane_gradient(m,d,pair,1e-6)
    _,tv=joint_slices(m,"target_free_joint")
    target=int(m.geom_bodyid[pair.geom_b])
    R=d.xmat[target].reshape(3,3)
    J=np.zeros(12)
    J[:3]=g[tv][:3]
    J[3:6]=g[tv][3:]@R.T
    J[6:9]=.02*J[:3]
    J[9:]=.02*J[3:6]
    margin=3*np.sqrt(max(0.,float(J@P@J)))+5e-6*np.linalg.norm(J[:3])+6e-6*np.linalg.norm(J[3:6])
    rhs=-h.config.clearance_barrier_gain*(delta-planning_minimum(pair)-margin)-g@drift
    alt_A,alt_lo=A.copy(),lo.copy()
    alt_A[i],alt_lo[i]=g@mapping,rhs
    tol=h.config.feasibility_tolerance
    return dict(time_s=rec["time_s"],pair=NAME,category=pair.category,
        support_plane_interior_m=extent,geometric_planar_normal_W=n,plane_signed_gap_m=delta,
        native_signed_gap_m=signed_distance(m,d,pair),configured_minimum_gap_m=planning_minimum(pair),
        original_row=A[i],original_row_lower_m_s=lo[i],isolated_plane_row=alt_A[i],isolated_plane_row_lower_m_s=rhs,
        tested_fd_sides_inside_frozen_target_face=edge>0,gradient_checks=samples,
        original_named_inequality_system=local_lp(A,lo,hi,tol),
        paired_static_LP_with_only_this_row_recomputed=local_lp(alt_A,alt_lo,hi,tol))


def main():
    cfg=load(R01/"config.json")
    diag=load(OUT/"r01_capture_transition_diagnosis.json")
    path=OUT/"r01_failed_candidate_matrices.npz"
    with operation("08_r01_frozen_geometry_derivative","diagnostic",allowance=0):
        c=FeasibleController(cfg["prior"],cfg["mission"])
        with np.load(path,allow_pickle=False) as z:
            result=[inspect_state(c,z,f"contact_mode_0_{k:02d}",diag["forecasts"][0]["solves"][k]) for k in (9,10)]
        write(OUT/"r01_pad_shell_distance_derivative.json",dict(status="COMPLETE",result=result,source=evidence(path),
            assessment_scope="static comparison on saved isolated forecast states; no command, controller, or threshold changed",
            paired_lp_row_change_only=True,physical_steps=0))
    print("R01: evaluated the frozen pair's geometry and a one-row static LP comparison",flush=True)


def remaining_candidates():
    cfg=load(R01/"config.json")
    diag=load(OUT/"r01_capture_transition_diagnosis.json")
    path=OUT/"r01_failed_candidate_matrices.npz"
    base=OUT/"r01_pad_shell_distance_derivative.json"
    rows=[dict(fraction=diag["forecasts"][0]["summary"]["fraction"],**load(base)["result"][-1])]
    with operation("10_r01_single_row_cross_candidates","diagnostic",allowance=0):
        c=FeasibleController(cfg["prior"],cfg["mission"])
        with np.load(path,allow_pickle=False) as z:
            for i,item in enumerate(diag["forecasts"][1:],start=1):
                k=len(item["solves"])-1
                row=inspect_state(c,z,f"contact_mode_{i}_{k:02d}",item["first_failed"])
                rows.append(dict(fraction=item["summary"]["fraction"],**row))
        write(OUT/"r01_single_row_cross_candidates.json",dict(status="COMPLETE",source=evidence(path),
            candidates=[{k:r[k] for k in ("fraction","time_s","pair","original_row_lower_m_s","isolated_plane_row_lower_m_s",
                           "support_plane_interior_m","original_named_inequality_system",
                           "paired_static_LP_with_only_this_row_recomputed")} for r in rows],
            passed_static_replacement_count=sum(r["paired_static_LP_with_only_this_row_recomputed"]["feasible"] for r in rows),
            scope="only isolated matrix feasibility at the recorded failure nodes; no forecast admission or controller modification"))
    print("R01: completed the single-row static comparison across the five failure nodes",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--remaining-candidates",action="store_true")
    remaining_candidates() if parser.parse_args().remaining_candidates else main()
