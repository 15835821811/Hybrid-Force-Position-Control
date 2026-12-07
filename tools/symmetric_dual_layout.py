"""Screen physical two-sided mounting and front positions before freezing a scene."""

import argparse
import itertools
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import closed_response, generalized_velocity, interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth as ClearanceCheck
from v6_mujoco.dual_chain.model import id_of
from v6_mujoco.symmetric_dual.book import OUT, ROOT, load, operation, sha, write
from v6_mujoco.symmetric_dual.contract import description
from v6_mujoco.symmetric_dual.model import (JOINT_SIGNS, MIRROR_FOLDER, PORT_SPAN, REAR_FACE, REFLECTION,
    REFERENCE, SCENE, TARGET_ROTATION, TARGET_SPIN_BODY, Plant, mesh_data, mirrored_description)


INITIAL_GAP = .035
FORWARD_CANDIDATES = (.93,1.08,1.23,1.38)
HEIGHT_CANDIDATES = (.04,.19,.34)


def static_candidates():
    plant = Plant(mirrored_description([1.08,0.,.19]),np.zeros(7))
    m,d = plant.model,plant.data
    clear = ClearanceCheck(plant)
    lo,hi = plant.range[:7].T
    reserve = .13
    rng=np.random.default_rng(5545)
    starts=[np.array([.355,-1.875,-2.70,1.037,.488,1.521,2.243]),np.array([0,-1.1,0,1.5,0,1.1,0]),
            np.array([-1.3,.4,1.2,1.7,0.,.6,0.]),*rng.uniform(lo+reserve,hi-reserve,size=(10,7))]
    results=[]
    for forward,height in itertools.product(FORWARD_CANDIDATES,HEIGHT_CANDIDATES):
        center=np.array([forward,0.,height])
        approach=np.array([forward-REAR_FACE-INITIAL_GAP,PORT_SPAN,height])
        stable = []

        def residual(q, start):
            d.qpos[plant.qj[:7]]=q
            mujoco.mj_kinematics(m,d)
            p,R,_=plant.site(d,plant.tool[0])
            return np.r_[4.*(p-approach),R[:,2]-[1.,0.,0.],.0003*(q-start)]

        for start in starts:
            fitted=least_squares(residual,np.clip(start,lo+reserve+1e-8,hi-reserve-1e-8),args=(start,),
                                 bounds=(lo+reserve,hi-reserve),max_nfev=120,ftol=3e-6)
            if np.linalg.norm(fitted.fun[:6])>3e-5:
                continue
            q=fitted.x
            d.qpos[plant.qj]=np.r_[q,JOINT_SIGNS*q]
            d.qpos[plant.tq[:3]]=center
            mujoco.mj_forward(m,d)
            margins=plant.clearance(d)-clear.minimum_clearance
            G,_=generalized_velocity(plant,mass_matrix(m,d),interfaces(plant,d),d)
            sigma=float(np.linalg.svd(G,compute_uv=False)[-1])
            q_margin=float(min(np.min(q-lo),np.min(hi-q)))
            safe=float(min(margins))
            tangent=d.site_xmat[plant.tool[0]].reshape(3,3)[:,0].copy()
            tangent[0]=0.
            tangent/=np.linalg.norm(tangent)
            tool_R=np.column_stack((tangent,np.cross([1.,0.,0.],tangent),[1.,0.,0.]))
            stable.append(dict(center_B_m=center,left_joints_rad=q,tool_rotation_B=tool_R,
                               initial_minimum_clearance_margin_m=safe,initial_sigma_min=sigma,
                               joint_range_margin_rad=q_margin,
                               static_score=float(sigma+.3*min(q_margin,.4)+min(safe,.1))))
        if stable:
            selected=max(stable,key=lambda row:(row["initial_minimum_clearance_margin_m"]>0,row["static_score"]))
            results.append(dict(**selected,static_status="FIT"))
        else:
            results.append(dict(center_B_m=center,static_status="NO_IK_WITH_MARGIN"))
    return results


def dynamic_screen(candidate):
    """Thirteen kinematic snapshots and free dynamics on the same compiled model."""
    xml=mirrored_description(candidate["center_B_m"],candidate["tool_rotation_B"])
    p=Plant(xml,candidate["left_joints_rad"])
    m,d=p.model,p.data
    checker=ClearanceCheck(p)
    span=np.linspace(0.,1.86,13)
    limits_lo,limits_hi=p.range.T
    q_previous=d.qpos[p.qj].copy()
    min_margin,min_joint,min_sigma=np.inf,np.inf,np.inf
    target_speed, fit_error=0.,0.
    dq_required=[]
    states=[]
    pre_gap=.0002
    for time in span:
        target_R=TARGET_ROTATION@Rotation.from_rotvec(time*TARGET_SPIN_BODY).as_matrix()
        d.qpos[p.tq[3:]]=np.roll(Rotation.from_matrix(target_R).as_quat(),1)
        mujoco.mj_kinematics(m,d)
        target_p=d.site_xpos[p.goal].copy()
        target_site_R=d.site_xmat[p.goal].reshape(2,3,3).copy()
        desired=[]
        for i in range(2):
            s=float(np.clip((time-.16*i)/1.7,0,1))
            gap=INITIAL_GAP-(INITIAL_GAP-pre_gap)*s*s*(3.-2.*s)
            speed=-(INITIAL_GAP-pre_gap)*6.*s*(1.-s)/1.7
            desired.append((target_p[i]-target_site_R[i,:,2]*gap, -speed*target_site_R[i,:,2]))

        def error(q):
            d.qpos[p.qj]=q
            mujoco.mj_kinematics(m,d)
            pos=d.site_xpos[p.tool]-np.array([a for a,_ in desired])
            angular=Rotation.from_matrix(d.site_xmat[p.tool].reshape(2,3,3)@target_site_R.transpose(0,2,1)).as_rotvec()
            return np.r_[4.*pos.ravel(),angular.ravel(),.0005*(q-q_previous)]

        solution=least_squares(error,q_previous,bounds=(limits_lo+.04,limits_hi-.04),max_nfev=95,ftol=1e-5)
        q_previous=solution.x
        d.qpos[p.qj]=q_previous
        d.qvel[:]=0.
        d.qvel[p.tv[3:]]=TARGET_SPIN_BODY
        mujoco.mj_forward(m,d)
        fit_error=max(fit_error,float(np.max(abs(solution.fun[:12]))))
        min_margin=min(min_margin,float(np.min(p.clearance(d)-checker.minimum_clearance)))
        min_joint=min(min_joint,float(min(np.min(q_previous-limits_lo),np.min(limits_hi-q_previous))))
        ports=interfaces(p,d)
        M=mass_matrix(m,d)
        G,drift=generalized_velocity(p,M,ports,d)
        min_sigma=min(min_sigma,float(np.linalg.svd(G,compute_uv=False)[-1]))
        required=np.r_[[np.r_[velocity,np.zeros(3)] for _,velocity in desired]].reshape(12)
        dq=np.linalg.lstsq(G,required-drift,rcond=None)[0]
        dq_required.append(dq)
        target_speed=max(target_speed,*(float(np.linalg.norm(port.target_J[:3]@d.qvel)) for port in ports))
        states.append(d.qpos.copy())
    dq_required=np.asarray(dq_required)
    acceleration=np.gradient(dq_required,span,axis=0)
    limit_ratio=0.
    for q,dq,ddq in zip(states,dq_required,acceleration):
        d.qpos[:]=q
        d.qvel[:]=0.
        d.qvel[p.tv[3:]]=TARGET_SPIN_BODY
        d.qvel[p.vj]=dq
        mujoco.mj_forward(m,d)
        M=mass_matrix(m,d)
        d.qvel[p.bv]=-np.linalg.solve(M[np.ix_(p.bv,p.bv)],M[np.ix_(p.bv,p.vj)]@dq)
        mujoco.mj_forward(m,d)
        response,*_=closed_response(p,d,M)
        command=np.linalg.solve(response[p.vj],ddq-d.qacc[p.vj])
        limit_ratio=max(limit_ratio,float(np.max(abs(command)/p.torque)))

    speed_ratio=float(np.max(abs(dq_required)/p.speed))
    acceleration_peak=float(np.max(abs(acceleration)))
    gates=dict(kinematic_fit=fit_error<=1e-4,clearance=min_margin>=0.,joint_travel=min_joint>=.04,
               task_rank_independent=min_sigma>1e-4,joint_speed=speed_ratio<=1.,
               joint_acceleration=acceleration_peak<=4.,motor_torque=limit_ratio<=1.)
    return dict(gates=gates,eligible=all(gates.values()),samples_s=span,maximum_fit_residual=fit_error,
                minimum_clearance_margin_m=min_margin,minimum_joint_travel_rad=min_joint,
                minimum_task_sigma=min_sigma,maximum_transport_speed_m_s=target_speed,
                maximum_speed_limit_fraction=speed_ratio,estimated_maximum_joint_acceleration_rad_s2=acceleration_peak,
                maximum_motor_limit_fraction=limit_ratio,score=float(min_sigma+.3*min(min_joint,.4)))


def mirror_evidence(plant):
    m,d=plant.model,plant.data
    entries = [("mount","BODY","base_link"),("shoulder","JOINT","joint2"),("elbow","JOINT","joint4"),
               ("wrist","JOINT","joint6"),("grasp_face","SITE","postgrasp_physical_latch_site")]
    initial={}
    q_original=d.qpos.copy()
    largest=0.
    for k,offset in enumerate((np.zeros(7),np.linspace(-.04,.04,7),np.linspace(.03,-.025,7))):
        d.qpos[:]=q_original
        d.qpos[plant.qj]+=np.r_[offset,JOINT_SIGNS*offset]
        mujoco.mj_forward(m,d)
        for label,entity,name in entries:
            ids=[id_of(m,entity,prefix+name) for prefix in ("left_","right_")]
            world=getattr(d,{"BODY":"xpos","JOINT":"xanchor","SITE":"site_xpos"}[entity])[ids]
            difference=float(np.linalg.norm(world[1]-REFLECTION@world[0]))
            largest=max(largest,difference)
            if k==0:
                initial[label]=dict(points_B_m=world.copy(),mirror_error_m=difference)
    d.qpos[:]=q_original
    mujoco.mj_forward(m,d)
    body_rotation=d.xmat.reshape(-1,3,3)
    determinants=np.linalg.det(body_rotation)
    assert largest<1e-10 and np.min(determinants)>.9999999999
    bus=plant.base
    names=[m.body(i).name for i in range(m.nbody)]
    total_H_spin=float(m.body_inertia[plant.target,1]*TARGET_SPIN_BODY[1])
    return dict(key_points=initial,maximum_forward_kinematics_mirror_error_m=largest,
        minimum_body_rotation_determinant=float(min(determinants)),mirror_B=REFLECTION,
        left_to_right_joint_signs=JOINT_SIGNS,joint_zero_offsets_rad=np.zeros(7),
        mount_normals_B=np.array([d.xmat[id_of(m,"BODY",f"{side}_base_link")].reshape(3,3)[:,2]
                                  for side in ("left","right")]),
        mass_by_body_kg=dict(zip(names,m.body_mass)),bus_principal_inertia_kg_m2=m.body_inertia[bus],
        target_principal_inertia_kg_m2=m.body_inertia[plant.target],
        home_target_com_B_m=d.xipos[plant.target],target_spin_body_rad_s=TARGET_SPIN_BODY,
        target_initial_spin_momentum_norm_kg_m2_s=total_H_spin,
        armature=m.dof_armature[plant.vj],internal_dof_damping=m.dof_damping[plant.vj],
        position_limits_rad=plant.range,velocity_limits_rad_s=plant.speed,motor_limits_nm=plant.torque,
        actuators=[m.actuator(i).name for i in range(m.nu)], external_boundary=dict(free_joint_count=2,
           gravity=m.opt.gravity,world_geometry_count=0,mocap_count=m.nmocap,external_forces=d.qfrc_applied,
           cartesian_force_path=d.xfrc_applied,only_equalities="two tool-to-target site welds"))


def screen_rows():
    rows=static_candidates()
    for row in rows:
        if row["static_status"]=="FIT" and row["initial_minimum_clearance_margin_m"]>=0.:
            row["dynamic"]=dynamic_screen(row)
            print(row["center_B_m"],row["dynamic"]["gates"],flush=True)
    admitted=[row for row in rows if row.get("dynamic",{}).get("eligible")]
    selected=max(admitted,key=lambda row:row["dynamic"]["score"]) if admitted else None
    return rows,selected


def verify():
    rows,selected=screen_rows()
    archived=load(OUT/"layout_screening.json")
    assert len(rows)==len(archived["candidates"]) and selected is not None
    for current,expected in zip(rows,archived["candidates"]):
        np.testing.assert_array_equal(current["center_B_m"],expected["center_B_m"])
        assert current["static_status"]==expected["static_status"]
        assert current.get("dynamic",{}).get("gates")==expected.get("dynamic",{}).get("gates")
    for field in ("center_B_m","left_joints_rad","tool_rotation_B"):
        np.testing.assert_allclose(selected[field],archived["selected"][field],rtol=1e-6,atol=1e-8)
    manifest=load(OUT/"model_manifest.json")
    assert sha(SCENE)==manifest["model_id"] and sha(REFERENCE)==manifest["input_pure_sha256"]
    for name,expected in manifest["mirrored_mesh_sha256"].items():
        assert sha(ROOT/"assets/meshes"/name)==expected
    installed=mujoco.MjModel.from_xml_path(SCENE.relative_to(ROOT).as_posix())
    assert (installed.nu,installed.neq,installed.nmocap)==(14,2,0)
    frozen=Plant(SCENE.read_bytes().decode("utf-8"),manifest["left_start_joints_rad"])
    assert mirror_evidence(frozen)["maximum_forward_kinematics_mirror_error_m"]<1e-10
    print("Verified frozen model",manifest["model_id"],flush=True)


def screen(operation_name):
    with operation(operation_name,"diagnostic"):
        rows,selected=screen_rows()
        write(OUT/"layout_screening.json",dict(candidates=rows,selected=selected,
              selection="Highest minimum dynamic singular value plus 0.3 times capped joint margin",
              initial_pad_gap_m=INITIAL_GAP,scope="Kinematic snapshots and instantaneous joint dynamics, no integration"))
        if selected is None:
            raise RuntimeError("No frozen candidate passed the A-stage screens")
        xml=mirrored_description(selected["center_B_m"],selected["tool_rotation_B"])
        real=Plant(xml,selected["left_joints_rad"])
        evidence=mirror_evidence(real)
        assert np.allclose(evidence["mount_normals_B"],[[0,1,0],[0,-1,0]],atol=1e-10)
        port=interfaces(real,real.data)
        assert min(ClearanceCheck(real).gaps(real.data,port))>.03
        assert not any(port_loads(real,real.data,port)["contacts"])
        for name,binary in mesh_data().items():
            if name.startswith(MIRROR_FOLDER):
                path=ROOT/"assets/meshes"/name
                path.parent.mkdir(parents=True,exist_ok=True)
                with path.open("xb") as out:
                    out.write(binary)
        with SCENE.open("xb") as opened:
            opened.write(xml.encode("utf-8"))
        write(OUT/"model_manifest.json",dict(**evidence,model_id=real.model_id,input_pure_sha256=sha(REFERENCE),
             frozen_scene=SCENE.relative_to(ROOT).as_posix(),left_start_joints_rad=selected["left_joints_rad"],
             mirrored_hardware="Right-hand simulated asset with reflected STL winding, local centers and physical axes",
             mirrored_mesh_sha256={name:sha(ROOT/"assets/meshes"/name) for name in mesh_data() if name.startswith(MIRROR_FOLDER)}))
        write(OUT/"task_contract.json",description())
        print("Frozen",selected["center_B_m"],real.model_id,flush=True)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--operation",help="New identifier in the append-only operation ledger")
    mode.add_argument("--verify",action="store_true",help="Recheck archived results without rewriting evidence")
    args=parser.parse_args()
    if args.verify:
        verify()
    else:
        screen(args.operation)
