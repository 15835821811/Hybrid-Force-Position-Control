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
from v6_mujoco.symmetric_dual.book import CUBE_OUT, ROOT, load, operation, sha, write
from v6_mujoco.symmetric_dual.contract import description
from v6_mujoco.symmetric_dual.model import (CUBE_REFERENCE, JOINT_SIGNS, MIRROR_FOLDER, REFLECTION,
    REFERENCE, REFERENCE_SLX_SHA256, SCENE, SIDE_NORMAL, TARGET_ROTATION, TARGET_SPIN_BODY,
    Plant, mesh_data, mirrored_description)


INITIAL_GAP = .035
FORWARD_CANDIDATES = (.44,.54,.64,.74,.84,.94)
HEIGHT_CANDIDATES = (0.,.11,.22)


def static_candidates():
    plant = Plant(mirrored_description([.64,0.,.11]),np.zeros(7))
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
        approach=center+np.array([0.,m.site_pos[plant.goal[0],1]+INITIAL_GAP,0.])
        stable = []

        def residual(q, start):
            d.qpos[plant.qj[:7]]=q
            mujoco.mj_kinematics(m,d)
            p,R,_=plant.site(d,plant.tool[0])
            return np.r_[4.*(p-approach),R[:,2]-SIDE_NORMAL,.0003*(q-start)]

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
            tangent-=SIDE_NORMAL*(tangent@SIDE_NORMAL)
            tangent/=np.linalg.norm(tangent)
            tool_R=np.column_stack((tangent,np.cross(SIDE_NORMAL,tangent),SIDE_NORMAL))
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


def dynamic_screen(candidate, *, target_velocity_W=None, target_omega_body=TARGET_SPIN_BODY):
    """Thirteen kinematic snapshots and free dynamics on the same compiled model."""
    xml=mirrored_description(candidate["center_B_m"],candidate["tool_rotation_B"])
    linear = np.zeros(3) if target_velocity_W is None else np.asarray(target_velocity_W)
    omega = np.asarray(target_omega_body)
    p=Plant(xml,candidate["left_joints_rad"],omega,linear_velocity_W=linear)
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
        target_R=TARGET_ROTATION@Rotation.from_rotvec(time*omega).as_matrix()
        d.qpos[p.tq[:3]]=candidate["center_B_m"]+time*linear
        d.qpos[p.tq[3:]]=np.roll(Rotation.from_matrix(target_R).as_quat(),1)
        mujoco.mj_kinematics(m,d)
        target_p=d.site_xpos[p.goal].copy()
        target_site_R=d.site_xmat[p.goal].reshape(2,3,3).copy()
        desired=[]
        for i in range(2):
            s=float(np.clip((time-.16*i)/1.7,0,1))
            gap=INITIAL_GAP-(INITIAL_GAP-pre_gap)*s*s*(3.-2.*s)
            speed=-(INITIAL_GAP-pre_gap)*6.*s*(1.-s)/1.7
            normal=target_site_R[i,:,2]
            desired.append((target_p[i]-normal*gap,-speed*normal-gap*np.cross(target_R@omega,normal)))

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
        d.qvel[p.tv]=np.r_[linear,omega]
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
        d.qvel[p.tv]=np.r_[linear,omega]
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
    bus_geom=id_of(m,"GEOM","satellite_base_collision")
    target_geom=id_of(m,"GEOM","tumbling_target_geom")
    target_half_size=m.geom_size[target_geom].copy()
    midpoints=np.array([[0.,target_half_size[1],0.],[0.,-target_half_size[1],0.]])
    np.testing.assert_allclose(m.site_pos[plant.goal],midpoints,atol=1e-14)
    np.testing.assert_allclose(m.geom_pos[plant.plates][:,[0,2]],0.,atol=1e-14)
    np.testing.assert_allclose(abs(m.geom_pos[plant.plates,1])+m.geom_size[plant.plates,2],target_half_size[1],atol=1e-14)
    bus_half_size=m.geom_size[bus_geom].copy()
    np.testing.assert_allclose(bus_half_size,bus_half_size[0])
    np.testing.assert_allclose(target_half_size,target_half_size[0])
    return dict(key_points=initial,maximum_forward_kinematics_mirror_error_m=largest,
        minimum_body_rotation_determinant=float(min(determinants)),mirror_B=REFLECTION,
        left_to_right_joint_signs=JOINT_SIGNS,joint_zero_offsets_rad=np.zeros(7),
        mount_normals_B=np.array([d.xmat[id_of(m,"BODY",f"{side}_base_link")].reshape(3,3)[:,2]
                                  for side in ("left","right")]),
        mass_by_body_kg=dict(zip(names,m.body_mass)),bus_principal_inertia_kg_m2=m.body_inertia[bus],
        target_principal_inertia_kg_m2=m.body_inertia[plant.target],
        cube_sizes_m=dict(bus=2*bus_half_size,target=2*target_half_size),
        target_side_midpoints_T_m=midpoints,target_plate_center_T_m=m.geom_pos[plant.plates],
        home_target_com_B_m=d.xipos[plant.target],target_spin_body_rad_s=TARGET_SPIN_BODY,
        target_initial_spin_momentum_norm_kg_m2_s=total_H_spin,
        armature=m.dof_armature[plant.vj],internal_dof_damping=m.dof_damping[plant.vj],
        position_limits_rad=plant.range,velocity_limits_rad_s=plant.speed,motor_limits_nm=plant.torque,
        actuators=[m.actuator(i).name for i in range(m.nu)], external_boundary=dict(free_joint_count=2,
           gravity=m.opt.gravity,world_geometry_count=0,mocap_count=m.nmocap,external_forces=d.qfrc_applied,
           cartesian_force_path=d.xfrc_applied,only_equalities="two tool-to-target site welds"))


def verify_live_mirrored_dynamics(plant):
    m,d = plant.model,plant.data
    names = [m.body(i).name for i in range(1,m.nbody) if m.body(i).name.startswith("left_")]
    for left_name in names:
        right_name = "right_"+left_name[len("left_"):]
        l,r = [id_of(m,"BODY",name) for name in (left_name,right_name)]
        np.testing.assert_equal(m.body_mass[l],m.body_mass[r])
        np.testing.assert_allclose(d.xipos[r],REFLECTION@d.xipos[l],atol=1e-12)
        R = d.ximat[[l,r]].reshape(2,3,3)
        inertia = np.einsum("nij,nj,nkj->nik",R,m.body_inertia[[l,r]],R)
        np.testing.assert_allclose(inertia[1],REFLECTION@inertia[0]@REFLECTION,atol=1e-12)
    left,right = plant.joints.reshape(2,7)
    np.testing.assert_allclose(JOINT_SIGNS[:,None]*d.xaxis[right],-d.xaxis[left]@REFLECTION,atol=1e-12)
    np.testing.assert_equal(m.dof_armature[plant.vj[:7]],m.dof_armature[plant.vj[7:]])
    np.testing.assert_equal(m.dof_damping[plant.vj[:7]],m.dof_damping[plant.vj[7:]])
    np.testing.assert_equal(plant.torque[:7],plant.torque[7:])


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
    archived=load(CUBE_OUT/"layout_screening.json")
    assert len(rows)==len(archived["candidates"]) and selected is not None
    for current,expected in zip(rows,archived["candidates"]):
        np.testing.assert_array_equal(current["center_B_m"],expected["center_B_m"])
        assert current["static_status"]==expected["static_status"]
        assert current.get("dynamic",{}).get("gates")==expected.get("dynamic",{}).get("gates")
    for field in ("center_B_m","left_joints_rad","tool_rotation_B"):
        np.testing.assert_allclose(selected[field],archived["selected"][field],rtol=1e-6,atol=1e-8)
    manifest=load(CUBE_OUT/"model_manifest.json")
    assert sha(SCENE)==manifest["model_id"] and sha(REFERENCE)==manifest["input_pure_sha256"]
    assert sha(CUBE_REFERENCE)==manifest["cube_source_sha256"]
    for name,expected in manifest["mirrored_mesh_sha256"].items():
        assert sha(ROOT/"assets/meshes"/name)==expected
    installed=mujoco.MjModel.from_xml_path(SCENE.relative_to(ROOT).as_posix())
    assert (installed.nu,installed.neq,installed.nmocap)==(14,2,0)
    frozen=Plant(SCENE.read_bytes().decode("utf-8"),manifest["left_start_joints_rad"])
    assert mirror_evidence(frozen)["maximum_forward_kinematics_mirror_error_m"]<1e-10
    verify_live_mirrored_dynamics(frozen)
    print("Verified frozen model",manifest["model_id"],flush=True)


def screen(operation_name):
    with operation(operation_name,"diagnostic"):
        rows,selected=screen_rows()
        CUBE_OUT.mkdir(exist_ok=True)
        write(CUBE_OUT/"layout_screening.json",dict(candidates=rows,selected=selected,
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
                if path.exists():
                    assert path.read_bytes()==binary
                else:
                    with path.open("xb") as out:
                        out.write(binary)
        with SCENE.open("xb") as opened:
            opened.write(xml.encode("utf-8"))
        write(CUBE_OUT/"model_manifest.json",dict(**evidence,model_id=real.model_id,input_pure_sha256=sha(REFERENCE),
             cube_source=str(CUBE_REFERENCE.relative_to(ROOT).as_posix()),cube_source_sha256=sha(CUBE_REFERENCE),
             reference_slx_sha256=REFERENCE_SLX_SHA256,simulink_side_midpoint_source="system_875.xml blocks 1790, 1866, 1865",
             simulink_mount_source="system_885.xml blocks 892, 893",simulink_capture_midpoints_T_m=[[0,.2,0],[0,-.2,0]],
             frozen_scene=SCENE.relative_to(ROOT).as_posix(),left_start_joints_rad=selected["left_joints_rad"],
             mirrored_hardware="Right-hand simulated asset with reflected STL winding, local centers and physical axes",
             mirrored_mesh_sha256={name:sha(ROOT/"assets/meshes"/name) for name in mesh_data() if name.startswith(MIRROR_FOLDER)}))
        write(CUBE_OUT/"task_contract.json",description())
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
