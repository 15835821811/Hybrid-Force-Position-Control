"""The dual-cube scene initialized at the original single-arm home."""

from itertools import product
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import closed_response, generalized_velocity, interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.dual_chain.model import id_of, values
from v6_mujoco.model import HOME_JOINT_POSITION

from .book import OUT, ROOT, load, sha
from .contract import CAPTURE_LIMITS, JOINT_ACCELERATION_LIMIT
from .model import JOINT_SIGNS, Plant


HOME_OUT = OUT / "single_arm_home"
HOME_SCENE = ROOT / "models/flexiv_rizon4s_symmetric_cubes_single_arm_home.xml"
HOME_KEYFRAME = "single_arm_home"
FORWARD_CASES_M = (.73, .75, .77, .79, .81, .83, .85)
HOME_CENTER_B_M = np.array([.79, 0., 0.])
ALIGNMENT_S = 2.
APPROACH_S = 1.7
STAGGER_S = .16
END_S = ALIGNMENT_S + APPROACH_S + STAGGER_S
STANDOFF_M = .035
END_GAP_M = .0002


def describe_scene(baseline, center, linear, omega):
    root = ET.fromstring(baseline)
    root.set("model", "flexiv_symmetric_cubes_single_arm_home")
    root.find("./worldbody/body[@name='tumbling_target']").set("pos", values(center))
    plant = Plant(ET.tostring(root, encoding="unicode"), HOME_JOINT_POSITION, omega, linear_velocity_W=linear)
    frame = ET.SubElement(root, "keyframe")
    qpos = " ".join(repr(float(x)) for x in plant.data.qpos)
    qvel = " ".join(repr(float(x)) for x in plant.data.qvel)
    ET.SubElement(frame, "key", name=HOME_KEYFRAME, qpos=qpos, qvel=qvel)
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode") + "\n"


def open_at_home(xml, linear, omega):
    """Load the physical scene and apply its named t=0 keyframe."""
    plant = Plant(xml, HOME_JOINT_POSITION, omega, linear_velocity_W=linear)
    m, d = plant.model, plant.data
    expected_q, expected_v = d.qpos.copy(), d.qvel.copy()
    key = id_of(m, "KEY", HOME_KEYFRAME)
    mujoco.mj_resetDataKeyframe(m, d, key)
    np.testing.assert_array_equal(d.qpos, expected_q)
    np.testing.assert_array_equal(d.qvel, expected_v)
    mujoco.mj_forward(m, d)
    np.testing.assert_array_equal(d.qpos[plant.qj[:7]], HOME_JOINT_POSITION)
    np.testing.assert_array_equal(d.qpos[plant.qj[7:]], JOINT_SIGNS * HOME_JOINT_POSITION)
    plant.check_boundary()
    return plant


def load_home_plant():
    """Open the registered scene with the saved t=0 configuration and twist."""
    definition = load(HOME_OUT/"layout.json")
    assert sha(HOME_SCENE)==definition["model_id"]
    initial = definition["initial"]
    return open_at_home(HOME_SCENE.read_bytes().decode("utf-8"),initial["target_linear_velocity_W_m_s"],
                        initial["target_omega_body_rad_s"])


def fit_ports(plant, guess, positions, rotations):
    m, d = plant.model, plant.data

    def residual(q):
        d.qpos[plant.qj] = q
        mujoco.mj_kinematics(m, d)
        dp = d.site_xpos[plant.tool] - positions
        R = d.site_xmat[plant.tool].reshape(2, 3, 3)
        dr = Rotation.from_matrix(R @ rotations.transpose(0, 2, 1)).as_rotvec()
        return np.r_[4.*dp.ravel(), dr.ravel(), .0006*(q-guess)]

    lower, upper = plant.range.T
    result = least_squares(residual, guess, bounds=(lower+.035, upper-.035), max_nfev=65, ftol=1e-6)
    error = residual(result.x)
    metrics = np.column_stack((np.linalg.norm(error[:6].reshape(2, 3), axis=1)/4.,
                               np.linalg.norm(error[6:12].reshape(2, 3), axis=1)))
    return result.x, metrics


def alignment_reference(time, duration, home_p, home_R, goals, goal_R, standoff=STANDOFF_M):
    u = np.clip(time / duration, 0., 1.)
    weight = u**3*(10.-15.*u+6.*u*u)
    turn = Rotation.from_matrix(goal_R @ home_R.transpose(0, 2, 1)).as_rotvec()
    positions = (1.-weight)*home_p + weight*(goals-standoff*goal_R[:, :, 2])
    return positions, Rotation.from_rotvec(weight*turn).as_matrix() @ home_R


def approach_reference(time, home_p, home_R, goals, goal_R):
    normal = goal_R[:, :, 2]
    if time < ALIGNMENT_S:
        return alignment_reference(time, ALIGNMENT_S, home_p, home_R, goals, goal_R)
    u = np.clip((time-ALIGNMENT_S-STAGGER_S*np.arange(2))/APPROACH_S, 0., 1.)
    gap = STANDOFF_M-(STANDOFF_M-END_GAP_M)*u*u*(3.-2.*u)
    return goals-gap[:, None]*normal, goal_R


def set_target(plant, center, attitude):
    plant.data.qpos[plant.tq] = np.r_[center, np.roll(attitude.as_quat(), 1)]
    mujoco.mj_kinematics(plant.model, plant.data)
    return (plant.data.site_xpos[plant.goal].copy(),
            plant.data.site_xmat[plant.goal].reshape(2, 3, 3).copy())


def relative_motion_limits(plant, states, time, positions, rotations, linear, omega):
    m, d = plant.model, plant.data
    nominal_dq = np.gradient(states[:, plant.qj], time, axis=0, edge_order=2)
    world_velocity = np.gradient(positions, time, axis=0, edge_order=2)
    turns = rotations[1:] @ rotations[:-1].transpose(0, 1, 3, 2)
    angular_step = Rotation.from_matrix(turns.reshape(-1, 3, 3)).as_rotvec().reshape(-1, 2, 3)
    angular_step /= np.diff(time)[:, None, None]
    world_rate = np.concatenate((angular_step[:1], .5*(angular_step[:-1]+angular_step[1:]), angular_step[-1:]))
    drive_velocity = []
    smallest_singular_value = np.inf
    for q, guess, v, w in zip(states, nominal_dq, world_velocity, world_rate):
        d.qpos[:] = q
        d.qvel[:] = 0.
        d.qvel[plant.tv] = np.r_[linear, omega]
        mujoco.mj_forward(m, d)
        ports = interfaces(plant, d)
        G, drift = generalized_velocity(plant, mass_matrix(m, d), ports, d)
        smallest_singular_value = min(smallest_singular_value, np.linalg.svd(G, compute_uv=False)[-1])
        target_velocity = np.array([port.target_J @ d.qvel for port in ports]).ravel()
        desired = np.column_stack((v, w)).ravel() - target_velocity
        dq = guess + np.linalg.lstsq(G, desired-drift-G@guess, rcond=None)[0]
        drive_velocity.append(dq)

    drive_velocity = np.asarray(drive_velocity)
    drive_acceleration = np.gradient(drive_velocity, time, axis=0, edge_order=2)
    maximum_effort = 0.
    for q, dq, ddq in zip(states, drive_velocity, drive_acceleration):
        d.qpos[:] = q
        d.qvel[:] = 0.
        d.qvel[plant.tv] = np.r_[linear, omega]
        d.qvel[plant.vj] = dq
        mujoco.mj_forward(m, d)
        M = mass_matrix(m, d)
        d.qvel[plant.bv] = -np.linalg.solve(M[np.ix_(plant.bv, plant.bv)], M[np.ix_(plant.bv, plant.vj)]@dq)
        mujoco.mj_forward(m, d)
        response = closed_response(plant, d, M)[0]
        torque = np.linalg.solve(response[plant.vj], ddq-d.qacc[plant.vj])
        maximum_effort = max(maximum_effort, float(np.max(abs(torque)/plant.torque)))
    return dict(minimum_task_sigma=float(smallest_singular_value), max_torque_fraction=maximum_effort,
                max_speed_fraction=float(np.max(abs(drive_velocity)/plant.speed)),
                max_estimated_accel_rad_s2=float(np.max(abs(drive_acceleration))))


def sample_approach(plant, linear, omega, interval):
    m, d = plant.model, plant.data
    observer = Truth(plant)
    cube_pair = next(i for i, pair in enumerate(plant.collision_pairs) if pair.name=="bus__target")
    initial = d.qpos[plant.qj].copy()
    home_p = d.site_xpos[plant.tool].copy()
    home_R = d.site_xmat[plant.tool].reshape(2, 3, 3).copy()
    center = d.qpos[plant.tq[:3]].copy()
    orientation = Rotation.from_quat(np.roll(d.qpos[plant.tq[3:]], -1))
    times = np.linspace(0., END_S, int(np.ceil(END_S/interval))+1)
    q_previous = initial
    error = np.zeros((2, 2))
    min_clearance = min_gap = min_cube = np.inf
    nearest = None
    contacts = 0
    states, positions, rotations = [], [], []
    for time in times:
        goals, R = set_target(plant, center+time*linear, orientation*Rotation.from_rotvec(time*omega))
        desired, axes = approach_reference(time, home_p, home_R, goals, R)
        q_previous, errors = fit_ports(plant, q_previous, desired, axes)
        error = np.maximum(error, errors)
        mujoco.mj_forward(m, d)
        distance = plant.clearance(d)
        margin = distance - observer.minimum_clearance
        k = int(np.argmin(margin))
        if margin[k] < min_clearance:
            min_clearance, nearest = float(margin[k]), plant.collision_pairs[k].name
        min_gap = min(min_gap, float(np.min(observer.gaps(d, interfaces(plant, d)))))
        min_cube = min(min_cube, float(distance[cube_pair]))
        contacts += int(d.ncon>0)
        states.append(d.qpos.copy())
        positions.append(desired)
        rotations.append(axes)

    states = np.asarray(states)
    np.testing.assert_array_equal(states[0, plant.qj], initial)
    joint_q = states[:, plant.qj]
    travel = float(np.min(np.minimum(joint_q-plant.range[:, 0], plant.range[:, 1]-joint_q)))
    limits = relative_motion_limits(plant, states, times, positions, np.asarray(rotations), linear, omega)
    d.qpos[:] = states[-1]
    d.qvel[:] = 0.
    mujoco.mj_kinematics(m, d)
    end_joints, endpoint_error = fit_ports(plant, joint_q[-1], d.site_xpos[plant.goal].copy(),
                                          d.site_xmat[plant.goal].reshape(2, 3, 3).copy())
    mujoco.mj_forward(m, d)
    endpoint_ports = interfaces(plant, d)
    endpoint_margin = float(np.min(plant.clearance(d)-observer.minimum_clearance))
    endpoint_pad_gap = float(np.min(observer.gaps(d, endpoint_ports)))
    unwanted = port_loads(plant, d, endpoint_ports)["unintended_contact_count"]
    gates = dict(full_port_pose=bool(np.all(error<=CAPTURE_LIMITS[:2])), physical_port_reach=bool(
        np.all(endpoint_error<=CAPTURE_LIMITS[:2]) and endpoint_margin>=0. and endpoint_pad_gap>=-1e-6 and not unwanted),
        clear_approach=bool(min_clearance>=0. and min_gap>0. and not contacts), joint_travel=travel>=.035,
        coupled_velocity_rank=limits["minimum_task_sigma"]>1e-4, joint_speed=limits["max_speed_fraction"]<=1.,
        joint_acceleration=limits["max_estimated_accel_rad_s2"]<=JOINT_ACCELERATION_LIMIT,
        motor_torque=limits["max_torque_fraction"]<=1.)
    summary = dict(pass_all_gates=all(gates.values()),gates=gates,samples=len(times),interval_s=times[1]-times[0],
        minimum_nonplanned_clearance_margin_m=min_clearance,nearest_constraint=nearest,minimum_pad_gap_m=min_gap,
        minimum_cube_distance_m=min_cube,minimum_joint_remaining_travel_rad=travel,maximum_port_fit_si=error,
        actual_port_endpoint_fit_si=endpoint_error,endpoint_gap_m=endpoint_pad_gap,**limits)
    return summary, dict(time_s=times,joint_q_rad=joint_q,target_pose_W=states[:, plant.tq],port_contact_joints_rad=end_joints)


def local_workspace(plant, path, linear, omega):
    """Check a finite neighborhood of the endpoint using the actual port geometry."""
    m, d = plant.model, plant.data
    observer = Truth(plant)
    cube_pair = next(i for i, pair in enumerate(plant.collision_pairs) if pair.name=="bus__target")
    guess = path["port_contact_joints_rad"]
    xyz = path["target_pose_W"][0, :3]+END_S*linear
    nominal_turn = Rotation.from_rotvec(END_S*omega)
    angle = np.deg2rad(8.)
    rotations = np.vstack((np.zeros(3),angle*np.eye(3),-angle*np.eye(3)))
    rows = []
    d.qvel[:] = 0.
    for shift, rotation in product(product((-.05,0.,.05), repeat=3), rotations):
        center = xyz+shift
        goals, goal_R = set_target(plant, center, Rotation.from_rotvec(rotation)*nominal_turn)
        q, error = fit_ports(plant, guess, goals-END_GAP_M*goal_R[:,:,2], goal_R)
        mujoco.mj_forward(m, d)
        distances = plant.clearance(d)
        margin = float(np.min(distances-observer.minimum_clearance))
        travel = float(np.min(np.minimum(q-plant.range[:, 0], plant.range[:, 1]-q)))
        ports = interfaces(plant, d)
        pads = observer.gaps(d, ports)
        unintended = port_loads(plant,d,ports)["unintended_contact_count"]
        safe = (margin>=0. and np.min(pads)>0. and not unintended)
        rows.append(dict(position_offset_m=shift, extra_rotation_rad=rotation,pass_case=bool(safe and np.all(error<=CAPTURE_LIMITS[:2])),
            minimum_nonplanned_margin_m=margin,minimum_joint_travel_rad=travel,cube_distance_m=float(distances[cube_pair]),
            port_fit_si=error,pad_gap_m=pads,unintended_contacts=unintended))
    return dict(cases=len(rows),passed=sum(row["pass_case"] for row in rows),stand_off_m=END_GAP_M,
        minimum_cube_distance_m=min(row["cube_distance_m"] for row in rows),
        minimum_joint_travel_rad=min(row["minimum_joint_travel_rad"] for row in rows),rows=rows)
