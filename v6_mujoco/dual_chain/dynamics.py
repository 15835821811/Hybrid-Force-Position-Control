"""Generalized velocity map, closed-chain torque response, and port wrenches."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.mission_audit.physics import constraint_jacobian


@dataclass
class Interface:
    p_error: np.ndarray
    r_error: np.ndarray
    relative_J: np.ndarray
    target_J: np.ndarray
    target_R: np.ndarray
    target_p: np.ndarray
    relative_twist: np.ndarray

    def values(self):
        return np.array([np.linalg.norm(vector) for vector in
                         [self.p_error, self.r_error, self.relative_twist[:3], self.relative_twist[3:]]])


def interfaces(plant, data):
    result = []
    for tool, goal in zip(plant.tool, plant.goal):
        p, R, J = plant.site(data, tool)
        pg, Rg, Jg = plant.site(data, goal)
        diff = J-Jg
        result.append(Interface(pg-p, Rotation.from_matrix(Rg@R.T).as_rotvec(), diff,
                                Jg, Rg, pg, diff@data.qvel))
    return result


def mass_matrix(model, data):
    mass = np.empty((model.nv, model.nv))
    mujoco.mj_fullM(model, mass, data.qM)
    return mass


def free_base_joint_map(plant, M):
    """Velocity variations at fixed instantaneous robot momentum and target twist."""
    Q = np.zeros((plant.model.nv, 14))
    Q[plant.vj] = np.eye(14)
    Q[plant.bv] = -np.linalg.solve(M[np.ix_(plant.bv, plant.bv)], M[np.ix_(plant.bv, plant.vj)])
    return Q


def generalized_velocity(plant, M, ports, data):
    """Free-base map plus the independently measured nonzero momentum drift."""
    J = np.vstack([p.relative_J for p in ports])
    Q = free_base_joint_map(plant, M)
    return J@Q, J@(data.qvel-Q@data.qvel[plant.vj])


def single_weld_joint_map(plant, data, M):
    """Joint variations tangent to the active weld and at fixed total momentum."""
    rigid = np.zeros((plant.model.nv, 6))
    origin = data.xpos[plant.base]
    for body, velocity in ((plant.base, plant.bv), (plant.target, plant.tv)):
        rigid[velocity[:3], :3] = np.eye(3)
        rigid[velocity[:3], 3:] = -skew(data.xpos[body] - origin)
        rigid[velocity[3:], 3:] = data.xmat[body].reshape(3, 3).T
    equality = data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    weld = constraint_jacobian(plant.model, data)[equality]
    if weld.shape != (6, plant.model.nv):
        raise ValueError("Expected six active weld rows for the single-lock mode")
    rows = np.vstack((rigid.T @ M, weld))
    free = np.r_[plant.bv, plant.tv]
    Q = np.zeros((plant.model.nv, 14))
    Q[plant.vj] = np.eye(14)
    Q[free] = np.linalg.solve(rows[:, free], -rows[:, plant.vj])
    return Q, weld


def closed_response(plant, data, M):
    """Local d(zdd)/d(tau) and d(lambda)/d(tau) for the active soft welds."""
    m = plant.model
    S = np.eye(m.nv)[:, plant.vdrive]
    eq = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    J = constraint_jacobian(m, data)[eq]
    inverse = np.linalg.solve(M, np.column_stack((S, J.T)))
    B, J_response = np.split(inverse, [m.nu], axis=1)
    derivative = -np.linalg.solve(J@J_response+np.diag(data.efc_R[eq]), J@B)
    return B+J_response@derivative, derivative, J, data.efc_id[eq]


def port_loads(plant, data, observations):
    """Individual actual port reactions from equality or contact rows."""
    m = plant.model
    masks = np.zeros((2, data.nefc), dtype=bool)
    equality = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    contact_row = data.efc_type >= int(mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS)
    J = constraint_jacobian(m, data)
    active_contact = np.zeros(2, dtype=bool)
    normal = np.zeros(2)
    max_individual_force = np.zeros(2)
    penetration = np.zeros(2)
    unintended = 0
    for port in range(2):
        masks[port] |= equality & (data.efc_id == plant.welds[port])
    for i in range(data.ncon):
        c = data.contact[i]
        pair = {int(c.geom1), int(c.geom2)}
        port = next((k for k in range(2) if pair == {int(plant.pads[k]),int(plant.plates[k])}), None)
        if port is None:
            unintended += 1
            continue
        if c.efc_address < 0:
            continue
        masks[port] |= contact_row & (data.efc_id == i)
        force = np.zeros(6)
        mujoco.mj_contactForce(m, data, i, force)
        normal[port] += force[0]
        active_contact[port] = True
        max_individual_force[port] = max(max_individual_force[port], np.linalg.norm(force[:3]))
        penetration[port] = max(penetration[port], -c.dist)

    world, local = np.zeros((2,6)), np.zeros((2,6))
    grasp = np.hstack([grasp_block(p.target_p-data.xipos[plant.target]) for p in observations])
    for i, port in enumerate(observations):
        generalized = J[masks[i]].T@data.efc_force[masks[i]]
        world[i] = np.linalg.solve(port.target_J[:,plant.tv].T, generalized[plant.tv])
        local[i] = np.r_[port.target_R.T@world[i,:3], port.target_R.T@world[i,3:]]
    rho = np.linalg.norm(local[:,:3],axis=1)/50+np.linalg.norm(local[:,3:],axis=1)/2
    internal = world.ravel()-np.linalg.pinv(grasp)@grasp@world.ravel()
    return dict(wrench_local=local, wrench_W=world, rho=rho, contacts=active_contact, normal_N=normal,
                individual_contact_force_N=max_individual_force, penetration_m=penetration,
                unintended_contact_count=unintended, internal_wrench_W=internal.reshape(2,6), grasp=grasp)


def grasp_block(offset):
    block = np.eye(6)
    block[3:,:3] = np.cross(offset,np.eye(3)).T
    return block
