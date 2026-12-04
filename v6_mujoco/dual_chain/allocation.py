"""Absolute angular deceleration with internal torque and bilateral wrench constraints."""

import numpy as np
from scipy.optimize import LinearConstraint, minimize


WORLD_RATE_LIMIT = np.deg2rad(.005)


def wrench_response(plant, ports, derivative, weld_J, eq_ids):
    rows = []
    for i, port in enumerate(ports):
        keep = eq_ids==plant.welds[i]
        force_map = weld_J[keep].T@derivative[keep]
        rows.append(np.linalg.solve(port.target_J[:,plant.tv].T,force_map[plant.tv]))
    return np.vstack(rows)


def allocate(plant, data, ports, load, response, q_hold, wheel_limit=None):
    A,D,J,ids = response
    vj,tv,bv = plant.vj,plant.tv,plant.bv
    m = plant.model
    accel_bias = data.qacc-A@data.ctrl
    W = wrench_response(plant,ports,D,J,ids)
    wrench_bias = load["wrench_W"].ravel()-W@data.ctrl
    G = load["grasp"]
    internal = np.eye(12)-G.T@np.linalg.solve(G@G.T,G)
    units = np.tile(np.repeat([1./50.,1./2.],3),2)
    internal_W = units[:,None]*(internal@W)
    internal_bias = units*(internal@wrench_bias)

    matrices,targets = [],[]

    def angular(body, dofs, weight):
        R = data.xmat[body].reshape(3,3)
        dofs = dofs[3:]
        target = -3.5*data.qvel[dofs]
        matrices.append(weight*(R@A[dofs]))
        targets.append(weight*(R@(target-accel_bias[dofs])))

    angular(plant.target,tv,45.)
    target_joint_accel = -2.*data.qvel[vj]
    if wheel_limit is not None:
        angular(plant.base,bv,45.)
        target_joint_accel += 2.*(q_hold-data.qpos[plant.qj])
    matrices.extend((.14*A[vj],.5*internal_W,.06*np.eye(m.nu)))
    targets.extend((.14*(target_joint_accel-accel_bias[vj]),-.5*internal_bias,np.zeros(m.nu)))
    M,z=np.vstack(matrices),np.concatenate(targets)
    candidate = np.linalg.lstsq(M,z,rcond=None)[0]

    dt = m.opt.timestep
    q,dq = data.qpos[plant.qj],data.qvel[vj]
    # Brake to a joint-range boundary at or below the physical acceleration cap.
    lower_speed = -np.minimum(plant.speed,np.sqrt(2.*3.6*np.maximum(0.,q-plant.range[:,0])))
    upper_speed = np.minimum(plant.speed,np.sqrt(2.*3.6*np.maximum(0.,plant.range[:,1]-q)))
    lower = np.maximum(-3.6,(lower_speed-dq)/dt)-accel_bias[vj]
    upper = np.minimum(3.6,(upper_speed-dq)/dt)-accel_bias[vj]
    rows = A[vj]
    if wheel_limit is not None:
        wj = plant.wj
        spin = data.qvel[wj]
        rows = np.vstack((rows,A[wj]))
        lower = np.r_[lower,(-wheel_limit-spin)/dt-accel_bias[wj]]
        upper = np.r_[upper,(wheel_limit-spin)/dt-accel_bias[wj]]

    def load_margin(command):
        wrench = (wrench_bias+W@command).reshape(2,6)
        return .8-np.linalg.norm(wrench[:,:3],axis=1)/50-np.linalg.norm(wrench[:,3:],axis=1)/2

    def verified(command):
        bound = rows@command
        return (np.all(np.isfinite(command)) and np.all(abs(command)<=plant.torque+1e-9)
                and np.all(bound>=lower-1e-8) and np.all(bound<=upper+1e-8)
                and np.min(load_margin(command))>=-1e-9)

    if verified(candidate):
        return candidate

    def error(command):
        residual = M@command-z
        return .5*residual@residual

    if np.any(lower>upper):
        return None
    result = minimize(error,np.clip(candidate,-plant.torque,plant.torque),method="SLSQP",
        jac=lambda command:M.T@(M@command-z),bounds=list(zip(-plant.torque,plant.torque)),
        constraints=[LinearConstraint(rows,lower,upper),dict(type="ineq",fun=load_margin)],
        options={"ftol":1e-10,"maxiter":65})
    return result.x if result.success and verified(result.x) else None
