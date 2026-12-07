"""Absolute angular deceleration with internal torque and bilateral wrench constraints."""

import mujoco
import numpy as np
from scipy.optimize import LinearConstraint, minimize
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.mission_audit.physics import point_jacobian


WORLD_RATE_LIMIT = np.deg2rad(.005)


def wrench_response(plant, ports, derivative, weld_J, eq_ids):
    rows = []
    for i, port in enumerate(ports):
        keep = eq_ids==plant.welds[i]
        force_map = weld_J[keep].T@derivative[keep]
        rows.append(np.linalg.solve(port.target_J[:,plant.tv].T,force_map[plant.tv]))
    return np.vstack(rows)


def translation_hold(plant, data, fixed_position_B):
    """Relative COM acceleration after removing base translation and rotation."""
    m = plant.model
    b,t = plant.base,plant.target
    p_b,p_t = data.xpos[b],data.xipos[t]
    B,T = (point_jacobian(m,data,body,p) for body,p in ((b,p_b),(t,p_t)))
    D=[]
    for body,p in ((b,p_b),(t,p_t)):
        jv,jw=np.zeros((3,m.nv)),np.zeros((3,m.nv))
        mujoco.mj_jacDot(m,data,jv,jw,p,body)
        D.append(np.vstack((jv,jw))@data.qvel)
    r = p_t-p_b
    rdot = (T[:3]-B[:3])@data.qvel
    w = B[3:]@data.qvel
    vrel = rdot-np.cross(w,r)
    J = T[:3]-B[:3]+skew(r)@B[3:]
    bias = D[1][:3]-D[0][:3]+skew(r)@D[0][3:]-np.cross(w,rdot)-np.cross(w,vrel)
    desired = 2.*(data.xmat[b].reshape(3,3)@fixed_position_B-r)-4.5*vrel
    return J,desired-bias


def allocate(plant, data, ports, load, response, q_hold, wheel_limit=None, translation_reference=None,
             *, target_attitude_W=None, attitude_gain=.8):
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

    def angular(body, dofs, weight, attitude=None):
        R = data.xmat[body].reshape(3,3)
        dofs = dofs[3:]
        target = -3.5*data.qvel[dofs]
        if attitude is not None:
            target += attitude_gain*Rotation.from_matrix(R.T@attitude).as_rotvec()
        matrices.append(weight*(R@A[dofs]))
        targets.append(weight*(R@(target-accel_bias[dofs])))

    angular(plant.target,tv,45.,target_attitude_W)
    target_joint_accel = -2.*data.qvel[vj]
    joint_weight = .14
    if wheel_limit is not None:
        angular(plant.base,bv,45.)
        target_joint_accel += 2.*(q_hold-data.qpos[plant.qj])
    if translation_reference is not None:
        Jv, ref = translation_hold(plant,data,translation_reference)
        matrices.append(35.*Jv@A)
        targets.append(35.*(ref-Jv@accel_bias))
        target_joint_accel -= 4.*data.qvel[vj]
        joint_weight = .75
    matrices.extend((joint_weight*A[vj],.5*internal_W,.06*np.eye(m.nu)))
    targets.extend((joint_weight*(target_joint_accel-accel_bias[vj]),-.5*internal_bias,np.zeros(m.nu)))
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
