"""Causal, world-frame kinematics for the ideal target measurement."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import skew


@dataclass(frozen=True)
class Motion:
    position: np.ndarray
    rotation: np.ndarray
    twist: np.ndarray
    acceleration: np.ndarray


@dataclass(frozen=True)
class TargetState:
    stamp: float
    center: Motion


def point_derivative(model, data, body, point):
    """Return Jdot in world axes at a material point currently at point."""
    derivative = np.empty((6, model.nv))
    mujoco.mj_jacDot(model, data, derivative[:3], derivative[3:], point, body)
    return derivative


def point_motion(model, data, body, point, rotation, jacobian=None):
    if jacobian is None:
        jacobian = np.empty((6, model.nv))
        mujoco.mj_jac(model, data, jacobian[:3], jacobian[3:], point, body)
    bias = point_derivative(model, data, body, point) @ data.qvel
    return Motion(point.copy(), rotation.copy(), jacobian @ data.qvel, jacobian @ data.qacc + bias)


def read_target(plant):
    """Sample only the current target COM, with the command already on the plant."""
    data, body = plant.data, plant.target
    center = point_motion(plant.model, data, body, data.xipos[body], data.xmat[body].reshape(3, 3))
    return TargetState(float(data.time), center)


def transported_motion(motion, local_offset, local_rotation=None, local_velocity=None, local_acceleration=None):
    """Transport [linear, angular] motion to a point moving in the body frame."""
    R = motion.rotation
    offset = R @ local_offset
    rate = np.zeros(3) if local_velocity is None else R @ local_velocity
    second = np.zeros(3) if local_acceleration is None else R @ local_acceleration
    v, omega = motion.twist[:3], motion.twist[3:]
    a, alpha = motion.acceleration[:3], motion.acceleration[3:]
    omega_offset = np.cross(omega, offset)
    acceleration = a + np.cross(alpha, offset) + np.cross(omega, omega_offset) + 2. * np.cross(omega, rate) + second
    rotation = R if local_rotation is None else R @ local_rotation
    return Motion(motion.position + offset, rotation, np.r_[v + omega_offset + rate, omega],
                  np.r_[acceleration, alpha])


def quintic_state(time, duration):
    u = np.clip(time / duration, 0., 1.)
    return (u**3 * (10. - 15. * u + 6. * u * u),
            30. * u**2 * (1. - u)**2 / duration,
            60. * u * (1. - u) * (1. - 2. * u) / duration**2)


def left_jacobian(angle, rate):
    """SO(3) exponential derivative for a world-frame angular velocity."""
    cross, cross_rate = skew(angle), skew(rate)
    square = cross @ cross
    theta = np.linalg.norm(angle)
    mixed = angle @ rate
    if theta < 1e-3:
        x = theta**2
        a = .5 - x / 24. + x * x / 720.
        b = 1. / 6. - x / 120. + x * x / 5040.
        da = (-1. / 12. + x / 180.) * mixed
        db = (-1. / 60. + x / 1260.) * mixed
    else:
        s, c = np.sin(theta), np.cos(theta)
        a, b = (1. - c) / theta**2, (theta - s) / theta**3
        da = (s / theta - 2. * a) * mixed / theta**2
        db = ((1. - c) / theta**2 - 3. * b) * mixed / theta**2
    return (np.eye(3) + a * cross + b * square,
            da * cross + a * cross_rate + db * square + b * (cross_rate @ cross + cross @ cross_rate))


def alignment_motion(home_p, home_R, moving, moving_J, blend):
    """Differentiate the home-to-standoff path with a moving SO(3) endpoint."""
    weight, rate, second = blend
    delta = moving.position - home_p
    phi = Rotation.from_matrix(moving.rotation @ home_R.T).as_rotvec()
    J, _ = left_jacobian(phi, np.zeros(3))
    phi_dot = np.linalg.solve(J, moving.twist[3:])
    _, J_dot = left_jacobian(phi, phi_dot)
    phi_ddot = np.linalg.solve(J, moving.acceleration[3:] - J_dot @ phi_dot)
    y = weight * phi
    dy = rate * phi + weight * phi_dot
    ddy = second * phi + 2. * rate * phi_dot + weight * phi_ddot
    R = Rotation.from_rotvec(y).as_matrix() @ home_R
    Jy, Jy_dot = left_jacobian(y, dy)
    v = rate * delta + weight * moving.twist[:3]
    a = second * delta + 2. * rate * moving.twist[:3] + weight * moving.acceleration[:3]
    result = Motion(home_p + weight * delta, R, np.r_[v, Jy @ dy], np.r_[a, Jy @ ddy + Jy_dot @ dy])
    sensitivity = np.vstack((weight * moving_J[:3], weight * Jy @ np.linalg.solve(J, moving_J[3:])))
    return result, sensitivity
