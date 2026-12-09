"""World-frame object and base twist errors and their acceleration models."""

from dataclasses import dataclass

import mujoco
import numpy as np

from v6_mujoco.mission_audit.physics import point_jacobian, transport_velocity


@dataclass(frozen=True)
class RelativeMotion:
    jacobian: np.ndarray
    error: np.ndarray
    drift: np.ndarray


def jacobian_drift(model, data, body, point):
    linear = np.zeros((3, model.nv))
    angular = np.zeros_like(linear)
    mujoco.mj_jacDot(model, data, linear, angular, point, body)
    return np.r_[linear @ data.qvel, angular @ data.qvel]


def corotation_error(model, data, body, point, motion):
    jacobian = point_jacobian(model, data, body, point)
    radius = point - motion.center
    omega = motion.twist[3:]
    velocity = (jacobian @ data.qvel)[:3]
    reference = transport_velocity(motion.twist[:3], omega, radius)
    reference_rate = np.cross(motion.omega_rate, radius) + np.cross(omega, velocity - motion.twist[:3])
    drift = jacobian_drift(model, data, body, point) - np.r_[reference_rate, motion.omega_rate]
    return RelativeMotion(jacobian, jacobian @ data.qvel - np.r_[reference, omega], drift)
