"""Centroidal rigid-motion projection and the local relative-energy power."""

from dataclasses import dataclass

import mujoco
import numpy as np

from v6_mujoco.adaptive_capture.contracts import skew


@dataclass(frozen=True)
class LockedMotion:
    center: np.ndarray
    rigid: np.ndarray
    momentum: np.ndarray
    inertia: np.ndarray
    inertia_rate: np.ndarray
    twist: np.ndarray
    omega_rate: np.ndarray
    relative_velocity: np.ndarray
    energy: float

    @property
    def geometry_power(self):
        omega = self.twist[3:]
        return float(.5 * omega @ self.inertia_rate @ omega)


def rigid_modes(plant, data):
    center = data.subtree_com[0].copy()
    rigid = np.zeros((plant.model.nv, 6))
    for body, indices in ((plant.base, plant.bv), (plant.target, plant.tv)):
        rigid[indices[:3], :3] = np.eye(3)
        rigid[indices[:3], 3:] = -skew(data.xpos[body] - center)
        rigid[indices[3:], 3:] = data.xmat[body].reshape(3, 3).T
    return center, rigid


def locked_inertia_rate(model, data, center, center_velocity):
    bodies = np.flatnonzero(model.body_mass > 0.)
    velocity = np.empty((len(bodies), 6))
    for row, body in zip(velocity, bodies):
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, int(body), row, 0)

    rotation = data.ximat[bodies].reshape(-1, 3, 3)
    inertia = (rotation * model.body_inertia[bodies, None, :]) @ rotation.transpose(0, 2, 1)
    generators = np.array([skew(omega) for omega in velocity[:, :3]])
    spin = np.sum(generators @ inertia - inertia @ generators, axis=0)
    radius = data.xipos[bodies] - center
    weighted_rate = model.body_mass[bodies, None] * (velocity[:, 3:] - center_velocity)
    orbital = radius.T @ weighted_rate
    return spin + 2. * np.trace(orbital) * np.eye(3) - orbital - orbital.T


def locked_motion(plant, data, mass):
    center, rigid = rigid_modes(plant, data)
    projection = mass @ rigid
    collective_inertia = rigid.T @ projection
    momentum = projection.T @ data.qvel
    twist = np.linalg.solve(collective_inertia, momentum)
    relative = data.qvel - rigid @ twist
    inertia = collective_inertia[3:, 3:]
    inertia_rate = locked_inertia_rate(plant.model, data, center, twist[:3])
    omega_rate = np.linalg.solve(inertia, -inertia_rate @ twist[3:])
    return LockedMotion(center, rigid, momentum, inertia, inertia_rate, twist, omega_rate,
                        relative, float(.5 * relative @ mass @ relative))


def relative_power(plant, data, motion, response):
    """Return (offset, slope) of nominal dK_rel/dt versus a torque increment.

    Treat P and H_C as fixed. Native weld power remains in the expression.
    """
    actuator = data.qvel[plant.vj]
    weld_velocity = response.jacobian @ data.qvel
    offset = (actuator @ response.origin + data.qfrc_passive @ data.qvel
              + weld_velocity @ response.multiplier + motion.geometry_power)
    return float(offset), actuator + weld_velocity @ response.multiplier_map
