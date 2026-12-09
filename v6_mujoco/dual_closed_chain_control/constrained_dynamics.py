"""Ideal bilateral dynamics and the separate MuJoCo soft-weld model."""

from dataclasses import dataclass

import mujoco
import numpy as np

from v6_mujoco.dual_chain.allocation import wrench_response
from v6_mujoco.dual_chain.dynamics import closed_response
from v6_mujoco.mission_audit.physics import constraint_jacobian


@dataclass(frozen=True)
class SoftWeldResponse:
    """Acceleration, weld force and target-port wrench affine in total torque."""

    origin: np.ndarray
    acceleration: np.ndarray
    acceleration_map: np.ndarray
    wrench: np.ndarray
    wrench_map: np.ndarray
    multiplier: np.ndarray
    multiplier_map: np.ndarray
    jacobian: np.ndarray
    regularizer: np.ndarray
    reference: np.ndarray
    condition: float

    def at(self, torque):
        delta = torque - self.origin
        return (self.acceleration + self.acceleration_map @ delta,
                self.wrench + self.wrench_map @ delta,
                self.multiplier + self.multiplier_map @ delta)


def bilateral_inverse(mass, jacobian):
    """Return ideal tangent mobility and its constraint Schur complement."""
    if np.linalg.matrix_rank(jacobian) != jacobian.shape[0]:
        raise ValueError("Ideal bilateral rows must be independent")
    inverse_mass = np.linalg.solve(mass, np.eye(len(mass)))
    lift = inverse_mass @ jacobian.T
    schur = jacobian @ lift
    return inverse_mass - lift @ np.linalg.solve(schur, lift.T), schur


def ideal_acceleration(mass, jacobian, generalized_force, convective):
    """Solve M a = generalized_force + J^T lambda, J a = -Jdot v."""
    inverse, schur = bilateral_inverse(mass, jacobian)
    lift = np.linalg.solve(mass, jacobian.T)
    free = np.linalg.solve(mass, generalized_force)
    multiplier = np.linalg.solve(schur, -convective - jacobian @ free)
    return inverse @ generalized_force - lift @ np.linalg.solve(schur, convective), multiplier


def ideal_kinematics(plant, data, ports):
    """Near closure, tool minus target world twist and its convective term."""
    jacobian = np.vstack([port.relative_J for port in ports])
    derivatives = []
    for sites in zip(plant.tool, plant.goal):
        pair = []
        for site in sites:
            linear = np.zeros((3, plant.model.nv))
            angular = np.zeros_like(linear)
            mujoco.mj_jacDot(plant.model, data, linear, angular, data.site_xpos[site],
                             plant.model.site_bodyid[site])
            pair.append(np.vstack((linear, angular)) @ data.qvel)
        derivatives.append(pair[0] - pair[1])
    return jacobian, np.concatenate(derivatives)


def soft_weld_response(plant, data, mass, ports):
    """Use the live equality reference and regularization of the nominal plant."""
    equality = data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    if data.nefc != 12 or not np.all(equality):
        raise ValueError("Expected two active welds and no other constraints")
    expected_ids = np.repeat(np.sort(plant.welds), 6)
    if not np.array_equal(np.sort(data.efc_id), expected_ids):
        raise ValueError("Unexpected equality rows in dual-lock mode")
    jacobian = constraint_jacobian(plant.model, data)
    regularizer = data.efc_R.copy()
    reference = data.efc_aref.copy()
    if not (np.isfinite(jacobian).all() and np.isfinite(reference).all()
            and np.isfinite(regularizer).all() and np.all(regularizer >= 0.)):
        raise ValueError("Invalid nominal equality response")
    lift = np.linalg.solve(mass, jacobian.T)
    schur = jacobian @ lift + np.diag(regularizer)
    scale = np.sqrt(np.diag(schur))
    if np.any(scale <= 0.) or not np.isfinite(scale).all():
        raise ValueError("Nonpositive soft-weld response diagonal")
    condition = float(np.linalg.cond(schur / scale[:, None] / scale[None, :]))
    if condition > 1.e8 or not np.isfinite(condition):
        raise ValueError("Ill-conditioned normalized soft-weld response")
    accel_map, lambda_map, rows, ids = closed_response(plant, data, mass)
    multiplier = np.linalg.solve(schur, reference - jacobian @ data.qacc_smooth)
    port_maps = wrench_response(plant, ports, np.column_stack((lambda_map, multiplier)),
                                rows, ids)
    return SoftWeldResponse(data.ctrl.copy(), data.qacc_smooth + lift @ multiplier, accel_map,
                            port_maps[:, -1], port_maps[:, :-1], multiplier, lambda_map,
                            jacobian, regularizer, reference, condition)
