"""Map world-frame interface wrenches to the target COM and split them."""

from dataclasses import dataclass

import numpy as np

from v6_mujoco.dual_chain.dynamics import grasp_block


WRENCH_SCALE = np.repeat([50., 2.], 3)
PORT_SCALE = np.tile(WRENCH_SCALE, 2)


@dataclass(frozen=True)
class Grasp:
    matrix: np.ndarray
    scaled: np.ndarray
    internal_basis: np.ndarray

    def split(self, wrench):
        """Return physical net, minimum-metric motion wrench and internal wrench."""
        normalized = np.asarray(wrench) / PORT_SCALE
        internal = (normalized @ self.internal_basis) @ self.internal_basis.T
        return normalized @ self.scaled.T * WRENCH_SCALE, (normalized - internal) * PORT_SCALE, internal * PORT_SCALE


def grasp_matrix(port_positions, center):
    """Ports and center use the same world frame, with force before moment."""
    matrix = np.hstack([grasp_block(position - center) for position in port_positions])
    scaled = matrix * PORT_SCALE[None, :] / WRENCH_SCALE[:, None]
    _, singular, right = np.linalg.svd(scaled, full_matrices=True)
    if singular[-1] <= 1.e-10 * singular[0]:
        raise ValueError("The scaled grasp matrix lost row rank")
    return Grasp(matrix, scaled, right[6:].T)


def carried_preload(positions, observed, maximum):
    """Bound the measured squeeze retained at handover in the bilateral weld."""
    axis = positions[1] - positions[0]
    axis = axis / np.linalg.norm(axis)
    squeeze = .5 * (observed[0, :3] - observed[1, :3]) @ axis
    return float(np.clip(squeeze, 0., maximum))


def preload_wrench(positions, force):
    direction = positions[1] - positions[0]
    vector = force * direction / np.linalg.norm(direction)
    return np.r_[vector, np.zeros(3), -vector, np.zeros(3)]
