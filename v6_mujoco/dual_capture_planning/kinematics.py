"""World-frame interface twists and rigid/internal motion in native DoF order."""

from dataclasses import dataclass

import mujoco
import numpy as np

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.dual_chain.dynamics import mass_matrix
from v6_mujoco.mission_audit.physics import constraint_jacobian


@dataclass(frozen=True)
class CaptureGeometry:
    position_W: np.ndarray
    rotation_W: np.ndarray
    relative_jacobian_W: np.ndarray


def capture_geometry(plant, data):
    """Twist of the hand relative to target, transported to the target site."""
    position, rotation, relative = [], [], []
    for tool, goal in zip(plant.tool, plant.goal):
        p, _, J = plant.site(data, tool)
        pg, Rg, Jg = plant.site(data, goal)
        at_goal = np.vstack((J[:3] - skew(pg - p) @ J[3:], J[3:]))
        position.append(pg.copy())
        rotation.append(Rg.copy())
        relative.append(at_goal - Jg)
    return CaptureGeometry(np.asarray(position), np.asarray(rotation), np.asarray(relative))


def rigid_velocity_map(plant, data, center_W=None):
    """Map a common twist at the system COM to native generalized velocities."""
    if center_W is None:
        center_W = data.subtree_com[0]
    velocity = np.zeros((plant.model.nv, 6))
    for body, dofs in ((plant.base, plant.bv), (plant.target, plant.tv)):
        velocity[dofs[:3], :3] = np.eye(3)
        velocity[dofs[:3], 3:] = -skew(data.xpos[body] - center_W)
        velocity[dofs[3:], 3:] = data.xmat[body].reshape(3, 3).T
    return velocity


def relative_energy(mass, rigid, velocity):
    """Kinetic energy in the mass-orthogonal complement of common motion."""
    momentum_map = rigid.T @ mass
    common = np.linalg.solve(momentum_map @ rigid, momentum_map @ velocity)
    internal = velocity - rigid @ common
    return float(.5 * internal @ mass @ internal)


def weld_rows(plant, data):
    """Read the native finite-stiffness site-weld velocity rows."""
    equality = data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    rows = equality & np.isin(data.efc_id, plant.welds)
    return constraint_jacobian(plant.model, data)[rows]


def balance_residual(plant, data):
    """Equation-of-motion check on an independently forwarded, unforced state."""
    mass = mass_matrix(plant.model, data)
    if np.any(data.qfrc_applied) or np.any(data.xfrc_applied):
        raise ValueError("The momentum model requires zero external applied force")
    return (mass @ data.qacc + data.qfrc_bias - data.qfrc_passive
            - data.qfrc_actuator - data.qfrc_constraint)
