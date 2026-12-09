"""Instantaneous frictionless impact under ideal existing welds."""

from dataclasses import dataclass
from itertools import combinations

import numpy as np
from scipy.linalg import solve_triangular

from .kinematics import capture_geometry, rigid_velocity_map


PORT_LENGTH_M = .10
SPATIAL_SCALE = np.repeat([1., PORT_LENGTH_M], 3)


def active_weld_jacobian(geometry, locked):
    return (geometry.relative_jacobian_W[np.asarray(locked, dtype=bool)]
            * SPATIAL_SCALE[None, :, None]).reshape(-1, geometry.relative_jacobian_W.shape[-1])


def constrained_inverse_mass(mass, constraints):
    """Work-conjugate mobility with increments tangent to the supplied rows."""
    factor = np.linalg.cholesky(mass)
    inverse_factor = solve_triangular(factor, np.eye(len(mass)), lower=True)
    whitened = constraints @ inverse_factor.T
    if len(whitened):
        _, singular, right = np.linalg.svd(whitened, full_matrices=True)
        tolerance = max(whitened.shape) * np.finfo(float).eps * singular[0]
        rank = int(np.count_nonzero(singular > tolerance))
        free = right[rank:] @ inverse_factor
    else:
        free = inverse_factor
    return free.T @ free


@dataclass(frozen=True)
class NormalImpact:
    impulse_Ns: np.ndarray
    velocity_increment: np.ndarray
    separating_before_m_s: np.ndarray
    separating_after_m_s: np.ndarray


def normal_impact(mobility, jacobian, velocity, restitution=0.):
    """Enumerate the unilateral active sets for one or two contact normals."""
    if not 0. <= restitution <= 1. or not 1 <= len(jacobian) <= 2:
        raise ValueError("Expected one or two normal rows and restitution in [0, 1]")
    before = jacobian @ velocity
    gram = jacobian @ mobility @ jacobian.T
    offset = before + restitution * np.minimum(before, 0.)
    tolerance = 1e-10
    for count in range(len(before) + 1):
        for indexes in combinations(range(len(before)), count):
            active = np.asarray(indexes, dtype=int)
            impulse = np.zeros_like(before)
            if count:
                block = gram[np.ix_(active, active)]
                impulse[active] = np.linalg.lstsq(block, -offset[active], rcond=None)[0]
            error = gram @ impulse + offset
            if (np.min(impulse) >= -tolerance and np.min(error) >= -tolerance
                    and np.all(np.abs(error[active]) <= tolerance)):
                impulse = np.maximum(impulse, 0.)
                dv = mobility @ jacobian.T @ impulse
                return NormalImpact(impulse, dv, before, before + jacobian @ dv)
    raise ValueError("No admissible normal impulse for the prescribed constraints")


def predict(plant, data, mass, approaching, locked, origin_W, restitution=0.):
    """Weld-compatible impulse prediction on a forwarded pre-contact state."""
    approaching = np.asarray(approaching, dtype=int)
    geometry = capture_geometry(plant, data)
    J6 = geometry.relative_jacobian_W[approaching]
    outward = -geometry.rotation_W[approaching, :, 2]
    Jn = np.einsum("ki,kij->kj", outward, J6[:, :3])
    weld = active_weld_jacobian(geometry, locked)
    inverse = constrained_inverse_mass(mass, weld)
    space = J6.reshape(-1, len(mass))
    free = np.linalg.solve(mass, Jn.T)
    inverse_direction = np.diag(Jn @ inverse @ Jn.T)
    inverse_free_direction = np.einsum("ij,ji->i", Jn, free)
    if np.any(inverse_direction <= 1e-12):
        raise ValueError("Contact direction has no constrained mobility")
    impulse = normal_impact(inverse, Jn, data.qvel, restitution)
    force_W = outward * impulse.impulse_Ns[:, None]
    moment_W = np.cross(geometry.position_W[approaching] - origin_W, force_W)
    contact_mobility = space @ inverse @ space.T
    scale = np.tile(SPATIAL_SCALE, len(approaching))
    equivalent_inertia = np.linalg.pinv(
        scale[:, None] * contact_mobility * scale[None, :], rcond=1e-10, hermitian=True)
    constraint_wrenches = np.empty((0, 6))
    if len(weld):
        response = np.linalg.solve(mass, weld.T)
        right = -weld @ free @ impulse.impulse_Ns
        reactions = np.linalg.lstsq(weld @ response, right, rcond=1e-10)[0]
        constraint_wrenches = reactions.reshape(-1, 6) * SPATIAL_SCALE
    rigid = rigid_velocity_map(plant, data, origin_W)
    robot = rigid.copy()
    robot[plant.tv] = 0.
    change = mass @ impulse.velocity_increment
    body_rotation = data.xmat[plant.base].reshape(3, 3)
    return dict(ports=approaching, prior_weld_ports=np.flatnonzero(locked),
                point_W_m=geometry.position_W[approaching],
                outward_normal_W=outward, restitution=restitution,
                inverse_contact_inertia=contact_mobility,
                equivalent_contact_inertia_scaled=equivalent_inertia,
                existing_weld_impulse_on_robot_W=constraint_wrenches,
                direction_mass_kg=1. / inverse_direction,
                free_direction_mass_kg=1. / inverse_free_direction,
                relative_twist_W=J6 @ data.qvel,
                separating_before_m_s=impulse.separating_before_m_s,
                separating_after_m_s=impulse.separating_after_m_s,
                normal_impulse_Ns=impulse.impulse_Ns,
                linear_impulse_on_robot_W_Ns=force_W,
                angular_impulse_on_robot_W_Nms=moment_W,
                base_velocity_increment_W=np.r_[impulse.velocity_increment[plant.bv[:3]],
                    body_rotation @ impulse.velocity_increment[plant.bv[3:]]],
                robot_momentum_increment_W=robot.T @ change,
                total_momentum_increment_W=rigid.T @ change,
                weld_velocity_increment_residual=float(np.linalg.norm(weld @ impulse.velocity_increment)))
