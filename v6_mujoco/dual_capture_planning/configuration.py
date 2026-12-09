"""Read-only configuration measures at free, single-lock and double-lock events."""

import numpy as np

from v6_mujoco.dual_chain.dynamics import (
    free_base_joint_map, grasp_block, interfaces, single_weld_joint_map,
)
from v6_mujoco.dual_opt_capture.detumbling import WRENCH_SCALE, nominal_weld_response

from .impact_dynamics import active_weld_jacobian, constrained_inverse_mass, SPATIAL_SCALE
from .kinematics import capture_geometry, relative_energy, rigid_velocity_map


def joint_task_map(plant, data, mass):
    """Return the inherited affine joint-space map for the currently open ports."""
    locked = data.eq_active[plant.welds].astype(bool)
    ports = interfaces(plant, data)
    if np.all(locked):
        raise ValueError("There are no open ports in double lock")
    elif np.any(locked):
        mapping, _ = single_weld_joint_map(plant, data, mass)
    else:
        mapping = free_base_joint_map(plant, mass)
    task = np.vstack([port.relative_J for port, active in zip(ports, locked) if not active])
    offset = data.qvel - mapping @ data.qvel[plant.vj]
    return task @ mapping, task @ offset


def double_lock_configuration(plant, data, mass):
    """Compare the rigid tangent model and frozen soft-weld torque response."""
    if not np.all(data.eq_active[plant.welds]):
        raise ValueError("Double-lock configuration requires two active welds")
    geometry = capture_geometry(plant, data)
    weld = active_weld_jacobian(geometry, [True, True])
    rigid = rigid_velocity_map(plant, data)
    inverse = constrained_inverse_mass(mass, weld)
    v_free = data.qvel - inverse @ mass @ data.qvel
    v_projected = data.qvel - v_free
    momentum_error = rigid.T @ mass @ (v_projected - data.qvel)
    joint_acceleration = inverse[np.ix_(plant.vj, plant.vdrive)]
    ideal_weld_spectrum = np.linalg.svd(joint_acceleration, compute_uv=False)
    metrics = dict(rigid_projection_relative_energy_J=relative_energy(mass, rigid, v_projected),
                   measured_relative_energy_J=relative_energy(mass, rigid, data.qvel),
                   projected_momentum_error=float(np.linalg.norm(momentum_error)),
                   ideal_joint_acceleration_singular_values=ideal_weld_spectrum,
                   ideal_internal_joint_rank=int(np.linalg.matrix_rank(joint_acceleration)))
    port_model = interfaces(plant, data)
    try:
        _, wrench, _ = nominal_weld_response(plant, data, mass, port_model)
    except (ValueError, np.linalg.LinAlgError) as error:
        metrics["soft_response_unavailable"] = str(error)
        return metrics
    grasp = np.hstack([grasp_block(p.target_p - data.xipos[plant.target]) for p in port_model])
    metrics.update(port_load_response_singular_values=np.linalg.svd(
                       np.tile(WRENCH_SCALE, 2)[:, None] * wrench, compute_uv=False),
                   target_net_wrench_response_singular_values=np.linalg.svd(
                       SPATIAL_SCALE[:, None] * (grasp @ wrench), compute_uv=False))
    return metrics
