"""Actuator reachability of net and internal wrench at a fixed plant state."""

import numpy as np

from .grasp_matrix import PORT_SCALE


def spectrum(matrix, *, effective_threshold=1.e-3, reference=0.):
    """Numerical rank and effective rank at the reported relative resolution."""
    u, singular, vh = np.linalg.svd(matrix, full_matrices=True)
    leading = float(singular[0]) if singular.size else 0.
    scale = max(leading, reference)
    rank = int(np.sum(singular > max(matrix.shape) * np.finfo(float).eps * scale))
    effective = int(np.sum(singular > effective_threshold * scale))
    return dict(singular_values=singular, rank=rank, effective_rank=effective,
                condition=float(leading / singular[-1]) if rank == min(matrix.shape) and rank else None,
                kernel=vh[rank:].T, image=u[:, :rank])


def realizability(grasp, wrench_map, torque_scale):
    actuator_map = wrench_map * torque_scale[None, :] / PORT_SCALE[:, None]
    net = grasp.scaled @ actuator_map
    internal = grasp.internal_basis.T @ actuator_map
    net_info = spectrum(net)
    return dict(grasp=spectrum(grasp.scaled), net=net_info,
                joint=spectrum(np.vstack((net, internal))),
                internal=spectrum(internal),
                fixed_net_internal=spectrum(internal @ net_info["kernel"],
                                            reference=np.linalg.norm(actuator_map, ord=2)))
