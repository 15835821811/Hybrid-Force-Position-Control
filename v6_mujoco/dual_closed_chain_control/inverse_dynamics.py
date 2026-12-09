"""Quadratic inverse dynamics in motor increments after eliminating the weld equations."""

from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.optimize import LinearConstraint, minimize


TORQUE_UNIT_NM = .10
POWER_UNIT_W = .01


@dataclass(frozen=True)
class Solution:
    delta: np.ndarray
    slack: float
    iterations: int


def solve(task, target, safety, energy, timeout_s):
    """Return an affine-feasible optimum or its deterministic failure code."""
    columns = task.shape[1]
    lower = np.maximum(safety.lower_torque, -safety.rate) / TORQUE_UNIT_NM
    upper = np.minimum(safety.upper_torque, safety.rate) / TORQUE_UNIT_NM
    if np.any(lower > upper):
        return None, "EMPTY_TORQUE_BOX"
    matrix = safety.matrix * TORQUE_UNIT_NM
    limit = safety.limit
    task = task * TORQUE_UNIT_NM
    if energy is not None:
        offset, slope, required = energy
        energy_row = np.r_[slope * TORQUE_UNIT_NM / POWER_UNIT_W, -1.]
        matrix = np.vstack((np.column_stack((matrix, np.zeros(len(matrix)))), energy_row))
        limit = np.r_[limit, (required - offset) / POWER_UNIT_W]
        lower, upper = np.r_[lower, 0.], np.r_[upper, np.inf]
        task = np.vstack((np.column_stack((task, np.zeros(len(task)))), np.r_[np.zeros(columns), 6.]))
        target = np.r_[target, 0.]

    hessian = task.T @ task
    gradient = -task.T @ target
    start = perf_counter()
    best = np.linalg.solve(hessian, -gradient)

    def feasible(x):
        return (np.isfinite(x).all() and np.all(x >= lower - 1.e-10) and np.all(x <= upper + 1.e-10)
                and np.max(matrix @ x - limit, initial=0.) <= 5.e-10)

    iterations = 0
    if not feasible(best):
        x0 = np.clip(best, lower, upper)
        if energy is not None:
            x0[-1] = max(0., energy_row[:-1] @ x0[:-1] - limit[-1])
        answer = minimize(lambda x: (.5 * x @ hessian @ x + gradient @ x, hessian @ x + gradient),
                          x0, jac=True, method="SLSQP", bounds=list(zip(lower, upper)),
                          constraints=(LinearConstraint(matrix, -np.inf, limit),),
                          options={"ftol": 1.e-11, "maxiter": 35})
        if perf_counter() - start > timeout_s:
            return None, "SOLVER_TIMEOUT"
        if not answer.success or not feasible(answer.x):
            return None, "QP_UNCERTIFIED"
        best, iterations = answer.x, answer.nit

    if perf_counter() - start > timeout_s:
        return None, "SOLVER_TIMEOUT"
    slack = float(best[-1] * POWER_UNIT_W) if energy is not None else 0.
    return Solution(best[:columns] * TORQUE_UNIT_NM, slack, iterations), "OPTIMAL"
