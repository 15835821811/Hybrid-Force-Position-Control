"""Predictive hard gates and independently checked fallback candidates."""

from dataclasses import dataclass
from itertools import product

import mujoco
import numpy as np

from v6_mujoco.dual_opt_capture.detumbling import load_utilization
from v6_mujoco.mission_audit.physics import point_jacobian
from v6_mujoco.symmetric_dual.contract import LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT, PREDICTED_LOAD

from .grasp_matrix import PORT_SCALE


ACCELERATION_LIMIT = 3.65
POSE_SCALE = np.repeat([LOAD_POSITION_LIMIT, LOAD_ROTATION_LIMIT] * 2, 3)
SIGNS3 = np.array(list(product((-1., 1.), repeat=3)))
SIGNS6 = np.array(list(product((-1., 1.), repeat=6)))
CLEARANCE_BUFFER_M = .008
TOLERANCE = 1.e-9


@dataclass(frozen=True)
class Safety:
    lower_torque: np.ndarray
    upper_torque: np.ndarray
    rate: float
    matrix: np.ndarray
    limit: np.ndarray
    exact_matrix: np.ndarray
    exact_limit: np.ndarray
    load_maps: np.ndarray
    load_offsets: np.ndarray
    closure_map: np.ndarray
    closure_offset: np.ndarray
    clearance_pairs: tuple

    def verify(self, delta, *, rate=True):
        if (not np.isfinite(delta).all() or np.any(delta < self.lower_torque - TOLERANCE)
                or np.any(delta > self.upper_torque + TOLERANCE)
                or (rate and np.any(abs(delta) > self.rate + TOLERANCE))):
            return False
        load = self.load_offsets + self.load_maps @ delta
        closure = self.closure_offset + self.closure_map @ delta
        return (np.all(self.exact_matrix @ delta <= self.exact_limit + TOLERANCE)
                and np.all(np.linalg.norm(closure, axis=-1) <= 1. + TOLERANCE)
                and np.max(load_utilization(load.reshape(2, 12)[0])) <= PREDICTED_LOAD + TOLERANCE
                and np.max(load_utilization(load.reshape(2, 12)[1])) <= PREDICTED_LOAD + TOLERANCE)


def joint_limits(plant, data):
    dt = plant.model.opt.timestep
    q = data.qpos[plant.qj]
    dq = data.qvel[plant.vj]
    q_min, q_max = plant.range.T
    if np.any(q < q_min) or np.any(q > q_max) or np.any(abs(dq) > plant.speed):
        raise ValueError("Joint position or speed is outside the original limit")
    brake_lo = -np.minimum(plant.speed, np.sqrt(2. * ACCELERATION_LIMIT * (q - q_min)))
    brake_hi = np.minimum(plant.speed, np.sqrt(2. * ACCELERATION_LIMIT * (q_max - q)))
    lower = np.maximum.reduce((-np.full_like(dq, ACCELERATION_LIMIT), (brake_lo - dq) / dt,
                               2. * (q_min - q - dt * dq) / dt**2))
    upper = np.minimum.reduce((np.full_like(dq, ACCELERATION_LIMIT), (brake_hi - dq) / dt,
                               2. * (q_max - q - dt * dq) / dt**2))
    return lower, upper


def clearance_constraints(plant, data, response):
    model, dt = plant.model, plant.model.opt.timestep
    matrix, rhs, close = [], [], []
    segment = np.empty(6)
    for pair in plant.collision_pairs:
        limit = .001 if pair.category == "target" else .04
        cutoff = limit + CLEARANCE_BUFFER_M
        distance = mujoco.mj_geomDistance(model, data, pair.geom_a, pair.geom_b, cutoff, segment)
        if distance < limit:
            raise ValueError(f"Nominal minimum clearance: {pair.name}")
        if distance >= cutoff:
            continue
        a, b = segment.reshape(2, 3)
        direction = (b - a) / np.linalg.norm(b - a)
        jac_a = point_jacobian(model, data, int(model.geom_bodyid[pair.geom_a]), a)[:3]
        jac_b = point_jacobian(model, data, int(model.geom_bodyid[pair.geom_b]), b)[:3]
        row = direction @ (jac_b - jac_a)
        matrix.append(-.5 * dt**2 * row @ response.acceleration_map)
        rhs.append(distance + dt * row @ data.qvel + .5 * dt**2 * row @ response.acceleration - limit)
        close.append((pair, limit))
    return np.array(matrix).reshape(-1, plant.model.nu), np.array(rhs), tuple(close)


def predict(plant, data, ports, observed, response, relative_jacobian, drift, slew):
    dt = plant.model.opt.timestep
    if (not np.isfinite(observed).all() or not np.isfinite(data.qacc).all()
            or np.max(load_utilization(observed)) > PREDICTED_LOAD
            or any(np.linalg.norm(port.p_error) > LOAD_POSITION_LIMIT
                   or np.linalg.norm(port.r_error) > LOAD_ROTATION_LIMIT for port in ports)):
        raise ValueError("Measured load, pose or acceleration cannot certify post-lock control")

    # Enforce the same acceleration envelope on nominal and sensor-based offsets.
    lower, upper = joint_limits(plant, data)
    nominal, measured = response.acceleration[plant.vj], data.qacc[plant.vj]
    acceleration_map = response.acceleration_map[plant.vj]
    collision, limits, nearby = clearance_constraints(plant, data, response)
    exact_matrix = np.vstack((acceleration_map, -acceleration_map, collision))
    exact_limit = np.r_[upper - np.maximum(nominal, measured), np.minimum(nominal, measured) - lower, limits]

    feedback_cap = np.tile(np.repeat([.12, .008], 3), 2)
    feedback = np.clip(.12 * (observed - response.wrench), -feedback_cap, feedback_cap)
    loads = np.stack((response.wrench + feedback, observed))
    load_map = np.broadcast_to(response.wrench_map, (2, *response.wrench_map.shape))

    position = np.concatenate([np.r_[port.p_error, port.r_error] for port in ports])
    closure = position - dt * (relative_jacobian @ data.qvel)
    closure -= .5 * dt**2 * (relative_jacobian @ response.acceleration + drift)
    closure_map = -.5 * dt**2 * relative_jacobian @ response.acceleration_map
    normalized_load = (loads / PORT_SCALE).reshape(4, 6)
    normalized_load_map = (load_map / PORT_SCALE[:, None]).reshape(4, 6, -1)
    normalized_closure = (closure / POSE_SCALE).reshape(4, 3)
    normalized_closure_map = (closure_map / POSE_SCALE[:, None]).reshape(4, 3, -1)
    # |F|_2/50 + |M|_2/2 <= |D_i^-1 w_i|_1. Each sign yields a
    # linear inequality, so the optimized feasible region is conservative.
    blocks = (exact_matrix, (SIGNS6 @ normalized_load_map).reshape(-1, plant.model.nu),
              (SIGNS3 @ normalized_closure_map).reshape(-1, plant.model.nu))
    bounds = (exact_limit, (PREDICTED_LOAD - normalized_load @ SIGNS6.T).ravel(),
              (1. - normalized_closure @ SIGNS3.T).ravel())
    return Safety(-plant.torque - response.origin, plant.torque - response.origin,
                  slew * dt, np.vstack(blocks), np.concatenate(bounds), exact_matrix, exact_limit,
                  load_map, loads, normalized_closure_map, normalized_closure, nearby)


def check_next_clearance(plant, data, response, delta, pairs, scratch):
    """Check the local next-pose approximation on pairs near a distance gate."""
    if not pairs:
        return True
    model = plant.model
    dt = model.opt.timestep
    acceleration = response.acceleration + response.acceleration_map @ delta
    scratch.qpos[:] = data.qpos
    mujoco.mj_integratePos(model, scratch.qpos, data.qvel + .5 * dt * acceleration, dt)
    mujoco.mj_kinematics(model, scratch)
    segment = np.empty(6)
    return all(mujoco.mj_geomDistance(model, scratch, pair.geom_a, pair.geom_b,
                                     limit + .001, segment) >= limit for pair, limit in pairs)
