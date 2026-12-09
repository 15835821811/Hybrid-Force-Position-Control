"""Weighted acceleration, internal-wrench and torque tasks for D2–D5."""

from dataclasses import dataclass

import numpy as np

from .grasp_matrix import PORT_SCALE


@dataclass(frozen=True)
class Tasks:
    internal: bool = False
    base_and_posture: bool = False
    energy: bool = False
    stride: int = 1


METHODS = {
    "D2": Tasks(),
    "D3": Tasks(internal=True),
    "D4": Tasks(internal=True, base_and_posture=True),
    "D5": Tasks(internal=True, base_and_posture=True, energy=True),
    "D5_no_internal": Tasks(base_and_posture=True, energy=True),
    "D5_no_base": Tasks(internal=True, energy=True),
    "D5_4ms": Tasks(internal=True, base_and_posture=True, energy=True, stride=2),
    "D5_no_energy": Tasks(internal=True, base_and_posture=True),
}

OBJECT_DAMPING_PER_S = np.repeat([4.5, 5.5], 3)
OBJECT_ACCEL_SCALE = np.repeat([.03, .12], 3)
ENERGY_RATE_PER_S = 5.
SOLVER_TIMEOUT_S = .10
PRELOAD_DECAY_S = .35


def tracking_tasks(plant, data, response, modes, object_motion, base_motion, grasp,
                   observed, reference, hold_position):
    size = plant.model.nu
    rows, targets = [], []

    def track(mapping, bias, desired, scale):
        scale = np.broadcast_to(scale, len(mapping))
        rows.append(mapping * scale[:, None])
        targets.append((desired - bias) * scale)

    track(object_motion.jacobian @ response.acceleration_map,
          object_motion.jacobian @ response.acceleration + object_motion.drift,
          -OBJECT_DAMPING_PER_S * object_motion.error, 1. / OBJECT_ACCEL_SCALE)

    dq = data.qvel[plant.vj]
    desired_joint = -3. * dq
    if modes.base_and_posture:
        q = data.qpos[plant.qj]
        if hold_position is not None:
            desired_joint += 2. * (hold_position - q)
        margin = .10
        desired_joint += 5. * (np.maximum(plant.range[:, 0] + margin - q, 0.) -
                                np.maximum(q - plant.range[:, 1] + margin, 0.))
        track(base_motion.jacobian @ response.acceleration_map,
              base_motion.jacobian @ response.acceleration + base_motion.drift,
              -3. * base_motion.error, .18 / OBJECT_ACCEL_SCALE)
    track(response.acceleration_map[plant.vj], response.acceleration[plant.vj],
          desired_joint, .65 / .40)

    if modes.internal:
        projection = grasp.internal_basis.T / PORT_SCALE
        # The measured port wrench anchors the local correction. Predicted
        # interface safety separately checks both measurement and nominal model.
        track(projection @ response.wrench_map, projection @ observed,
              projection @ reference, 12.)

    eye = np.eye(size)
    track(eye, response.origin, np.zeros(size), .10 / .10)
    track(eye, np.zeros(size), np.zeros(size), .08 / .016)
    return np.vstack(rows), np.concatenate(targets)
