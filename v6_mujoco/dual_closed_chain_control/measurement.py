"""Post-latch perturbations applied to the existing public packet, at the frontend."""

from collections import deque
from dataclasses import replace

import numpy as np


class PostLockMeasurement:
    def __init__(self, frontend, parameters):
        self.frontend = frontend
        self.delay = parameters.get("pose_delay_s", 0.)
        self.sigma = np.repeat([parameters.get("force_sigma_n", 0.), parameters.get("moment_sigma_nm", 0.)], 3)
        self.rng = np.random.default_rng(parameters.get("seed", 0))
        self.poses = deque()

    def sample(self, plant, load):
        packet = self.frontend.sample(plant, load)
        if not np.all(packet.latched):
            return packet
        telemetry = packet.telemetry
        self.poses.extend(telemetry.poses)
        deliver = []
        while self.poses and self.poses[0].stamp + self.delay <= telemetry.time + 1.e-9:
            deliver.append(self.poses.popleft())
        wrench = packet.wrench_W
        if np.any(self.sigma):
            wrench = wrench + self.sigma * self.rng.standard_normal(wrench.shape)
        telemetry = replace(telemetry, poses=tuple(deliver), wrench_target_at_grasp_world=wrench.sum(axis=0))
        return replace(packet, wrench_W=wrench, telemetry=telemetry)
