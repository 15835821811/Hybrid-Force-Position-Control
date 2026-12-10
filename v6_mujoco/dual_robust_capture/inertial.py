"""Impulse regression and physical projection in the target geometry frame."""

from collections import deque

import numpy as np

from v6_mujoco.adaptive_capture.contracts import skew


PRIOR = np.array([20., 0., 0., 0., .3, .3, .3, 0., 0., 0.])
PARAMETER_SCALE = np.array([6., .4, .4, .4, .09, .09, .09, .05, .05, .05])
WINDOW_S = .16
UPDATE_S = .04


def spatial_inertia(theta):
    """Linear-first spatial inertia about the fixed body origin."""
    mass, first = theta[0], theta[1:4]
    xx, yy, zz, xy, xz, yz = theta[4:]
    tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    cross = skew(first)
    return np.block([[mass * np.eye(3), -cross], [cross, tensor]])


BASIS = np.stack([spatial_inertia(row) for row in np.eye(10)], axis=-1)


def target_parameters(theta):
    mass, first = theta[0], theta[1:4]
    center = first / mass
    centroidal = spatial_inertia(theta)[3:, 3:] - mass * (np.eye(3) * (center @ center) - np.outer(center, center))
    return mass, center, centroidal


def physical_projection(theta):
    mass = float(np.clip(theta[0], 14., 26.))
    center = theta[1:4] / mass
    center *= min(1., .020 / max(np.linalg.norm(center), 1e-12))
    fixed_tensor = spatial_inertia(theta)[3:, 3:]
    shift = mass * (np.eye(3) * (center @ center) - np.outer(center, center))
    centroidal = fixed_tensor - shift
    moments, axes = np.linalg.eigh(.5 * np.trace(centroidal) * np.eye(3) - centroidal)
    moments = np.clip(moments, .105, .195)
    covariance = (axes * moments) @ axes.T
    tensor = moments.sum() * np.eye(3) - covariance + shift
    projected = np.r_[mass, mass * center, tensor[0, 0], tensor[1, 1], tensor[2, 2],
                      tensor[0, 1], tensor[0, 2], tensor[1, 2]]
    if np.linalg.eigvalsh(spatial_inertia(projected))[0] <= 0.:
        raise ValueError("Projected target spatial inertia is not positive definite")
    return projected


def impulse_terms(twist):
    velocity, omega = twist[:3], twist[3:]
    momentum = np.einsum("ijk,j->ik", BASIS, twist)
    cross = np.block([[skew(omega), np.zeros((3, 3))], [skew(velocity), skew(omega)]])
    return momentum, cross @ momentum


class InertiaEstimator:
    """Update observable directions using rolling, noise-scaled impulse windows."""

    def __init__(self, offsets):
        self.offsets = offsets
        self.theta = PRIOR.copy()
        self.sigma = PARAMETER_SCALE.copy()
        self.spectrum = np.zeros(10)
        self.rank = 0
        self.residuals = np.full(2, np.nan)
        self.history = deque(maxlen=32)
        self.samples = deque()
        self.regressions = deque(maxlen=8)
        self.last_window = -np.inf
        self.updates = 0
        self.applied = 0

    def observe(self, estimate, packet):
        self.history.append((packet.telemetry.time, estimate.R.copy(), estimate.v.copy(), estimate.w.copy()))
        if not packet.force_fresh:
            return False
        timestamp = packet.force_stamp_s
        match = next((entry for entry in reversed(self.history) if abs(entry[0] - timestamp) < 1e-9), None)
        if match is None:
            return False
        _, axes, velocity, omega = match
        force = packet.wrench_W[:, :3] @ axes
        moment = packet.wrench_W[:, 3:] @ axes + np.cross(self.offsets, force)
        momentum, convective = impulse_terms(np.r_[axes.T @ velocity, axes.T @ omega])
        wrench = np.r_[force.sum(axis=0), moment.sum(axis=0)]
        if self.samples and timestamp - self.samples[-1][0] > .002 + 1e-9:
            self.samples.clear()
            self.regressions.clear()
        self.samples.append((timestamp, momentum, convective, wrench))
        while len(self.samples) > 2 and self.samples[1][0] <= timestamp - WINDOW_S + 1e-9:
            self.samples.popleft()
        if timestamp - self.samples[0][0] < WINDOW_S - 1e-9 or timestamp - self.last_window < UPDATE_S - 1e-9:
            return False
        self.last_window = timestamp
        time, integral = np.array([row[0] for row in self.samples]), np.array([row[2] for row in self.samples])
        y = np.trapz(np.array([row[3] for row in self.samples]), time, axis=0)
        Y = self.samples[-1][1] - self.samples[0][1] + np.trapz(integral, time, axis=0)
        # Include floors for velocity-state error and correlated force/torque uncertainty.
        sigma = packet.force_wrench_uncertainty_si
        normalizer = np.maximum(np.repeat([3e-4, 3e-5], 3),
                                WINDOW_S * 2. * (sigma + np.r_[np.zeros(3), .15 * sigma[:3]]))
        self.regressions.append((Y / normalizer[:, None], y / normalizer))
        return self.fit()

    def fit(self):
        Y = np.vstack([entry[0] for entry in self.regressions])
        y = np.concatenate([entry[1] for entry in self.regressions])
        scaled = Y * PARAMETER_SCALE
        left, singular, right = np.linalg.svd(scaled, full_matrices=False)
        self.spectrum.fill(0.)
        self.spectrum[:len(singular)] = singular
        identifiable = singular >= max(1., .025 * singular[0])
        self.rank = int(np.count_nonzero(identifiable))
        residual = y - Y @ self.theta
        self.residuals[:] = np.sqrt(np.mean(residual**2))
        self.updates += 1
        if not self.rank or self.residuals[0] > 6.:
            return False
        directions = right[identifiable]
        strength = singular[identifiable]
        change = directions.T @ (strength * (left[:, identifiable].T @ residual) / (strength**2 + 4.))
        change *= min(.30, .08 / max(np.linalg.norm(change), 1e-12))
        proposed = self.theta + PARAMETER_SCALE * change
        candidate = physical_projection(proposed)
        projected_change = (candidate - self.theta) / PARAMETER_SCALE
        leakage = projected_change - directions.T @ (directions @ projected_change)
        after = float(np.sqrt(np.mean((y - Y @ candidate)**2)))
        if np.linalg.norm(leakage) > .01 or after >= self.residuals[0] - 1e-8:
            return False
        self.theta = candidate
        # Add uncertainty in the orthogonal nullspace at its prior scale.
        determined = np.sum(directions**2, axis=0)
        measured = np.sum(directions**2 / (1. + strength[:, None]**2), axis=0)
        self.sigma = PARAMETER_SCALE * np.sqrt(np.maximum(.1**2, 1. - determined + measured))
        self.residuals[1] = after
        self.applied += 1
        return True

    def record(self):
        return dict(stage2_theta=self.theta.copy(), stage2_theta_sigma=self.sigma.copy(),
                    stage2_id_singular=self.spectrum.copy(), stage2_id_rank=self.rank,
                    stage2_id_residual=self.residuals.copy(), stage2_id_updates=self.updates,
                    stage2_id_applied=self.applied)


def blank_inertia_record():
    return dict(stage2_theta=np.full(10, np.nan), stage2_theta_sigma=np.full(10, np.nan),
                stage2_id_singular=np.zeros(10), stage2_id_rank=0, stage2_id_residual=np.full(2, np.nan),
                stage2_id_updates=0, stage2_id_applied=0)
