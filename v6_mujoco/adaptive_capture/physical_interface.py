"""Frozen pad/plate mating frames and world-frame point transports."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.model import PROJECT_ROOT, geom_id, site_id
from v6_mujoco.postgrasp.physics import body_jacobian
from .contracts import skew


PHYSICAL_SCENE = PROJECT_ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
PHYSICAL_SITE = "postgrasp_physical_latch_site"
TARGET_SITE = "target_grasp_site"
MATING_ROTATION = np.diag([1., -1., -1.])


def rotation_wxyz(q):
    return Rotation.from_quat(np.roll(q, -1)).as_matrix()


def transport_point(v, w, a, alpha, r):
    """Return linear velocity and acceleration at F+r in W."""
    return v + np.cross(w, r), a + np.cross(alpha, r) + np.cross(w, np.cross(w, r))


def transport_wrench(wrench, r):
    """Move [force, moment] from F to F+r with unchanged axes."""
    force, moment = wrench[:3], wrench[3:]
    return np.r_[force, moment - np.cross(r, force)]


def transport_covariance(covariance, r, w, alpha=None):
    """World left-error [p,theta,v,w,(a,alpha)] covariance at the shifted point."""
    size = covariance.shape[0]
    if covariance.shape not in ((12, 12), (18, 18)):
        raise ValueError("Expected the full 12- or 18-dimensional error covariance")
    J = np.eye(size)
    S = skew(r)
    W = skew(w)
    J[:3, 3:6] = -S
    J[6:9, 3:6] = -W @ S
    J[6:9, 9:12] = -S
    if size == 18:
        J[12:15, 3:6] = -(skew(alpha) + W @ W) @ S
        J[12:15, 9:12] = -skew(np.cross(w, r)) - W @ S
        J[12:15, 15:18] = -S
    return J @ covariance @ J.T


@dataclass(frozen=True)
class PhysicalInterface:
    tool: int
    target: int
    flange_to_contact_position: np.ndarray
    flange_to_contact_rotation: np.ndarray
    target_to_face_position: np.ndarray
    target_to_face_rotation: np.ndarray

    @classmethod
    def from_model(cls, m, d):
        tool, target, flange = (site_id(m, n) for n in (PHYSICAL_SITE, TARGET_SITE, "flange_site"))
        pad, plate = (geom_id(m, name) for name in ("gripper_contact_pad", "target_contact_plate"))
        R_plate = rotation_wxyz(m.geom_quat[plate])
        R_pad = rotation_wxyz(m.geom_quat[pad])
        p_plate = m.geom_pos[plate] - R_plate[:, 2] * m.geom_size[plate, 2]
        R_face = R_plate @ MATING_ROTATION
        assert m.geom_bodyid[pad] == m.site_bodyid[tool] and m.geom_bodyid[plate] == m.site_bodyid[target]
        np.testing.assert_allclose(m.site_pos[tool], m.geom_pos[pad] + R_pad[:, 2] * m.geom_size[pad, 1], atol=1e-12, rtol=0)
        np.testing.assert_allclose(rotation_wxyz(m.site_quat[tool]), R_pad, atol=1e-12, rtol=0)
        np.testing.assert_allclose(m.site_pos[target], p_plate, atol=1e-12, rtol=0)
        np.testing.assert_allclose(rotation_wxyz(m.site_quat[target]), R_face @ MATING_ROTATION, atol=1e-12, rtol=0)
        assert m.neq == 1 and m.eq_obj1id[0] == tool and m.eq_obj2id[0] == target
        R_F = d.site_xmat[flange].reshape(3, 3)
        return cls(tool, target, R_F.T @ (d.site_xpos[tool] - d.site_xpos[flange]),
                   R_F.T @ d.site_xmat[tool].reshape(3, 3), p_plate, R_face)

    @property
    def target_to_mate_rotation(self):
        return self.target_to_face_rotation @ MATING_ROTATION

    def target_pose(self, p, R):
        return p + R @ self.target_to_face_position, R @ self.target_to_mate_rotation

    def gate_vectors(self, model, data, estimate, cfg):
        """One estimated physical point for the mean and its uncertainty."""
        p, R = self.target_pose(estimate.p, estimate.R)
        offset = p - estimate.p
        v = estimate.v + np.cross(estimate.w, offset)
        J = body_jacobian(model, data, int(model.site_bodyid[self.tool]), data.site_xpos[self.tool])
        measured = J @ data.qvel
        vals = np.array([np.linalg.norm(p - data.site_xpos[self.tool]),
            Rotation.from_matrix(data.site_xmat[self.tool].reshape(3, 3).T @ R).magnitude(),
            np.linalg.norm(v - measured[:3]), np.linalg.norm(estimate.w - measured[3:])])
        P = getattr(estimate, "full_covariance", estimate.covariance)
        Pc = transport_covariance(P, offset, estimate.w, getattr(estimate, "alpha", None))
        margins = cfg["margin_sigma"] * np.array([
            np.sqrt(max(0., float(np.linalg.eigvalsh(Pc[i:i + 3, i:i + 3])[-1]))) for i in (0, 3, 6, 9)])
        bias = cfg.get("rotation_bias_bound_rad", 0.)
        margins[:2] += [cfg.get("position_bias_bound_m", 0.) + np.linalg.norm(offset) * bias, bias]
        return vals, margins


class ConfirmationWindow:
    def __init__(self, interval_s, duration_s):
        self.interval_s = interval_s
        self.duration_s = duration_s
        self.start = None
        self.previous = None

    def update(self, time_s, within):
        if not within:
            self.start = self.previous = None
            return False
        consecutive = self.previous is not None and abs(time_s - self.previous - self.interval_s) <= 1e-9
        if not consecutive:
            self.start = time_s
        self.previous = time_s
        return time_s - self.start >= self.duration_s - 1e-9
