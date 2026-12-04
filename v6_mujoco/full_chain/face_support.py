"""Local analytic cylinder-to-box face distance in generalized coordinates."""

import mujoco
import numpy as np

from v6_mujoco.model import site_id
from v6_mujoco.postgrasp.physics import body_jacobian


PAD_SHELL = "gripper_contact_pad__tumbling_target_geom"


class PadFaceSupport:
    """Use the supporting plane while the whole cylinder projects inside it.

    Both geometries move. The linear and angular terms below refer to the
    world velocities of their centers and axes. The result is a row in the
    full MuJoCo velocity coordinates, including both free bodies.
    """

    def __init__(self, model):
        self.model = model
        self.target_site = site_id(model, "target_grasp_site")

    def evaluate(self, data, pair):
        if pair.name != PAD_SHELL:
            return None
        model = self.model
        pad, shell = pair.geom_a, pair.geom_b
        if (model.geom_type[pad] != mujoco.mjtGeom.mjGEOM_CYLINDER or
                model.geom_type[shell] != mujoco.mjtGeom.mjGEOM_BOX):
            return None
        axis = data.geom_xmat[pad].reshape(3, 3)[:, 2]
        box_axes = data.geom_xmat[shell].reshape(3, 3)
        normal = -data.site_xmat[self.target_site].reshape(3, 3)[:, 2]
        projections = box_axes.T @ normal
        face = int(abs(projections).argmax())
        if abs(projections[face]) < 1 - 1e-12:
            return None
        tangential = np.arange(3) != face
        center = data.geom_xpos[pad] - data.geom_xpos[shell]
        radius, height = model.geom_size[pad, :2]
        along = box_axes.T @ axis
        projected_extent = height * abs(along) + radius * np.sqrt(np.maximum(0., 1. - along**2))
        edge_clearance = model.geom_size[shell, tangential] - (
            abs(box_axes[:, tangential].T @ center) + projected_extent[tangential])
        edge = float(np.min(edge_clearance))
        axial = float(normal @ axis)
        normal_cross = np.cross(axis, normal)
        radial = float(np.linalg.norm(normal_cross))
        center_depth = float(normal @ center)
        gap = center_depth - model.geom_size[shell, face] - height * abs(axial) - radius * radial
        # Preserve the original nearest-shape path at edges, behind the relevant
        # face, or at exact axial alignment where the cylinder rim is nonsmooth.
        if edge <= max(1e-10, -gap) or center_depth <= 0 or radial < 1e-10 or abs(axial) < 1e-10:
            return None
        J_pad = body_jacobian(model, data, int(model.geom_bodyid[pad]), data.geom_xpos[pad])
        J_box = body_jacobian(model, data, int(model.geom_bodyid[shell]), data.geom_xpos[shell])
        direction_change = normal_cross @ (J_pad[3:] - J_box[3:])
        gradient = (normal @ (J_pad[:3] - J_box[:3]) + np.cross(normal, center) @ J_box[3:] +
                    (radius * axial / radial - height * np.sign(axial)) * direction_change)
        return float(gap), gradient
