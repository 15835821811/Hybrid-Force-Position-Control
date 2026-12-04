"""Independent certified clearance for the intended pad-to-shell safety pair."""

import mujoco
import numpy as np

from tools.g1_online_truth import safety as original_safety
from v6_mujoco.geometry_capture.design import extra_pairs
from v6_mujoco.model import site_id

from .acceleration import JOINT_ACCELERATION_LIMIT


PAIR_NAME="gripper_contact_pad__tumbling_target_geom"


def cylinder_front_interval(model, data, pair, outward_normal=None):
    """Bound cylinder penetration against a box using independent axis intervals.

    The intended face is established by the target's compiled grasp site.
    For an interior projection, translating the cylinder by -gap along the
    face normal separates the bodies, so negative gap conservatively bounds
    penetration depth. The value also applies when the axes are parallel.
    """
    pad, box = pair.geom_a, pair.geom_b
    if (model.geom_type[pad] != mujoco.mjtGeom.mjGEOM_CYLINDER or
            model.geom_type[box] != mujoco.mjtGeom.mjGEOM_BOX):
        return None
    axes = data.geom_xmat[box].reshape(3,3)
    n = (-data.site_xmat[site_id(model,"target_grasp_site")].reshape(3,3)[:,2]
         if outward_normal is None else outward_normal)
    box_normal=axes.T@n
    j=int(np.argmax(abs(box_normal)))
    polarity=np.sign(box_normal[j])
    if abs(box_normal[j])<1.-1e-12:
        return None
    point=axes.T@(data.geom_xpos[pad]-data.geom_xpos[box])
    axis=axes.T@data.geom_xmat[pad].reshape(3,3)[:,2]
    face_center=float(point[j]*polarity)
    h,r=float(model.geom_size[pad,1]),float(model.geom_size[pad,0])
    extent=np.array([h*abs(axis[k])+r*np.linalg.norm(np.delete(axis,k)) for k in range(3)])
    margin=model.geom_size[box]-abs(point)-extent
    tangent_margin=float(min(np.delete(margin,j)))
    gap=float(face_center-model.geom_size[box,j]-extent[j])
    if face_center<=0 or tangent_margin<=max(1e-10,-gap):
        return None
    return gap,tangent_margin


class SafetyCheck:
    def __init__(self,model,*,enforce_joint_acceleration=False):
        self.model=model
        self.enforce_joint_acceleration=enforce_joint_acceleration
        self.idx,self.pair=next((i,p) for i,p in enumerate(extra_pairs(model)) if p.name==PAIR_NAME)
        self.data=mujoco.MjData(model)

    def evaluate(self,real,observation,initial):
        # Only kinematics are needed; no write to the plant or its inputs.
        self.data.qpos[:]=real.qpos
        mujoco.mj_kinematics(self.model,self.data)
        actual=cylinder_front_interval(self.model,self.data,self.pair)
        native=float(observation["extra_pair_distances_m"][self.idx])
        distance=np.nan
        if actual is not None:
            distance,_=actual
            distances=np.asarray(observation["extra_pair_distances_m"]).copy()
            distances[self.idx]=distance
            observation=dict(observation,extra_pair_distances_m=distances)
        result=original_safety(observation,initial,self.model)
        if (result[0] is None and self.enforce_joint_acceleration and
                np.max(abs(observation["joint_acceleration_rad_s2"]))>JOINT_ACCELERATION_LIMIT+1e-8):
            result=("JOINT_ACCELERATION_LIMIT", "Actual joint acceleration exceeds 4 rad/s²")
        return result,native,distance
