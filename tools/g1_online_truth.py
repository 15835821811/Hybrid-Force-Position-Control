"""Independent truth policy on the plant side of the existing runner boundary."""

import copy

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from tools.g1_candidate_model import MATING, NEW_SITE, TARGET_SITE, faces_world, site_world
from v6_mujoco.adaptive_capture import evaluation
from v6_mujoco.geometry_capture import observer
from v6_mujoco.model import geom_id, site_id
from v6_mujoco.mission_audit.physics import point_jacobian


OBSERVE = evaluation.observe
SAFETY = evaluation.safety
CAPTURE = evaluation.capture


def physical_values(m, d):
    """The face pair comes from the compiled collision geometry, independently of online mapping."""
    C, G = faces_world(m,d)
    D=G@MATING
    bC,bD=(int(m.geom_bodyid[geom_id(m,n)]) for n in ("gripper_contact_pad","target_contact_plate"))
    JC=point_jacobian(m,d,bC,C[:3,3])
    JD=point_jacobian(m,d,bD,D[:3,3])
    twist=(JD-JC)@d.qvel
    angle=Rotation.from_matrix(C[:3,:3].T@D[:3,:3]).magnitude()
    return np.array([np.linalg.norm(C[:3,3]-D[:3,3]),angle,np.linalg.norm(twist[:3]),np.linalg.norm(twist[3:])]), twist, C


def observe(plant, controller, first=None):
    row=OBSERVE(plant,controller,first)
    m,d=plant.model,copy.copy(plant.data)
    mujoco.mj_kinematics(m,d)
    mujoco.mj_comPos(m,d)
    phys,twist,C=physical_values(m,d)
    L=site_world(m,d,NEW_SITE)
    Csite,Gsite=(site_id(m,n) for n in (NEW_SITE,TARGET_SITE))
    goal=site_world(m,d,TARGET_SITE)
    J=point_jacobian(m,d,int(m.site_bodyid[Gsite]),goal[:3,3])-point_jacobian(m,d,int(m.site_bodyid[Csite]),L[:3,3])
    u=J@d.qvel
    row["physical_capture_values_si"]=phys
    row["physical_capture_twist_W"]=twist
    row["bound_site_capture_values_si"]=np.array([np.linalg.norm(goal[:3,3]-L[:3,3]),
        Rotation.from_matrix(L[:3,:3].T@goal[:3,:3]).magnitude(),np.linalg.norm(u[:3]),np.linalg.norm(u[3:])])
    row["C_tracking_error_m"]=np.linalg.norm(row["approach_reference_position_world_m"]-C[:3,3])
    row["C_tracking_error_rad"]=Rotation.from_matrix(C[:3,:3].T@row["approach_reference_rotation_world"]).magnitude()
    return row


def physical_view(row):
    values=row["physical_capture_values_si"]
    return dict(row,interface_translation_error_m=values[0],interface_rotation_error_deg=np.rad2deg(values[1]),
                interface_relative_twist_world=row["physical_capture_twist_W"])


def capture(row):
    return CAPTURE(physical_view(row))


def safety(row,first,m):
    return SAFETY(physical_view(row),first,m)
