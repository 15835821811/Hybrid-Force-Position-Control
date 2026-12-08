"""The two existing Flexiv geometric arm angles in a shared task nullspace."""

from copy import copy
from dataclasses import replace

import numpy as np

from v6_mujoco.fpmfc.shape import ArmShapeKinematics
from v6_mujoco.model import default_model_spec

from .model import PREFIXES


class DualArmShape:
    def __init__(self, plant):
        original=default_model_spec()
        self.arms=[]
        for prefix in PREFIXES:
            spec=replace(original,joint_names=tuple(prefix+x for x in original.joint_names),
                         actuator_names=tuple(prefix+x for x in original.actuator_names))
            self.arms.append(ArmShapeKinematics(spec,plant.model,copy(plant.data),
                shoulder_joint=prefix+"joint2",elbow_joint=prefix+"joint4",wrist_joint=prefix+"joint6"))
        self.geometry_reference=self.observe(plant.data)

    def observe(self,data):
        samples=[arm.sample(data) for arm in self.arms]
        if any(sample.singular for sample in samples):
            raise ValueError("Geometric arm-angle coordinate reached its singularity margin")
        return np.array([sample.angle_rad for sample in samples])

    def kinematics(self, data):
        angles=self.observe(data)
        shape_J=np.zeros((2,14))
        for i,arm in enumerate(self.arms):
            shape_J[i,7*i:7*(i+1)]=arm.jacobian(copy(data))
        return angles, shape_J

    def correction(self,data,task_jacobian,primary):
        angles,shape_J=self.kinematics(data)
        error=(self.geometry_reference-angles+np.pi)%(2*np.pi)-np.pi
        _,s,Vh=np.linalg.svd(task_jacobian,full_matrices=True)
        rank=np.count_nonzero(s>max(task_jacobian.shape)*np.finfo(float).eps*s[0])
        Z=Vh[rank:].T
        shape_rate=2.*error-shape_J@primary
        projected=shape_J@Z
        z=np.linalg.lstsq(np.vstack((projected,.02*np.eye(Z.shape[1]))),
                          np.r_[shape_rate,np.zeros(Z.shape[1])],rcond=None)[0]
        correction=Z@z
        peak=np.max(abs(correction))
        return correction*min(1.,.25/max(peak,1e-12)),angles,shape_J
