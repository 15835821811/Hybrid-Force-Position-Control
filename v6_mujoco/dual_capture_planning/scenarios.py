"""Paired validation variations applied only when constructing a registered run."""

from dataclasses import asdict, dataclass
from math import isfinite
from xml.etree import ElementTree

import numpy as np


@dataclass(frozen=True)
class Scenario:
    name: str = "nominal"
    archive_case: str = "nominal"
    spin_scale: float = 1.
    spin_axis_body: tuple = ()
    position_offset_W_m: tuple = (0., 0., 0.)
    rotation_offset_W_rad: tuple = (0., 0., 0.)
    mass_factor: float = 1.
    inertia_factors: tuple = (1., 1., 1.)
    com_offset_m: tuple = (0., 0., 0.)
    joint_offset_rad: float = 0.
    right_port_offset_m: float = 0.
    contact_time_factor: float = 1.
    pose_noise_m: float = 0.
    pose_noise_rad: float = 0.
    delay_s: float = 0.
    seed: int = 61813

    def __post_init__(self):
        if self.archive_case not in ("nominal", "delay10"):
            raise ValueError("Only the nominal and frozen 10 ms archive cases are supported")
        for name in ("spin_axis_body", "position_offset_W_m", "rotation_offset_W_rad",
                     "inertia_factors", "com_offset_m"):
            value = tuple(getattr(self, name))
            object.__setattr__(self, name, value)
            if name == "spin_axis_body" and not value:
                continue
            if len(value) != 3 or not all(map(isfinite, value)):
                raise ValueError(f"{name} must contain three finite values")
        inertia = self.inertia_factors
        if min(inertia) <= 0. or 2.*max(inertia) >= sum(inertia):
            raise ValueError("Target principal moments must satisfy strict inertia triangle inequalities")
        positive = (self.mass_factor, self.contact_time_factor)
        zero_or_positive = (self.spin_scale, self.pose_noise_m, self.pose_noise_rad, self.delay_s)
        if (any(not isfinite(v) or v <= 0. for v in positive)
                or any(not isfinite(v) or v < 0. for v in zero_or_positive)
                or not isfinite(self.joint_offset_rad) or not isfinite(self.right_port_offset_m)
                or (self.spin_axis_body and np.linalg.norm(self.spin_axis_body) < 1e-12)
                or type(self.seed) is not int or self.seed < 1):
            raise ValueError("Invalid physically registered case")
        if self.archive_case == "delay10":
            reference = Scenario(name=self.name)
            if any(value != getattr(reference, key) for key, value in asdict(self).items()
                   if key != "archive_case"):
                raise ValueError("The frozen delay case must retain its original parameters")

    def effective_config(self, config):
        config["planning_scenario"] = asdict(self)
        if self.archive_case == "delay10":
            return config
        if self.name == "nominal" and self == Scenario():
            return config
        spin = np.asarray(config["target_omega_body_rad_s"])
        if self.spin_axis_body:
            axis = np.asarray(self.spin_axis_body)
            spin = axis / np.linalg.norm(axis) * np.linalg.norm(spin)
        config.update(target_omega_body_rad_s=(self.spin_scale * spin).tolist(),
                      truth_position_offset_W_m=self.position_offset_W_m,
                      truth_rotation_offset_W_rad=self.rotation_offset_W_rad,
                      truth_mass_factor=self.mass_factor, truth_inertia_factor=self.inertia_factors,
                      truth_com_offset_m=self.com_offset_m)
        config["sensors"].update(seed=self.seed, delay_s=self.delay_s,
                                 position_sigma_m=self.pose_noise_m, rotation_sigma_rad=self.pose_noise_rad)
        return config

    def model_xml(self, source):
        if not self.right_port_offset_m and self.contact_time_factor == 1.:
            return source
        root = ElementTree.fromstring(source)
        for kind, name in (("geom", "right_target_contact_plate"), ("site", "right_target_grasp_site")):
            element = root.find(f".//{kind}[@name='{name}']")
            xyz = np.fromstring(element.attrib["pos"], sep=" ")
            xyz[0] += self.right_port_offset_m
            element.set("pos", " ".join(map(str, xyz)))
        if self.contact_time_factor != 1.:
            for side in ("left", "right"):
                for suffix in ("_target_contact_plate", "_gripper_contact_pad"):
                    geom = root.find(f".//geom[@name='{side + suffix}']")
                    solref = np.fromstring(geom.attrib["solref"], sep=" ")
                    solref[0] *= self.contact_time_factor
                    geom.set("solref", " ".join(map(str, solref)))
        return ElementTree.tostring(root, encoding="unicode")
