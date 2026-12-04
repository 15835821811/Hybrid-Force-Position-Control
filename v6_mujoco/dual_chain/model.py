"""Two complete Flexiv chains on one free bus and one two-port free target."""

import copy
import hashlib
import itertools
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.collision import CollisionPair, signed_distance
from v6_mujoco.geometry_capture.design import from_xml
from v6_mujoco.mission_audit.physics import object_id, point_jacobian
from v6_mujoco.model import PROJECT_ROOT, default_model_spec


SOURCE = PROJECT_ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
PREFIXES = ("left_", "right_")
DIRECTIONS = (-1, 1)
SEED_JOINTS = np.array([.355, -1.875, -2.70, 1.037, .488, 1.521, 2.243])
PORT_HALF_SPAN = .42
TARGET_HALF_DIMENSIONS = np.array([PORT_HALF_SPAN+.08, .15, .15])
BUS_HALF_DIMENSIONS = np.array([PORT_HALF_SPAN+.15, .25, .25])


def values(a):
    return " ".join(f"{float(x):.16g}" for x in a)


def wxyz(R):
    return values(np.roll(Rotation.from_matrix(R).as_quat(), 1))


def box_inertia(mass, half_dimensions):
    dimensions_squared = np.asarray(half_dimensions)**2
    return mass/3 * (np.sum(dimensions_squared) - dimensions_squared)


def id_of(model, entity, name):
    return object_id(model, getattr(mujoco.mjtObj, "mjOBJ_"+entity), name)


def symmetric_xml(gap_m, *, wheel_inertia=None, wheel_mass=None):
    text = SOURCE.read_text(encoding="utf-8")
    root = ET.fromstring(text)
    anchor = from_xml(text)
    seed = mujoco.MjData(anchor)
    joints, _ = default_model_spec().joint_addresses(anchor)
    seed.qpos[joints] = SEED_JOINTS
    mujoco.mj_forward(anchor, seed)
    tool = id_of(anchor, "SITE", "postgrasp_physical_latch_site")
    tool_R = seed.site_xmat[tool].reshape(3, 3)
    normal = tool_R[:, 2]
    lateral = np.cross(normal, [0., 0., 1.])
    lateral /= np.linalg.norm(lateral)
    target_R = np.column_stack((lateral, normal, np.cross(lateral, normal)))
    target_p = seed.site_xpos[tool] + normal*(TARGET_HALF_DIMENSIONS[1]+gap_m)
    root.set("model", "dual_flexiv_port_pair" if wheel_inertia is None else "dual_flexiv_port_pair_wheels")
    root.remove(root.find("keyframe"))
    bus = root.find('.//body[@name="base_link_0"]')
    bus_R = Rotation.from_euler("z", np.arctan2(lateral[1], lateral[0])).as_matrix()
    bus_inertia = bus.find("inertial")
    bus_inertia.set("quat", wxyz(bus_R))
    bus_inertia.set("diaginertia", values(box_inertia(float(bus_inertia.get("mass")), BUS_HALF_DIMENSIONS)))
    bus_geom = bus.find('geom[@name="satellite_base_collision"]')
    bus_geom.set("quat", wxyz(bus_R))
    bus_geom.set("size", values(BUS_HALF_DIMENSIONS))
    target = root.find('.//body[@name="tumbling_target"]')
    target.set("pos", values(target_p))
    target.set("quat", wxyz(target_R))
    target.find('geom[@name="tumbling_target_geom"]').set("size", values(TARGET_HALF_DIMENSIONS))
    inertia = target.find("inertial")
    inertia.set("diaginertia", values(box_inertia(float(inertia.get("mass")), TARGET_HALF_DIMENSIONS)))
    arm = bus.find('body[@name="base_link"]')
    pad = target.find('geom[@name="target_contact_plate"]')
    site = target.find('site[@name="target_grasp_site"]')
    welds, motors, contacts = (root.find(name) for name in ("equality", "actuator", "contact"))
    weld, motor_templates, contact_templates = welds[0], list(motors), list(contacts)
    sensors = root.find("sensor")
    sensor_templates = list(sensors)
    for parent, nodes in ((bus, [arm]), (target, [pad, site]), (welds, [weld]),
                          (motors, motor_templates), (contacts, contact_templates), (sensors, sensor_templates)):
        for node in nodes:
            parent.remove(node)

    for i, (pref, sign) in enumerate(zip(PREFIXES, DIRECTIONS)):
        new_arm = copy.deepcopy(arm)
        for element in new_arm.iter():
            if element.get("name"):
                element.set("name", pref+element.get("name"))
        new_arm.set("pos", values(sign*PORT_HALF_SPAN*lateral+[0., 0., BUS_HALF_DIMENSIONS[2]]))
        bus.append(new_arm)
        a, b = str(2 << (2*i)), str(4 << (2*i))
        new_arm.find(f'.//geom[@name="{pref}gripper_contact_pad"]').attrib.update(contype=a, conaffinity=b)
        target.append(ET.Element("geom", dict(pad.attrib, name=pref+"target_contact_plate",
            pos=values([sign*PORT_HALF_SPAN, -.145, 0.]), contype=b, conaffinity=a)))
        site_attributes = dict(site.attrib, name=pref+"target_grasp_site", quat=wxyz(target_R.T@tool_R),
                               pos=values([sign*PORT_HALF_SPAN, -.15, 0.]))
        site_attributes.pop("euler")
        target.append(ET.Element("site", site_attributes))
        welds.append(ET.Element("weld", dict(weld.attrib, name=pref+"postgrasp_latch",
            site1=pref+"postgrasp_physical_latch_site", site2=pref+"target_grasp_site")))
        for motor in motor_templates:
            motors.append(ET.Element("motor", dict(motor.attrib, name=pref+motor.get("name"), joint=pref+motor.get("joint"))))
        for exclude in contact_templates:
            first, second = (exclude.get(k) for k in ("body1", "body2"))
            contacts.append(ET.Element("exclude", dict(body1=first if first=="base_link_0" else pref+first, body2=pref+second)))
        for sensor in sensor_templates:
            sensors.append(ET.Element(sensor.tag, dict(sensor.attrib, name=pref+sensor.get("name"),
                                                      objname=pref+sensor.get("objname"))))

    if wheel_inertia is not None:
        # Three balanced internal flywheels, with physical mass and transverse inertia.
        for i, axis in enumerate(np.eye(3)):
            R = np.roll(np.eye(3), i-2, axis=0)
            wheel = ET.SubElement(bus, "body", {"name":f"reaction_wheel_{i}", "pos":values(.12*axis)})
            name = f"wheel_joint_{i}"
            ET.SubElement(wheel, "joint", dict(name=name, type="hinge", axis=values(axis), damping="0", armature="0"))
            ET.SubElement(wheel, "inertial", dict(mass=str(wheel_mass), pos="0 0 0", quat=wxyz(R),
                diaginertia=values([.52*wheel_inertia, .52*wheel_inertia, wheel_inertia])))
            ET.SubElement(motors, "motor", dict(name=f"wheel_motor_{i}", joint=name, ctrlrange="-.4 .4", forcerange="-.4 .4"))
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")+"\n"


class DualPlant:
    def __init__(self, xml, omega_body):
        m = self.model = from_xml(xml)
        d = self.data = mujoco.MjData(m)
        self.model_id = hashlib.sha256(xml.encode()).hexdigest()
        self.base, self.target = (id_of(m, "BODY", name) for name in ("base_link_0", "tumbling_target"))
        self.bv, self.tv = (m.jnt_dofadr[id_of(m, "JOINT", name)] + np.arange(6)
                            for name in ("base_free_joint", "target_free_joint"))
        j = [id_of(m, "JOINT", p+f"joint{i}") for p in PREFIXES for i in range(1, 8)]
        self.qj, self.vj = m.jnt_qposadr[j], m.jnt_dofadr[j]
        self.wj = np.array([m.jnt_dofadr[id_of(m, "JOINT", f"wheel_joint_{i}")] for i in range(m.nu-14)], dtype=int)
        self.vdrive = np.r_[self.vj, self.wj]
        self.tool, self.goal, self.pads, self.plates, self.welds = [np.array([id_of(m, entity, p+name) for p in PREFIXES])
            for entity, name in (("SITE", "postgrasp_physical_latch_site"), ("SITE", "target_grasp_site"),
                                  ("GEOM", "gripper_contact_pad"), ("GEOM", "target_contact_plate"), ("EQUALITY", "postgrasp_latch"))]
        self.range = m.jnt_range[j]
        self.speed = np.tile(default_model_spec().velocity_limits_rad_s, 2)
        self.torque = m.actuator_ctrlrange[:, 1].copy()
        d.qpos[self.qj] = np.tile(SEED_JOINTS, 2)
        d.qvel[self.tv[3:]] = omega_body
        mujoco.mj_forward(m, d)
        assert (m.nv, m.neq) == (26+len(self.wj), 2) and m.nu == len(self.vdrive)
        actuator_joints = m.actuator_trnid[:, 0]
        np.testing.assert_array_equal(m.jnt_dofadr[actuator_joints], self.vdrive)
        assert not np.any(m.opt.gravity) and not np.any(d.eq_active)
        self.collision_pairs = self.make_pairs()

    def make_pairs(self):
        m = self.model
        links = [[id_of(m, "GEOM", p+f"link{i}_collision") for i in range(8)] for p in PREFIXES]
        shell, bus = (id_of(m, "GEOM", name) for name in ("tumbling_target_geom", "satellite_base_collision"))
        arms = [row + [pad] for row, pad in zip(links, self.pads)]
        rows = [(a, b, "inter_arm") for a, b in itertools.product(*arms)]
        rows += [(a, b, "self") for arm in links for i, a in enumerate(arm) for b in arm[i+4:]]
        rows += [(a, bus, "bus") for arm in arms for a in arm[2:]]
        rows += [(a, shell, "target") for arm in links for a in arm]
        rows += [(self.pads[i], self.plates[1-i], "other_port") for i in range(2)]
        return tuple(CollisionPair(f"{m.geom(a).name}__{m.geom(b).name}", a, b, kind) for a,b,kind in rows)

    def site(self, data, site):
        m = self.model
        p = data.site_xpos[site]
        return p, data.site_xmat[site].reshape(3, 3), point_jacobian(m, data, int(m.site_bodyid[site]), p)

    def clearance(self, data):
        return np.array([signed_distance(self.model, data, p) for p in self.collision_pairs])

    def latch(self, port):
        m,d = self.model,self.data
        q,v = d.qpos.copy(),d.qvel.copy()
        d.eq_active[self.welds[port]] = True
        m.geom_contype[self.pads[port]] = m.geom_conaffinity[self.pads[port]] = 0
        assert np.array_equal(q,d.qpos) and np.array_equal(v,d.qvel)

    def step(self, command):
        assert not np.any(self.data.qfrc_applied) and not np.any(self.data.xfrc_applied)
        self.data.ctrl[:] = command
        mujoco.mj_step(self.model, self.data)
