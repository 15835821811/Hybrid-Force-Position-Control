"""True mirrored right-hand hardware and bilateral side mounting in B."""

from functools import lru_cache
import hashlib
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.collision import CollisionPair
from v6_mujoco.dual_chain.model import DualPlant, PREFIXES, id_of, values, wxyz
from v6_mujoco.model import PROJECT_ROOT, default_model_spec


REFERENCE = PROJECT_ROOT / "output/dual_arm_v1/runs/DUAL_V1_12_geometric_pure_60s/model.xml"
CUBE_REFERENCE = PROJECT_ROOT / "models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml"
SCENE = PROJECT_ROOT / "models/flexiv_rizon4s_symmetric_cubes_v2.xml"
REFERENCE_SLX_SHA256 = "9c1755c8d4452746b76d30cd828439faae72f1e2da4106e79518564af67567a5"
REFLECTION = np.diag([1., -1., 1.])
JOINT_SIGNS = np.array([-1., 1., -1., 1., -1., 1., -1.])
# Follow the reference shoulders' x/y ratio on the original cube.
MOUNT = np.array([.25 * .265 / .43, .25, 0.])
MOUNT_ROTATION = Rotation.from_euler("x", -90., degrees=True).as_matrix()
TARGET_ROTATION = np.eye(3)
TARGET_SPIN_BODY = np.array([0., .08, 0.])
SIDE_NORMAL = np.array([0., -1., 0.])
MIRROR_FOLDER = "rizon4s_symmetric_v2/collision"
STL_FACET = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])


def reflection_stl(content):
    count = struct.unpack_from("<I", content, 80)[0]
    if len(content) != 84 + count * STL_FACET.itemsize:
        raise ValueError("Expected a binary Flexiv collision STL")
    faces = np.frombuffer(content, STL_FACET, count, offset=84).copy()
    faces["normal"][:, 1] *= -1
    faces["vertices"][:, :, 1] *= -1
    faces["vertices"] = faces["vertices"][:, [0, 2, 1], :]
    return content[:84] + faces.tobytes()


@lru_cache(maxsize=1)
def mesh_data():
    _, original = default_model_spec()._xml_and_assets()
    reflected = {f"{MIRROR_FOLDER}/right_{name.rsplit('/', 1)[-1]}": reflection_stl(content)
                 for name, content in original.items()}
    return original | reflected


def rotation(element):
    if "quat" in element.attrib:
        return Rotation.from_quat(np.roll(np.fromstring(element.attrib["quat"], sep=" "), -1)).as_matrix()
    if "euler" in element.attrib:
        return Rotation.from_euler("XYZ", np.fromstring(element.attrib["euler"], sep=" ")).as_matrix()
    return np.eye(3)


def set_rotation(element, matrix):
    if np.max(abs(matrix.T@matrix - np.eye(3))) > 1e-12 or np.linalg.det(matrix) < 0:
        raise ValueError("A MuJoCo body or site requires a proper rotation")
    element.attrib.pop("euler", None)
    element.set("quat", wxyz(matrix))


def mirrored_description(initial_center, tool_rotation=None):
    root = ET.fromstring(REFERENCE.read_bytes())
    cubes = ET.fromstring(CUBE_REFERENCE.read_bytes()).find("worldbody")
    root.set("model", "flexiv_two_side_mirror_cube_midpoints_v2")
    world = root.find("worldbody")
    for node in list(world):
        if node.tag == "geom" or node.get("mocap") == "true":
            world.remove(node)
    bus = world.find('body[@name="base_link_0"]')
    bus_geom = bus.find('geom[@name="satellite_base_collision"]')
    original_bus = cubes.find('body[@name="base_link_0"]')
    bus_geom.set("size", original_bus.find('geom[@name="satellite_base_collision"]').get("size"))
    set_rotation(bus_geom, np.eye(3))
    inertia = bus.find("inertial")
    inertia.attrib.clear()
    inertia.attrib.update(original_bus.find("inertial").attrib)
    assert float(bus_geom.get("size").split()[1]) == MOUNT[1]
    left = bus.find('body[@name="left_base_link"]')
    right = bus.find('body[@name="right_base_link"]')
    left.set("pos", values(MOUNT))
    set_rotation(left, MOUNT_ROTATION)
    right.set("pos", values(REFLECTION@MOUNT))
    set_rotation(right, REFLECTION@MOUNT_ROTATION@REFLECTION)

    for node in list(right.iter())[1:]:
        if "pos" in node.attrib:
            node.set("pos", values(REFLECTION@np.fromstring(node.get("pos"), sep=" ")))
        if "quat" in node.attrib or "euler" in node.attrib:
            set_rotation(node, REFLECTION@rotation(node)@REFLECTION)
        if node.tag == "joint":
            axis = np.fromstring(node.get("axis"), sep=" ")
            i = int(node.get("name")[-1])-1
            np.testing.assert_allclose(-REFLECTION@axis, JOINT_SIGNS[i]*axis)
            node.set("range", values(np.sort(JOINT_SIGNS[i]*np.fromstring(node.get("range"), sep=" "))))
        if node.tag == "geom" and "mesh" in node.attrib:
            node.set("mesh", "mirror_"+node.get("mesh"))

    asset = root.find("asset")
    for mesh in list(asset.findall("mesh")):
        file = mesh.get("file").rsplit("/", 1)[-1]
        ET.SubElement(asset, "mesh", {"name": "mirror_"+mesh.get("name"), "file": f"{MIRROR_FOLDER}/right_{file}"})
    target = world.find('body[@name="tumbling_target"]')
    target.set("pos", values(initial_center))
    set_rotation(target, TARGET_ROTATION)
    original_target = cubes.find('body[@name="tumbling_target"]')
    shell = target.find('geom[@name="tumbling_target_geom"]')
    shell.set("size", original_target.find('geom[@name="tumbling_target_geom"]').get("size"))
    target.find("inertial").attrib.update(original_target.find("inertial").attrib)
    side = float(shell.get("size").split()[1])
    if tool_rotation is None:
        tool_rotation = np.column_stack((np.eye(3)[0], np.eye(3)[2], SIDE_NORMAL))
    right_tool = REFLECTION@tool_rotation@REFLECTION
    for prefix, sign, tool in zip(PREFIXES, (1., -1.), (tool_rotation, right_tool)):
        plate = target.find(f'geom[@name="{prefix}target_contact_plate"]')
        midpoint = np.array([0., sign*side, 0.])
        local_frame = TARGET_ROTATION.T @ tool
        depth = float(plate.get("size").split()[2])
        plate.set("pos", values(midpoint + depth * local_frame[:, 2]))
        set_rotation(plate, local_frame)
        site = target.find(f'site[@name="{prefix}target_grasp_site"]')
        site.set("pos", values(midpoint))
        set_rotation(site, local_frame)
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")+"\n"


def compile_description(xml):
    xml = xml.replace('meshdir="../assets/meshes"', 'meshdir="."')
    return mujoco.MjModel.from_xml_string(xml, mesh_data())


class Plant(DualPlant):
    """The inherited port activation and step paths, with exactly fourteen motors."""

    def __init__(self, xml, left_joint_position, omega_body=TARGET_SPIN_BODY, *, linear_velocity_W=None):
        m = self.model = compile_description(xml)
        d = self.data = mujoco.MjData(m)
        self.model_id = hashlib.sha256(xml.encode("utf-8")).hexdigest()
        self.base, self.target = (id_of(m, "BODY", name) for name in ("base_link_0", "tumbling_target"))
        base_joint, target_joint = (id_of(m, "JOINT", name) for name in ("base_free_joint", "target_free_joint"))
        self.bq, self.tq = (m.jnt_qposadr[joint] + np.arange(7) for joint in (base_joint, target_joint))
        self.bv, self.tv = (m.jnt_dofadr[joint] + np.arange(6) for joint in (base_joint, target_joint))
        self.joints = np.array([id_of(m, "JOINT", prefix+f"joint{i}") for prefix in PREFIXES for i in range(1, 8)])
        self.qj, self.vj = m.jnt_qposadr[self.joints], m.jnt_dofadr[self.joints]
        self.vdrive = self.vj
        self.tool, self.goal, self.pads, self.plates, self.welds = [np.array([id_of(m, entity, prefix+name)
            for prefix in PREFIXES]) for entity, name in (("SITE", "postgrasp_physical_latch_site"),
            ("SITE", "target_grasp_site"), ("GEOM", "gripper_contact_pad"), ("GEOM", "target_contact_plate"),
            ("EQUALITY", "postgrasp_latch"))]
        self.range = m.jnt_range[self.joints]
        self.speed = np.tile(default_model_spec().velocity_limits_rad_s, 2)
        self.torque = m.actuator_ctrlrange[:, 1].copy()
        d.qpos[self.qj] = np.r_[left_joint_position, JOINT_SIGNS*left_joint_position]
        d.qvel[self.tv[3:]] = omega_body
        if linear_velocity_W is not None:
            d.qvel[self.tv[:3]] = linear_velocity_W
        mujoco.mj_forward(m, d)
        self.check_boundary()
        self.collision_pairs = self.make_pairs()

    def make_pairs(self):
        m = self.model
        result = list(super().make_pairs())
        bus, shell = (id_of(m, "GEOM", name) for name in ("satellite_base_collision", "tumbling_target_geom"))
        for prefix, other in zip(PREFIXES, PREFIXES[::-1]):
            spacer = id_of(m, "GEOM", prefix+"n206_spacer")
            result.extend(CollisionPair(f"{m.geom(spacer).name}__{m.geom(g).name}", spacer, g, tag)
                          for g, tag in ((bus, "bus"), (shell, "target"),
                                         *[(id_of(m, "GEOM", other+f"link{i}_collision"), "inter_arm") for i in range(8)],
                                         (id_of(m, "GEOM", other+"gripper_contact_pad"), "inter_arm")))
        result.append(CollisionPair("bus__target", bus, shell, "bus"))
        return tuple(result)

    def check_boundary(self):
        m, d = self.model, self.data
        assert (m.nq, m.nv, m.nu, m.neq, m.nmocap) == (28, 26, 14, 2, 0)
        np.testing.assert_array_equal(m.actuator_trnid[:, 0], self.joints)
        assert np.all(m.jnt_limited[self.joints]) and np.all(m.actuator_gear[:, 0] == 1.)
        assert np.all(m.actuator_trntype == int(mujoco.mjtTrn.mjTRN_JOINT))
        assert np.all(m.actuator_ctrllimited) and np.all(m.actuator_forcelimited)
        assert not np.any(m.opt.gravity) and not np.any(m.body_gravcomp)
        assert not np.any(m.dof_damping[np.r_[self.bv, self.tv]]) and not np.any(m.dof_armature[np.r_[self.bv, self.tv]])
        assert m.ntendon == 0 and not np.any(m.jnt_stiffness) and not np.any(m.geom_bodyid == 0)
        assert not np.any(d.eq_active) and not np.any(d.qfrc_applied) and not np.any(d.xfrc_applied)
        assert set(zip(m.eq_obj1id, m.eq_obj2id)) == set(zip(self.tool, self.goal))
        assert np.all(m.eq_type == int(mujoco.mjtEq.mjEQ_WELD))
        assert mujoco.get_mjcb_control() is None and mujoco.get_mjcb_passive() is None
