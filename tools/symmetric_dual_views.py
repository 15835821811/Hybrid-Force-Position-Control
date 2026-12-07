"""Render the frozen physical t=0 model from three fixed inertial cameras."""

import xml.etree.ElementTree as ET

import mujoco
from PIL import Image, ImageDraw, ImageFont

from tools.symmetric_dual_layout import mirror_evidence
from v6_mujoco.symmetric_dual.book import CUBE_OUT, ROOT, load, sha
from v6_mujoco.symmetric_dual.model import Plant, SCENE


VIEWS = {
    "front": ("FRONT   /   FROM +X", "3.0 0 .04", "0 1 0 0 0 1", "1.4", "+Y", "+Z"),
    "top": ("TOP   /   FROM +Z", ".43 0 3.0", "1 0 0 0 1 0", "2.28", "+X", "+Y"),
    "side": ("SIDE   /   FROM -Y", ".43 -3.0 .04", "1 0 0 0 0 1", "1.4", "+X", "+Z"),
}
COLORS = {
    "Left arm": (.21, .58, .95, 1.),
    "Right arm": (.98, .46, .25, 1.),
    "Servicing base": (.50, .55, .64, 1.),
    "Target": (.89, .73, .31, 1.),
}
AXIS_COLORS = {"+X": "#fa787d", "+Y": "#68d292", "+Z": "#77aafd"}


def reference_plant():
    manifest = load(CUBE_OUT / "model_manifest.json")
    assert sha(SCENE) == manifest["model_id"]
    for name, expected in manifest["mirrored_mesh_sha256"].items():
        assert sha(ROOT / "assets/meshes" / name) == expected
    xml = SCENE.read_bytes().decode("utf-8")
    home = manifest["left_start_joints_rad"]
    plant = Plant(xml, home)
    observed = mirror_evidence(plant)
    assert observed["maximum_forward_kinematics_mirror_error_m"] < 1e-10
    assert plant.data.time == 0.
    return xml, home


def color_physical_geometry(model):
    for geom in range(model.ngeom):
        name = model.geom(geom).name
        if name == "satellite_base_collision":
            color = COLORS["Servicing base"]
        elif name == "tumbling_target_geom":
            color = COLORS["Target"]
        elif name.endswith("target_contact_plate"):
            color = (1., .88, .57, 1.)
        elif name.startswith("left_"):
            color = COLORS["Left arm"]
        elif name.startswith("right_"):
            color = COLORS["Right arm"]
        else:
            continue
        model.geom_matid[geom] = -1
        model.geom_rgba[geom] = color


def annotation(pixels, view):
    title, _, _, _, horizontal, vertical = view
    raw = Image.fromarray(pixels)
    canvas = Image.new("RGB", (raw.width, raw.height + 80), "#161c2a")
    canvas.paste(raw, (0, 44))
    draw = ImageDraw.Draw(canvas)
    title_font = ImageFont.load_default(size=19)
    label_font = ImageFont.load_default(size=14)
    draw.text((22, 12), title, font=title_font, fill="#f5f7fa")
    draw.text((raw.width - 199, 15), "t = 0   |   W = B at t = 0", font=label_font, fill="#cfd8e8")
    axis_x, axis_y = 52, raw.height + 10
    x_color, y_color = AXIS_COLORS[horizontal], AXIS_COLORS[vertical]
    draw.line((axis_x, axis_y, axis_x + 30, axis_y), fill=x_color, width=3)
    draw.polygon([(axis_x + 33, axis_y), (axis_x + 24, axis_y - 4), (axis_x + 24, axis_y + 4)], fill=x_color)
    draw.text((axis_x + 38, axis_y - 8), horizontal, font=label_font, fill=x_color)
    draw.line((axis_x, axis_y, axis_x, axis_y - 30), fill=y_color, width=3)
    draw.polygon([(axis_x, axis_y - 33), (axis_x - 4, axis_y - 24), (axis_x + 4, axis_y - 24)], fill=y_color)
    draw.text((axis_x + 8, axis_y - 39), vertical, font=label_font, fill=y_color)
    for index, (name, rgb) in enumerate(COLORS.items()):
        left = 28 + index * 146
        low = raw.height + 53
        draw.rounded_rectangle((left, low, left + 13, low + 13), radius=2, fill=tuple(round(255*c) for c in rgb[:3]))
        draw.text((left + 20, low - 1), name, font=label_font, fill="#e8edf7")
    return canvas


def render():
    xml, home = reference_plant()
    camera_scene = ET.fromstring(xml)
    world = camera_scene.find("worldbody")
    for name, (_, position, axes, height, *_) in VIEWS.items():
        ET.SubElement(world, "camera", name=f"home_check_{name}", pos=position, xyaxes=axes,
                      orthographic="true", fovy=height)
    plant = Plant(ET.tostring(camera_scene, encoding="unicode"), home)
    plant.model.vis.global_.offwidth = 900
    plant.model.vis.global_.offheight = 560
    color_physical_geometry(plant.model)
    folder = CUBE_OUT / "figures"
    folder.mkdir(exist_ok=True)
    renderer = mujoco.Renderer(plant.model, 560, 900)
    try:
        for name, view in VIEWS.items():
            renderer.update_scene(plant.data, camera=f"home_check_{name}")
            annotation(renderer.render(), view).save(folder / f"initial_{name}.png")
    finally:
        renderer.close()


if __name__ == "__main__":
    render()
