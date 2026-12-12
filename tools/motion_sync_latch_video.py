"""Fixed-camera close-ups of the two contact interfaces. One physical sample per frame."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_chain.model import values
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.symmetric_dual.model import compile_description

VIDEO = "lock_interfaces_0p1x.mp4"
WIDTH, HEIGHT, FPS = 1920, 1080, 50
W, H, FOV = 916, 486, .154
TEXT, MUTED, FG, SEA, GOLD = "#eff5ff", "#afc2d7", "#64c1ff", "#59e2c3", "#ffcf75"
WHITE, NAVY, PANEL = "#ffffff", "#0a1322", "#111f33"


def norm(x):
    return np.linalg.norm(x, axis=-1)


@lru_cache(None)
def font(size, style):
    path = Path("C:/Windows/Fonts") / {"b": "msyhbd.ttc", "r": "msyh.ttc", "m": "consola.ttf",
                                      "n": "consolab.ttf"}[style]
    return ImageFont.truetype(str(path), size)


def label(d, x, y, txt, size=24, color=TEXT, style="r", anchor="lm"):
    d.text((x, y), txt, font=font(size, style), fill=color, anchor=anchor)


def scene(xml, a, lock):
    root = ET.fromstring(xml)
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth=str(W), offheight=str(H))
    ET.SubElement(visual, "quality", offsamples="4")
    ET.SubElement(visual, "map", znear="0.01", zfar="4")
    cameras = []
    R = a["target_orientation_W"][lock]
    for k, sign in enumerate([1, -1]):
        back = R @ np.array([1., sign * .48, .65])
        back /= norm(back)
        x = np.cross([0., 0., 1.], back)
        x /= norm(x)
        y = np.cross(back, x)
        center = a["goal_position_W"][lock, k] + R[:, 1] * sign * .014
        ET.SubElement(root.find("worldbody"), "camera", name=f"close{k}", pos=values(center + 1.25 * back),
                      xyaxes=values(np.r_[x, y]), orthographic="true", fovy=str(FOV))
        cameras.append((center, np.stack([x, -y]) * H / FOV))
    model = compile_description(ET.tostring(root, encoding="unicode"))
    model.site_rgba[:, 3] = 0.
    model.light_active[:] = False
    model.vis.headlight.ambient[:] = .51
    model.vis.headlight.diffuse[:] = .63
    model.vis.headlight.specular[:] = .18
    for j in range(model.ngeom):
        name = model.geom(j).name
        color = (.15, .54, .92, 1.) if name.startswith("left") else (.05, .69, .59, 1.)
        if name == "tumbling_target_geom":
            color = (.92, .67, .29, 1.)
        if name.endswith("gripper_contact_pad"):
            color = (.17, .25, .37, 1.)
        if name.endswith("n206_spacer"):
            color = (.62, .77, .91, 1.)
        # Show the flush square plate as a boundary on its coplanar target face.
        if name.endswith("target_contact_plate") or ("collision" in name and "link7" not in name):
            color = (0., 0., 0., 0.)
        model.geom_matid[j] = -1
        model.geom_rgba[j] = color
    return model, cameras


def stroke(scene, p, q, width, color):
    geom = scene.geoms[scene.ngeom]
    kind = mujoco.mjtGeom.mjGEOM_CAPSULE
    mujoco.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array(color, np.float32))
    mujoco.mjv_connector(geom, kind, width, p, q)
    scene.ngeom += 1


def markings(scene, a, i, k):
    """Virtual 20 mm surface grid and boundary of the 100 mm square contact plate."""
    R, p = a["target_orientation_W"][i], a["target_com_W"][i]
    s = 1 - 2 * k
    for normal, tangent, sign in [(0, 1, 1), (1, 0, s)]:
        c = p + R[:, normal] * (.15012 * sign)
        for u, v in [(tangent, 2), (2, tangent)]:
            for j in range(-7, 8):
                origin = c + R[:, u] * (.02 * j)
                span = R[:, v] * .1499
                stroke(scene, origin - span, origin + span, .000145 if j else .00031, (.63, .43, .16, 1.))
    face = a["goal_position_W"][i, k] + s * R[:, 1] * .00026
    points = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) @ a["goal_rotation_W"][i, k, :, :2].T
    for x, y in zip(points, np.roll(points, 1, axis=0)):
        stroke(scene, face + .05 * x, face + .05 * y, .00052, (1., .95, .78, 1.))


def series(a):
    t = a["time_s"]
    locked = a["eq_active"].astype(bool)
    right, left = (int(np.flatnonzero(locked[:, j])[0]) for j in [1, 0])
    w = a["twist_T_W"][:, 3:]
    wnorm = norm(w)
    signed = w @ (w[left] / wnorm[left])
    enter = int(np.flatnonzero(a["closed_active"])[0])
    full = int(np.flatnonzero(a["closed_blend"] >= 1.)[0])
    contact = int(np.flatnonzero(a["precontact"].any(axis=1))[0])
    return t, contact, right, left, enter, full, wnorm, signed


class Dashboard:
    def __init__(self, a, cameras):
        self.a = a
        self.cameras = cameras
        t, self.c, self.r, self.l, self.enter, self.full, self.omega, self.signed = series(a)
        self.t = t
        self.vel = 1e3 * norm(a["twist_T_W"][:, :3])
        loads = a["load_local"].reshape(len(t), 2, 2, 3)
        world = np.einsum("nkij,nkmj->nkmi", a["goal_rotation_W"], loads)
        self.moment = norm((a["grasp"] @ world.reshape(len(t), 12, 1))[:, 3:, 0])
        np.testing.assert_allclose(self.moment, .3 * norm(a["target_acceleration_out_W"][:, 3:]), atol=1e-10)

        self.tcp = 1e3 * norm(a["tip_twist_W"][:, :, :3])
        self.error = 1e3 * norm(a["tip_twist_W"][:, :, :3] - a["goal_twist_W"][:, :, :3])
        self.xy = []
        self.bg = Image.new("RGB", (WIDTH, HEIGHT), NAVY)
        d = ImageDraw.Draw(self.bg)
        label(d, 35, 47, "双臂捕获  /  锁紧前后", 37, TEXT, "b")
        label(d, 444, 49, "D    ·    2 ms / 帧    ·    0.1 倍速", 24, MUTED)
        label(d, 1885, 49, "固定惯性视角    /    金色网格随目标运动", 23, GOLD, anchor="rm")
        for k, (side, color) in enumerate([("左臂接口", FG), ("右臂接口", SEA)]):
            x = 32 + 940 * k
            d.rounded_rectangle((x, 96, x + W, 706), radius=14, fill=PANEL)
            label(d, x + 22, 126, side, 26, color, "b")
            label(d, x + 186, 126, "锁紧时刻  %.3f s" % (t[self.l if not k else self.r]), 22, MUTED)
            label(d, x + 22, 672, "TCP 线速", 23, TEXT)
            label(d, x + 412, 672, "与捕获点的速差", 23, TEXT)
            origin, proj = cameras[k]
            # A fixed material point on the +X face, projected in the same inertial camera.
            offset = np.array([.15, (1 - 2 * k) * .12, .04])
            point = a["target_com_W"] + a["target_orientation_W"] @ offset
            self.xy.append((point - origin) @ proj.T + [x + W / 2, 156 + H / 2])
        d.rounded_rectangle((32, 722, 1260, 1047), radius=15, fill=PANEL)
        d.rounded_rectangle((1276, 722, 1888, 1047), radius=15, fill=PANEL)
        label(d, 55, 758, "目标惯性角速度  (rad/s)", 24, TEXT, "b")
        for x, txt, color in [(458, "模长", GOLD), (613, "双锁转轴投影", SEA), (900, "控制权重渐变", FG)]:
            if color == FG:
                d.rectangle((x, 750, x + 31, 766), fill="#1d3c5d", outline=FG)
            else:
                d.line((x, 758, x + 31, 758), fill=color, width=4)
            label(d, x + 43, 758, txt, 21, MUTED)
        self.xx = 134 + 1074 * (t - t[0]) / (t[-1] - t[0])
        self.sy = 965 - self.signed * 1960
        self.oy = 965 - self.omega * 1960
        d.rectangle((self.xx[self.enter], 792, self.xx[self.full], 987), fill="#1d3c5d")
        for value in [0., .04, .08]:
            y = 965 - value * 1960
            label(d, 118, y, f"{value:.2f}", 21, MUTED, "m", "rm")
            d.line((134, y, 1208, y), fill="#5d748a" if value == 0 else "#304158", width=1)
        for x in [3.7, 4., 4.5, 5., 5.5, 6.]:
            px = 134 + (x - t[0]) / (t[-1] - t[0]) * 1074
            label(d, px, 1013, f"{x:.1f} s", 21, MUTED, "m", "mm")
        for j, col in [(self.c, "#8995a9"), (self.r, SEA), (self.l, FG)]:
            d.line((self.xx[j], 791, self.xx[j], 987), fill=col, width=2)
        for y, color, width in [(self.oy, GOLD, 5), (self.sy, SEA, 2)]:
            d.line(list(zip(self.xx, y)), fill=color, width=width, joint="curve")
        for j, title in enumerate(["角速度模长", "双锁轴投影", "质心线速", "质心合力矩", "闭链权重"]):
            label(d, 1306, 762 + j * 61, title, 24, MUTED)
        label(d, 34, 1064, "十字标记双锁时的位置，圆点跟随目标表面同一位置。网格间距 20 mm，浅色轮廓标出接触板。", 17, MUTED)
        label(d, 1885, 1064, "D_nominal_02     /     500 Hz     /     3.700 – 6.000 s", 17, MUTED, "m", "rm")


    def frame(self, i, renderer, data):
        a, t = self.a, self.t
        image = self.bg.copy()
        d = ImageDraw.Draw(image)
        stage = ("双臂随动" if i < self.c else "接触确认" if i < self.r else "右侧单锁" if i < self.l else
                 "双侧锁紧" if i < self.enter else "闭链过渡" if i < self.full else "闭链消旋")
        label(d, 821, 48, f"t = {t[i]:.3f} s", 34, WHITE, "n")
        label(d, 1127, 47, stage, 28, GOLD, "b")
        for k, color in enumerate([FG, SEA]):
            x = 32 + 940 * k
            renderer.update_scene(data, camera=f"close{k}")
            markings(renderer.scene, a, i, k)
            image.paste(Image.fromarray(renderer.render()), (x, 156))
            state = "已锁紧" if a["eq_active"][i, k] else "接触中" if a["precontact"][i, k] else "未接触"
            label(d, x + 890, 126, state, 24, color, "b", "rm")
            label(d, x + 165, 673, f"{self.tcp[i,k]:.4f} mm/s", 25, color, "n")
            label(d, x + 668, 673, f"{self.error[i,k]:.6f} mm/s", 24, TEXT, "m")
            u, v = np.round(self.xy[k][self.l]).astype(int)
            for off in [-1, 1]:
                d.line((u + off * 7, v, u + off * 23, v), fill=NAVY, width=3)
                d.line((u, v + off * 7, u, v + off * 23), fill=NAVY, width=3)
            u, v = np.round(self.xy[k][i]).astype(int)
            d.ellipse((u-7, v-7, u+7, v+7), fill=WHITE, outline=NAVY, width=3)
        x = self.xx[i]
        d.line((x, 789, x, 988), fill=WHITE, width=2)
        for y, color in [(self.sy[i], SEA), (self.oy[i], GOLD)]:
            d.ellipse((x-6, y-6, x+6, y+6), fill=color, outline=WHITE, width=2)
        readings = [f"{self.omega[i]:.6f} rad/s", f"{self.signed[i]:+.6f} rad/s",
                    f"{self.vel[i]:.4f} mm/s", f"{self.moment[i]:.6f} N m", f"{100*a['closed_blend'][i]:.2f} %"]
        for j, (value, color) in enumerate(zip(readings, [GOLD, SEA, TEXT, TEXT, FG])):
            label(d, 1855, 762 + j * 61, value, 29, color, "n", "rm")
        return image


def render(result_path, directory, preview=False):
    r, folder, cfg, trace = load_trial(result_path)
    if r["id"] != "D_nominal_02" or not r["physical_pass"]:
        raise ValueError("This close-up uses the qualified nominal D trial")
    window = (trace["time_s"] >= 3.7 - 1e-9) & (trace["time_s"] <= 6. + 1e-9)
    a = {key: val[window] for key, val in trace.items()}
    t, _, _, lock, *_ = series(a)
    np.testing.assert_allclose(t, 3.7 + .002 * np.arange(1151), rtol=0., atol=1e-9)
    model, cameras = scene((folder / "model.xml").read_text(encoding="utf-8"), a, lock)
    np.testing.assert_allclose(model.body("tumbling_target").inertia, np.full(3, .3))
    data, panel = mujoco.MjData(model), Dashboard(a, cameras)
    directory.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=directory) as tmp, mujoco.Renderer(model, H, W) as renderer:
        def at(i):
            data.qpos[:] = a["qpos"][i]
            data.qvel[:] = a["qvel"][i]
            data.eq_active[:] = a["eq_active"][i]
            mujoco.mj_kinematics(model, data)
            mujoco.mj_camlight(model, data)
            return panel.frame(i, renderer, data)
        if preview:
            for j in [0, lock, lock + 55, lock + 432, len(t)-1]:
                at(j).save(directory / f"preview_{j}.png")
            print([xy[lock] for xy in panel.xy])
            return
        movie = Path(tmp) / VIDEO
        cmd = ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
               "-threads", "5", "-preset", "veryfast", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
               str(movie)]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)) as proc:
            for i in range(len(t)):
                proc.stdin.write(at(i).tobytes())
                if i % 250 == 0:
                    print(f"Rendered {i + 1}/{len(t)}", flush=True)
            proc.stdin.close()
        if proc.returncode:
            raise RuntimeError("Video encoding failed")
        info = json.loads(subprocess.check_output(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
                    "-show_entries", "stream=codec_name,width,height,avg_frame_rate,duration,nb_read_frames",
                    "-of", "json", str(movie)]))["streams"][0]
        if (int(info["nb_read_frames"]) != len(t) or info["avg_frame_rate"] != f"{FPS}/1" or
                abs(float(info["duration"]) - len(t) / FPS) > 1e-6):
            raise ValueError("Decoded frame count or playback duration mismatch")
        movie.replace(directory / VIDEO)
        write_atomic(directory / "lock_video.json", dict(
            source_run=r["id"], raw_index_sha256=r["raw_index_sha256"], source_receipt_sha256=sha(result_path),
            model_sha256=cfg["model_id"], physical_samples=len(t), frame_step_in_simulation_s=.002,
            speed_factor=.002 * FPS, first_and_last_frame_s=[t[0], t[-1]],
            fixed_orthographic_views=["left", "right"], generated_with="mj_kinematics on recorded qpos",
            overlay="20 mm target grid; square contact plate outline; fixed lock cross and body marker",
            cameras_center_and_world_to_pixels=cameras, ffprobe=info, file=VIDEO, sha256=sha(directory / VIDEO)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    render(args.result.resolve(), args.output.resolve(), args.preview)
