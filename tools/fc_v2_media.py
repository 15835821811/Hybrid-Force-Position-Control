"""Plot and render a completed or stopped physical trajectory without integrating it."""

import argparse
import os
import shutil
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

from tools.g1_candidate_common import plant
from v6_mujoco.full_chain.book import OUT, load, sha, write
from v6_mujoco.full_chain.controller import Stage
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.physics import Observer, point_jacobian


def momentum_components(real, trace):
    m = real.model
    d = mujoco.MjData(m)
    observer = Observer(m, collision_audit=False)
    ids = observer.bodies
    mass = observer.mass
    groups = np.where(ids == observer.target, 2, np.where(ids == observer.base, 0, 1))
    H = np.empty((len(trace["time_s"]), 3, 3))
    for i, (q, v, center) in enumerate(zip(trace["qpos"], trace["qvel"], trace["center_W"])):
        d.qpos[:] = q
        d.qvel[:] = v
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        V = np.array([point_jacobian(m, d, int(b), d.xipos[b]) @ v for b in ids])
        R = d.ximat[ids].reshape(-1, 3, 3)
        I = np.einsum("nij,nj,nkj->nik", R, m.body_inertia[ids], R)
        spin = np.einsum("nij,nj->ni", I, V[:, 3:])
        orbital = np.cross(d.xipos[ids] - center, mass[:, None] * V[:, :3])
        for group in range(3):
            H[i, group] = (spin + orbital)[groups == group].sum(axis=0)
    error = float(np.max(abs(H.sum(axis=1) - trace["H_C_W"])))
    if error > 1e-10:
        raise ValueError(f"Component angular momentum fails to close: {error}")
    return H, error


def plots(folder, trace, qualification, components):
    t = trace["time_s"]
    latch = qualification["latch_time_s"]
    colors = ["#255f88", "#177a71", "#af633f", "#7b5994", "#667235", "#4861b4", "#a14f64"]
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "font.size": 10, "axes.prop_cycle": plt.cycler(color=colors)})

    def finish(fig, axes, name):
        for ax in axes.flat:
            ax.set_xlim(t[0], t[-1])
            ax.set_xlabel("Simulation time (s)")
            ax.grid(alpha=.22)
            if latch is not None:
                ax.axvline(latch, color="#242930", linestyle=":", linewidth=.9)
        fig.savefig(folder / name, dpi=180)
        plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(11, 8), layout="constrained")
    fig.suptitle("Physical mating interface and load")
    for ax, key, unit, factor, gate in zip(axes.flat, ("face_ep_W", "face_eR_G", "face_ev_W", "face_ew_W"),
            ("Position error (mm)", "Orientation error (deg)", "Linear speed error (mm/s)", "Angular speed error (deg/s)"),
            (1e3, 180/np.pi, 1e3, 180/np.pi), (.1, .05, 1., .2)):
        error = factor * np.linalg.norm(trace[key], axis=1)
        ax.semilogy(t, np.ma.masked_equal(error, 0.0), linewidth=1.1)
        ax.axhline(gate, color="#a44341", linestyle="--", label="Capture limit")
        ax.set_ylabel(unit)
        ax.legend(loc="upper right")
    for ax, limits, label in ((axes[2, 0], slice(0, 3), "Net force (N)"),
                              (axes[2, 1], slice(3, 6), "Net moment (N m)")):
        ax.plot(t, trace["wrench_G"][:, limits], linewidth=1.0, label=("x", "y", "z"))
        ax.set_ylabel(label)
        ax.legend(loc="upper right")
    finish(fig, axes, "capture_and_load.png")

    fig, axes = plt.subplots(3, 2, figsize=(11, 8), layout="constrained")
    fig.suptitle("Target motion in the base frame and the seven arm joints")
    relative = trace["T_BT"]
    rotvec = Rotation.from_matrix(relative[:, :3, :3] @ relative[0, :3, :3].T).as_rotvec()
    arrays = (relative[:, :3, 3], np.rad2deg(rotvec), 1e3*trace["v_rel_B"], np.rad2deg(trace["w_rel_B"]),
              trace["joint_q_rad"], trace["joint_dq_rad_s"])
    labels = ("Relative position (m)", "Relative rotation from start (deg)", "Relative velocity (mm/s)",
              "Relative angular velocity (deg/s)", "Joint position (rad)", "Joint velocity (rad/s)")
    for ax, array, label in zip(axes.flat, arrays, labels):
        names = list("xyz") if array.shape[1] == 3 else [str(i) for i in range(1, 8)]
        ax.plot(t, array, linewidth=1.0, label=names)
        ax.set_ylabel(label)
        ax.legend(loc="best", ncol=3 if len(names) == 3 else 4, fontsize=8)
    finish(fig, axes, "relative_motion_and_joints.png")

    fig, axes = plt.subplots(4, 2, figsize=(11, 9.5), layout="constrained")
    fig.suptitle("World angular velocity and momentum about the system center of mass")
    for ax, key, part in ((axes[0, 0], "twist_B_W", "Base"), (axes[0, 1], "twist_T_W", "Target")):
        ax.plot(t, np.rad2deg(trace[key][:, 3:]), linewidth=1.0, label=list("xyz"))
        ax.set_ylabel(f"{part} angular speed (deg/s)")
        ax.legend(loc="best", ncol=3)
    for j, ax in enumerate(axes.flat[2:5]):
        ax.plot(t, np.column_stack((components[:, :, j], trace["H_C_W"][:, j])), linewidth=1.0,
                label=("Base", "Arm", "Target", "Total"))
        ax.set_ylabel(f"H {chr(120+j)} (kg m²/s)")
        ax.legend(loc="best", ncol=2, fontsize=8)
    axes[2, 1].plot(t, trace["P_W"], linewidth=1.0, label=list("xyz"))
    axes[2, 1].set_ylabel("Total linear momentum (kg m/s)")
    axes[2, 1].legend(loc="best", ncol=3)
    axes[3, 0].plot(t, np.linalg.norm(trace["H_C_W"] - trace["H_C_W"][0], axis=1), linewidth=1.1)
    axes[3, 0].set_ylabel("Angular momentum drift (kg m²/s)")
    axes[3, 1].plot(t, trace["K_relative_J"], linewidth=1.1)
    axes[3, 1].set_ylabel("Internal kinetic energy (J)")
    finish(fig, axes, "angular_motion_and_momentum.png")


def video(folder, real, trace, *, label_at=None):
    ffmpeg = shutil.which("ffmpeg")
    ffprobe = shutil.which("ffprobe")
    if ffmpeg is None or ffprobe is None:
        raise RuntimeError("The complete-trajectory video requires ffmpeg and ffprobe on PATH")
    m = real.model
    width, height, fps = 960, 540, 25
    m.vis.global_.offwidth = width
    m.vis.global_.offheight = height
    m.vis.headlight.ambient[:] = [.45, .45, .45]
    m.vis.headlight.diffuse[:] = [.65, .65, .65]
    target_mat = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "target_cube_material")
    m.mat_rgba[target_mat] = [.09, .62, .45, .84]
    d = mujoco.MjData(m)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = np.mean(trace["T_WB"][:, :3, 3]+trace["T_WT"][:, :3, 3], axis=0)*.5
    camera.lookat[2] += .06
    camera.distance = 2.65
    camera.azimuth = 132
    camera.elevation = -22
    t = trace["time_s"]
    duration = float(t[-1]-t[0])
    frames = max(2, int(np.ceil(duration * fps))+1)
    ids = np.minimum(np.searchsorted(t, np.linspace(t[0], t[-1], frames)), len(t)-1)
    partial = folder / "trajectory.pending.mp4"
    final = folder / "trajectory.mp4"
    font = ImageFont.truetype(font_manager.findfont("DejaVu Sans"), 15)
    args = [ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "rgb24",
            "-video_size", f"{width}x{height}", "-framerate", str(fps), "-i", "-", "-an",
            "-c:v", "libx264", "-threads", "1", "-crf", "21", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(partial)]
    with mujoco.Renderer(m, height=height, width=width) as renderer:
        with subprocess.Popen(args, stdin=subprocess.PIPE,
                              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)) as encoder:
            for i in ids:
                d.qpos[:] = trace["qpos"][i]
                d.qvel[:] = trace["qvel"][i]
                d.time = t[i]
                d.eq_active[:] = trace["eq_active"][i]
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                mujoco.mj_camlight(m, d)
                renderer.update_scene(d, camera=camera)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rectangle((0, height-30, width, height), fill=(14, 23, 34))
                if label_at is None:
                    label = f"t = {t[i]:06.3f} s     {Stage(int(trace['stage'][i])).name}     interface load {trace['rho_load'][i]:.3f}"
                else:
                    label = label_at(i)
                draw.text((12, height-25), label, fill=(240, 244, 251), font=font)
                encoder.stdin.write(frame.tobytes())
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed to encode the archived trajectory")
    probe = subprocess.check_output([ffprobe, "-v", "error", "-select_streams", "v:0", "-show_entries",
                                     "stream=nb_frames", "-of", "csv=p=0", str(partial)], text=True)
    if int(probe.strip()) != frames or ids[0] != 0 or ids[-1] != len(t)-1:
        raise RuntimeError("Encoded video omits part of the executed horizon")
    os.replace(partial, final)
    return dict(path=final.name, sha256=sha(final), frames=frames, fps=fps,
                first_s=float(t[ids[0]]), last_s=float(t[ids[-1]]), final_physics_frame_included=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("--plots-only", action="store_true")
    args = p.parse_args()
    run = OUT / "runs" / args.name
    trace = read(run / "raw")
    qualification = load(run / "qualification.json")
    config = load(run / "config.json")
    destination = run / "media"
    destination.mkdir(exist_ok=True)
    real = plant(config)
    H, residual = momentum_components(real, trace)
    np.savez_compressed(destination / "momentum_by_body_group.npz", time_s=trace["time_s"],
                        base_H_C_W=H[:, 0], arm_H_C_W=H[:, 1], target_H_C_W=H[:, 2],
                        H_C_W=trace["H_C_W"], P_W=trace["P_W"])
    plots(destination, trace, qualification, H)
    result = dict(raw_index_sha256=sha(run / "raw/index.json"), samples=len(trace["time_s"]),
                  body_group_angular_momentum_closure_kg_m2_s=residual,
                  momentum_groups=["base", "arm", "target"])
    if not args.plots_only:
        result["video"] = video(destination, real, trace)
    write(destination / "manifest.json", result)
    print(f"{args.name}: physical trace plots and momentum decomposition verified", flush=True)


if __name__ == "__main__":
    main()
