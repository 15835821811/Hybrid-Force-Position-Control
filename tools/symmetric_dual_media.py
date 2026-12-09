"""Render synchronized inertial and orthogonal views of entire archived trajectories."""

import argparse
import json
import subprocess
import xml.etree.ElementTree as ET

import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from tools.symmetric_dual_views import VIEWS, color_physical_geometry
from v6_mujoco.full_chain.journal import read
from v6_mujoco.symmetric_dual.book import CUBE_OUT, load, sha, write
from v6_mujoco.symmetric_dual.contract import ABSOLUTE_RATE
from v6_mujoco.dual_chain.model import values
from v6_mujoco.symmetric_dual.model import Plant
from v6_mujoco.symmetric_dual.policy import Phase


AXES = np.array([[1.,.29,.33,1.],[.28,.83,.49,1.],[.29,.59,1.,1.]],dtype=np.float32)
GROUPS = ("Base","Left arm","Right arm","Target")
POWER_NAMES = ("14 motor work","Internal passive work","Weld work","Contact / limit work")
FPS = 24
WIDTH,HEIGHT = 1280,760
VIEW_WIDTH,VIEW_HEIGHT = 640,318


def plot_trace(trace, verdict, path):
    t = trace["time_s"]
    fig,axes = plt.subplots(5,1,figsize=(9.5,10.0),sharex=True,layout="constrained")
    axes[0].semilogy(t,np.maximum(2e-8,np.rad2deg(np.linalg.norm(trace["twist_T_W"][:,3:],axis=1))),label="Target")
    axes[0].semilogy(t,np.maximum(2e-8,np.rad2deg(np.linalg.norm(trace["twist_B_W"][:,3:],axis=1))),label="Base")
    axes[0].axhline(np.rad2deg(ABSOLUTE_RATE),color="#b72539",linestyle="--",label="Inertial rate limit")
    axes[0].set_ylabel("World rate [deg/s]")
    axes[1].plot(t,trace["rho_ports"][:,0],label="Left port")
    axes[1].plot(t,trace["rho_ports"][:,1],label="Right port")
    axes[1].axhline(1.,color="#b72539",linestyle="--",label="Actual load limit")
    axes[1].set_ylabel("Interface load ratio")
    H0 = trace["H_C_W"][0]
    initial_axis = H0/np.linalg.norm(H0)
    for i,label in enumerate(GROUPS):
        axes[2].plot(t,trace["H_group_C_W"][:,i]@initial_axis,label=label)
    sum_label = "Total H, about COM"
    axes[2].plot(t,trace["H_C_W"]@initial_axis,color="#161925",linestyle="--",linewidth=1.2,label=sum_label)
    axes[2].set_ylabel("H along initial total H [kg m²/s]")
    axes[3].plot(t,np.max(abs(trace["joint_ddq_rad_s2"]),axis=1),label="Peak joint acceleration")
    axes[3].axhline(4.,color="#b72539",linestyle="--",label="Physical acceleration limit")
    axes[3].set_ylabel("Acceleration [rad/s²]")
    power = .5*(trace["power_right_W"][:-1]+trace["power_left_W"][1:])
    work = np.vstack((np.zeros(4),np.cumsum(power*np.diff(t)[:,None],axis=0)))
    for i,label in enumerate(POWER_NAMES):
        axes[4].plot(t,1e3*work[:,i],label=label)
    axes[4].plot(t,1e3*(trace["K_total_J"]-trace["K_total_J"][0]),label="Change in kinetic energy",linestyle="--")
    axes[4].set_ylabel("Work or energy [mJ]")
    axes[4].set_xlabel("Time from initial state [s]")
    display_window = verdict.get("absolute") or verdict.get("relative")
    for ax in axes:
        for latch in verdict["latches"]:
            ax.axvline(latch["time_s"],color="#8394ab",linewidth=.65)
        if display_window:
            ax.axvspan(*display_window["window_s"],alpha=.12,color="#708da8")
        ax.grid(alpha=.16)
        ax.legend(loc="upper right",fontsize=7,ncols=2)
    fig.savefig(path,dpi=165)
    plt.close(fig)


def plot_spatial_motion(trace, verdict, path):
    t = trace["time_s"]
    T = trace["twist_T_W"]
    rel = trace["T_BT"][:,:3,3]
    fig,axes = plt.subplots(3,2,figsize=(11.,7.6),sharex="col",layout="constrained")
    variables = ((1e3*T[:,:3],"Target world velocity [mm/s]"),(np.rad2deg(T[:,3:]),"Target world spin [deg/s]"),
                 (1e3*(rel-rel[0]),"Target displacement in B [mm]"))
    for r,(components,label) in enumerate(variables):
        for j in range(2):
            plot = axes[r,j]
            for k,(axis,color) in enumerate(zip("XYZ",("#bb374c","#289960","#2869bd"))):
                plot.plot(t,components[:,k],label=axis,color=color)
            for event in verdict["latches"]:
                plot.axvline(event["time_s"],color="#8793a6",linewidth=.8,linestyle="--")
            plot.grid(alpha=.2)
            if j==0:
                plot.set_ylabel(label)
                plot.set_xlim(0.,3.)
            else:
                plot.set_xlim(0.,t[-1])
    axes[0,0].set_title("Approach and two physical captures")
    axes[0,1].set_title("Full trajectory")
    axes[0,0].legend(ncols=3,loc="best")
    for x in axes[-1]:
        x.set_xlabel("Time from initial state [s]")
    fig.savefig(path,dpi=165)
    plt.close(fig)


def camera_xml(xml):
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    location = np.array([1.4,-1.7,1.16])
    backward = location-[.28,0.,0.]
    backward /= np.linalg.norm(backward)
    right = np.cross([0.,0.,1.],backward)
    right /= np.linalg.norm(right)
    up = np.cross(backward,right)
    ET.SubElement(world,"camera",name="physical_oblique",pos=values(location),xyaxes=values(np.r_[right,up]),
                  orthographic="true",fovy="1.24")
    view_height = {"front":"1.02","top":"1.62","side":".95"}
    for name,(_,position,axes,*_) in VIEWS.items():
        ET.SubElement(world,"camera",name=f"physical_{name}",pos=position,xyaxes=axes,orthographic="true",fovy=view_height[name])
    return ET.tostring(root,encoding="unicode")


def triad(scene,origin,rotation,length,width):
    for i,color in enumerate(AXES):
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),color)
        mujoco.mjv_connector(geom,mujoco.mjtGeom.mjGEOM_ARROW,width,origin,origin+length*rotation[:,i])
        scene.ngeom += 1


def render_plant(xml,cfg):
    plant = Plant(camera_xml(xml),cfg["home_left_joints_rad"],cfg["target_omega_body_rad_s"],
                  linear_velocity_W=cfg.get("target_linear_velocity_W_m_s"))
    color_physical_geometry(plant.model)
    return plant


def load_render_tick(plant,trace,index):
    d = plant.data
    d.qpos[:] = trace["qpos"][index]
    d.qvel[:] = trace["qvel"][index]
    d.eq_active[:] = trace["eq_active"][index]
    mujoco.mj_kinematics(plant.model,d)


def video(trace,cfg,xml,destination,*,overlay=None):
    if destination.exists():
        raise FileExistsError(destination)
    plant = render_plant(xml,cfg)
    m,d = plant.model,plant.data
    renderer = mujoco.Renderer(m,VIEW_HEIGHT,VIEW_WIDTH,max_geom=1024)
    temp = destination.with_suffix(".partial.mp4")
    ffmpeg = ["ffmpeg","-hide_banner","-loglevel","error","-nostdin","-y","-f","rawvideo","-pixel_format","rgb24",
              "-video_size",f"{WIDTH}x{HEIGHT}","-framerate",str(FPS),"-i","-","-c:v","libx264","-threads","4",
              "-preset","veryfast","-crf","19","-pix_fmt","yuv420p","-movflags","+faststart",str(temp)]
    out = subprocess.Popen(ffmpeg,stdin=subprocess.PIPE,stderr=subprocess.PIPE,
                           creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
    time = trace["time_s"]
    frames = int(np.ceil(time[-1]*FPS))+1
    movie_time = np.minimum(np.arange(frames)/FPS,time[-1])
    sample_ids = np.minimum(np.searchsorted(time,movie_time,side="left"),len(time)-1)
    fonts = {size:ImageFont.load_default(size=size) for size in (14,17,22)}
    c = "#dfe9f9"
    bg = "#101723"
    titles = ("W   |   Fixed inertial view","Front   |   from +X","Top   |   from +Z","Side   |   from -Y")
    try:
        for frame,i in enumerate(sample_ids):
            load_render_tick(plant,trace,i)
            canvas = Image.new("RGB",(WIDTH,HEIGHT),bg)
            draw = ImageDraw.Draw(canvas)
            if overlay is None:
                pose_state = Phase(int(trace["phase"][i])).name.replace("_"," ")
                caption = None
            else:
                pose_state,caption = overlay(i)
            draw.text((19,10),f"{time[i]:06.3f} s   {pose_state}",fill=c,font=fonts[22])
            state = tuple("LATCHED" if trace["eq_active"][i,g] else "CONTACT" if trace["precontact"][i,k] else "OPEN"
                          for k,g in enumerate(plant.welds))
            draw.text((560,14),f"L {state[0]:7}   R {state[1]:7}   /   {cfg['sensing'].upper()} FEEDBACK",fill=c,font=fonts[17])
            for k,name in enumerate(("oblique","front","top","side")):
                left,top = k%2*VIEW_WIDTH,47+k//2*(VIEW_HEIGHT+8)
                renderer.update_scene(d,camera=f"physical_{name}")
                if name=="oblique":
                    R = d.xmat[plant.base].reshape(3,3)
                    triad(renderer.scene,np.array([-.27,-.46,.01]),np.eye(3),.14,.008)
                    triad(renderer.scene,d.xpos[plant.base]+R@np.array([0.,-.32,.24]),R,.14,.011)
                canvas.paste(Image.fromarray(renderer.render()),(left,top))
                draw.text((left+14,top+9),titles[k],fill=c,font=fonts[17])
                if name=="oblique":
                    annotation = "W at outer marker   B at base   /   X red   Y green   Z blue"
                    draw.text((left+14,top+VIEW_HEIGHT-25),annotation,fill=c,font=fonts[14])
            target = np.rad2deg(np.linalg.norm(trace["twist_T_W"][i,3:]))
            base = np.rad2deg(np.linalg.norm(trace["twist_B_W"][i,3:]))
            rho = trace["rho_ports"][i]
            bottom = f"World rates   target {target:.6f} deg/s   base {base:.6f} deg/s      Interface rho   L {rho[0]:.5f}   R {rho[1]:.5f}"
            draw.text((19,713),bottom,fill=c,font=fonts[17])
            if caption is not None:
                draw.text((19,737),caption,fill=c,font=fonts[14])
            elif cfg.get("motion_case")=="spatial":
                translation = 1e3*trace["twist_T_W"][i,:3]
                rotation = np.rad2deg(trace["twist_T_W"][i,3:])
                components = (f"Target W  v XYZ  {translation[0]:+.3f}, {translation[1]:+.3f}, {translation[2]:+.3f} mm/s"
                              f"      angular XYZ  {rotation[0]:+.3f}, {rotation[1]:+.3f}, {rotation[2]:+.3f} deg/s")
                draw.text((19,737),components,fill=c,font=fonts[14])
            out.stdin.write(canvas.tobytes())
            if frame%(FPS*20)==0:
                print(destination.stem,f"rendered through {time[i]:.3f} s",flush=True)
    except BaseException:
        out.kill()
        out.wait()
        raise
    finally:
        out.stdin.close()
        renderer.close()
    error = out.stderr.read()
    if out.wait()!=0:
        raise RuntimeError(error.decode("utf-8",errors="replace"))
    temp.replace(destination)
    ffprobe = ["ffprobe","-v","error","-show_entries","stream=nb_frames,avg_frame_rate,width,height,duration,codec_name",
               "-select_streams","v:0","-of","json",str(destination)]
    saved = json.loads(subprocess.check_output(ffprobe))["streams"][0]
    assert int(saved["nb_frames"])==frames and abs(float(saved["duration"])-time[-1])<2./FPS+1e-9
    return dict(status="PASS",video_sha256=sha(destination),simulation_interval_s=[float(time[0]),float(time[-1])],
                movie_fps=FPS,frames=frames,ffprobe=saved,fixed_inertial_cameras=["oblique","front","top","side"],
                stage_overlay=True,body_and_world_axes=True,contact_and_rate_overlays=True)


def media(trial):
    folder = CUBE_OUT/"runs"/trial
    qualification,cfg = load(folder/"qualification.json"),load(folder/"config.json")
    assert qualification["status"]=="COMPLETED"
    index = folder/"raw/index.json"
    assert sha(index)==qualification["raw_index_sha256"]
    scene = folder/"model.xml"
    assert sha(scene)==cfg["model_id"]
    trace = read(folder/"raw")
    plot = folder/"physical_curves.png"
    plot_trace(trace,qualification,plot)
    spatial = {}
    if cfg.get("motion_case")=="spatial":
        motion_plot = folder/"spatial_kinematics.png"
        plot_spatial_motion(trace,qualification,motion_plot)
        spatial["spatial_kinematics_sha256"] = sha(motion_plot)
    result = video(trace,cfg,scene.read_bytes().decode("utf-8"),folder/"full_fixed_world.mp4")
    write(folder/"media.json",dict(**result,**spatial,raw_index_sha256=sha(index),curve_sha256=sha(plot)))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials",nargs="+")
    for trial in parser.parse_args().trials:
        media(trial)
