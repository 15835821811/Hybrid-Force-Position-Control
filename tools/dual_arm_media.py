"""Plot both ports and both arms and render the actual dual-arm execution horizon."""

import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from tools.fc_v2_media import video
from v6_mujoco.dual_chain.book import OUT, load, sha, write
from v6_mujoco.dual_chain.model import DualPlant
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS


def plots(path,a,q,has_wheels):
    t = a["time_s"]
    latches = [s["time_s"] for s in q["latches"]]
    absolute = q.get("absolute")

    def finish(f,axes,name):
        for panel in axes.flat:
            for time in latches:
                panel.axvline(time,color="#3c545c",alpha=.7,linestyle=":",linewidth=.8)
            if absolute:
                panel.axvline(absolute["absolute_control_start_s"],color="#975d3e",alpha=.65,linewidth=.8)
            panel.grid(alpha=.21)
            panel.set_xlim(t[0],t[-1])
            panel.set_xlabel("Simulation time (s)")
        f.savefig(path/name,dpi=175)
        plt.close(f)

    plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,"font.size":10})
    fig,axes=plt.subplots(3,2,figsize=(11,8.25),layout="constrained")
    fig.suptitle("Physical capture of the left and right ports")
    labels=("Position error (mm)","Rotation error (deg)","Linear speed error (mm/s)","Angular speed error (deg/s)")
    factors=np.array([1e3,180/np.pi,1e3,180/np.pi])
    for j,panel in enumerate(axes.flat[:4]):
        val=a["capture_si"][:,:,j]*factors[j]
        panel.semilogy(t,np.ma.masked_equal(val,0.),label=["Left","Right"],linewidth=1.0)
        panel.axhline(CAPTURE_LIMITS[j]*factors[j],color="#a44341",linestyle="--",label="Capture limit")
        panel.set_ylabel(labels[j])
        panel.legend(loc="best",fontsize=8)
    for offset,ax in enumerate(axes[2]):
        norm=np.linalg.norm(a["load_local"][:,:,offset*3:(offset+1)*3],axis=2)
        ax.plot(t,norm,label=["Left","Right"],linewidth=1.1)
        ax.set_ylabel(("Interface force (N)","Interface moment (N m)")[offset])
        ax.legend(loc="best")
    finish(fig,axes,"dual_capture_and_load.png")

    fig,axes=plt.subplots(4,2,figsize=(11,10),layout="constrained")
    fig.suptitle("Relative six-axis motion and actual joint motion")
    Q=a["T_BT"][:, :3,:3]
    angle=Rotation.from_matrix(Q@Q[0].T).as_rotvec()
    for panel,value,label in zip(axes.flat[:4],(a["T_BT"][:,:3,3],np.rad2deg(angle),1e3*a["v_rel_B"],np.rad2deg(a["w_rel_B"])),
                                 ("Relative position (m)","Relative rotation (deg)","Relative velocity (mm/s)","Relative angular velocity (deg/s)")):
        panel.plot(t,value,linewidth=1.0,label=list("xyz"))
        panel.set_ylabel(label)
        panel.legend(loc="best",ncol=3,fontsize=8)
    for i,side in enumerate(("Left","Right")):
        for j,key in enumerate(("joint_q_rad","joint_dq_rad_s")):
            ax=axes[2+j,i]
            ax.plot(t,a[key][:,7*i:7*(i+1)],linewidth=.95,label=[str(k) for k in range(1,8)])
            ax.set_ylabel(f"{side} joint {'position (rad)' if j==0 else 'velocity (rad/s)'}")
            ax.legend(loc="best",ncol=4,fontsize=8)
    finish(fig,axes,"dual_relative_and_joints.png")

    if "arm_shape_angle_actual_rad" in a:
        fig,axes=plt.subplots(1,2,figsize=(11,4),layout="constrained")
        for i,(ax,side) in enumerate(zip(axes,("Left","Right"))):
            actual=np.rad2deg(np.unwrap(a["arm_shape_angle_actual_rad"][:,i]))
            reference=np.rad2deg(a["arm_shape_angle_reference_rad"][:,i])
            ax.plot(t,actual,label="Geometric arm angle")
            ax.plot(t,reference,"--",label="Capture reference")
            ax.set_ylabel(f"{side} arm angle (deg)")
            ax.legend(loc="best")
        finish(fig,axes,"arm_shape_angles.png")

    fig,axes=plt.subplots(3,2,figsize=(11,8),layout="constrained")
    fig.suptitle("World rotation and angular momentum about the system center of mass")
    for i,key in enumerate(("twist_T_W","twist_B_W")):
        ax=axes[0,i]
        ax.plot(t,np.rad2deg(a[key][:,3:]),linewidth=1.0,label=list("xyz"))
        ax.set_ylabel(f"{'Target' if i==0 else 'Base'} angular velocity (deg/s)")
        ax.legend(loc="best",ncol=3)
    count=5 if has_wheels else 4
    names=["Base","Left arm","Right arm","Target","Wheels"][:count]+["Total"]
    for axis,ax in enumerate(axes.flat[2:5]):
        ax.plot(t,np.column_stack((a["H_group_C_W"][:,:count,axis],a["H_C_W"][:,axis])),linewidth=1.05,label=names)
        ax.set_ylabel(f"H {chr(120+axis)} (kg m²/s)")
        ax.legend(loc="best",ncol=3,fontsize=8)
    axes[2,1].plot(t,np.linalg.norm(a["H_C_W"]-a["H_C_W"][0],axis=1),label="Angular momentum drift")
    axes[2,1].set_ylabel("Angular momentum drift (kg m²/s)")
    finish(fig,axes,"dual_world_motion_and_momentum.png")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("--output-name",default="media")
    args=parser.parse_args()
    if not args.output_name.replace("_","").isalnum():
        parser.error("output name must contain only letters, digits and underscores")
    run=OUT/"runs"/args.name
    a=read(run/"raw")
    q=load(run/"qualification.json")
    cfg=load(run/"config.json")
    real=DualPlant((run/"model.xml").read_text(encoding="utf-8"),cfg["target_omega_body_rad_s"])
    out=run/args.output_name
    out.mkdir()
    plots(out,a,q,bool(len(real.wj)))
    for k,body in (("T_WB",real.base),("T_WT",real.target)):
        j=int(real.model.jnt_qposadr[real.model.body_jntadr[body]])
        a[k]=np.broadcast_to(np.eye(4),(len(a["time_s"]),4,4)).copy()
        a[k][:,:3,3]=a["qpos"][:,j:j+3]

    absolute=a.get("absolute_control",np.zeros(len(a["time_s"]),dtype=bool))

    def label(i):
        t=float(a["time_s"][i])
        omega=float(np.rad2deg(np.linalg.norm(a["twist_T_W"][i,3:])))
        phase="ABSOLUTE" if absolute[i] else "RELATIVE"
        count=int(np.count_nonzero(a["eq_active"][i]))
        return f"t = {t:06.3f} s    {phase if count==2 else 'CAPTURE'}    {count}/2 latches    target {omega:.4f} deg/s"

    verification=video(out,real,a,label_at=label)
    write(out/"manifest.json",dict(raw_index_sha256=sha(run/"raw/index.json"),video=verification,samples=len(a["time_s"])))


if __name__=="__main__":
    main()
