"""Generate the thesis tables and scientific figures from committed experiment journals."""
from collections import Counter
from pathlib import Path

from common import ARCHIVE, DT, OUT, SCENE, load, np, save_new, sha, sample_at, read
from cases import A_CASES, A02, BLIND, L01, L02, L03, PRESSURE
from controller import truth_plant
from execute import load_trial
from scipy.spatial.transform import Rotation

COLOR=("#0072B2","#D55E00","#009E73","#7851A9","#A56C00")
COMP=("Full","No relief","No arm shape","Single active arm","No force feedback")
SHORT=("Full","No relief","No shape","Single arm","No force")

def style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size":9.5,"font.family":"serif","font.serif":["Times New Roman","DejaVu Serif"],
                         "axes.spines.top":False,"axes.spines.right":False,"axes.grid":True,
                         "axes.axisbelow":True,"grid.color":"#e0e4eb","grid.linewidth":.6,
                         "legend.fontsize":8.5,"savefig.dpi":300,"mathtext.fontset":"stix"})
    return plt

def save(fig,name):
    path=OUT/"figures"/name
    path.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(path,dpi=300,facecolor="white")

def label(ax,j):
    ax.text(0,1.01,f"({chr(97+j)})",va="bottom",transform=ax.transAxes,fontweight="bold")

def max_norm(a):
    return float(np.max(np.linalg.norm(a,axis=-1)))

def prefix_metrics(z,p,stop):
    t=z["time_s"]
    n=sample_at(t,stop)+1
    q=z["joint_q_rad"][:n]
    R=Rotation.from_quat(z["qpos"][:n,p.bq[3:][[1,2,3,0]]])
    normals=z["contact_normal_N"][:n]
    margins=np.minimum(q-p.range[:,0],p.range[:,1]-q)
    utilization=np.maximum(z["rho_ports"][:n],z["rho_left"][:n])
    latches=[dict(port=int(z["latch_applied"][i]),time_s=float(t[i])) for i in np.flatnonzero(z["latch_applied"][:n]>=0)]
    return dict(time_s=[0.,float(t[n-1])],samples=n,latches=latches,
        base_rotation_from_initial_peak_rad=float((R*R[0].inv()).magnitude().max()),
        base_peak_omega_W_rad_s=max_norm(z["twist_B_W"][:n,3:]),peak_interface_utilization_by_port=utilization.max(axis=0),
        normal_peak_N_by_port=normals.max(axis=0),normal_impulse_Ns_by_port=np.trapz(normals,t[:n],axis=0),
        joint_hard_margin_rad=float(margins.min()),collision_margin_m=float(z["clearance_margin_m"][:n].min()))

def ordered_latch_data(make):
    name,is_archived=make
    if is_archived:
        folder=ARCHIVE/"runs"/name
        q=load(folder/"qualification.json")
        assert sha(folder/"raw/index.json")==q["raw_index_sha256"]
        z=read(folder/"raw")
    else:
        folder,_,q,z=load_trial(name)
    e=q["latches"][1]
    t=z["time_s"]
    k=sample_at(t,e["time_s"])
    i=slice(k-100,min(k+176,len(t)))
    port=e["port"]
    return dict(t=1e3*(t[i]-t[k]),actual=z["rho_ports"][i,port],
                contact=z["contact_normal_N"][i,port],predicted=max(e["predicted"]["rho"]),
                at_actual=max(e["actual"]["rho"]))

def load_relief(rows_by_id, ablation_name=None):
    """Plot two-sided second-port loads and positive-contact windows on a latch-relative axis."""
    if not all(k in rows_by_id and rows_by_id[k]["second_latch"] is not None for k in (L01,L02,L03)):
        return
    pairs=[
        ((ablation_name,False), (rows_by_id[L01]["run_name"],False),"Nominal") if ablation_name else
        (("C01_home079_nominal60",True),(rows_by_id[L01]["run_name"],False),"Nominal archive / revised"),
        (("D01_home079_public60",True),(rows_by_id[L02]["run_name"],False),"Public 2 ms"),
        (("E01_home079_right_first",True),(rows_by_id[L03]["run_name"],False),"Right first")]
    plt=style()
    fig,axes=plt.subplots(2,3,figsize=(12.3,6.2),layout="constrained",sharex=True)
    for j,(original,revised,descriptor) in enumerate(pairs):
        for k,key in enumerate((original,revised)):
            d=ordered_latch_data(key)
            color=COLOR[k]
            legend=("No relief" if j==0 and ablation_name else "Archived") if k==0 else "With relief"
            axes[0,j].plot(d["t"],d["actual"],color=color,lw=1.2,ls=("--","-")[k],label=legend)
            axes[0,j].plot([0],[d["predicted"]],marker="o",mfc="white",mec=color,ms=5,linestyle="none")
            axes[1,j].plot(d["t"],d["contact"],color=color,lw=1.2,ls=("--","-")[k])
        axes[0,j].set(title=descriptor,ylim=(-.015,.92))
        axes[0,j].axhline(.68,ls=":",lw=.8,color="#666666")
        axes[0,j].legend(loc="upper right",frameon=False)
        axes[1,j].set_xlabel("Time from second latch (ms)")
        for axis in axes[:,j]:
            axis.axvline(0,ls=":",lw=.8,color="#666666")
            axis.axvspan(-40,0,alpha=.2,color="#ACBAC9",lw=0)
            axis.set_xlim(-150,180)
    axes[0,0].set_ylabel("Second port load utilization")
    axes[1,0].set_ylabel("Normal contact force (N)")
    save(fig,"second_latch_load_relief.png")
    plt.close(fig)

def make_ablation(rows):
    reference=rows[0]
    f,base,_,z=load_trial(reference["run_name"])
    initial_q,initial_v=z["qpos"][0].copy(),z["qvel"][0].copy()
    stop=min(r["end_s"] for r in rows)
    port=truth_plant(SCENE.read_bytes().decode("utf8"),base)
    refined=[]
    changes={}
    traces={}
    for row in rows:
        folder,cfg,q,z=load_trial(row["run_name"])
        np.testing.assert_array_equal(z["qpos"][0],initial_q)
        np.testing.assert_array_equal(z["qvel"][0],initial_v)
        difference={key:[base[key],value] for key,value in cfg.items() if base.get(key)!=value}
        assert set(difference)<= {"case","controller_variant","enable_second_latch_preload_relief"}
        changes[row["label"]]=difference
        receipt=load(folder/"replay/replay_qualification.json")
        assert receipt["status"]==("PASS" if row["status"]=="PASS" else "PASS_PREFIX")
        metrics=prefix_metrics(z,port,stop)
        data=dict(**row,common_prefix=metrics,replay_status=receipt["status"],
                  trace_path=(folder/"raw/index.json").relative_to(OUT).as_posix(),
                  final_metrics_scope="FULL_SUCCESS_WINDOW" if row["status"]=="PASS" else "FAILED_PREFIX_ONLY")
        n=metrics["samples"]
        R=Rotation.from_quat(z["qpos"][:n,port.bq[3:][[1,2,3,0]]])
        traces[row["label"]]=(z["time_s"][:n], np.linalg.norm(z["twist_B_W"][:n,3:],axis=1),
                              (R*R[0].inv()).magnitude())
        refined.append(data)
    norelief=refined[1]
    f,_,_,b=load_trial(reference["run_name"])
    with np.load(f/"control_timing.npz",allow_pickle=False) as p:
        count=int(np.flatnonzero(p["relief"][:,0]>0)[0])
    _,_,_,comp=load_trial(norelief["run_name"])
    np.testing.assert_array_equal(b["qpos"][:count+1],comp["qpos"][:count+1])
    np.testing.assert_array_equal(b["qvel"][:count+1],comp["qvel"][:count+1])
    np.testing.assert_array_equal(b["ctrl_nm"][:count],comp["ctrl_nm"][:count])
    before,after=norelief["second_latch"],reference["second_latch"]
    delta=None if before is None else dict(predicted=after["predicted"]-before["predicted"],
                                            actual=after["actual"]-before["actual"])
    table=dict(status="PASS_MATRIX_COMPLETE",groups=len(rows),rows=refined,common_prefix_s=[0.,stop],
               baseline_model_sha256=sha(SCENE),identical_initial_qpos_and_qvel=True,
               effective_config_differences=changes,pre_relief_identical_states=count+1,
               pre_relief_identical_commands=count,relief_paired_delta_after_minus_before=delta,
               success_count=sum(r["full_task_pass"] for r in rows), denominator=len(rows))
    save_new(OUT/"ablation_table.json",table)
    plot_ablation(table,traces)
    gate=load(OUT/"phase2a/gate.json")
    load_relief({r["case"]:r for r in gate["rows"]},norelief["run_name"] if before else None)
    return table

def plot_ablation(table,traces):
    plt=style()
    fig,ax=plt.subplots(2,2,figsize=(11.4,6.2),layout="constrained")
    x=np.arange(len(table["rows"]))
    for j,(row,(t,omega,angle)) in enumerate(zip(table["rows"],traces.values())):
        ax[0,0].plot(t,1e3*omega,color=COLOR[j],lw=1.2,label=COMP[j])
        ax[0,1].plot(t,np.rad2deg(angle),color=COLOR[j],lw=1.2,ls=("-","--",":","-.",(0,(5,2,1,2)))[j])
        event=row["second_latch"]
        if event:
            ax[1,0].scatter(j-.11,event["predicted"],s=27,edgecolors=COLOR[j],facecolors="none")
            ax[1,0].scatter(j+.11,event["actual"],s=22,color=COLOR[j])
        else:
            ax[1,0].text(j,.25,"no latch",ha="center",va="center",fontsize=7.9,rotation=90)
        q=row["timing"]
        ax[1,1].plot([j,j],[q["mean"],q["p99"]],color=COLOR[j],lw=1.5)
        ax[1,1].scatter(j,q["mean"],s=20,color=COLOR[j])
        ax[1,1].scatter(j,q["p99"],s=30,color=COLOR[j],marker="^")
    for j,a in enumerate(ax.ravel()):
        label(a,j)
    ax[0,0].set(xlabel="Common prefix time (s)",ylabel="Base angular speed (mrad/s)")
    ax[0,1].set(xlabel="Common prefix time (s)",ylabel="Base attitude displacement (deg)")
    ax[0,0].legend(loc="upper right",frameon=False,ncol=2)
    ax[1,0].set(ylabel="Second latch utilization",ylim=(0,.88))
    ax[1,0].axhline(.68,ls=":",lw=.8,color="#666666")
    ax[1,0].scatter([],[],s=27,edgecolors="#555555",facecolors="none",label="Predicted")
    ax[1,0].scatter([],[],s=22,color="#555555",label="Actual")
    ax[1,0].legend(frameon=False,loc="lower right")
    ax[1,1].axhline(2.,ls=":",lw=.8,color="#666666")
    ax[1,1].scatter([],[],s=20,color="#555555",label="Mean")
    ax[1,1].scatter([],[],s=27,color="#555555",marker="^",label="P99")
    ax[1,1].set(ylabel="Per-decision wall time (ms)")
    ax[1,1].legend(frameon=False,loc="upper right")
    for a in ax[1]:
        a.set_xticks(x,SHORT,rotation=15,ha="right")
    save(fig,"ablation_comparison.png")
    plt.close(fig)

def reduced_trial(row):
    f=OUT/"runs"/row["run_name"]
    cfg=load(f/"effective_config.json")["effective"]
    receipt=f/"replay/replay_qualification.json"
    if row["status"]=="PASS":
        assert load(receipt)["status"]=="PASS"
    return dict(**row,latency_s=cfg["sensors"]["delay_s"],sensors=cfg["sensors"],
                truth_target_mass_factor=cfg["truth_mass_factor"],truth_inertia_factor=cfg["truth_inertia_factor"],
                truth_com_offset_m=cfg["truth_com_offset_m"],
                replay_status="PASS" if row["status"]=="PASS" else "FAILED_PREFIX_RETAINED")

def long_audit(row,selection):
    f,cfg,q,z=load_trial(row["run_name"])
    prefix_name=selection["source"]
    _,_,old,prefix=load_trial(prefix_name)
    n=len(prefix["time_s"])
    for key in ("time_s","qpos","qvel","eq_active"):
        np.testing.assert_array_equal(z[key][:n],prefix[key])
    np.testing.assert_array_equal(z["ctrl_nm"][:n-1],prefix["ctrl_nm"][:n-1])
    assert old["latches"]==q["latches"]
    assert q["physical_steps"]-old["physical_steps"]==20000
    receipt=load(f/"replay/replay_control_time.json")
    dynamics=load(f/"replay/closed_dynamics.json")
    assert receipt["status"]==dynamics["status"]=="PASS"
    plant=truth_plant((f/"model.xml").read_bytes().decode("utf8"),cfg)
    t=z["time_s"]
    latch=q["latches"][1]["time_s"]
    k0=sample_at(t,latch)
    verify=sample_at(t,latch+20.)
    i=sample_at(t,receipt["q_star"]["time_s"])
    np.testing.assert_array_equal(z["joint_q_rad"][i],receipt["q_star"]["q_rad"])
    rb=Rotation.from_quat(z["qpos"][:,plant.bq[3:][[1,2,3,0]]]).as_matrix()
    h0=z["H_C_W"][0]
    locked_b=rb[i].T@z["I_locked_W"][i]@rb[i]
    bc = rb.transpose(0,2,1)@h0
    wb = np.linalg.solve(locked_b,bc.T).T
    wc = np.einsum("nij,nj->ni",rb,wb)
    v_base,v_target=z["twist_B_W"][:,3:],z["twist_T_W"][:,3:]
    r_base=v_base-wc
    r_target=v_target-wc
    Q=z["T_BT"][:, :3,:3]
    local_position=z["T_BT"][:,:3,3]-z["T_BT"][verify,:3,3]
    local_angle=Rotation.from_matrix(Q@Q[verify].T).as_rotvec()
    joint=z["joint_q_rad"]-z["joint_q_rad"][verify]
    tpost=t[k0:]-t[k0]
    series=dict(time_from_second_latch_s=tpost,omega_c_W_rad_s=wc[k0:],omega_B_W_rad_s=v_base[k0:],
                omega_T_W_rad_s=v_target[k0:], relative_linear_B_m_s=z["v_rel_B"][k0:],
                relative_angular_B_rad_s=z["w_rel_B"][k0:], relative_position_drift_B_m=local_position[k0:],
                relative_attitude_drift_B_rad=local_angle[k0:],joint_drift_rad=joint[k0:],
                residual_base_W=r_base[k0:],residual_target_W=r_target[k0:],
                rho_L_R=np.maximum(z["rho_ports"],z["rho_left"])[k0:])
    assert len(tpost)==30001 and abs(tpost[-1]-60)<1e-8
    evidence=OUT/"long60_witness.npz"
    with evidence.open("xb") as stream:
        np.savez_compressed(stream,**series)
    plot_long(series)
    result=dict(status="PASS",pressure_source=prefix_name,same_twenty_second_prefix_state_samples=n,
                terminal_time_s=float(t[-1]),post_latch_elapsed_s=float(tpost[-1]),post_latch_samples=len(tpost),
                metrics_window_from_second_latch_s=[20.,60.],fixed_drift_reference_s=float(t[verify]),
                q_star=receipt["q_star"],I_locked_B_kg_m2=locked_b,H_C_initial_W_kg_m2_s=h0,
                corotation_peak_B_T_residual_rad_s=[max_norm(r_base[verify:]),max_norm(r_target[verify:])],
                relative_linear_peak_m_s=max_norm(z["v_rel_B"][verify:]),
                relative_angular_peak_rad_s=max_norm(z["w_rel_B"][verify:]),
                relative_position_peak_drift_m=max_norm(local_position[verify:]),
                relative_attitude_peak_drift_rad=max_norm(local_angle[verify:]),
                joint_maximum_drift_rad=float(np.max(abs(joint[verify:]))),
                independent_momentum_max_drift_P_H=dynamics["momentum_max_drift_P_H"],
                witness_path=evidence.name,witness_sha256=sha(evidence))
    return result

def make_robust(reference,pressure,blind,extension,selection):
    reference=reduced_trial(reference)
    pressure=[reduced_trial(r) for r in pressure]
    blind=[reduced_trial(r) for r in blind]
    assert [r["case"] for r in pressure]==list(PRESSURE)
    assert [r["case"] for r in blind]==list(BLIND)
    count=sum(r["status"]=="PASS" for r in blind)
    blind_data=dict(rows=blind,n=10,success_count=count, success_over_10=f"{count}/10",
                    failed_by_primary_code=dict(Counter(r["failure_code"] for r in blind if r["status"]=="FAIL")),
                    manifest_sha256=sha(OUT/"blind_test_manifest.json"))
    long = None
    if extension is not None and extension["status"]=="PASS":
        long=long_audit(extension,selection)
    summary=dict(status="COMPLETE_8_PRESSURE_AND_10_BLIND",reference_2ms=reference,pressure=pressure,
                blind=blind_data,long_extension=extension,long_selection=selection,long_corotation=long,
                full_task_success_requires="Two captures, nominal physical safety/relative holding, and three replays",
                candidate_acceptance_scope="0.68/0.72 recorded for all; strict Phase 2A admission applied to L01–L03")
    save_new(OUT/"robustness_envelope.json",summary)
    plot_robust(summary)
    plot_blind(blind_data)
    return summary

def plot_robust(summary):
    plt=style()
    fig,axes=plt.subplots(2,2,figsize=(11.2,6.7),layout="constrained")
    r=summary["pressure"]
    for ax,rows in ((axes[0,0],[summary["reference_2ms"],*r[:3]]),(axes[0,1],r[3:5])):
        for row in rows:
            x=round(1e3*row["latency_s"])
            event=row["second_latch"]
            if event is None:
                ax.scatter(x,.05,marker="x",color=COLOR[1],s=48)
            else:
                ax.scatter(x-.3,event["predicted"],s=28,facecolors="none",edgecolors=COLOR[0])
                ax.scatter(x+.3,event["actual"],s=25,color=COLOR[0])
        ax.set(xticks=[round(1e3*row["latency_s"]) for row in rows],xlabel="Transport delay (ms)",
               ylabel="Second latch utilization",ylim=(0.,1.04))
        ax.axhline(.68,color="#666666",lw=.8,ls=":")
    axes[0,0].scatter([],[],facecolors="none",edgecolors=COLOR[0],label="Predicted")
    axes[0,0].scatter([],[],color=COLOR[0],label="Actual")
    axes[0,0].scatter([],[],marker="x",color=COLOR[1],label="No second latch")
    axes[0,0].legend(frameon=False,ncol=3,loc="upper right")
    axes[0,0].set_title("Delay only")
    axes[0,1].set_title("Noise and delay")
    names=["Mass/inertia\n+25%","Mass/inertia\n−25%","CoM offset, inertia,\nand 10 ms"]
    for i,row in enumerate(r[5:]):
        event=row["second_latch"]
        if event:
            axes[1,0].scatter(i-.11,event["predicted"],s=28,facecolors="none",edgecolors=COLOR[0])
            axes[1,0].scatter(i+.11,event["actual"],s=25,color=COLOR[0])
        else:
            axes[1,0].scatter(i,.05,marker="x",color=COLOR[1],s=48)
    axes[1,0].set(xticks=np.arange(3),xticklabels=names,ylabel="Second latch utilization",ylim=(0,1.04))
    axes[1,0].axhline(.68,color="#666666",lw=.8,ls=":")
    for i,row in enumerate(r):
        axes[1,1].bar(i,row["end_s"],color=COLOR[0] if row["status"]=="PASS" else COLOR[1],
                      hatch=None if row["status"]=="PASS" else "////")
    axes[1,1].set(xticks=np.arange(8),xticklabels=[f"R{i+1:02d}" for i in range(8)],ylabel="Terminal time from t = 0 (s)")
    for i,ax in enumerate(axes.ravel()):
        label(ax,i)
    save(fig,"robustness_envelope.png")
    plt.close(fig)

def plot_blind(data):
    plt=style()
    fig,ax=plt.subplots(1,2,figsize=(11.0,4.2),layout="constrained",gridspec_kw={"width_ratios":[2,1]})
    for i,row in enumerate(data["rows"]):
        success=row["status"]=="PASS"
        color=COLOR[0] if success else COLOR[1]
        ax[0].bar(i,row["end_s"],color=color,hatch=None if success else "///")
    ax[0].set(xticks=np.arange(10),xticklabels=[r["case"] for r in data["rows"]],
              ylabel="Terminal time (s)",xlabel="Frozen blind case")
    ax[0].tick_params(axis="x", labelrotation=35)
    success=data["success_count"]
    ax[1].bar([0,1],[success,10-success],color=[COLOR[0],COLOR[1]])
    ax[1].set(xticks=[0,1],xticklabels=["Pass","Fail"],ylim=(0,11),ylabel="Case count")
    for y,j in ((success,0),(10-success,1)):
        ax[1].text(j,y+.25,f"{y}/10",ha="center")
    label(ax[0],0)
    label(ax[1],1)
    save(fig,"blind_test_summary.png")
    plt.close(fig)

def plot_long(series):
    plt=style()
    t=series["time_from_second_latch_s"]
    fig,ax=plt.subplots(3,2,figsize=(10.8,8.3),sharex=True,layout="constrained")
    for i,key in enumerate(("omega_B_W_rad_s","omega_T_W_rad_s","omega_c_W_rad_s")):
        ax[0,0].plot(t,1e3*np.linalg.norm(series[key],axis=1),color=COLOR[i],ls=("-","--",":")[i],
                     label=("Base","Target","Locked-inertia theory")[i])
    ax[0,0].legend(frameon=False)
    ax[0,0].set_ylabel("World angular speed (mrad/s)")
    for i,key in enumerate(("residual_base_W","residual_target_W")):
        ax[0,1].plot(t,1e6*np.linalg.norm(series[key],axis=1),color=COLOR[i],label=("Base","Target")[i])
    ax[0,1].legend(frameon=False)
    ax[0,1].set(ylabel="Co-rotation residual (μrad/s)",yscale="symlog")
    for a,key,scale,label_text in (
            (ax[1,0],"relative_linear_B_m_s",1e6,"Relative linear speed (μm/s)"),
            (ax[1,1],"relative_angular_B_rad_s",1e6,"Relative angular speed (μrad/s)"),
            (ax[2,0],"relative_position_drift_B_m",1e6,"Relative position drift (μm)")):
        a.plot(t,scale*np.linalg.norm(series[key],axis=1),color=COLOR[0])
        a.set(ylabel=label_text,yscale="symlog")
    for i,key in enumerate(("Left","Right")):
        ax[2,1].plot(t,series["rho_L_R"][:,i],color=COLOR[i],label=key)
    ax[2,1].legend(frameon=False)
    ax[2,1].set(ylabel="Actual interface utilization",yscale="symlog")
    for i,a in enumerate(ax.ravel()):
        a.axvspan(20,60,color="#b1bcc9",lw=0,alpha=.17)
        a.set_xlim(0,60)
        label(a,i)
    for a in ax[-1]:
        a.set_xlabel("Time after second latch (s)")
    save(fig,"worst_nonideal_60s.png")
    plt.close(fig)
