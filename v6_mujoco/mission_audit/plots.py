"""Figures from frozen audit arrays only: no controller, model or integration calls."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from .common import OUT, RUNS, CAPTURE_LIMITS, G5, sha, save_new
from .pipeline import load_trace


def _save(fig, name, manifest):
    path=OUT/'figures'/name
    path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists():raise FileExistsError(path)
    fig.tight_layout()
    fig.savefig(path,dpi=155,bbox_inches='tight')
    plt.close(fig)
    manifest[name]=sha(path)


def build_figures(results):
    plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.25,'lines.linewidth':1.1})
    names=list(RUNS)
    traces={name:load_trace(OUT/'runs'/name/'audit_trace.npz') for name in names}
    manifest={}
    # Only a fixed pre/post event neighborhood; not a replacement evaluation window.
    fig,axes=plt.subplots(4,3,figsize=(15,11),squeeze=False)
    labels=['Position error (mm)','Orientation error (deg)','Relative linear speed (mm/s)','Relative angular speed (deg/s)']
    factors=[1000,180/np.pi,1000,180/np.pi]
    truth_keys=['capture_ep_W','capture_eR_G','capture_ev_W','capture_ew_W']
    face_keys=['face_ep_W','face_eR_G','face_ev_W','face_ew_W']
    for c,name in enumerate(names):
        a=traces[name];tl=results[name]['capture']['latch_time_s'];t=a['time_s']
        mask=(t>=tl-.08-1e-9)&(t<=tl+.02+1e-9)
        for r,(tk,fk,factor) in enumerate(zip(truth_keys,face_keys,factors)):
            ax=axes[r,c];x=1000*(t[mask]-tl)
            ax.plot(x,np.linalg.norm(a[tk][mask],axis=1)*factor,label='E_model truth')
            ax.plot(x,np.linalg.norm(a[fk][mask],axis=1)*factor,label='E_face truth',alpha=.85)
            ax.plot(x,a['estimated_interface_values'][mask,r]*factor,'--',label='Archived estimate')
            ax.axhline(CAPTURE_LIMITS[r]*factor,color='r',linestyle=':',label='Frozen gate')
            ax.axvspan(-40,0,color='green',alpha=.07);ax.axvline(0,color='k',alpha=.6)
            ax.set_ylabel(labels[r]);ax.set_xlabel('Time relative to latch (ms)')
            if r==0:ax.set_title(name)
    axes[0,0].legend(fontsize=7);fig.suptitle('Independent capture audit: two distinct fixed interface definitions',y=1.01)
    _save(fig,'capture_truth_vs_estimate.png',manifest)

    fig,axes=plt.subplots(4,3,figsize=(15,11),squeeze=False)
    for c,name in enumerate(names):
        a=traces[name];tl=results[name]['capture']['latch_time_s'];t=a['time_s']-tl;mask=t>=0
        axes[0,c].plot(t[mask],1000*np.linalg.norm(a['v_rel_B'][mask],axis=1),label='Correct transported relative velocity')
        axes[0,c].plot(t[mask],1000*np.linalg.norm(a['v_naive_B'][mask],axis=1),'--',label='Naive vT-vB')
        axes[0,c].axhline(.35,color='r',linestyle=':');axes[0,c].set_ylabel('Relative linear speed (mm/s)')
        axes[1,c].plot(t[mask],np.rad2deg(np.linalg.norm(a['w_rel_B'][mask],axis=1)),label='Target / base')
        axes[1,c].plot(t[mask],np.rad2deg(np.linalg.norm(a['corotation_B_residual_W'][mask],axis=1)),label='Base vs I_L^-1 H0')
        axes[1,c].plot(t[mask],np.rad2deg(np.linalg.norm(a['corotation_T_residual_W'][mask],axis=1)),label='Target vs I_L^-1 H0')
        axes[1,c].axhline(.02,color='r',linestyle=':');axes[1,c].set_ylabel('Angular residual (deg/s)')
        axes[2,c].plot(t[mask],np.max(abs(a['joint_dq_rad_s'][mask]),axis=1));axes[2,c].axhline(.00035,color='r',linestyle=':')
        axes[2,c].set_ylabel('Max |joint speed| (rad/s)')
        window=(t>=18-1e-9)&(t<=20+1e-9);p=a['T_BT'][window,:3,3]
        if len(p):axes[3,c].plot(t[window],1000*np.linalg.norm(p-p[0],axis=1),label='Relative position drift from 18s')
        else:axes[3,c].text(.1,.5,'NOT_EVALUATED: missing window',transform=axes[3,c].transAxes)
        axes[3,c].axhline(.5,color='r',linestyle=':');axes[3,c].set_ylabel('Window position drift (mm)')
        for r in range(4):
            axes[r,c].axvspan(18,20,color='green',alpha=.07);axes[r,c].set_xlabel('Post-latch time (s)')
        axes[0,c].set_title(name)
    axes[0,0].legend(fontsize=6);axes[1,0].legend(fontsize=6)
    fig.suptitle('Relative-motion diagnostics: fixed [18,20]s post-latch window; no 60s controlled evidence',y=1.01)
    _save(fig,'relative_motion.png',manifest)

    fig,axes=plt.subplots(4,3,figsize=(15,12),squeeze=False)
    for c,name in enumerate(names):
        a=traces[name];t=a['time_s'];tl=results[name]['capture']['latch_time_s']
        for r,key,limit in [(0,'P_W',1e-4),(1,'H_C_W',1e-5)]:
            axes[r,c].semilogy(t,np.maximum(1e-16,np.linalg.norm(a[key]-a[key][0],axis=1)),label='True vector drift')
            axes[r,c].axhline(limit,color='r',linestyle=':',label='Fixed physical gate')
        axes[0,c].set_ylabel('Linear momentum drift (kg m/s)');axes[1,c].set_ylabel('Angular momentum drift (kg m2/s)')
        for key,label in [('K_total_J','Total'),('K_translation_J','Translation'),('K_locked_J','Locked rotation'),('K_relative_J','Internal relative')]:
            axes[2,c].plot(t,a[key],label=label)
        axes[2,c].set_ylabel('Kinetic energy (J)')
        powers=['actuator_power_W','passive_power_W','constraint_power_W','weld_power_W']
        for key in powers:axes[3,c].plot(t,a[key],label=key.removesuffix('_power_W'))
        axes[3,c].set_ylabel('Power (W)')
        for r in range(4):axes[r,c].axvline(tl,color='k',alpha=.5);axes[r,c].set_xlabel('Mission time (s)')
        axes[0,c].set_title(name)
    axes[2,0].legend(fontsize=6);axes[3,0].legend(fontsize=6)
    fig.suptitle('Whole-system momentum and exact body + armature energy accounting',y=1.01)
    _save(fig,'momentum_energy.png',manifest)

    fig,axes=plt.subplots(5,3,figsize=(15,14),squeeze=False)
    for c,name in enumerate(names):
        a=traces[name];t=a['time_s'];tl=results[name]['capture']['latch_time_s']
        axes[0,c].plot(t,np.rad2deg(a['joint_q_rad']));axes[0,c].set_ylabel('Joint angles (deg)')
        axes[1,c].plot(t,a['joint_dq_rad_s']);axes[1,c].set_ylabel('Joint speeds (rad/s)')
        axes[2,c].plot(t,a['joint_ddq_rad_s2']);axes[2,c].axhline(4,color='r',linestyle=':');axes[2,c].axhline(-4,color='r',linestyle=':')
        axes[2,c].set_ylabel('True joint acceleration (rad/s2)')
        axes[3,c].plot(t,a['joint_power_W']);axes[3,c].set_ylabel('Per-joint actual power (W)')
        axes[4,c].plot(t,a['rho_load'],label='Interface load fraction')
        axes[4,c].plot(t,np.max(abs(a['actuator_torque_nm'])/np.array([123,123,64,64,39,39,39]),axis=1),label='Max actuator fraction')
        axes[4,c].axhline(1,color='r',linestyle=':');axes[4,c].set_ylabel('Load utilization')
        for r in range(5):axes[r,c].axvline(tl,color='k',alpha=.5);axes[r,c].set_xlabel('Mission time (s)')
        axes[0,c].set_title(name)
    axes[4,0].legend(fontsize=6);fig.suptitle('Seven-joint configuration, velocity, acceleration, power and loads',y=1.01)
    _save(fig,'joints_loads.png',manifest)

    fig,axes=plt.subplots(3,3,figsize=(15,9),squeeze=False)
    for c,name in enumerate(names):
        a=traces[name];tl=results[name]['capture']['latch_time_s'];t=a['time_s'];mask=abs(t-tl)<=.010000001
        x=1000*(t[mask]-tl)
        axes[0,c].plot(x,np.linalg.norm(a['P_W'][mask]-a['P_W'][mask][0],axis=1),label='P delta')
        axes[0,c].plot(x,np.linalg.norm(a['H_C_W'][mask]-a['H_C_W'][mask][0],axis=1),label='H_C delta')
        axes[0,c].set_ylabel('Momentum change (SI, see legend)')
        axes[1,c].plot(x,a['K_total_J'][mask]-a['K_total_J'][mask][0]);axes[1,c].set_ylabel('Kinetic energy change (J)')
        axes[2,c].plot(x,a['constraint_power_W'][mask],label='All constraints')
        axes[2,c].plot(x,a['weld_power_W'][mask],label='Weld only');axes[2,c].set_ylabel('Constraint power (W)')
        for r in range(3):axes[r,c].axvline(0,color='k');axes[r,c].set_xlabel('Time relative to latch (ms)')
        event=results[name]['weld']['event_checks'][0]
        axes[0,c].set_title(name+'\nEvent dqpos='+str(event['qpos_jump'])+', dqvel='+str(event['qvel_jump']))
    axes[0,0].legend(fontsize=7);axes[2,0].legend(fontsize=7)
    fig.suptitle('Latch continuity: same-time event check versus finite-step physical response',y=1.01)
    _save(fig,'weld_continuity.png',manifest)

    fig,axes=plt.subplots(2,2,figsize=(12,8))
    for name in ['nominal_free','H1_free','nominal_welded','H1_welded']:
        a=load_trace(OUT/'calibration'/name/'trace.npz',['time_s','P_W','H_C_W','generalized_constraint_rigid_wrench_W','K_relative_J'])
        t=a['time_s']
        for ax,key in [(axes[0,0],'P_W'),(axes[0,1],'H_C_W')]:
            ax.semilogy(t,np.maximum(1e-17,np.linalg.norm(a[key]-a[key][0],axis=1)),label=name)
        axes[1,0].plot(t,np.linalg.norm(a['generalized_constraint_rigid_wrench_W'][:,3:],axis=1),label=name)
        axes[1,1].plot(t,a['K_relative_J'],label=name)
    axes[0,0].set_ylabel('P drift (kg m/s)');axes[0,1].set_ylabel('H_C drift (kg m2/s)')
    axes[1,0].set_ylabel('Net constraint torque about C (Nm)');axes[1,1].set_ylabel('Internal kinetic energy (J)')
    for ax in axes.flat:ax.set_xlabel('Independent diagnostic time (s)');ax.axvline(20,color='k',linestyle=':')
    axes[0,0].legend(fontsize=7)
    fig.suptitle('Zero-control 60s numerical diagnostics - NOT 60s controlled holding trials',y=1.01)
    _save(fig,'numerical_calibration.png',manifest)
    from scipy.spatial.transform import Rotation
    fig,axes=plt.subplots(4,3,figsize=(15,11),squeeze=False)
    keys=['capture_ep_W','capture_eR_W','capture_ev_W','capture_ew_W']
    for c,name in enumerate(names):
        a=traces[name];t=a['time_s'];tl=results[name]['capture']['latch_time_s']
        for r,key in enumerate(keys):
            axes[r,c].plot(t,a[key]*factors[r]);axes[r,c].axvline(tl,color='k',alpha=.5)
            axes[r,c].set_ylabel(['Position error xyz (mm)','Rotation error xyz (deg)','Linear error xyz (mm/s)','Angular error xyz (deg/s)'][r])
            axes[r,c].set_xlabel('Mission time (s)')
        axes[0,c].set_title(name)
    fig.suptitle('Full three-component capture errors in common world axes',y=1.01)
    _save(fig,'six_dimensional_capture.png',manifest)
    fig,axes=plt.subplots(6,3,figsize=(15,16),squeeze=False)
    labels=['Target COM position in B (m)','Relative SO(3) log xyz (deg)','Relative velocity xyz in B (mm/s)',
            'Relative omega xyz in B (deg/s)','Base world omega xyz (deg/s)','Target world omega xyz (deg/s)']
    for c,name in enumerate(names):
        a=traces[name];t=a['time_s']
        curves=[a['T_BT'][:,:3,3],np.rad2deg(Rotation.from_matrix(a['T_BT'][:,:3,:3]).as_rotvec()),
                a['v_rel_B']*1000,np.rad2deg(a['w_rel_B']),np.rad2deg(a['twist_B_W'][:,3:]),np.rad2deg(a['twist_T_W'][:,3:])]
        for r,curve in enumerate(curves):
            axes[r,c].plot(t,curve);axes[r,c].set_ylabel(labels[r]);axes[r,c].set_xlabel('Mission time (s)')
        axes[0,c].set_title(name)
    fig.suptitle('Complete relative pose / twist and both world angular velocities',y=1.01)
    _save(fig,'six_dimensional_relative_motion.png',manifest)
    save_new(OUT/'figures/manifest.json',dict(files=manifest,source_traces={n:sha(OUT/'runs'/n/'audit_trace.npz') for n in names},
        calibration_sources={n:sha(OUT/'calibration'/n/'trace.npz') for n in ['nominal_free','H1_free','nominal_welded','H1_welded']},
        new_physics_steps=0))
    return manifest
