"""A2. Joint-travel and inertial hold audit of the archived nominal and public trajectories."""
from audit_common import (
    OUT, artifact, base_rotation_path, figure_style, frame, frames, load, load_home_plant,
    np, npz_evidence, quat_matrix, save_figure, save_new, sha,
)

AXIS = ["x", "y", "z"]
COLORS = ("#0072B2", "#D55E00")
JOINT_COLORS = ["#0072B2", "#D55E00", "#009E73", "#7C4D9B", "#A56C00", "#247888", "#494949"]

def minimum_record(time, margin, side, names, offset):
    k, j = np.unravel_index(np.argmin(margin), margin.shape)
    return dict(margin_rad=float(margin[k, j]), joint_id=int(j+1), joint=names[j],
                limit_side=("lower" if side[k, j] else "upper"),
                time_s=float(time[k]), sample=int(k+offset))

def forecast(t, q, lower, upper, names, seconds):
    use = frames(t, round(float(t[-1])-seconds, 3), float(t[-1]))
    x = t[use] - t[use].mean()
    y = q[use]
    slope = x @ (y-y.mean(axis=0)) / (x @ x)
    distance = np.where(slope >= 0.0, upper-q[-1], q[-1]-lower)
    remaining = np.divide(distance, abs(slope), where=abs(slope)>1e-12,
                          out=np.full(len(slope), np.inf))
    fitted_residual = y-y.mean(axis=0)-x[:, None]*slope
    rates = []
    for j, name in enumerate(names):
        rates.append(dict(joint_id=j+1, joint=name, slope_rad_s=float(slope[j]),
                          trend_fit_rms_rad=float(np.sqrt(np.mean(fitted_residual[:, j]**2))),
                          approached_bound="upper" if slope[j]>0. else "lower",
                          terminal_distance_to_approached_bound_rad=float(distance[j]),
                          seconds_after_record_end=float(remaining[j]) if np.isfinite(remaining[j]) else None))
    winner = rates[int(np.argmin(remaining))] if np.any(np.isfinite(remaining)) else None
    return dict(fit_window_s=[float(t[use][0]), float(t[-1])], data=rates, earliest=winner)

def analyze(case, plant):
    folder, verdict, cfg, tr = artifact(case)
    time = tr["time_s"]
    s0, s1 = (round(k, 3) for k in verdict["absolute"]["window_s"])
    use_hold = frames(time, s0, s1)
    assert len(time[use_hold]) == 30001
    q, dq = tr["joint_q_rad"], tr["joint_dq_rad_s"]
    names = [plant.model.joint(int(i)).name for i in plant.joints]
    lower, upper = plant.range.T
    mu_margin = plant.model.jnt_margin[plant.joints]
    low_distance, high_distance = q-lower, upper-q
    hard = np.minimum(low_distance, high_distance)
    low_nearest = low_distance <= high_distance
    q_lower_brake = dq.clip(max=0)**2 / (2*3.6)
    q_upper_brake = dq.clip(min=0)**2 / (2*3.6)
    active = tr["fixed_reference_active"]
    brake_low, brake_high = low_distance-q_lower_brake, high_distance-q_upper_brake
    braking_margin = np.minimum(brake_low, brake_high)
    assert np.all(active[use_hold])
    R = quat_matrix(tr["qpos"][:, plant.bq[3:]])
    signed, axis_path, path = base_rotation_path(R)
    omega = tr["twist_B_W"][:, 3:]
    np.testing.assert_allclose(np.einsum("nij,nj->ni",R,tr["qvel"][:,plant.bv[3:]]),omega,atol=1e-12,rtol=0)
    per_window = {}
    for label, use in (("full",slice(None)),("hold60", use_hold)):
        start = use.start or 0
        end = (use.stop or len(time)) - 1
        min_trace = hard[use].min(axis=1)
        per_window[label] = dict(
            interval_s=[float(time[start]), float(time[end])], samples=end-start+1,
            rotation_path_rad=float(path[end]-path[start]),
            world_axis_signed_integrated_rotation_rad=signed[end]-signed[start],
            world_axis_absolute_integrated_rotation_rad=axis_path[end]-axis_path[start],
            net_base_rotation_vector_W_rad=Rotation_from_relative(R[end], R[start]),
            peak_base_angular_rate_rad_s=float(np.max(np.linalg.norm(omega[use],axis=1))),
            minimum_hard_margin=minimum_record(time[use],hard[use],low_nearest[use],names,start),
            start_hard_margin_rad=float(min_trace[0]), end_hard_margin_rad=float(min_trace[-1]),
            minimum_final_joint_id=int(np.argmin(hard[end])+1),
            minimum_final_joint=names[int(np.argmin(hard[end]))],
            minimum_margin_endpoint_slope_rad_s=float((min_trace[-1]-min_trace[0])/(time[end]-time[start])),
            per_joint_range_consumed_rad=np.ptp(q[use],axis=0),
            per_joint_endpoint_change_rad=q[end]-q[start],
        )
    active_ids = np.flatnonzero(active)
    assert np.array_equal(active_ids, np.arange(active_ids[0], len(time)))
    braking = minimum_record(time[active], braking_margin[active], (brake_low<=brake_high)[active],
                             names, int(active_ids[0]))
    schema = set(load(folder/"raw/index.json")["schema"])
    timing_keys = sorted(key for key in schema if any(tag in key.lower() for tag in (
        "wall", "solve_time", "elapsed", "duration", "cpu_time", "compute_time", "latency")))
    assert not timing_keys, timing_keys
    calculation = dict(
        HQP_50_Hz=dict(status="NOT_LOGGED", scheduled_in_this_chain=False, mean_s=None,p99_s=None,max_s=None),
        servo_500_Hz=dict(status="NOT_LOGGED", nominal_period_s=cfg["dt_s"],
                          decisions=int(np.count_nonzero(tr["control_decided"])),mean_s=None,p99_s=None,max_s=None),
        timing_fields_found=timing_keys)
    doc = dict(trial=folder.name, raw_index_sha256=verdict["raw_index_sha256"], model_id=cfg["model_id"],
               qualification_sha256=sha(folder/"qualification.json"),
               joint_order=names, model_hard_limit_rad=plant.range,
               independent_static_soft_position_limit="NOT_CONFIGURED",
               mujoco_activation_buffer_rad=mu_margin,
               braking_envelope_active_interval_s=[float(time[active][0]), float(time[-1])],
               minimum_motion_dependent_braking_margin=braking,
               windows=per_window,
               remaining_time_projection={k: forecast(time,q,lower,upper,names,s)
                                          for k,s in (("hold60",60),("tail20",20),("tail10",10))},
               calculation_time=calculation)
    return doc, dict(time_s=time, base_omega_W_rad_s=omega, base_rotation_path_rad=path,
                     base_rotation_signed_W_rad=signed, base_rotation_absolute_W_axis_rad=axis_path,
                     joint_angle_rad=q, joint_speed_rad_s=dq, joint_hard_margin_rad=hard,
                     minimum_joint_id=np.argmin(hard,axis=1)+1, minimum_hard_margin_rad=hard.min(axis=1),
                     minimum_braking_margin_rad=np.where(active,braking_margin.min(axis=1),np.nan),
                     joint_angle_change_from_t0_rad=q-q[0])

def Rotation_from_relative(end, start):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(end @ start.T).as_rotvec()

def plot(data, rows):
    plt = figure_style()
    fig, ax = plt.subplots(3, 2, figsize=(11.4, 8.8), sharex=True, layout="constrained")
    for j, (case, d) in enumerate(data.items()):
        style = "-" if j == 0 else "--"
        t = d["time_s"]
        draw = dict(linestyle=style,linewidth=1.15)
        ax[0,0].plot(t,np.rad2deg(d["base_rotation_path_rad"]),color=COLORS[j],label=case,**draw)
        ax[1,1].plot(t,np.rad2deg(d["minimum_hard_margin_rad"]),color=COLORS[j],label=case,**draw)
        ax[1,1].plot(t,np.rad2deg(d["minimum_braking_margin_rad"]),color=COLORS[j],alpha=.5,ls=":",lw=1)
        for k, name in enumerate(AXIS):
            ax[0,1].plot(t,np.rad2deg(d["base_rotation_signed_W_rad"][:,k]),color=JOINT_COLORS[k],
                         label=name if j==0 else None,**draw)
            ax[1,0].plot(t,1e3*d["base_omega_W_rad_s"][:,k],color=JOINT_COLORS[k],
                         label=name if j==0 else None,**draw)
        for arm in range(2):
            for k in range(7):
                a = d["joint_angle_change_from_t0_rad"][:,7*arm+k]
                ax[2,arm].plot(t,np.rad2deg(a),color=JOINT_COLORS[k],label=f"J{k+1}" if j==0 else None,**draw)
    labels = [
        "Base rotation path (deg)", "Signed base rotation in W (deg)",
        r"Base angular velocity in W (mrad s$^{-1}$)", "Minimum joint margin (deg)",
        "Left joint travel from 0 s (deg)", "Right joint travel from 0 s (deg)"
    ]
    for k, (axis,label) in enumerate(zip(ax.ravel(),labels)):
        axis.set_ylabel(label)
        axis.text(0.,1.01,f"({chr(97+k)})",transform=axis.transAxes,va="bottom",fontweight="bold")
        axis.axvline(rows["C01"]["windows"]["hold60"]["interval_s"][0],color="#777777",lw=.75,ls=":")
        axis.set_xlim(0,84.012)
    ax[0,0].legend(loc="lower right", frameon=False)
    ax[0,1].legend(loc="center left", ncol=3,frameon=False)
    ax[1,0].legend(loc="upper right", ncol=3,frameon=False)
    ax[1,1].text(.98,.13,"Dotted: braking envelope",transform=ax[1,1].transAxes,
                 ha="right",color="#555555")
    inset = ax[1,1].inset_axes([.33,.33,.60,.52])
    for j,(case,d) in enumerate(data.items()):
        t = d["time_s"]
        start,end = rows[case]["windows"]["hold60"]["interval_s"]
        use = (t>=start) & (t<=end)
        inset.plot(t[use]-start, d["minimum_hard_margin_rad"][use], color=COLORS[j],
                   ls="-" if j==0 else "--", lw=1.0)
    inset.set(xlim=(0,60),xticks=[0,20,40,60],yticks=[.961,.9614,.9618])
    inset.tick_params(labelsize=7)
    inset.set_ylabel("Margin (rad)",fontsize=7)
    inset.set_xlabel("Time in hold (s)",fontsize=7)
    for i,axis in enumerate(ax[2]):
        axis.legend(loc="upper right" if i==0 else "center right",ncol=4,frameon=False,
                    columnspacing=.9,handlelength=1.3)
        axis.set_xlabel("Time (s)")
    save_figure(fig,"inertial_hold60_margins.png")

def main():
    p = load_home_plant()
    rows, data = {}, {}
    for case in ("C01","D01"):
        rows[case], data[case] = analyze(case,p)
    arrays = {f"{case}_{key}": val for case,entry in data.items() for key,val in entry.items()}
    linked = npz_evidence("inertial_hold60_timeseries.npz", **arrays)
    plot(data, rows)
    result = dict(status="PASS_READ_ONLY", integration_steps=0, runs=rows, exact_grid_time_series=linked,
                  attitude_definition="SO(3) consecutive world increments R[k] R[k-1]^T. Sum magnitudes "
                                      "for path, sum vector components separately. Not Euler differences.",
                  static_limits="Model jnt_range is the range/safety boundary. jnt_margin is a contact activation buffer "
                                "and is zero for all joints. No separate static soft position limit is configured.",
                  dynamic_margin="Directional distance minus dq^2/(2*3.6) for motion toward that limit, "
                                 "only while the frozen absolute allocator is active. This is diagnostic.",
                  projection_definition="Unconstrained per-joint least-squares q(t) slope over 60, 20, or 10 s "
                                        "at record end; earliest directional crossing using actual terminal angles. "
                                        "Extrapolation assumes local rates persist, with no claim beyond the record.",
                  realtime_scope="500 Hz decision cadence is in the archive. No per-step wall/CPU/solver time "
                                 "is logged. The symmetric dual controller has no separately scheduled 50 Hz HQP.")
    save_new(OUT/"diagnostics/inertial_hold60_margin_audit.json",result)
    for case,row in rows.items():
        print(case, row["windows"]["full"]["minimum_hard_margin"],
              row["remaining_time_projection"]["hold60"]["earliest"], flush=True)

if __name__=="__main__":
    import argparse

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--figure-only", action="store_true")
    if cli.parse_args().figure_only:
        rows = load(OUT/"diagnostics/inertial_hold60_margin_audit.json")["runs"]
        with np.load(OUT/"diagnostics/inertial_hold60_timeseries.npz",allow_pickle=False) as arrays:
            data = {case:{key[len(case)+1:]:arrays[key] for key in arrays.files
                          if key.startswith(case+"_")} for case in rows}
        plot(data,rows)
    else:
        main()
