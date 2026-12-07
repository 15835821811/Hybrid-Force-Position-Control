"""Read-only matched approach and terminal counterexamples for the Step 2 report."""
from scipy.spatial.transform import Rotation

from common import OUT, np, load, plain, sample_at, sha, save_new
from execute import load_trial
from cases import A03,A04

def approach_evidence(table):
    rows=[r for r in table["rows"] if r["label"] in ("A01_full",A03,A04)]
    loaded={}
    for row in rows:
        folder,cfg,qual,z=load_trial(row["run_name"])
        loaded[row["label"]]=z
    onset=[]
    for z in loaded.values():
        contact=np.flatnonzero(np.any(z["precontact"],axis=1))
        assert len(contact)>0
        onset.append(float(z["time_s"][contact[0]]))
    common_first_contact=min(onset)
    full=rows[0]
    shared_start=full["second_latch"]["time_s"]
    shared_stop=table["common_prefix_s"][1]
    stats={}
    for label,z in loaded.items():
        t=z["time_s"]
        # Model has a 7-coordinate target free joint followed by a 7-coordinate base free joint.
        base=Rotation.from_quat(z["qpos"][:,[11,12,13,10]])
        approach_end=sample_at(t,common_first_contact)+1
        r=(base[:approach_end]*base[0].inv()).magnitude()
        i=sample_at(t,shared_start)
        j=sample_at(t,shared_stop)+1
        ix=slice(i,j)
        loads=np.maximum(z["rho_left"][ix],z["rho_ports"][ix])
        stats[label]=dict(
            pre_contact_peak_rotation_rad=float(np.max(r)),
            pre_contact_base_peak_rad_s=float(np.max(np.linalg.norm(z["twist_B_W"][:approach_end,3:],axis=1))),
            pre_contact_base_rotation_path_rad=float(np.trapz(
                np.linalg.norm(z["twist_B_W"][:approach_end,3:],axis=1),t[:approach_end])),
            common_after_full_latch_peak_rho_both_ports=loads.max(axis=0),
            common_after_full_latch_integrated_rho_both_ports_s=np.trapz(loads,t[ix],axis=0),
            common_after_full_latch_peak_relative_rate_norm_rad_s=float(np.max(np.linalg.norm(z["w_rel_B"][ix],axis=1))),
            common_after_full_latch_active_welds_by_port_samples=z["eq_active"][ix].sum(axis=0))
    return dict(approach_common_window_s=[0.,common_first_contact],
                common_post_full_second_latch_s=[shared_start,shared_stop],cases=stats)

def failures(envelope):
    output={}
    for row in envelope["pressure"]+envelope["blind"]["rows"]:
        if row["status"]=="PASS":
            continue
        path=OUT/"runs"/row["run_name"]
        cfg=load(path/"config.json")
        result=load(path/"case_result.json")
        zidx=load(path/"raw/index.json")
        last=zidx["blocks"][-1]
        block=path/"raw"/last["file"]
        assert sha(block)==last["sha256"]
        with np.load(block,allow_pickle=False) as raw:
            timestamp=float(raw["time_s"][-1])
            age_stamp=float(raw["estimate_measurement_time_s"][-1])
            ekf_valid=bool(raw["estimate_valid"][-1])
            measured=int(raw["latch_requested"][-1])
            acceleration=float(np.max(abs(raw["joint_ddq_rad_s2"][-1])))
            phase_code=int(raw["phase"][-1])
        byid={k:v for v,k in cfg["phase_codes"].items()}
        refuse=next((r for r in reversed(load(path/"refused_latches.json")) if r["time_s"]==timestamp),None)
        output[row["case"]]=dict(terminal_time_s=timestamp,stage=byid[phase_code],
            failure_code=result["failure_code"],latest_pose_age_s=timestamp-age_stamp if age_stamp>=0. else None,
            estimate_valid_at_stop=ekf_valid,latest_pose_measurement_s=age_stamp if age_stamp>=0. else None,
            latch_request_at_stop=measured,observed_joint_acceleration_peak_rad_s2=acceleration,
            last_same_tick_refusal=refuse,raw_index_sha256=result["raw_index_sha256"])
    return output

def supporting_evidence(table,envelope,verify=False):
    results={}
    if table["status"]=="PASS_MATRIX_COMPLETE":
        results["approach_and_load_share"]=approach_evidence(table)
    if "pressure" in envelope:
        results["pressure_and_blind_terminal_failures"]=failures(envelope)
    path=OUT/"diagnostics/supporting_evidence.json"
    if verify or path.exists():
        assert load(path)==plain(results)
    else:
        save_new(path,results)
    return results
