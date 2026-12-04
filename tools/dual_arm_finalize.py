"""Bind dual-arm qualification and paired comparisons to archived physics."""

import os
from pathlib import Path
import tempfile

import numpy as np

from v6_mujoco.dual_chain.book import OUT, ROOT, load, sha, write
from v6_mujoco.full_chain.journal import read


RUNS = {
    "relative": "DUAL_V1_01_relative",
    "pure_absolute": "DUAL_V1_03_absolute",
    "wheels_rate_only": "DUAL_V1_04_wheels",
    "wheels_ideal": "DUAL_V1_05_wheels_hold",
    "public_rejected": "DUAL_V1_06_public",
    "wheels_public": "DUAL_V1_07_public",
    "without_shape": "DUAL_V1_08_no_shape",
    "position_only": "DUAL_V1_09_position_only",
    "pure_long": "DUAL_V1_10_absolute_60s",
    "wheels_public_long": "DUAL_V1_11_public_wheels_60s",
}


def replace(name,payload):
    with tempfile.TemporaryDirectory(dir=OUT,prefix=".summary-") as scratch:
        pending=Path(scratch)/name
        write(pending,payload)
        os.replace(pending,OUT/name)


def case(role):
    folder=OUT/"runs"/RUNS[role]
    result=load(folder/"qualification.json")
    model=load(folder/"config.json")
    receipt=load(OUT/"operations"/RUNS[role]/"result.json")
    assert result["raw_index_sha256"]==sha(folder/"raw/index.json")
    assert model["model_id"]==sha(folder/"model.xml")
    assert result["physical_steps"]==receipt["steps"]["formal"]
    replay=folder/"replay_actuator.json"
    if replay.is_file():
        proof=load(replay)
        assert proof["status"]=="PASS" and proof["raw_index_sha256"]==result["raw_index_sha256"]
        assert proof["fixed_input_steps"]==result["physical_steps"]
    return folder,result,model


def comparison(role, baseline, baseline_id):
    folder,res,model=case(role)
    assert model["model_id"]==baseline_id
    trace=read(folder/"raw")
    common_end=min(float(trace["time_s"][-1]),float(baseline["time_s"][-1]),1.7)
    mask=trace["time_s"]<=common_end+1e-9
    effort=float(np.trapz(np.sum(trace["ctrl_nm"][mask]**2,axis=1),trace["time_s"][mask]))
    force=np.linalg.norm(trace["load_local"][:,:,:3],axis=2)
    peak=[float(np.max(force[~trace["eq_active"][:,port].astype(bool),port])) for port in range(2)]
    inter=["__right_" in k and k.startswith("left_") for k in model["clearance_pairs"]]
    return dict(status=res["status"],qualified=res["qualified"],active_ports_s=[x["time_s"] for x in res["latches"]],
                prespecified_common_prefix_end_s=common_end,prefix_torque_squared_integral=effort,
                peak_prelatch_force_N_by_port=peak,rho_global_per_port=res["maximum_rho_by_port"],
                minimum_interarm_clearance_m=float(np.min(trace["clearance_m"][:,inter])))


def main():
    roles={}
    for key in RUNS:
        folder,res,model=case(key)
        roles[key]=dict(result=res["status"],relative_qualified=res["qualified"],
            absolute_qualified=res.get("qualified_absolute",False),end_time_s=res["end_time_s"],
            model_id=model["model_id"],sensor_mode=model["sensing"],physical_qualification=str((folder/"qualification.json").relative_to(OUT)),
            raw_index_sha256=res["raw_index_sha256"],whole_momentum_drift=res["momentum_drift"],
            independent_actuator_replay=(folder/"replay_actuator.json").is_file())
        if res.get("absolute") is not None:
            roles[key]["absolute"]=res["absolute"]

    for name in ("relative","pure_absolute","wheels_ideal","wheels_public"):
        assert roles[name]["relative_qualified"] and roles[name]["independent_actuator_replay"]
        if name!="relative":
            assert roles[name]["absolute_qualified"]
    baseline,_,config=case("relative")
    data=read(baseline/"raw")
    comparisons={name:comparison(name,data,config["model_id"])
                 for name in ("relative","without_shape","position_only")}

    public,_,model=case("wheels_public")
    observed=read(public/"raw")
    visible=observed["sensor_pose_present"]
    delay=observed["time_s"][visible]-observed["sensor_pose_time_s"][visible]
    assert np.all(delay>=model["sensors"]["delay_s"]-1e-9) and np.all(np.diff(observed["sensor_pose_time_s"][visible])>0)
    assert np.all(observed["estimate_valid"][observed["time_s"]>=.030])
    measurement=dict(source=RUNS["wheels_public"],arrived_poses=int(visible.sum()),
                     observed_delay_range_s=[float(np.min(delay)),float(np.max(delay))],config=model["sensors"])

    replace("qualification.json",dict(status="PASS_FOR_REGISTERED_DEVELOPMENT_SCENARIO",cases=roles,
            comparisons=comparisons,public_pose_causality=measurement,independent_dual_budget="run_ledger.json"))
    source=ROOT/"output/g1_r2_engineering_closure/acceptance/after/master_acceptance_matrix.json"
    old=load(source)["items"]
    assert len(old)==27
    by_item={
        "02":["relative"],"10":["relative","position_only"],"11":["relative","wheels_public"],
        "12":["relative","pure_absolute","wheels_public"],"13":["relative","wheels_public"],
        "14":["relative","wheels_public"],"15":["relative","wheels_public"],"16":["relative","wheels_public"],
        "17":["pure_absolute","wheels_public"],"20":["wheels_public"],"22":["relative","without_shape","position_only"],
        "23":["relative","pure_absolute","wheels_public"],"P3":["wheels_rate_only","public_rejected"],
    }
    supplement=[dict(item_id=item["item_id"],dual_development_evidence=[roles[k]["physical_qualification"]
                   for k in by_item.get(item["item_id"],[])]) for item in old]
    replace("master_acceptance_matrix.json",dict(original_items=old,original_matrix_sha256=sha(source),
            original_source=str(source.relative_to(ROOT)),dual_scoped_evidence=supplement))


if __name__=="__main__":
    main()
