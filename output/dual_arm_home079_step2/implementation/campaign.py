"""Sequential hard gates and append-only case orchestration."""
import argparse
import subprocess
import sys

from common import HERE, OUT, STEP1, check_wall, git, load, np, registered, save_new, sha
from cases import A_CASES, BLIND, L01, L02, L_CASES, LONG, NOISE, PRESSURE, configuration
import observer_retry
observer_retry.apply()
from execute import folder_id, load_trial
from prefix_replay import verify_failure

def case_folder(run_name):
    return OUT/"runs"/run_name

def start(action,name,version,long_source=None):
    args=[sys.executable,"-B",str(HERE/"observer_retry.py"),action,name,"--version",version]
    if long_source:
        args.extend(("--long-source",long_source))
    subprocess.run(args,check=True)

def replay_status(name):
    path=case_folder(name)/"replay/replay_qualification.json"
    if not path.is_file():
        return None
    result=load(path)
    for receipt,digest in result["receipt_sha256"].items():
        assert sha(path.parent/(receipt+".json"))==digest
    return result["status"]

def case(name,version,long_source=None,prefix=False):
    reg=registered()
    check_wall(reg)
    run_name=folder_id(name,version)
    path=case_folder(run_name)
    if not path.exists():
        start("run",name,version,long_source)
    assert (path/"case_result.json").exists(), f"Recorded operation needs implementation-error audit: {run_name}"
    verdict=load(path/"case_result.json")
    assert verdict["case"]==name and verdict["implementation_version"]==version
    if verdict["status"]=="PASS":
        if replay_status(run_name) is None:
            start("replay",name,version,long_source)
        assert replay_status(run_name)=="PASS"
    elif prefix:
        if replay_status(run_name) is None:
            manifest=load(OUT/"blind_test_manifest.json")
            verify_failure(configuration(name,version,manifest),run_name)
        assert replay_status(run_name)=="PASS_PREFIX"
    return verdict

def phase2a():
    gate_file=OUT/"phase2a/gate.json"
    if gate_file.is_file():
        return load(gate_file)["status"]=="PASS"
    for version in ("v1","v2"):
        rows=[]
        failure=None
        for name in L_CASES:
            row=case(name,version)
            rows.append(row)
            if row["status"]=="FAIL":
                failure=row
                break
            assert row["phase2a_local_gates_pass"] and replay_status(row["run_name"])=="PASS"
        if failure is None:
            assert len(rows)==3
            gate=dict(status="PASS",version=version,
                      policy_profile=configuration(L01,version,load(OUT/"blind_test_manifest.json"))["relief"],
                      rows=rows,next_phase="phase2b")
            save_new(gate_file,gate)
            return True
        record=dict(status="PHASE2A_FAILED",version=version,first_failing=failure["run_name"],
                    failure=failure["counterexample"],rows=rows)
        dest=OUT/f"phase2a/{version}_counterexample.json"
        if not dest.exists():
            save_new(dest,record)
        if version=="v1":
            dest=OUT/"phase2a/v2_admission.json"
            if not dest.exists():
                save_new(dest,dict(status="AUTHORIZED_BY_REGISTERED_V1_FAILURE",
                                   failed_run=failure["run_name"],failure_code=failure["failure_code"]))
        else:
            save_new(gate_file,dict(**record,hard_stop=True))
            return False
    raise AssertionError("Phase 2A version state")

def phase2b():
    from publication import make_ablation
    gate_file=OUT/"phase2b/gate.json"
    if gate_file.is_file():
        return load(gate_file)["status"]=="PASS"
    accept=load(OUT/"phase2a/gate.json")
    if accept["status"]!="PASS":
        return False
    version=accept["version"]
    main=next(r for r in accept["rows"] if r["case"]==L01)
    assert replay_status(main["run_name"])=="PASS"
    rows = [{"label":"A01_full","aliased_existing":True,**main}]
    for name in A_CASES:
        rows.append(dict(label=name,aliased_existing=False,**case(name,version,prefix=True)))
    table = make_ablation(rows)
    assert len(table["rows"])==5 and (OUT/"figures/ablation_comparison.png").is_file()
    save_new(gate_file,dict(status="PASS",version=version,planned_groups=5,
        matrix_status="COMPLETE_ALL_ROWS_AND_REPLAY_RECEIPTS",
        successful_tasks=sum(r["full_task_pass"] for r in rows),failed_tasks=sum(not r["full_task_pass"] for r in rows),
        table_sha256=sha(OUT/"ablation_table.json"),next_phase="phase2c"))
    return True

def severity(row):
    cfg=load(case_folder(row["run_name"])/"effective_config.json")["effective"]
    sensor=cfg["sensors"]
    delay=sensor["delay_s"]
    engineered=all(sensor[key]==expected for key,expected in NOISE.items())
    inertia=max(abs(np.asarray(cfg["truth_inertia_factor"])-1.))
    mass=abs(cfg["truth_mass_factor"]-1.)
    offset=float(np.linalg.norm(cfg["truth_com_offset_m"]))
    mismatch=inertia>0. or mass>0. or offset>0.
    score=(-int(delay>0. and engineered and mismatch),-(int(delay>0.)+int(engineered)+int(mismatch)),
           -delay,-(max(inertia,mass)+offset),row["case"])
    return score

def phase2c():
    from publication import make_robust
    gate_file=OUT/"phase2c/gate.json"
    if gate_file.is_file():
        return load(gate_file)["status"]=="PASS"
    if load(OUT/"phase2b/gate.json")["status"]!="PASS":
        return False
    accept=load(OUT/"phase2a/gate.json")
    version=accept["version"]
    manifest_sha=sha(OUT/"blind_test_manifest.json")
    recorded=git("show","HEAD:output/dual_arm_home079_step2/blind_test_manifest.json")
    # Confirm the frozen, precommitted manifest contains the same signed case ordering.
    import json
    assert json.loads(recorded)==load(OUT/"blind_test_manifest.json")
    assert manifest_sha==registered()["blind_manifest_sha256"]
    p_rows=[case(name,version) for name in PRESSURE]
    b_rows=[case(name,version) for name in BLIND]
    completed=sorted([r for r in p_rows+b_rows if r["status"]=="PASS"],key=severity)
    choice=completed[0]["case"] if completed else None
    selected=OUT/"phase2c/long_selection.json"
    selection=dict(status="SELECTED" if choice else "NO_SUCCESSFUL_NONIDEAL_CASE",
                   source=choice,candidates=[r["case"] for r in completed],
                   frozen_blind_manifest_sha256=manifest_sha)
    if selected.is_file():
        assert load(selected)==selection
    else:
        save_new(selected,selection)
    extension=case(LONG,version,long_source=choice) if choice else None
    ref=next(row for row in accept["rows"] if row["case"]==L02)
    envelope=make_robust(ref,p_rows,b_rows,extension,selection)
    ok=extension is not None and extension["status"]=="PASS"
    save_new(gate_file,dict(status="PASS" if ok else "FAIL_LONG_HOLD_GATE",version=version,
        pressure_cases=len(p_rows),blind_cases=len(b_rows),success_rate=envelope["blind"]["success_over_10"],
        long_selection=selection,long_extension=extension,envelope_sha256=sha(OUT/"robustness_envelope.json")))
    return ok

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("through",choices=("phase2a","phase2b","phase2c"))
    args=cli.parse_args()
    for fn in (phase2a,phase2b,phase2c):
        if not fn():
            print(fn.__name__,"STOP at the registered gate",flush=True)
            break
        print(fn.__name__,"PASS",flush=True)
        if fn.__name__==args.through:
            break
