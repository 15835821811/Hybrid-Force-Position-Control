"""Step 1 preregistration, one duration-only closed-loop attempt, and one F01-spec replay."""
import __future__
import argparse
from contextlib import contextmanager
from importlib.abc import MetaPathFinder
from importlib.machinery import PathFinder, SourceFileLoader
import os
from pathlib import Path
import platform
import sys
import time
from unittest.mock import patch

import scipy

from audit_common import (
    BASE_COMMIT, BASELINE_RECEIPT, BRANCH, FIXED_WINDOW, OUT, PROJECT,
    TRIALS, artifact, frame, frames, git, load, load_home_plant, mujoco, np, save_new, sha, source_identity,
)
from v6_mujoco.symmetric_dual.book import current, operation, register
from v6_mujoco.symmetric_dual.contract import TIMESTEP, WINDOWS

# These two frozen source modules use 3.10 union syntax in annotations.
# The requested Python 3.9 runtime reads identical source and defers only those annotations.
ANNOTATED = {"v6_mujoco.symmetric_dual.policy", "v6_mujoco.symmetric_dual.sensing"}
class DeferredAnnotationsLoader(SourceFileLoader):
    def get_code(self, fullname):
        path = self.get_filename(fullname)
        return compile(self.get_data(path), path, "exec", flags=__future__.annotations.compiler_flag,
                       dont_inherit=True)

class DeferredAnnotationsFinder(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname not in ANNOTATED:
            return None
        spec = PathFinder.find_spec(fullname,path)
        assert spec is not None and spec.origin is not None and PROJECT in Path(spec.origin).resolve().parents
        spec.loader = DeferredAnnotationsLoader(fullname,spec.origin)
        return spec

finder = DeferredAnnotationsFinder()
if sys.version_info < (3,10):
    sys.meta_path.insert(0,finder)
try:
    from tools.symmetric_dual_replay import fixed_input
    from tools.dual_arm_home079_audit import verify_latches
    from v6_mujoco.symmetric_dual.engine import load_frozen_scene, run
    from v6_mujoco.symmetric_dual.policy import Policy
    from v6_mujoco.symmetric_dual.sensing import Packet
finally:
    if finder in sys.meta_path:
        sys.meta_path.remove(finder)

RUN_NAME = TRIALS["E01"]
REPLAY_NAME = "F01_home079_relhold60_replay"
TRIAL = OUT / "runs" / RUN_NAME
PACKAGE_EXPECTED = dict(mujoco="3.3.2", numpy="1.26.4", scipy="1.11.2")
INTERPRETER = r"C:\Users\admin\.conda\envs\rltoorch\python.exe"
END_STEPS = int(round(FIXED_WINDOW[1]/TIMESTEP))
RUNTIME_CONFIG_KEYS = {"model_id","source_git","dt_s","home_left_joints_rad","clearance_pair_names",
                       "phase_codes","mujoco_version"}

def runtime():
    assert os.path.normcase(sys.executable) == os.path.normcase(INTERPRETER),sys.executable
    versions = dict(mujoco=mujoco.__version__,numpy=np.__version__,scipy=scipy.__version__)
    assert versions==PACKAGE_EXPECTED,versions
    threads = {name:os.environ.get(name) for name in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS")}
    assert set(threads.values())=={"1"}, threads
    return dict(executable=sys.executable,python=platform.python_version(),**versions,
                threads=threads,deferred_annotation_modules=sorted(ANNOTATED) if sys.version_info<(3,10) else [])

def reject_integrate(*args, **kwargs):
    raise RuntimeError("This operation is restricted to zero integration steps.")

def check_deadline(deadline):
    if time.time() >= deadline:
        raise RuntimeError("The registered two-hour wall-clock budget is exhausted.")

@contextmanager
def bounded_steps(deadline, limit):
    step = mujoco.mj_step
    ticks = 0
    def budgeted(model, data, nstep=1):
        nonlocal ticks
        check_deadline(deadline)
        if ticks+nstep > limit:
            raise RuntimeError("Per-operation registered integration horizon exhausted.")
        step(model,data,nstep)
        ticks += nstep
    with patch.object(mujoco,"mj_step",budgeted):
        yield

def replay_ideal(xml, cfg, z, deadline, *, stop=None, exact=True):
    """Same F01 packet redecision checks, using only the archived ideal telemetry fields."""
    assert cfg["sensing"]=="ideal" and np.all(~z["sensor_pose_present"])
    assert np.all(np.isnan(z["sensor_pose_stamp_s"]))
    assert np.all(np.isfinite(z["sensor_ideal_pose"])) and np.all(np.isfinite(z["sensor_ideal_velocity"]))
    time_axis = z["time_s"]
    policy = Policy(xml,cfg["home_left_joints_rad"],cfg)
    p = policy.plant
    np.testing.assert_array_equal(z["sensor_ideal_pose"],z["qpos"][:,p.tq])
    np.testing.assert_array_equal(z["sensor_ideal_velocity"],z["qvel"][:,p.tv])
    np.testing.assert_array_equal(z["sensor_latched"],z["eq_active"] &
                                  (z["latch_applied"][:,None] != np.arange(2)))
    assert not np.any(z["fixed_reference_active"]) and np.isnan(z["fixed_reference_W"]).all()
    assert z["control_decided"][:-1].all() and not z["control_decided"][-1]
    command_error = estimate_error = 0.
    requests, approvals = [], []
    freeze = None
    num = len(time_axis)-1 if stop is None else stop
    np.testing.assert_array_equal(time_axis[:num],z["estimate_measurement_time_s"][:num])
    with patch.object(mujoco,"mj_step",reject_integrate):
        for i,t in enumerate(time_axis[:num]):
            if i % 500 == 0:
                check_deadline(deadline)
            packet = Packet.from_record(z,i,False)
            decision = policy.decide(packet)
            expected = (z["latch_requested"][i],z["latch_approved"][i],z["policy_phase"][i])
            actual = (decision.request,decision.approved,int(decision.phase))
            if actual!=expected:
                raise ValueError(f"Packet decision history differs at tick {i}: {actual} != {expected}")
            assert decision.reason is None and decision.command is not None and policy.reference is None
            command_error = max(command_error,float(np.max(abs(decision.command-z["proposed_ctrl_nm"][i]))))
            for key,value in policy.prediction.estimate_record().items():
                if key=="estimate_valid":
                    assert value==z[key][i]
                else:
                    estimate_error = max(estimate_error,float(np.max(abs(value-z[key][i]))))
            if decision.request>=0:
                requests.append([float(t),decision.request])
            if decision.approved>=0:
                approvals.append([float(t),decision.approved])
            if freeze is None and policy.app.q_hold is not None:
                np.testing.assert_array_equal(policy.app.q_hold,z["joint_q_rad"][i])
                freeze = dict(sample=i,time_s=float(t),q_star_rad=policy.app.q_hold.copy())
    assert (command_error==estimate_error==0.0) if exact else (command_error<1e-8 and estimate_error<1e-12), (
        command_error, estimate_error)
    if stop is None:
        assert freeze is not None
    return dict(status="PASS",integration_steps=0,telemetry_packets=len(time_axis),decisions=num,
                sensing="ideal",maximum_command_difference_nm=command_error,
                maximum_estimate_element_difference=estimate_error,
                measured_delivery_span_s=None,packet_delay_contract="IDEAL_SAME_TICK_NO_PUBLIC_POSE_PACKETS",
                ideal_target_telemetry_replayed=True,physical_truth_fields_supplied_outside_packet=False,
                latch_requests=requests,latch_approvals=approvals,
                fixed_reference_time_s=policy.reference_time,terminal_policy_called=False, joint_reference=freeze)

def preregister():
    env = runtime()
    baseline = load(BASELINE_RECEIPT)
    check_deadline(baseline["deadline_epoch"])
    assert source_identity() == baseline["frozen_source"]
    assert git("rev-parse","HEAD")==BASE_COMMIT and git("branch","--show-current")==BRANCH
    assert not (OUT/"registration.json").exists() and not TRIAL.exists()
    diag = OUT/"diagnostics"
    assert all(load(diag/f)["integration_steps"]==0 for f in
               ("second_latch_load_audit.json","inertial_hold60_margin_audit.json"))
    folder,q,cfg,z = artifact("R01")
    assert q["qualified_relative"] and cfg["window"]=="relative20" and cfg["mode"]=="relative"
    xml = (folder/"model.xml").read_bytes().decode("utf-8")
    plant = load_home_plant()
    np.testing.assert_array_equal(plant.data.qpos,z["qpos"][0])
    np.testing.assert_array_equal(plant.data.qvel,z["qvel"][0])
    assert frame(z["time_s"],FIXED_WINDOW[0])==len(z["time_s"])-1
    assert round(q["latches"][1]["time_s"],3)==4.012
    with patch.object(mujoco,"mj_step",reject_integrate):
        load_frozen_scene()
        second = verify_latches(z,q["latches"],cfg["first_port"])
        stop = frame(z["time_s"],second) + 2
        history = replay_ideal(xml,cfg,z,baseline["deadline_epoch"],stop=stop,exact=False)
        assert history["latch_approvals"] == [[e["time_s"],e["port"]] for e in q["latches"]]
    prereg = dict(
        baseline_commit=BASE_COMMIT,branch=BRANCH,trial=RUN_NAME,replay=REPLAY_NAME,
        limits=dict(formal_attempts=1,integration_steps=150_000),
        replay_operations_limit=1,
        implementation_retry_reserved=1,
        retry_gate="Only a recorded and diagnosed implementation failure can consume the reserve. "
                   "A retry must preserve the failed receipt, fit the total step/deadline caps, and cannot tune physics.",
        wall_clock_limit_s=7200, started_epoch=baseline["started_epoch"], deadline_epoch=baseline["deadline_epoch"],
        absolute_verification_window_s=list(FIXED_WINDOW), closed_loop_end_step=END_STEPS,
        source_run=folder.name, same_model_xml_sha256=cfg["model_id"],
        source_config_sha256=sha(folder/"config.json"), source_raw_index_sha256=q["raw_index_sha256"],
        only_functional_configuration_change=dict(window_before="relative20", window_after="relative60",
                                                  old_latch_offsets_s=[18.0,20.0],new_latch_offsets_s=[20.0,80.0]),
        observer_fingerprint=baseline["frozen_source"],
        baseline_inventory_sha256=sha(BASELINE_RECEIPT), runtime=env,
        autostarted_tuning=False, preflight=dict(packet_readback_of_archived_R01_prefix=history, integration_steps=0),
    )
    register(OUT,prereg)
    print("Pre-registered E01. R01 archived packet prefix:",stop,"decisions",
          history["maximum_command_difference_nm"],"Nm max error",flush=True)

def validate_registration():
    prereg = load(OUT/"registration.json")
    assert prereg["runtime"]==runtime()
    check_deadline(prereg["deadline_epoch"])
    assert source_identity()==prereg["observer_fingerprint"]
    assert sha(BASELINE_RECEIPT)==prereg["baseline_inventory_sha256"]
    return prereg

def closed_loop():
    reg = validate_registration()
    folder,q,old,z = artifact("R01")
    assert sha(folder/"config.json")==reg["source_config_sha256"]
    assert q["raw_index_sha256"]==reg["source_raw_index_sha256"]
    assert not current(OUT)["operations"] and not TRIAL.exists()
    cfg = {name:value for name,value in old.items() if name not in RUNTIME_CONFIG_KEYS}
    cfg["window"] = "relative60"
    # The runner/evaluator share the same duration dictionary. Only this process-local window is added.
    with bounded_steps(reg["deadline_epoch"],END_STEPS),patch.dict(WINDOWS,{"relative60":(20.,80.)}):
        result = run(RUN_NAME,cfg,development=False,run_output=OUT,ledger_output=OUT,registration=reg)
    assert [round(e["time_s"],3) for e in result["latches"]] == [3.772,4.012]
    assert result["status"]=="COMPLETED" and result["qualified_relative"], result
    assert result["relative"]["samples"]==30001 and result["physical_steps"]==END_STEPS
    assert [round(t,3) for t in result["relative"]["window_s"]]==list(FIXED_WINDOW)
    print("Closed-loop E01 completed",result["physical_steps"],"steps",flush=True)

def replay():
    reg = validate_registration()
    ledger = current(OUT)
    assert [item["name"] for item in ledger["operations"]]==[RUN_NAME]
    assert ledger["operations"][0]["error"] is None
    assert ledger["used"]["integration_steps"]+END_STEPS<=reg["limits"]["integration_steps"]
    folder,q,cfg,trace = artifact("E01")
    assert q["qualified_relative"] and len(trace["time_s"])==END_STEPS+1
    assert verify_latches(trace,q["latches"],cfg["first_port"]) == q["latches"][1]["time_s"]
    window = frames(trace["time_s"],*FIXED_WINDOW)
    assert np.all(trace["eq_active"][window])
    assert not folder.joinpath("replay").exists()
    basics = dict(trial=RUN_NAME,model_id=cfg["model_id"],raw_index_sha256=q["raw_index_sha256"])
    xml = (folder/"model.xml").read_bytes().decode("utf-8")
    with bounded_steps(reg["deadline_epoch"],END_STEPS),operation(REPLAY_NAME,"replay",output=OUT,registration=reg):
        fixed,dynamics = fixed_input(xml,cfg,trace)
        expected = [{"port":e["port"],"time_s":e["time_s"]} for e in q["latches"]]
        assert fixed["activated_ports"]==expected and all(v==0. for v in fixed["maximum_error"].values())
        assert fixed["integration_steps"]==END_STEPS and fixed["terminal_time_s"]==trace["time_s"][-1]
        save_new(folder/"replay/replay_actuator.json",dict(**basics,**fixed))
        save_new(folder/"replay/closed_dynamics.json",dict(**basics,**dynamics))
        print("Independent input and dynamic replay PASS",fixed["maximum_error"],flush=True)
        decisions = replay_ideal(xml,cfg,trace,reg["deadline_epoch"])
        assert decisions["latch_approvals"]==[[event["time_s"],event["port"]] for event in expected]
        assert decisions["decisions"]==END_STEPS
        save_new(folder/"replay/replay_control_time.json",dict(**basics,**decisions))
        print("Ideal packet and control-time replay PASS",decisions["maximum_command_difference_nm"],flush=True)

if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("operation",choices=("register","run","replay"))
    action = cli.parse_args().operation
    {"register":preregister,"run":closed_loop,"replay":replay}[action]()
