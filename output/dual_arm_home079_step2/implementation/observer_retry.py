"""Registered zero-step A03 retry. Only its diagnostic arm-shape readout is adapted."""
import argparse
import inspect
import sys

from common import HERE, OUT, git, load, save_new, sha
from cases import A03
import execute
from v6_mujoco.dual_chain.shape import DualArmShape
from v6_mujoco.symmetric_dual import engine

MANIFEST=OUT/"phase2b/observer_retry.json"
RETRY=A03+"_r1"
FAULT="AttributeError: 'NoneType' object has no attribute 'observe'"
RECORD="policy.app.arm_angles.observe(d)"
REPLACEMENT="record_shape_for_disabled_objective(policy,d)"
original_folder_id=execute.folder_id
original_phase_for=execute.phase_for
original_run=engine.run

def matches_zero_step_failure():
    operation=load(OUT/"operations"/A03/"result.json")
    folder=OUT/"runs"/A03
    stop=load(folder/"stop.json")
    return (operation["kind"]=="formal" and operation["steps"]==0 and operation["error"]==repr(
            AttributeError("'NoneType' object has no attribute 'observe'"))
            and stop["status"]=="IMPLEMENTATION_ERROR" and FAULT in stop["detail"]
            and load(folder/"raw/index.json")["rows"]==0)

def recovery_receipt():
    assert matches_zero_step_failure()
    frozen=load(OUT/"registration.json")["frozen"]
    return dict(status="AUTHORIZED_ZERO_STEP_LOGGER_RETRY",case=A03,retry_run=RETRY,
                error=FAULT,counted_formal_attempts=1,failed_integration_steps=0,
                technical_stop_sha256=sha(OUT/"runs"/A03/"stop.json"),
                original_operation_receipt_sha256=sha(OUT/"operations"/A03/"result.json"),
                baseline_engine_sha256=sha(engine.__file__),
                policy_fingerprint=frozen["step2_composite_sha256"],
                adapter_sha256=sha(__file__),uses_remaining_phase2b_attempt=True,
                changed_record_field="arm_shape_angle_actual_rad",
                variant="no_shape_opt",shape_objective_present=False)

def register_recovery():
    assert load(OUT/"phase2a/gate.json")["status"]=="PASS"
    assert not (OUT/"phase2b/gate.json").exists()
    assert not (OUT/"runs"/RETRY).exists()
    save_new(MANIFEST,recovery_receipt())

def folder_id(case,version):
    return RETRY if case==A03 else original_folder_id(case,version)

def phase_for(name):
    return "phase2b" if name in (RETRY,"replay_"+RETRY) else original_phase_for(name)

def record_shape_for_disabled_objective(policy,d):
    assert policy.app.arm_angles is None and not policy.app.shape_enabled
    observer=getattr(policy,"diagnostic_arm_shape",None)
    if observer is None:
        observer=DualArmShape(policy.plant)
        policy.diagnostic_arm_shape=observer
    return observer.observe(d)

def adapted_run(name,cfg,**options):
    if name!=RETRY:
        return original_run(name,cfg,**options)
    assert cfg["controller_variant"]=="no_shape_opt"
    # The nominal allocation, decisions, latches and core simulator still run from frozen source.
    source=inspect.getsource(original_run)
    assert source.count(RECORD)==1
    namespace=dict(engine.__dict__,record_shape_for_disabled_objective=record_shape_for_disabled_objective)
    exec(compile(source.replace(RECORD,REPLACEMENT),engine.__file__,"exec"),namespace)
    return namespace["run"](name,cfg,**options)

def apply():
    if MANIFEST.is_file():
        assert load(MANIFEST)==recovery_receipt()
        execute.folder_id=folder_id
        execute.phase_for=phase_for
        engine.run=adapted_run

if __name__=="__main__":
    if sys.argv[1:]==["register-retry"]:
        register_recovery()
        print("A03 zero-step diagnostic observer retry registered",flush=True)
    else:
        apply()
        execute.main()
