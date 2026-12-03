"""Run the frozen R2 comparison in the original S02 and archived N209 runners."""

import argparse
import copy
import time
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np

from tools import g1_online_truth as truth
from tools.g1_candidate_common import plant, plant_module
from tools.g1_candidate_run import n209_frozen_runner
from tools.g1_index_compatibility import observe_with_bound_site
from tools.g1_online_common import OUT, ORDER, PRIOR, SCENE, SCENE_SHA, config, environment, historical, identity, ledger, load, operation, sha, write
from v6_mujoco.adaptive_capture import evaluation
from v6_mujoco.adaptive_capture.runner import jsonable
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.feasible_capture import common as n209_common
from v6_mujoco.geometry_capture import observer as geometry_observer
from v6_mujoco.system_capture.estimation import runner as s02_runner


S02, N209 = OUT / "engines/S02", OUT / "engines/N209"
S02_CASE, R01_CASE, H1_CASE = ORDER
PREFLIGHT = ("replay_termination_audit","reference_mapping_tests","guard_alignment_audit",
             "predictor_model_state_audit","runner_boundary_smoke","transition_load_diagnostics")


def folder(name):
    return (S02 if name==S02_CASE else N209)/"runs"/name


def freeze():
    records={key:load(OUT/(key+".json")) for key in PREFLIGHT}
    assert all(records[k]["status"]=="PASS" for k in PREFLIGHT[:-1])
    assert records[PREFLIGHT[-1]]["status"]=="COMPLETE"
    reg=load(OUT/"registration.json")
    assert sha(SCENE)==SCENE_SHA and sha(OUT/"EXPERIMENT_PLAN.md")==reg["preregistration_sha256"]
    assert all(sha(historical(name)/"config.json")==reg["case_config_sha256"][name] for name in ORDER)
    sources={name:sha(n209_frozen_runner(name).__file__) for name in ORDER[1:]}
    state=dict(**identity(),environment=environment(),physics_model_id=reg["physics_model_id"],
               frame_contract_sha256=sha(OUT/"reference_frame_contract.md"),archived_runner_sha256=sources,
               prerequisites_sha256={key:sha(OUT/(key+".json")) for key in PREFLIGHT})
    write(OUT/"implementation_identity.json",state)
    print(f"Frozen R2 implementation {state['id']}",flush=True)


def verify():
    state=load(OUT/"implementation_identity.json")
    assert state["id"]==identity()["id"] and state["environment"]==environment()
    assert all(sha(OUT/(key+".json"))==digest for key,digest in state["prerequisites_sha256"].items())
    return state


class S02Context:
    out=S02
    plan={"maximum_full_robot_attempts":1,"journal_block_records":200}

    def verify(self):
        return verify()

    def config(self,name):
        cfg=config(name)
        cfg["r2_scene_sha256"]=SCENE_SHA
        return cfg

    def controller(self,cfg,replay=False):
        return s02_runner.controller(cfg)

    def remaining_cpu(self):
        return load(OUT/"registration.json")["limits"]["cpu_s"]-sum(row["cpu_s"] for row in ledger())

    def wall_expired(self):
        reg=load(OUT/"registration.json")
        return time.time()-reg["started_epoch"]>=reg["limits"]["wall_s"]


def plant_factory(name,counter,events=None):
    cfg=config(name)

    def make(private_truth,dt,tolerance):
        assert jsonable(private_truth)==cfg["truth_evaluation_only"] and dt==cfg["dt"]
        assert tolerance==cfg["mission"]["solver_tolerance"]
        real=plant(cfg)
        counter["plant_model"]=real.model
        if events is None:
            return real
        original=real.latch
        def latch():
            d,m=real.data,real.model
            q,v=d.qpos.copy(),d.qvel.copy()
            eq=d.eq_active.copy()
            masks=np.stack((m.geom_contype[pads(m)],m.geom_conaffinity[pads(m)]))
            original()
            events.append(dict(time_s=float(d.time),qpos_before=q,qvel_before=v,qpos_after=d.qpos.copy(),
                qvel_after=d.qvel.copy(),eq_active_before=eq,eq_active_after=d.eq_active.copy(),
                masks_before=masks,masks_after=np.stack((m.geom_contype[pads(m)],m.geom_conaffinity[pads(m)]))))
        real.latch=latch
        return real

    return make


def policy(stack,module):
    stack.enter_context(patch.object(geometry_observer,"inherited_observe",observe_with_bound_site))
    for key in ("observe","safety","capture"):
        stack.enter_context(patch.object(module,key,getattr(truth,key)))


def assert_admission(name):
    previous=ORDER[:ORDER.index(name)]
    for other in previous:
        result=load(folder(other)/"metrics.json")
        assert result["status"] not in {"IMPLEMENTATION_ERROR","PERSISTENCE_ERROR","INCOMPLETE_BUDGET"},other
    if name==H1_CASE:
        nominal=load(OUT/"audited_runs"/S02_CASE/"qualification.json")
        assert nominal["nominal_G1_6_all_pass"], "G1.6 H1 is not admitted after the nominal result"


def run(name):
    state=verify()
    assert_admission(name)
    assert not folder(name).exists()
    cfg=config(name)
    events=[]
    with operation("formal_"+name,"formal") as counter, ExitStack() as stack:
        make=plant_factory(name,counter,events)
        if name==S02_CASE:
            S02.mkdir(parents=True,exist_ok=True)
            write(S02/"run_ledger.json",dict(attempts=[],operations=[],replays=[]))
            policy(stack,evaluation)
            stack.enter_context(patch.object(plant_module,"Plant",make))
            result=s02_runner.run_one(name,S02Context())
        else:
            module=n209_frozen_runner(name)
            assert sha(module.__file__)==state["archived_runner_sha256"][name]
            scenario="nominal" if name==R01_CASE else "H1_prior"
            policy(stack,module)
            for obj,key,value in ((n209_common,"ROOT",N209),(module,"ROOT",N209),(module,"Plant",make),
                                  (module,"mission",lambda *args:copy.deepcopy(cfg["mission"])),
                                  (module,"identity",lambda:state["files_sha256"]),
                                  (module,"archive_sources",lambda _:state["id"])):
                stack.enter_context(patch.object(obj,key,value))
            result=module.run(name,"ideal","B1",scenario,"regression",cfg["dt"])
        write(folder(name)/"activation_events.json",events)
        effective=load(folder(name)/"config.json")
        assert all(effective[k]==cfg[k] for k in ("mission","prior","sensors","truth_evaluation_only","dt"))
        write(folder(name)/"r2_identity.json",dict(run_id=name,physics_model_id=state["physics_model_id"],
              controller_id=state["id"],frame_contract_id=state["frame_contract_sha256"],
              config_sha256=sha(folder(name)/"config.json"),R1_config_sha256=sha(historical(name)/"config.json"),
              scene_sha256=SCENE_SHA,sole_configuration_delta={"mission.online_physical_interface":True},
              runner_status=result["status"]))
        if result["status"] in {"IMPLEMENTATION_ERROR","PERSISTENCE_ERROR","INCOMPLETE_BUDGET"}:
            raise RuntimeError(result["reason"])
    print(f"R2 {name} {result['status']} t={result['end_time_s']:.6f}s",flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command",choices=("freeze","run"))
    parser.add_argument("case",nargs="?",choices=ORDER)
    args=parser.parse_args()
    freeze() if args.command=="freeze" else run(args.case)


if __name__=="__main__":
    main()
