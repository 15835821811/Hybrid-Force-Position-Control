"""R01 from home with the corrected geometry and original approach and brake laws."""

import copy
from contextlib import ExitStack
from unittest.mock import patch

from tools.g1_candidate_run import n209_frozen_runner
from tools.g1_e1_common import R01
from tools.g1_online_run import policy, plant_factory
from v6_mujoco.feasible_capture import common as n209_common
from v6_mujoco.full_chain.book import HIST, OUT, ROOT, load, operation, sha, write


NAME="R01_V2_01_face_support"
ENGINE=OUT/"engine"


def identity():
    paths=sorted((ROOT/"v6_mujoco").rglob("*.py"))
    return {p.relative_to(ROOT).as_posix():sha(p) for p in paths}


def main():
    assert load(OUT/"support_face_regression.json")["status"]=="PASS"
    checks=load(HIST/"patch_semantics_audit.json")
    assert checks["fixed_input_replay"] and checks["archived_controller_prefix_packets"]==1119
    cfg=load(R01/"config.json")
    cfg["mission"]["pad_face_support"]=True
    engine=n209_frozen_runner("N209_R01")
    sources=identity()
    with operation(NAME,"formal") as counter, ExitStack() as stack:
        policy(stack,engine)
        for obj,key,value in ((n209_common,"ROOT",ENGINE),(engine,"ROOT",ENGINE),
                              (engine,"Plant",plant_factory("N209_R01",counter)),
                              (engine,"mission",lambda *args:copy.deepcopy(cfg["mission"])),
                              (engine,"identity",lambda:sources),(engine,"archive_sources",lambda _:"V2_01_face_support")):
            stack.enter_context(patch.object(obj,key,value))
        result=engine.run(NAME,"ideal","B1","nominal","development",cfg["dt"])
        if result["status"] in {"IMPLEMENTATION_ERROR","PERSISTENCE_ERROR"}:
            raise RuntimeError(result["reason"])
        write(ENGINE/"runs"/NAME/"development_admission.json",dict(status=result["status"],
              from_home=True,previous_config_sha256=sha(R01/"config.json"),
              version="V2_01_face_support",scientific_scope="geometry-only paired development",
              operator={"rejected_controls_unchanged":True,"frozen_physical_model":True},
              source_script_sha256=sha(__file__),archived_engine_sha256=sha(engine.__file__)))


if __name__=="__main__":
    main()
