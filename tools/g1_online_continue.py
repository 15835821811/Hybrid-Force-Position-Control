"""Bounded R01 continuation after the archived S02-specific serializer stop."""

import argparse
import gzip
import inspect
import json
from itertools import islice
from unittest.mock import patch

from tools import g1_online_run as runner
from tools.g1_candidate_run import n209_frozen_runner
from tools.g1_online_common import OUT, config, historical, load, operation, sha, write
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.system_capture import common as s02_common, contracts as s02_contracts


SCOPE=OUT/"s02_failure_scope.json"


def audit_scope():
    source=runner.folder(runner.S02_CASE)
    done=load(source/"completion.json")
    assert done["status"]=="IMPLEMENTATION_ERROR"
    assert "list_iterator" in done["reason"] and "contracts.py" in done["reason"] and "plain" in done["reason"]
    assert done["raw_validation"]["passed"]
    replay=OUT/"audited_runs"/runner.S02_CASE/"decision_termination_replay.json"
    term=load(replay)["termination"]
    assert term["recorded_chain"]=="PASS" and not term["terminal_input_applied"]
    with operation("13_s02_failure_scope","diagnostic"):
        name=runner.R01_CASE
        cfg=config(name)
        archive=n209_frozen_runner(name)
        from v6_mujoco.adaptive_capture.runner import jsonable
        assert archive.jsonable is jsonable
        assert "clean_diagnostics(control_states)" not in inspect.getsource(archive._run)  # It serializes via the N209 per-file loop.
        assert "clean_diagnostics(data)" in inspect.getsource(archive._run)
        with gzip.open(historical(name)/"packets.jsonl.gz","rt",encoding="utf-8") as stream:
            public=[packet_from_dict(json.loads(line)["packet"]) for line in islice(stream,31)]
        def forbidden(*args,**kwargs):
            raise AssertionError("N209 used S02 snapshot serializer")
        with patch.object(s02_contracts,"plain",forbidden),patch.object(s02_common,"plain",forbidden):
            c=archive.FeasibleController(cfg["prior"],cfg["mission"])
            for i,p in enumerate(public):
                cmd,latch=c.update(p,i%10==0)
                a={"command":cmd,"latch":latch,"estimate":c.estimate,"reference":c.latest_reference,
                   "gate":c.last_gate,"qref":c.qref,"posterior":c.estimator.snapshot(),"phase":c.phase}
                json.dumps(archive.clean_diagnostics(a),allow_nan=False)
        assert c.tasks and c.predictor.physics_steps
        write(SCOPE,dict(status="PASS",original_exception_scope="S02 wrapper snapshot serializer",
            causes_supported="original chronological exception location and absence of that serializer on the tested N209 path",
            exact_runtime_exception_cause="UNRESOLVED",
            terminal_status_from_same_public_packet=term["deterministic_exception_replay"]["status"],
            S02_completion_sha256=sha(source/"completion.json"),S02_recorded_event_chain_sha256=sha(replay),
            R01_archived_runner_sha256=sha(archive.__file__),R01_public_startup_packets=len(public),
            R01_predictions_exercised=c.predictor.physics_steps,N209_serialization_with_S02_serializer_disabled="PASS",
            R01_admission="independent path may run under the registered shared-defect stop rule",
            S02_formal_retry_authorized=False,H1_G1_6_admission="NOT_ADMITTED"))
    print("R01 runner uses its own serialization path; S02 failure and no-retry admission preserved",flush=True)


def run_r01():
    scope=load(SCOPE)
    assert scope["status"]=="PASS"
    def admission(name):
        assert name==runner.R01_CASE
        assert scope["S02_completion_sha256"]==sha(runner.folder(runner.S02_CASE)/"completion.json")
        assert scope["R01_archived_runner_sha256"]==sha(n209_frozen_runner(name).__file__)
        assert load(runner.folder(runner.S02_CASE)/"metrics.json")["status"]=="IMPLEMENTATION_ERROR"
    with patch.object(runner,"assert_admission",admission):
        runner.run(runner.R01_CASE)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",choices=("audit_scope","run_r01"))
    {"audit_scope":audit_scope,"run_r01":run_r01}[parser.parse_args().stage]()
