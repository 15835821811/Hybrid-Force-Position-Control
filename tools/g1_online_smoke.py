"""Pre-admission tests of the registered runner and brake rejection boundary."""

import io
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np

from tools import g1_online_truth as truth
from tools.g1_candidate_run import n209_frozen_runner
from tools.g1_online_common import OUT, ORDER, config, operation, sha, write
from tools.g1_online_run import policy, plant_factory
from v6_mujoco.adaptive_capture import evaluation
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController
from v6_mujoco.system_capture.adapters import packet_from_legacy
from v6_mujoco.system_capture.estimation import runner,tests


def main():
    records={}
    with operation("12_runner_boundary_smoke","diagnostic"):
        for name in ORDER:
            cfg=config(name)
            make=plant_factory(name,{})
            from v6_mujoco.adaptive_capture.plant import TruthConfig
            plant=make(TruthConfig(**cfg["truth_evaluation_only"]),cfg["dt"],cfg["mission"]["solver_tolerance"])
            sensor=SensorFrontend(cfg["sensors"])
            p=sensor.sample(plant.model,plant.data)
            if name==ORDER[0]:
                wrapper=runner.controller(cfg)
                wrapper.update(packet_from_legacy(p),True)
                c=wrapper.legacy
                def reject(self,packet,task_tick,servo_tick):
                    self.phase="ABORT"
                    self.abort_reason="no feasible brake candidate in sampled prior prediction"
                    return np.ones(7),False
                from dataclasses import replace
                next_packet=packet_from_legacy(replace(p,time=p.time+cfg["dt"]))
                with patch.object(FeasibleController,"update",reject):
                    proposal=wrapper.update(next_packet,False)
                assert not proposal.actuation_valid and proposal.decision=="NO_VERIFIED_CONTROL"
                assert not np.any(plant.data.ctrl) and not np.any(plant.data.eq_active)
                c.phase="OBSERVE"
                module=evaluation
            else:
                module=n209_frozen_runner(name)
                c=module.FeasibleController(cfg["prior"],cfg["mission"])
                c.update(p,True)
            with ExitStack() as stack:
                policy(stack,module)
                assert module.observe is truth.observe
                row=module.observe(plant,c)
                np.testing.assert_allclose(row["physical_capture_values_si"],row["bound_site_capture_values_si"],rtol=0,atol=1e-12)
                assert module.safety(row,row,plant.model)==(None,None)
                assert not module.capture(row)
            records[name]=dict(initial_physical_values_si=row["physical_capture_values_si"],first_safety="PASS",
                               restored_N209_runner_sha256=sha(module.__file__) if name!=ORDER[0] else None)
        stream=io.StringIO()
        result=unittest.TextTestRunner(stream=stream).run(tests.suite())
        assert not result.errors and [test._testMethodName for test,_ in result.failures]==[
            "test_legacy_identity_and_predictor_only_diff"], stream.getvalue()
        # Preserve the archived byte-for-byte invariant as a failing historical
        # assertion. Its premise predates the explicit R2 mapping authorization.
        write(OUT/"runner_boundary_smoke.json",dict(status="PASS",cases=records,S02_tests=result.testsRun,
            S02_behavior_and_persistence_passed=result.testsRun-len(result.failures),
            S02_archived_source_equality=dict(status="FAIL",output=stream.getvalue(),
                reason="R2 intentionally versions the source files named by the historical equality test"),
            brake_rejection_produces_invalid_proposal=True,isolated_no_plant_integration=True))
    print("PASS preserved legacy tests and R2 runner boundaries",flush=True)


if __name__=="__main__":
    main()
