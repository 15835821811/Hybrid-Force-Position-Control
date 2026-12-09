"""Independent campaign runner around the frozen truth, gates and packet controller."""

from contextlib import redirect_stderr, redirect_stdout
from hashlib import sha256
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import mujoco
import numpy as np

from v6_mujoco.dual_opt_capture import evaluate as physical, synchronized
from v6_mujoco.dual_opt_capture.plan import Plan
from v6_mujoco.dual_opt_capture.run import receipt
from v6_mujoco.symmetric_dual.model import JOINT_SIGNS

from .measurements import summarize
from .policy import PlanningAdapter
from .readback import load_run
from .scenarios import Scenario
from .trajectory import CaptureReference


class ScenarioAdapter(PlanningAdapter):
    def __init__(self, plan, config, settings, reference, scenario):
        super().__init__(plan, config, settings, reference)
        self.scenario = scenario

    def truth_plant(self, xml, *unused):
        plant = super().truth_plant(self.scenario.model_xml(xml))
        shift = self.scenario.joint_offset_rad
        if shift:
            data = plant.data
            if data.time != 0.:
                raise ValueError("A case may vary joint positions only at construction")
            joints = plant.qj[[2, 9]]
            data.qpos[joints] += shift * np.array([1., JOINT_SIGNS[2]])
            mujoco.mj_forward(plant.model, data)
        return plant

    def policy_factory(self, xml, home, ignored):
        return super().policy_factory(self.scenario.model_xml(xml), home, ignored)


def adapter_for_case(config, settings, reference):
    return ScenarioAdapter(Plan(), config, settings, reference,
                           Scenario(**config["planning_scenario"]))


def analyze(directory, settings, reference):
    result, config, xml, trace = load_run(directory)
    if "planning_scenario" in config:
        adapter = adapter_for_case(config, settings, reference)
    else:
        adapter = PlanningAdapter(Plan(), config, settings, reference)
    plant = adapter.truth_plant(xml)
    return summarize(result, trace, plant)


def simulate(directory, job):
    """Each worker owns its process-local factories, truth model and raw journal."""
    directory = Path(directory)
    scenario = Scenario(**job["scenario"])
    reference = None if job["reference"] is None else CaptureReference(**job["reference"])
    settings = synchronized.OptimalSettings(**job["controller"])
    original_case_config = physical.case_config

    def registered_config(name, plan):
        config = scenario.effective_config(original_case_config(scenario.archive_case, plan))
        config.update(case=name, planning_reference=job["reference"])
        return config

    def adapter_factory(plan, config, frozen):
        return ScenarioAdapter(plan, config, frozen, reference, scenario)

    with (directory / "run.log").open("w", encoding="utf-8") as log, redirect_stdout(log), redirect_stderr(log):
        with patch.object(physical, "case_config", registered_config), patch.object(
                synchronized, "OptimalAdapter", adapter_factory):
            result = physical.evaluate_candidate(
                Plan(), scenario.name, "post20",
                dict(id=job["id"], max_steps=job["step_cap"], timeout_s=job["timeout_s"]),
                directory, fusion=settings,
            )
    folder = directory / "runs/capture"
    if (folder / "model.xml").is_file():
        source = (folder / "model.xml").read_bytes().decode("utf-8")
        effective = scenario.model_xml(source)
        if effective != source:
            (folder / "effective_model.xml").write_bytes(effective.encode("utf-8"))
    metrics = None
    error = result.get("error")
    if "raw_index_sha256" in result:
        try:
            metrics = analyze(directory, settings, reference)
        except (ValueError, RuntimeError, np.linalg.LinAlgError, AssertionError, KeyError) as exception:
            error = repr(exception)
    report = dict(job=job, status=result["status"], physical_pass=result["physical_pass"],
                  physical_result_sha256=physical.sha(directory / "result.json"),
                  raw_index_sha256=result.get("raw_index_sha256"), steps=result["steps"],
                  stop_status=result.get("stop_status"), qualified_capture=bool(
                      result.get("qualification", {}).get("qualified_capture")),
                  qualified_hold=bool(result.get("qualification", {}).get("qualified_relative")),
                  capture=result.get("metrics"), diagnostics=result.get("diagnostics"),
                  events=result.get("events"), safety=result.get("safety"),
                  timing=result.get("timing"), decision_timing=result.get("decision_timing"),
                  observed=metrics, analysis_error=error)
    physical.write_atomic(directory / "analysis.json", report)
    return physical.load_json(directory / "analysis.json")


def replay(directory, destination):
    """Reintegrate saved actuator inputs and replay public packets separately."""
    from tools import symmetric_dual_replay as referee

    directory = Path(directory)
    result, cfg, xml, trace = load_run(directory)
    settings = synchronized.OptimalSettings(**result["plan"])
    reference = cfg.get("planning_reference")
    plan = None if reference is None else CaptureReference(**reference)
    if "planning_scenario" in cfg:
        adapter = adapter_for_case(cfg, settings, plan)
    else:
        adapter = PlanningAdapter(Plan(), cfg, settings, plan)
    original_step = mujoco.mj_step
    count = 0
    started = perf_counter()

    def integrated(model, data, nstep=1):
        nonlocal count
        if count + nstep > result["steps"]:
            raise ValueError("Replay exceeded the source's physical integration count")
        count += nstep
        return original_step(model, data, nstep)

    def replay_plant(content, *unused_args, **unused_keywords):
        return adapter.truth_plant(content)

    def no_integration(*args, **kwargs):
        raise ValueError("Public packet replay may not integrate")

    report = dict(source=str(directory), raw_index_sha256=result["raw_index_sha256"], status="FAIL")
    try:
        with patch.object(referee, "Plant", replay_plant), patch.object(mujoco, "mj_step", integrated):
            fixed, dynamics = referee.fixed_input(xml, cfg, trace)
        with patch.object(referee, "Policy", adapter.policy_factory), patch.object(mujoco, "mj_step", no_integration):
            packets = referee.control_time(xml, cfg, trace)
        events = [{k: item[k] for k in ("port", "time_s")} for item in result["qualification"]["latches"]]
        if count != result["steps"] or fixed["activated_ports"] != events:
            raise ValueError("Replay changed the physical integration count or lock events")
        report.update(status="PASS", fixed_input=fixed, dynamics=dynamics, public_packet=packets)
    except (AssertionError, ValueError, RuntimeError) as exception:
        from traceback import format_exc

        report["error"] = repr(exception)
        report["traceback"] = format_exc()
    report.update(steps=count, wall_s=perf_counter()-started)
    physical.write_atomic(destination, report)
    return report
