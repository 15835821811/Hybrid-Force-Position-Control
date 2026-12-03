"""G1 paired campaign using the existing runners and controller families."""

import argparse
import copy
import importlib.util
import os
import time
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.g1_candidate_common import (
    CASES, LIMITS, M0, M1, OUT, ROOT, atomic, env, load, operation, plant, plant_module,
    run_config, sha, source_identity, write,
)
from v6_mujoco.adaptive_capture.runner import jsonable
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.feasible_capture import benchmark, common as n209_common
from v6_mujoco.system_capture.estimation import replay as s02_replay, runner as s02_runner


S02_OUT = OUT / "engines/S02"
N209_OUT = OUT / "engines/N209"
S02_CASE = "S02_E0_C2"
GATES = ["model_diff", "interface_alignment_tests", "unlatch_equivalence", "kinematics_validation"]
N209_RUNNER = "v6_mujoco/feasible_capture/benchmark.py"


def run_folder(name):
    return (S02_OUT if name == S02_CASE else N209_OUT) / "runs" / name


def n209_frozen_runner(name):
    cfg = run_config(name)
    archive = CASES[name].parents[1] / "source_versions" / cfg["source_key"] / N209_RUNNER
    assert sha(archive) == cfg["identity"][N209_RUNNER], archive
    spec = importlib.util.spec_from_file_location("v6_mujoco.feasible_capture._archived_g1_benchmark", archive)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def inherited_dependencies():
    result = {}
    for name in CASES:
        cfg = run_config(name)
        registered = load(OUT / "registration.json")["configs"][name]
        assert sha(CASES[name] / "config.json") == registered["sha256"]
        hashes = cfg.get("source_identity", cfg["identity"])
        changes = [p for p, v in hashes.items() if not (ROOT / p).is_file() or sha(ROOT / p) != v]
        if name == S02_CASE:
            assert set(changes) <= {"v6_mujoco/system_capture/cli.py",
                                    "v6_mujoco/system_capture/estimation/runner.py",
                                    "v6_mujoco/system_capture/estimation/replay.py"}, changes
        else:
            non_online = {"__main__.py", "benchmark.py", "campaign.py", "common.py", "report.py",
                          "selftest.py", "statistics.py", "supporting_audit.py"}
            assert all(Path(p).name in non_online and p.startswith("v6_mujoco/feasible_capture/") for p in changes), changes
            n209_frozen_runner(name)
            assert cfg["mission"] == benchmark.mission("ideal", "B1")
        result[name] = {"config_sha256": registered["sha256"], "historical_source_key": registered["source_key"],
                        "existing_matching_dependencies": len(hashes) - len(changes),
                        "offline_or_runner_deltas": changes, "online_code_changed": False}
    return result


def freeze():
    for gate in GATES:
        assert load(OUT / (gate + ".json"))["status"] == "PASS", gate
    assert sha(OUT / "EXPERIMENT_PLAN.md") == load(OUT / "registration.json")["preregistration_sha256"]
    model_diff = load(OUT / "model_diff.json")
    assert model_diff["M0_sha256"] == sha(M0) and model_diff["M1_sha256"] == sha(M1)
    identity = source_identity()
    identity["model_ids_at_geometry_registration"] = model_diff["model_ids"]
    identity["inherited_dependencies"] = inherited_dependencies()
    identity["environment"] = env()
    write(OUT / "implementation_identity.json", identity)
    print("Formal launch SHA-256", identity["implementation_sha256"], flush=True)
    return identity


def verify():
    identity = load(OUT / "implementation_identity.json")
    actual = source_identity()
    assert identity["implementation_sha256"] == actual["implementation_sha256"], "implementation changed"
    assert identity["effective_config_sha256"] == actual["effective_config_sha256"], "config changed"
    assert identity["environment"] == env(), "runtime changed"
    return identity


def prior_charges():
    return sum(load(p)["cpu_s"] for p in (OUT / "operations").glob("*/result.json"))


class S02Context:
    out = S02_OUT
    plan = {"maximum_full_robot_attempts": 1, "journal_block_records": 200}

    def verify(self):
        return verify()

    def config(self, name):
        cfg = run_config(name)
        cfg["g1_model"] = {"file": M1.relative_to(ROOT).as_posix(), "sha256": sha(M1)}
        return cfg

    def controller(self, cfg, replay=False):
        return s02_runner.controller(cfg)

    def remaining_cpu(self):
        return LIMITS["cpu_s"] - prior_charges()

    def wall_expired(self):
        return time.time() - load(OUT / "registration.json")["started_epoch"] >= LIMITS["wall_s"]


def run_plant_factory(name, counter, events=None):
    cfg = run_config(name)

    def make(truth, dt, tolerance):
        assert jsonable(truth) == cfg["truth_evaluation_only"] and dt == cfg["dt"]
        assert tolerance == cfg["mission"]["solver_tolerance"]
        real = plant(cfg)
        counter["plant_model"] = real.model
        if events is not None:
            original_latch = real.latch

            def observe_event():
                d, m = real.data, real.model
                q, v = d.qpos.copy(), d.qvel.copy()
                before = d.eq_active.copy()
                masks = np.stack((m.geom_contype[pads(m)], m.geom_conaffinity[pads(m)]))
                original_latch()
                events.append({"time_s": float(d.time), "qpos_before": q, "qvel_before": v,
                               "qpos_after": d.qpos.copy(), "qvel_after": d.qvel.copy(),
                               "eq_active_before": before, "eq_active_after": d.eq_active.copy(),
                               "masks_before": masks,
                               "masks_after": np.stack((m.geom_contype[pads(m)], m.geom_conaffinity[pads(m)]))})

            real.latch = observe_event
        return real

    return make


def execute_run(name):
    identity = verify()
    command = f"python -m tools.g1_candidate_run run {name}"
    operation_id = "run_" + name
    folder = run_folder(name)
    assert not folder.exists()
    events = []
    with operation(operation_id, "formal", command) as counter:
        make_plant = run_plant_factory(name, counter, events)
        if name == S02_CASE:
            S02_OUT.mkdir(parents=True, exist_ok=True)
            write(S02_OUT / "run_ledger.json", {"attempts": [], "operations": [], "replays": []})
            with patch.object(plant_module, "Plant", make_plant):
                result = s02_runner.run_one(name, S02Context())
        else:
            module = n209_frozen_runner(name)
            cfg = run_config(name)
            with ExitStack() as stack:
                stack.enter_context(patch.object(n209_common, "ROOT", N209_OUT))
                stack.enter_context(patch.object(module, "ROOT", N209_OUT))
                stack.enter_context(patch.object(module, "Plant", make_plant))
                stack.enter_context(patch.object(module, "mission", lambda *args: copy.deepcopy(cfg["mission"])))
                stack.enter_context(patch.object(module, "identity", lambda: cfg["identity"]))
                stack.enter_context(patch.object(module, "archive_sources", lambda _: cfg["source_key"]))
                scenario = "nominal" if name == "N209_R01" else "H1_prior"
                result = module.run(name, "ideal", "B1", scenario, "regression", cfg["dt"])
        effective = load(folder / "config.json")
        science_keys = ("mission", "prior", "sensors", "truth_evaluation_only", "dt")
        old_cfg = run_config(name)
        assert all(effective[k] == old_cfg[k] for k in science_keys)
        write(folder / "g1_run_identity.json", {"run_id": name, "model_label": "M1",
              "candidate_model_id": identity["models"]["M1"], "plant_model_sha256": sha(M1),
              "original_config_sha256": sha(CASES[name] / "config.json"), "config_sha256": sha(folder / "config.json"),
              "implementation_sha256": identity["implementation_sha256"],
              "science_config_diff": {}, "legacy_runner_status": result["status"]})
        write(folder / "activation_events.json", events)
        if result["status"] in {"IMPLEMENTATION_ERROR", "PERSISTENCE_ERROR"}:
            raise RuntimeError(result.get("reason", result["status"]))
    return result


def execute_replay(name):
    verify()
    if name == S02_CASE:
        with operation("decision_" + name, "decision", f"python -m tools.g1_candidate_run replay {name}"):
            result = s02_replay.replay_one(name, "decision", S02Context())
    else:
        with operation("dual_" + name, "dual", f"python -m tools.g1_candidate_run replay {name}") as counter:
            with patch.object(n209_common, "ROOT", N209_OUT), patch.object(benchmark, "ROOT", N209_OUT):
                with patch.object(benchmark, "Plant", run_plant_factory(name, counter)):
                    result = benchmark.replay(name, "g1")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["freeze", "run", "replay", "campaign"])
    parser.add_argument("name", nargs="?", choices=list(CASES))
    args = parser.parse_args()
    if args.command == "freeze":
        freeze()
    if args.command == "run":
        execute_run(args.name)
    if args.command == "replay":
        execute_replay(args.name)
    if args.command == "campaign":
        for name in CASES:
            if not (OUT / "operations" / ("run_" + name) / "result.json").exists():
                execute_run(name)
        for name in CASES:
            prefix = "decision_" if name == S02_CASE else "dual_"
            if not (OUT / "operations" / (prefix + name) / "result.json").exists():
                execute_replay(name)


if __name__ == "__main__":
    main()
