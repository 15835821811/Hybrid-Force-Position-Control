"""Resume the bounded nominal capture study, matched braking and independent replays."""

from dataclasses import asdict, replace
import sys
from unittest.mock import patch

import numpy as np

from . import evaluate as physical
from .plan import Plan
from .run import own_file, receipt, score
from .synchronized import OptimalAdapter, OptimalSettings


START_COMMIT = "9f3b430697ccee9cb8972ae37b6a220c70ccca1f"
CAP_STEPS = 300_000
FINAL_RESERVE = 60_000
METRICS = ("B_omega_rad_s", "B_R_rad", "L", "C_left_Ns", "C_right_Ns", "S_integral_Js")
OUTPUT = physical.PROJECT_ROOT / "output/dual_opt_capture/optimal_sync_detumbling"
SETTINGS = physical.PROJECT_ROOT / "configs/dual_opt_capture/optimal_sync_detumbling.json"
REPLAY = "independent_replay.json"


class CaptureStudy:
    def __init__(self, directory, config, settings_path, nominal_only):
        self.directory = directory
        self.settings_path = settings_path.resolve()
        self.nominal_only = nominal_only
        self.path = directory / "progress.json"
        self.nominal = OptimalSettings(**config["controller"])
        if self.nominal.shape_offsets_rad != (0., 0.) or self.nominal.detumble:
            raise ValueError("The nominal starting plan must have zero offsets and use common damping")
        trials = [tuple(pair) for pair in config["shape_trials_rad"]]
        if len(trials) > 22 or len(set(trials)) != len(trials) or (0., 0.) in trials:
            raise ValueError("Invalid finite search grid")
        self.trials = [replace(self.nominal, shape_offsets_rad=pair) for pair in trials]
        gains = config["braking_gain_scales"]
        floors = np.asarray(config["metric_floors_si"])
        if len(gains) > 3 or any(not 0. < gain <= 1. for gain in gains) or not gains:
            raise ValueError("Expected one to three finite braking gain choices")
        if floors.shape != (6,) or np.any(~np.isfinite(floors)) or np.any(floors <= 0.):
            raise ValueError("Expected six positive normalization floors")

        frozen = directory / "config.json"
        expected = dict(config, start_commit=START_COMMIT, model_sha256=physical.MODEL_SHA,
                        layout_sha256=physical.LAYOUT_SHA, numerical_environment=physical.environment(),
                        controller=asdict(self.nominal))
        if frozen.is_file() and physical.digest(physical.load_json(frozen)) != physical.digest(expected):
            raise ValueError("Study configuration changed. Use a new study directory.")
        if not frozen.exists():
            physical.write_atomic(frozen, expected)
        if self.path.exists():
            self.progress = physical.load_json(self.path)
            if self.progress["config_sha256"] != physical.digest(expected):
                raise ValueError("Study ledger belongs to a different configuration")
        else:
            archived = physical.load_json(physical.PROJECT_ROOT / "output/dual_capture_fusion/progress.json")
            self.progress = dict(start_commit=START_COMMIT, model_sha256=physical.MODEL_SHA,
                                 layout_sha256=physical.LAYOUT_SHA, config_sha256=physical.digest(expected),
                                 step_cap=CAP_STEPS, historical_steps=archived["used_steps"], used_steps=0,
                                 completed=[], pending=None, current_viable_plan=None, blocker=None)
            self.import_development()
        if self.progress["pending"] is not None:
            self.settle_pending()
        self.save(next_command=self.resume_command(), stage="running", blocker=None)

    def resume_command(self):
        return [sys.executable, "-m", "v6_mujoco.dual_opt_capture.run", "--study",
                str(self.directory), "optimal-sync", "--settings", str(self.settings_path),
                *(["--nominal-only"] if self.nominal_only else [])]

    def save(self, **fields):
        self.progress.update(fields)
        physical.write_atomic(self.path, self.progress)

    def import_development(self):
        baseline = self.directory / "baseline_regression/progress.json"
        if baseline.exists():
            old = physical.load_json(baseline)
            self.progress["used_steps"] += old["used_steps"]
            self.progress["completed"].extend(
                dict(row, result="baseline_regression/" + row["result"], role="baseline_regression")
                for row in old["completed"]
            )
        for folder in sorted(self.directory.glob("runs/development_sync_*")):
            path = folder / "result.json"
            if not path.is_file():
                raise ValueError(f"Unsettled development trajectory: {folder}")
            item = receipt(path)
            status = "INFRA_INTERRUPTED" if item.get("error") else item["status"]
            self.progress["used_steps"] += item["steps"]
            self.progress["completed"].append(dict(id=item["id"], role="development", status=status,
                                                   steps=item["steps"],
                                                   result=path.relative_to(self.directory).as_posix()))

    def settle_pending(self):
        job = self.progress["pending"]
        path = self.directory / job["result"]
        item = None
        if path.is_file():
            item = physical.load_json(path) if job["role"] == "replay" else receipt(path)
            if item["input_sha256"] != job["input_sha256"] or item["steps"] > job["reserved_steps"]:
                raise ValueError("Reservation and committed run evidence do not match")
        charge = job["reserved_steps"] if item is None else item["steps"]
        self.progress["used_steps"] += charge
        self.progress["completed"].append(dict(job, steps=charge,
                                               status="INTERRUPTED_RESERVATION" if item is None else item["status"]))
        self.save(pending=None)

    def reserve(self, job, validation):
        limit = CAP_STEPS if validation else CAP_STEPS - FINAL_RESERVE
        if self.progress["historical_steps"] + self.progress["used_steps"] + job["reserved_steps"] > limit:
            raise RuntimeError("The physical-step reservation would exceed the bounded study budget")
        self.save(stage=job["role"], pending=job)

    def evaluate(self, role, settings, case="nominal", horizon="post20"):
        plan = Plan()
        identity = physical.physical_identity(plan, case, horizon, fusion=settings)
        base_name = f"{role}-{identity[:10]}"
        path = self.directory / "runs" / base_name
        if path.exists() and not (path / "result.json").is_file():
            # A crashed process may have left raw evidence in the reserved path.
            index = 2
            while path.exists() and not (path / "result.json").is_file():
                path = self.directory / "runs" / f"{base_name}-{index}"
                index += 1
        result_path = path / "result.json"
        if result_path.exists():
            item = receipt(result_path)
            if item["input_sha256"] != identity:
                raise ValueError("Cached candidate has a different physical identity")
            print(f"{item['id']}: {item['status']} (retained)", flush=True)
            return item
        reservation = physical.HORIZONS[horizon][1]
        self.reserve(dict(id=path.name, role=role, input_sha256=identity, reserved_steps=reservation,
                          result=result_path.relative_to(self.directory).as_posix()), horizon != "short")
        result = physical.evaluate_candidate(plan, case, horizon, dict(id=path.name, max_steps=reservation,
                                             timeout_s=240. if horizon == "short" else 720.),
                                             path, fusion=settings)
        self.settle_pending()
        print(f"{path.name}: {result['status']}; {result['steps']} steps", flush=True)
        return result

    def replay(self, result, settings):
        from tools import symmetric_dual_replay as referee
        from tools.dual_capture_fusion_report import load_trial

        source = self.directory / "runs" / result["id"] / "result.json"
        result, folder, cfg, trace = load_trial(source)
        path = self.directory / REPLAY
        identity = physical.digest(dict(input_sha256=result["input_sha256"],
                                        raw_index_sha256=result["raw_index_sha256"]))
        if path.is_file():
            previous = physical.load_json(path)
            if previous["input_sha256"] != identity:
                raise ValueError("Existing replay belongs to a different trajectory")
            if previous["status"] != "PASS":
                raise RuntimeError(f"Inspect retained failure at {path}")
            return previous
        budget = result["steps"]
        self.reserve(dict(id=result["id"], role="replay", input_sha256=identity, reserved_steps=budget,
                          result=REPLAY), validation=True)
        adapter = OptimalAdapter(Plan(), cfg, settings)
        xml = (folder / "model.xml").read_bytes().decode("utf-8")
        original = physical.mujoco.mj_step
        steps = 0

        def counted_step(model, data, nstep=1):
            nonlocal steps
            if steps + nstep > budget:
                raise RuntimeError("Fixed-input replay exceeded the source physical-step count")
            steps += nstep
            return original(model, data, nstep)

        def no_integration(*args, **kwargs):
            raise RuntimeError("The public-packet replay cannot physically integrate")

        def replay_plant(xml, *args, **kwargs):
            return adapter.truth_plant(xml)

        evidence = dict(source=result["id"], raw_index_sha256=result["raw_index_sha256"],
                        input_sha256=identity, status="FAIL")
        try:
            with patch.object(referee, "Plant", replay_plant), patch.object(
                physical.mujoco, "mj_step", counted_step
            ):
                fixed, dynamics = referee.fixed_input(xml, cfg, trace)
            with patch.object(referee, "Policy", adapter.policy_factory), patch.object(
                physical.mujoco, "mj_step", no_integration
            ):
                public = referee.control_time(xml, cfg, trace)
            events = [{k: event[k] for k in ("port", "time_s")} for event in result["qualification"]["latches"]]
            if fixed["activated_ports"] != events or steps != budget:
                raise ValueError("The fixed-input replay changed physical steps or activation events")
            evidence.update(status="PASS", fixed_input=fixed, dynamics=dynamics, public_packet=public)
        except Exception as error:
            evidence["error"] = repr(error)
            raise
        finally:
            evidence["steps"] = steps
            physical.write_atomic(path, evidence)
            self.settle_pending()
        return evidence


def metrics_vector(result):
    metrics = result["metrics"]
    return [metrics["B_omega_rad_s"], metrics["B_R_rad"], metrics["L"],
            *metrics["C_normal_Ns"], metrics["S_integral_Js"]]


def run_study(directory, settings_path, *, nominal_only=False):
    from .optimal_evidence import compare_runs, summarize_run

    config = physical.load_json(settings_path)
    with own_file(directory / "study.lock"):
        study = CaptureStudy(directory, config, settings_path, nominal_only)
        try:
            baseline = study.evaluate("unoptimized", study.nominal)
            if not baseline["physical_pass"]:
                raise RuntimeError("The synchronous compliant zero-offset plan failed its complete run")
            study.save(current_viable_plan=baseline["id"])
            scales = dict(zip(METRICS, np.maximum(metrics_vector(baseline), config["metric_floors_si"])))
            contract = dict(scales=scales)
            screen = []
            for i, settings in enumerate(study.trials, start=1):
                result = study.evaluate(f"shape_{i:02}", settings, horizon="short")
                screen.append(dict(id=result["id"], status=result["status"], settings=asdict(settings),
                                   metrics=result.get("metrics"), safety=result.get("safety"),
                                   objective=score(result, contract), steps=result["steps"]))
            selected, selected_settings = baseline, study.nominal
            checked = []
            ranked = sorted((row for row in screen if row["objective"] and row["objective"]["J"] < 1. - 1.e-6),
                            key=lambda row: (row["objective"]["J"], row["id"]))
            for i, row in enumerate(ranked[:2], start=1):
                settings = OptimalSettings(**row["settings"])
                complete = study.evaluate(f"shape_full_{i}", settings)
                objective = score(complete, contract)
                checked.append(dict(id=complete["id"], short_id=row["id"], status=complete["status"],
                                    objective=objective, metrics=complete.get("metrics"), steps=complete["steps"]))
                if objective and objective["J"] < score(selected, contract)["J"] - 1.e-6:
                    selected, selected_settings = complete, settings
            study.save(current_viable_plan=selected["id"])
            pick = dict(unoptimized=baseline["id"], selected=selected["id"],
                        zero_offset_fallback=selected["id"] == baseline["id"],
                        controller=asdict(selected_settings), scales=scales, screen=screen,
                        complete_candidates=checked, objective=score(selected, contract))
            physical.write_atomic(directory / "selected_plan.json", pick)

            attempts = []
            active = None
            for i, gain in enumerate(config["braking_gain_scales"], start=1):
                brake_settings = replace(selected_settings, detumble=True,
                                         linear_damping_Ns_m=gain * selected_settings.linear_damping_Ns_m,
                                         angular_damping_Nms=gain * selected_settings.angular_damping_Nms)
                result = study.evaluate(f"coordinated_{i}", brake_settings)
                summary = summarize_run(directory, result)
                attempts.append(dict(id=result["id"], gain_scale=gain, summary=summary))
                if result["physical_pass"] and summary["active"]["acted"]:
                    active = result
                    break

            pair = compare_runs(directory, selected, active) if active else None
            evidence = dict(unoptimized=summarize_run(directory, baseline), planning=pick,
                            optimized_common=summarize_run(directory, selected),
                            braking_attempts=attempts, nominal_pair=pair, independent_replay=None, pressure=None)
            physical.write_atomic(directory / "comparison.json", evidence)
            # The chosen full control is replayed from the same recorded t=0
            # independently. Keep the qualified common method available if no
            # braking attempt delivered safe commands.
            replayed = active or selected
            replay = study.replay(replayed, OptimalSettings(**replayed["plan"]))
            evidence["independent_replay"] = dict(status=replay["status"], source=replay["source"],
                                                  path=REPLAY, steps=replay["steps"])
            pressure = config["pressure_case"]
            if pressure and active and not nominal_only:
                left = study.evaluate("pressure_common", selected_settings, case=pressure)
                right = study.evaluate("pressure_coordinated", brake_settings, case=pressure)
                evidence["pressure"] = dict(case=pressure, common=summarize_run(directory, left),
                                            coordinated=summarize_run(directory, right),
                                            paired=compare_runs(directory, left, right)
                                            if left["physical_pass"] and right["physical_pass"] else None)
            physical.write_atomic(directory / "comparison.json", evidence)
            next_command = [] if active else study.resume_command()
            study.save(stage="verified" if active else "common_only", next_command=next_command,
                       blocker=None if active else "No physically qualified braking increment")
        except Exception as error:
            study.save(stage="interrupted", blocker=str(error))
            raise
