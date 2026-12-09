"""Run and resume the frozen dual-arm experiment in an independent worktree."""
import os

# Set these before importing NumPy, SciPy or MuJoCo, including in spawned workers.
for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[variable] = "1"

import argparse
from contextlib import contextmanager, redirect_stdout
from pathlib import Path
import shutil
from time import perf_counter, time

from . import evaluate as physical
from .plan import BASELINE, Plan

ROOT = physical.PROJECT_ROOT
CONFIG = ROOT / "configs/dual_opt_capture"
DEFAULT_STUDY = ROOT / "output/dual_opt_capture/seed1_v2"
DEFAULT_CONFIG = dict(schema_version=2, task_version="v2-execution", approved_physics_step_cap=2_000_000,
                      validation_reserve_steps=400_000, run_timeout_s={"short": 240, "post20": 720, "post60": 1800},
                      invocation_wall_s=5400, study_data_limit_bytes=12_000_000_000,
                      minimum_free_bytes=5_000_000_000, active_seed=1, candidate_batch_size=24)


@contextmanager
def own_file(path):
    """OS lock released even if a dispatcher or worker is interrupted."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+b", buffering=0) as stream:
        if stream.seek(0, 2) == 0:
            stream.write(b"0")
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def receipt(path):
    item = physical.load_json(path)
    if item["sha256"] != physical.digest(item["result"]):
        raise ValueError(f"Candidate result checksum mismatch: {path}")
    return item["result"]


def worker(job):
    directory = Path(job["directory"])
    with own_file(directory / "worker.lock"), (directory / "worker.log").open("w", encoding="utf-8") as log:
        with redirect_stdout(log):
            return physical.evaluate_candidate(Plan(**job["plan"]), job["case"], job["horizon"],
                                               job["budget"], directory)


class Study:
    def __init__(self, directory):
        self.path = Path(directory).resolve()
        self.index = self.path / "progress.json"
        self.started = perf_counter()
        if self.index.exists():
            self.progress = physical.load_json(self.index)
            if self.progress["baseline_commit"] != BASELINE or self.progress["environment"] != physical.environment():
                raise ValueError("Study baseline or numerical environment mismatch")
        else:
            self.progress = dict(
                **DEFAULT_CONFIG, phase="P0", baseline_commit=BASELINE, execution_status="RUNNING",
                physical_status="NOT_TESTED", scientific_status="NOT_TESTED", spin_status="NOT_REQUESTED",
                used_physics_steps=0, reserved_inflight_steps=0, reserved_validation_inflight_steps=0,
                validation_reserve_remaining_steps=DEFAULT_CONFIG["validation_reserve_steps"],
                environment=physical.environment(), released_seeds=[1], workers=1,
                parallel_check="NOT_TESTED", consumed_slots_per_method_seed1=dict.fromkeys(("B1", "B2", "B3"), 0),
                cost_profile=None, current_batch_manifest=None, best_feasible_plan=None,
                attempts={}, results={}, cache={}, inflight={}, completed_tasks=[], blockers=[],
                next_action="Run the frozen baseline and matched short evaluation")
            self.save()

    def save(self):
        physical.write_atomic(self.index, self.progress)

    def recover(self):
        for name, job in list(self.progress["inflight"].items()):
            directory = Path(job["directory"])
            with own_file(directory / "worker.lock"):
                path = directory / "result.json"
                old = receipt(path) if path.is_file() else None
                if old is None:
                    old = dict(id=name, status="INFRA_INTERRUPTED", physical_pass=False,
                               steps=job["budget"]["max_steps"], input_sha256=job["input_sha256"],
                               attempt_dir=str(directory), error="Previous worker exited without a committed result")
                self.settle(job, old)

    def result_path(self, name):
        return self.path / "results" / f"{name}.json"

    def result(self, name):
        result = receipt(self.result_path(name))
        index = Path(result["replay_source"]) if "replay_source" in result else (
            Path(result["attempt_dir"]) / result["raw_directory"])
        if result["raw_index_sha256"] != physical.sha(index / "index.json"):
            raise ValueError(f"Raw index checksum mismatch: {name}")
        return result

    def reserve(self, name, plan, case, horizon, *, validation=False, replicate=False):
        if not name or not name.isascii() or not name.replace("_", "").isalnum():
            raise ValueError("Candidate ID must contain only ASCII letters, numbers, and underscores")
        identity = physical.physical_identity(plan, case, horizon)
        if name in self.progress["results"]:
            existing = self.result(name)
            if existing["input_sha256"] != identity:
                raise ValueError(f"{name} belongs to a different experiment version")
            return existing, None
        if not replicate and identity in self.progress["cache"]:
            original = self.progress["cache"][identity]
            existing = self.result(original)
            raw = Path(existing["attempt_dir"]) / existing["raw_directory"]
            for block in physical.load_json(raw / "index.json")["blocks"]:
                if physical.sha(raw / block["file"]) != block["sha256"]:
                    raise ValueError(f"Raw cache block checksum mismatch: {original}/{block['file']}")
            alias = dict(existing, id=name, plan=plan.as_dict(), cached_from=original, steps=0)
            self.commit(alias, update_cache=False)
            return alias, None
        max_steps = physical.HORIZONS[horizon][1]
        if name in self.progress["inflight"]:
            raise ValueError(f"An attempt is already reserved for {name}")
        if (shutil.disk_usage(self.path).free < self.progress["minimum_free_bytes"]
                or self.progress.get("recorded_attempt_bytes", 0) >= self.progress["study_data_limit_bytes"]):
            raise RuntimeError("STUDY_DISK_LIMIT")
        if self.progress["used_physics_steps"] + self.progress["reserved_inflight_steps"] + max_steps > (
            self.progress["approved_physics_step_cap"] - (0 if validation else self.progress["validation_reserve_remaining_steps"])
        ):
            raise RuntimeError("STUDY_PHYSICS_BUDGET_EXHAUSTED")
        remaining_wall = self.progress["invocation_wall_s"] - (perf_counter() - self.started)
        if remaining_wall <= 0:
            raise RuntimeError("STUDY_SESSION_TIME_BUDGET_EXHAUSTED")
        attempt_number = self.progress["attempts"].get(name, 0) + 1
        directory = self.path / "runs" / name / f"attempt_{attempt_number:02d}"
        budget = dict(id=name, max_steps=max_steps, timeout_s=min(self.progress["run_timeout_s"][horizon], remaining_wall))
        job = dict(plan=plan.as_dict(), case=case, horizon=horizon, budget=budget, directory=str(directory),
                   input_sha256=identity, validation=validation, dispatched_epoch=time())
        self.progress["attempts"][name] = attempt_number
        self.progress["inflight"][name] = job
        self.progress["reserved_inflight_steps"] += max_steps
        if validation:
            self.progress["reserved_validation_inflight_steps"] += max_steps
        self.save()
        return None, job

    def commit(self, result, *, update_cache):
        name = result["id"]
        physical.write_atomic(self.result_path(name), dict(result=result, sha256=physical.digest(result)))
        self.progress["results"][name] = result["status"]
        if update_cache:
            self.progress["cache"].setdefault(result["input_sha256"], name)
        self.save()

    def settle(self, job, result):
        name = job["budget"]["id"]
        if name not in self.progress["inflight"]:
            raise ValueError(f"Attempt {name} has no active reservation")
        if result["id"] != name or result["input_sha256"] != job["input_sha256"]:
            raise ValueError(f"Result identity mismatch for {name}")
        count, maximum = result["steps"], job["budget"]["max_steps"]
        if not 0 <= count <= maximum:
            raise ValueError(f"Physical step count outside reservation for {name}")
        self.progress["used_physics_steps"] += count
        self.progress["recorded_attempt_bytes"] = self.progress.get("recorded_attempt_bytes", 0) + sum(
            path.stat().st_size for path in Path(job["directory"]).rglob("*") if path.is_file())
        self.progress["reserved_inflight_steps"] -= maximum
        if job["validation"]:
            self.progress["reserved_validation_inflight_steps"] -= maximum
            self.progress["validation_reserve_remaining_steps"] = max(
                0, self.progress["validation_reserve_remaining_steps"] - count)
        del self.progress["inflight"][name]
        if result["status"] != "INFRA_INTERRUPTED":
            self.commit(result, update_cache=True)
        else:
            self.progress["blockers"].append(dict(id=name, directory=job["directory"], error=result["error"]))
            self.save()
        return result

    def execute(self, name, plan, case="nominal", horizon="short", *, validation=False, replicate=False):
        cached, job = self.reserve(name, plan, case, horizon, validation=validation, replicate=replicate)
        if job is None:
            return cached
        result = self.settle(job, worker(job))
        if result["status"] == "INFRA_INTERRUPTED":
            raise RuntimeError(result["error"])
        details = result.get("metrics")
        metrics = "" if not details else f" Bω={details['B_omega_rad_s']:.8g} BR={details['B_R_rad']:.8g} L={details['L']:.8g}"
        print(f"{name}: {result['status']} ({result['steps']} steps){metrics}", flush=True)
        return result


def baseline(study, args):
    config = physical.scene_contract()
    for name, doc in (("scene_contract.json", config), ("baseline_plan.json", Plan().as_dict()),
                      ("experiment.json", DEFAULT_CONFIG)):
        path = CONFIG / name
        if not path.exists():
            physical.write_atomic(path, doc)
        elif physical.digest(doc) != physical.digest(physical.load_json(path)):
            raise ValueError(f"Frozen protocol differs from {path}")
    if args.only != "short":
        full = study.execute("B0_full", Plan(), horizon="post20", validation=True)
        if not full["physical_pass"]:
            raise RuntimeError(f"Baseline did not pass: {full['status']} ({full['stop_status']})")
    if args.only != "full":
        short = study.execute("B0_short", Plan())
        if not short["physical_pass"]:
            raise RuntimeError(f"Baseline short evaluation did not pass: {short['status']}")
        study.progress["cost_profile"] = short["timing"]
        study.save()


METHODS = ("B1", "B2", "B3")
SHAPES = ("L1", "L2", "R1", "R2")
PROBE_PROTOCOL = dict(variables=SHAPES, amplitudes_rad=[.15, -.15], optional_runs=0,
                      bounds_rule="Keep each passing endpoint. Halve only the extent of a rejected sign.",
                      actual_response_window="From t=0 through the earlier first lock or stop at equal ticks.",
                      actual_response_fixed_floor_rad=1e-5, candidate_scope="fixed B0 order and timing")
SELECTION = dict(weights=[.4, .4, .1, .1], full_initial=1, full_maximum=3,
                 ordering=["J", "actual second latch", "stable candidate ID"],
                 near_tie_rule="Within propagated baseline numerical error, prefer earlier latch.",
                 default_rule="Among formally passing joint gains, minimize J. Otherwise retain B0.",
                 extra_full_rule="On failure, continue through at most three. Also check a distinct joint gain tied in J.",
                 checks=[24, 48, 72, 96], nonnegative_scale_floor=[1e-6, 1e-6, 1e-3, 1e-8, 1e-8, 1e-8])


def trial_trace(result):
    return physical.read(Path(result["attempt_dir"]) / result["raw_directory"])


def freeze_baseline(study):
    n = physical.np
    baseline_full = study.result("B0_full")
    baseline_short = study.result("B0_short")
    reference_root = physical.ARCHIVE / "runs" / physical.CASES["nominal"]
    q = physical.load_json(reference_root / "qualification.json")
    assert physical.sha(reference_root / "raw/index.json") == q["raw_index_sha256"]
    old = physical.read(reference_root / "raw")
    full = trial_trace(baseline_full)
    short = trial_trace(baseline_short)
    old["load_left_local"] = old["load_local"]  # Legacy B/L/C/S never reads this auxiliary impulse field.
    base_qpos = physical.load_json(CONFIG / "scene_contract.json")["base_qpos_indices"]
    other = physical.measurements(old, q["latches"], base_qpos)["metrics"]
    for result in (baseline_full, baseline_short):
        assert result["physical_pass"]
        latches = result["qualification"]["latches"]
        assert [e["port"] for e in latches] == [e["port"] for e in q["latches"]]
        n.testing.assert_allclose([e["time_s"] for e in latches], [e["time_s"] for e in q["latches"]],
                                  rtol=0., atol=1e-8)
    errors = {}
    for key in ("qpos", "qvel", "rho_left", "rho_ports"):
        errors[key] = float(n.max(n.abs(full[key] - old[key])))
        count = len(short[key]) - int(key == "rho_ports")
        errors[key + "_short_vs_full"] = float(n.max(n.abs(short[key][:count] - full[key][:count])))
        if errors[key] > 2e-8 or errors[key + "_short_vs_full"] > 2e-10:
            raise ValueError(f"Baseline trajectory regression exceeds predeclared tolerance: {key}, {errors}")
    now = baseline_short["metrics"]
    names = ("B_omega_rad_s", "B_R_rad", "L", "C_left_Ns", "C_right_Ns", "S_integral_Js")
    def values(metrics):
        return [metrics["B_omega_rad_s"], metrics["B_R_rad"], metrics["L"], *metrics["C_normal_Ns"],
                metrics["S_integral_Js"]]
    floor = SELECTION["nonnegative_scale_floor"]
    scales = dict(zip(names, n.maximum(values(now), floor)))
    epsilon = n.maximum([1e-8]*3 + [1e-10]*3, 10*n.abs(n.array(values(now)) - values(other)))
    epsilon_B = max(1e-6, .5*(epsilon[0]/scales[names[0]] + epsilon[1]/scales[names[1]]))
    epsilon_J = max(1e-6, float(2*n.dot([.2, .2, .4, .05, .05, .1], epsilon/n.array(list(scales.values())))))
    recorded_comparators = {}
    for name in ("public2ms", "right_reference"):
        folder = physical.ARCHIVE / "runs" / physical.CASES[name]
        cfg = physical.load_json(folder / "effective_config.json")["effective"]
        result = physical.load_json(folder / "case_result.json")
        recorded_comparators[name] = dict(case=cfg["case"], status=result["status"],
                                          latches=result["latches"], full_rho=result["actual_rho_full"],
                                          sensing=cfg["sensors"])
    contract = dict(
        baseline_identity=baseline_short["input_sha256"], measurements=now,
        scales=scales, epsilon_B=epsilon_B, epsilon_L=float(epsilon[2]), epsilon_J=epsilon_J,
        per_quantity_epsilon=dict(zip(names, epsilon)), trajectory_error=errors,
        historical_baseline_fields=dict(zip(names, values(other))), archived_regression=recorded_comparators,
        selection=SELECTION, cost_profile=baseline_short["timing"], probe_protocol=PROBE_PROTOCOL,
    )
    path = study.path / "controls_frozen.json"
    if path.exists() and physical.digest(physical.load_json(path)) != physical.digest(contract):
        raise ValueError("Baseline scale or acceptance protocol changed after freezing")
    physical.write_atomic(path, contract)
    study.progress.update(phase="P1", cost_profile=baseline_short["timing"], physical_status="PASS",
                          next_action="Run the eight preregistered shape sensitivity probes")
    if "P0" not in study.progress["completed_tasks"]:
        study.progress["completed_tasks"].append("P0")
    for issue in study.progress["blockers"]:
        if issue["id"] == "B0_full" and "recovered_input_sha256" in baseline_full:
            issue["resolved"] = "Existing physical evidence checksum-verified and repackaged; no additional steps."
    study.save()
    print(f"B0 regression accepted: maximum qpos delta {errors['qpos']:.3g}, "
          f"short evaluation {baseline_short['timing']['total_s']:.1f} s", flush=True)
    return contract


def score(result, contract):
    if not result["physical_pass"] or not result["metrics"]:
        return None
    m, s = result["metrics"], contract["scales"]
    b = .5*(m["B_omega_rad_s"]/s["B_omega_rad_s"])**2 + .5*(m["B_R_rad"]/s["B_R_rad"])**2
    l = (m["L"]/s["L"])**2
    c = .5*((m["C_normal_Ns"][0]/s["C_left_Ns"])**2 + (m["C_normal_Ns"][1]/s["C_right_Ns"])**2)
    relative = (m["S_integral_Js"]/s["S_integral_Js"])**2
    return dict(B=float(b**.5), normalized_B_squared=b, normalized_L_squared=l, C=c, S=relative,
                J=.4*b + .4*l + .1*c + .1*relative)


def paired_delta(result, baseline_result, contract):
    a, b = score(result, contract), score(baseline_result, contract)
    return a["B"] - b["B"], result["metrics"]["L"] - baseline_result["metrics"]["L"]


def compare_trace(one, two, contract):
    n = physical.np
    if one["status"] != two["status"] or one["stop_status"] != two["stop_status"]:
        raise ValueError("Parallel physical outcome mismatch")
    a, b = trial_trace(one), trial_trace(two)
    for key in ("latch_requested", "latch_approved", "latch_applied"):
        n.testing.assert_array_equal(a[key], b[key])
    for key in ("time_s", "qpos", "qvel", "arm_shape_angle_actual_rad", "rho_ports"):
        n.testing.assert_allclose(a[key], b[key], atol=2e-10, rtol=0.)
    if one["physical_pass"]:
        db, dl = paired_delta(one, two, contract)
        if abs(db) > contract["epsilon_B"] or abs(dl) > contract["epsilon_L"]:
            raise ValueError("Parallel B/L mismatch")


def execute_many(study, definitions, workers, *, measured=False, replicate=False):
    if workers == 1 and not measured:
        return [study.execute(item["id"], Plan(**item["plan"]), item.get("case", "nominal"),
                              item.get("horizon", "short"), validation=item.get("validation", False),
                              replicate=replicate) for item in definitions]

    from concurrent.futures import ProcessPoolExecutor, as_completed
    from multiprocessing import get_context

    results = {}
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("spawn")) as pool:
        inflight = {}
        for item in definitions:
            if len(inflight) >= workers:
                future = next(as_completed(inflight))
                job = inflight.pop(future)
                result = study.settle(job, future.result())
                if result["status"] == "INFRA_INTERRUPTED":
                    raise RuntimeError(result["error"])
                results[result["id"]] = result
                print(f"{result['id']}: {result['status']} ({result['steps']} steps)", flush=True)
            cached, job = study.reserve(item["id"], Plan(**item["plan"]), item.get("case", "nominal"),
                                        item.get("horizon", "short"), validation=item.get("validation", False),
                                        replicate=replicate)
            if job is None:
                results[item["id"]] = cached
            else:
                inflight[pool.submit(worker, job)] = job
        for future in as_completed(inflight):
            result = study.settle(inflight[future], future.result())
            if result["status"] == "INFRA_INTERRUPTED":
                raise RuntimeError(result["error"])
            results[result["id"]] = result
            print(f"{result['id']}: {result['status']} ({result['steps']} steps)", flush=True)
    return [results[item["id"]] for item in definitions]


def probes(study, args):
    n = physical.np
    contract = freeze_baseline(study) if not (study.path / "controls_frozen.json").exists() else (
        physical.load_json(study.path / "controls_frozen.json"))
    reference = study.result("B0_short")
    assert contract["baseline_identity"] == reference["input_sha256"]
    manifest = []
    for k, shape in enumerate(SHAPES):
        for suffix, amplitude in zip(("pos", "neg"), PROBE_PROTOCOL["amplitudes_rad"]):
            vector = list(Plan().vector)
            vector[k+2] = amplitude
            manifest.append(dict(id=f"probe_{shape}_{suffix}", coefficient=shape, amplitude=amplitude,
                                 plan=Plan.from_vector("LEFT_FIRST", vector).as_dict()))
    physical.write_atomic(study.path / "probe_manifest.json", dict(protocol=PROBE_PROTOCOL, jobs=manifest))

    first = study.execute(manifest[0]["id"], Plan(**manifest[0]["plan"]))
    if args.first_only:
        return
    if study.progress["parallel_check"] == "NOT_TESTED" and args.workers > 1:
        started = perf_counter()
        reps = [dict(id="parallel_B0", plan=reference["plan"]), dict(id="parallel_shape", plan=first["plan"])]
        try:
            repeats = execute_many(study, reps, 2, measured=True, replicate=True)
            parallel_elapsed = perf_counter() - started
            for old, new in zip((reference, first), repeats):
                compare_trace(old, new, contract)
            speedup = (reference["timing"]["total_s"] + first["timing"]["total_s"]) / parallel_elapsed
            status = "PASS" if speedup > 1.1 else "NO_SPEEDUP"
            physical.write_atomic(study.path / "parallel_check.json", dict(
                status=status, matched=["event sequence", "physical qualification", "B/L", "qpos/qvel", "shape", "load"],
                serial_wall_s=reference["timing"]["total_s"] + first["timing"]["total_s"],
                simultaneous_wall_s=parallel_elapsed, speedup=speedup, workers=2,
                reference_ids=[reference["id"], first["id"]], repeat_ids=[r["id"] for r in repeats]))
        except (AssertionError, ValueError) as exc:
            status = "MISMATCH"
            physical.write_atomic(study.path / "parallel_check.json", dict(status=status, error=repr(exc)))
        study.progress["parallel_check"] = status
        study.save()

    workers = args.workers if study.progress["parallel_check"] == "PASS" else 1
    study.progress["workers"] = workers
    study.save()
    records = [first, *execute_many(study, manifest[1:], workers)]
    b0 = trial_trace(reference)
    b0_first = int(round(reference["qualification"]["latches"][0]["time_s"] / physical.DT))
    response, bounds = [], []
    for item, record in zip(manifest, records):
        trace = trial_trace(record)
        events = record["qualification"]["latches"]
        end = min(b0_first, len(trace["time_s"])-1, int(round(events[0]["time_s"]/physical.DT)) if events else b0_first)
        delta = physical.wrap_angle(trace["arm_shape_angle_actual_rad"][:end+1] -
                                    b0["arm_shape_angle_actual_rad"][:end+1])
        peak = n.max(n.abs(delta), axis=0)
        response.append(dict(id=item["id"], coefficient=item["coefficient"], amplitude_rad=item["amplitude"],
                             status=record["status"], evaluation_ticks=end+1, actual_delta_peak_rad=peak,
                             actual_delta_rms_rad=n.sqrt(n.mean(delta**2, axis=0)), shape=record["shape"],
                             score=score(record, contract),
                             delta_B_L=paired_delta(record, reference, contract) if record["physical_pass"] else None,
                             events=record["events"], safety=record["safety"]))

    for k in range(len(SHAPES)):
        positive, negative = response[2*k:2*k+2]
        peak = max(r["actual_delta_peak_rad"][k//2] for r in (positive, negative))
        if peak <= PROBE_PROTOCOL["actual_response_fixed_floor_rad"]:
            raise ValueError(f"Shape coefficient {SHAPES[k]} failed to move its own arm")
        bounds.append([-.15 if negative["status"] == "SAFE_COMPLETE_PREFIX" else -.075,
                       +.15 if positive["status"] == "SAFE_COMPLETE_PREFIX" else +.075])
    frozen = dict(bounds=bounds, ranges_sha256=physical.digest(bounds), probe_trials=response,
                  protocol=PROBE_PROTOCOL, search_seed=1)
    prior = study.path / "ranges_frozen.json"
    if prior.exists() and physical.digest(physical.load_json(prior)) != physical.digest(frozen):
        raise ValueError("Shape ranges already frozen with different evidence")
    physical.write_atomic(prior, frozen)
    for label in ("P1", "shape_sensitivity"):
        if label not in study.progress["completed_tasks"]:
            study.progress["completed_tasks"].append(label)
    study.progress.update(phase="P2", next_action="Evaluate one balanced 24-slot batch per method")
    study.save()
    print(f"Four coefficient responses verified. Frozen bounds: {bounds}", flush=True)


def rank_candidates(results, contract):
    candidates = [(result, score(result, contract)) for result in results if result["physical_pass"]]
    # Form successive ties around the minimum remaining J, independent of input order.
    ranked = []
    candidates.sort(key=lambda row: (row[1]["J"], row[0]["id"]))
    while candidates:
        best = candidates[0][1]["J"]
        end = next((i for i, row in enumerate(candidates)
                    if row[1]["J"] > best + contract["epsilon_J"]), len(candidates))
        group, candidates = candidates[:end], candidates[end:]
        ranked.extend(row[0] for row in sorted(group, key=lambda row:
                      (row[0]["qualification"]["latches"][-1]["time_s"], row[0]["id"])))
    return ranked


def pareto(results, contract):
    points = [(r["id"], score(r, contract)["B"], r["metrics"]["L"]) for r in results if r["physical_pass"]]
    return [dict(id=name, B=b, L=l) for name, b, l in points
            if not any(other_b <= b and other_l <= l and (other_b < b or other_l < l)
                       for _, other_b, other_l in points)]


def latin_hypercube(rng, size, dims):
    n = physical.np
    if size == 0:
        return n.empty((0, dims))
    return n.column_stack([(rng.permutation(size) + rng.random(size)) / size for _ in range(dims)])


def batch_jobs(method, seed, number, bounds, count, past, contract):
    from .plan import ORDERS, TIME_BOUNDS

    n = physical.np
    if method == "B1":
        dims = [0, 1]
    elif method == "B2":
        dims = [2, 3, 4, 5]
    else:
        dims = list(range(6))
    axis = n.array([*TIME_BOUNDS, *bounds["bounds"]])[dims]
    centre = n.array(Plan().vector)
    orders = ORDERS[:1] if method == "B2" else ORDERS
    jobs = []
    for order_index, order in enumerate(orders):
        local_count = count // len(orders)
        rng = n.random.default_rng(n.random.SeedSequence([seed, number, METHODS.index(method), order_index]))
        feasible = rank_candidates([r for r in past if r["plan"]["mode_order"] == order], contract)
        exploiter = centre[dims] if not feasible else n.asarray(Plan(**feasible[0]["plan"]).vector)[dims]
        anchor = int(number == 1)
        near_count = (local_count - anchor + 1) // 2
        radius = .22 if number == 1 else .30 * (.8**(number-2))
        near_low = n.maximum(axis[:, 0], exploiter - radius*n.diff(axis, axis=1)[:, 0])
        near_high = n.minimum(axis[:, 1], exploiter + radius*n.diff(axis, axis=1)[:, 0])
        local = near_low + latin_hypercube(rng, near_count, len(dims))*(near_high - near_low)
        broad = axis[:, 0] + latin_hypercube(rng, local_count-anchor-near_count, len(dims))*(axis[:, 1]-axis[:, 0])
        candidates = [centre[dims]] * anchor + list(local) + list(broad)
        for offset, params in enumerate(candidates):
            reference = centre.copy()
            reference[dims] = params
            plan = Plan.from_vector(order, reference, optimizer_seed=seed, search_bounds_id=bounds["ranges_sha256"])
            ordinal = order_index * local_count + offset
            jobs.append(dict(id=f"s{seed:02d}_b{number:02d}_{method}_{ordinal:03d}", method=method,
                             ordinal=ordinal, plan=plan.as_dict(), sensor_seed=61813))
    return jobs


def load_search(study, seed):
    paths = sorted((study.path / "batches").glob(f"s{seed:02d}_b*_summary.json"))
    return [physical.load_json(path) for path in paths]


def write_candidates(study, seed):
    import csv
    import io

    summary = load_search(study, seed)
    rows = [line for batch in summary for line in batch["rows"]]
    if not rows:
        return
    output = io.StringIO(newline="")
    fields = ("id", "method", "status", "cached_from", "steps", "order", "T_a_s", "stagger_s",
              "a_L1_rad", "a_L2_rad", "a_R1_rad", "a_R2_rad", "B_omega_rad_s", "B_R_rad",
              "B", "L", "C", "S", "J", "t_latch2_s", "input_sha256")
    writer = csv.DictWriter(output, fieldnames=fields, extrasaction="ignore")
    writer.writeheader()
    writer.writerows(rows)
    target = study.path / ("candidates.csv" if seed == 1 else f"candidates_seed{seed}.csv")
    temp = target.with_suffix(".pending")
    with temp.open("w", encoding="utf-8", newline="") as stream:
        stream.write(output.getvalue())
    temp.replace(target)


def optimize(study, args):
    import inspect

    seed = args.seed
    if seed not in study.progress["released_seeds"]:
        raise ValueError(f"Seed {seed} has not been released under the stage contract")
    contract = physical.load_json(study.path / "controls_frozen.json")
    bounds = physical.load_json(study.path / "ranges_frozen.json")
    workers = args.workers or study.progress["workers"]
    if workers > 1 and study.progress["parallel_check"] != "PASS":
        raise ValueError("Parallel candidate execution requires the two-worker P1 check")
    source_hash = physical.digest([inspect.getsource(f) for f in (batch_jobs, latin_hypercube, rank_candidates, score)])
    search_identity = dict(code=physical.code_identity(), source_sha256=source_hash, ranges=bounds["ranges_sha256"],
                           controls_sha256=physical.digest(contract), seed=seed, workers_independent=True,
                           methods=METHODS, batch_size=24, checkpoint_slots=[24, 48, 72, 96],
                           local_and_broad="Randomized Latin hypercube, centred locally on the per-order prior winner",
                           shared="One nominal B0 timing anchor per eligible order in batch 1. No cross-method winners.",
                           rng="PCG64 SeedSequence(search seed, batch number, method index, order index)",
                           observations="Frozen L01; seed 61813 across all paired physics")
    protocol_path = study.path / f"search_seed{seed}_protocol.json"
    if protocol_path.exists() and physical.digest(physical.load_json(protocol_path)) != physical.digest(search_identity):
        raise ValueError("Search generation or evaluation identity changed")
    physical.write_atomic(protocol_path, search_identity)

    previous = load_search(study, seed)
    for item in previous:
        tag = f"s{seed:02d}_b{item['checkpoint_slots']//24:02d}"
        manifest_path = study.path / "batches" / f"{tag}_manifest.json"
        cached_manifest = physical.load_json(manifest_path)
        if (physical.digest(dict(cached_manifest, updated_optimizer=False)) != item["manifest_sha256"]
                or not item["updated_optimizer"]):
            raise ValueError(f"Completed batch is inconsistent: {tag}")
        if not cached_manifest["updated_optimizer"]:
            physical.write_atomic(manifest_path, dict(cached_manifest, updated_optimizer=True))
    if previous:
        write_candidates(study, seed)
    past = {method: [study.result(row["id"]) for group in previous for row in group["rows"] if row["method"] == method]
            for method in METHODS}
    first = len(previous) + 1
    for batch in range(first, min(first + args.batches, 5)):
        tag = f"s{seed:02d}_b{batch:02d}"
        path = study.path / "batches" / f"{tag}_manifest.json"
        if path.is_file():
            manifest = physical.load_json(path)
            if manifest["protocol_sha256"] != physical.digest(search_identity):
                raise ValueError("Incomplete batch uses a different protocol")
        else:
            jobs = [job for method in METHODS for job in batch_jobs(method, seed, batch, bounds, 24, past[method], contract)]
            manifest = dict(protocol_sha256=physical.digest(search_identity), jobs=jobs, updated_optimizer=False)
            physical.write_atomic(path, manifest)
        study.progress.update(current_batch_manifest=str(path.relative_to(study.path)), phase="P2",
                              next_action="Finish the frozen manifest and aggregate in stable candidate order")
        study.save()
        results = execute_many(study, manifest["jobs"], workers)
        rows = []
        for job, result in zip(manifest["jobs"], results):
            m = result["metrics"] or {}
            t2 = result["qualification"]["latches"][-1]["time_s"] if result["physical_pass"] else None
            p = Plan(**job["plan"])
            row = dict(zip(("T_a_s", "stagger_s", "a_L1_rad", "a_L2_rad", "a_R1_rad", "a_R2_rad"), p.vector))
            rows.append(dict(**row, id=result["id"], method=job["method"], order=p.mode_order,
                             status=result["status"], cached_from=result.get("cached_from"),
                             steps=result["steps"], t_latch2_s=t2, input_sha256=result["input_sha256"],
                             B_omega_rad_s=m.get("B_omega_rad_s"), B_R_rad=m.get("B_R_rad"),
                             L=m.get("L"), **(score(result, contract) or {})))
            past[job["method"]].append(result)
        base = study.result("B0_short")
        metrics = {}
        for method, trials in past.items():
            eligible = rank_candidates(trials, contract)
            metrics[method] = dict(slots=len(trials), physically_evaluated=sum("cached_from" not in r for r in trials),
                                   steps=sum(r["steps"] for r in trials), passed=len(eligible),
                                   next_validation=[r["id"] for r in eligible
                                                    if r["input_sha256"] != base["input_sha256"]][:3],
                                   pareto=pareto([base, *trials], contract))
        summary = dict(seed=seed, checkpoint_slots=batch*24, methods=metrics, rows=rows, updated_optimizer=True,
                       manifest_sha256=physical.digest(manifest))
        physical.write_atomic(study.path / "batches" / f"{tag}_summary.json", summary)
        manifest["updated_optimizer"] = True
        physical.write_atomic(path, manifest)
        if seed == 1:
            study.progress["consumed_slots_per_method_seed1"] = dict.fromkeys(METHODS, batch*24)
        study.progress.update(current_batch_manifest=None,
                              next_action=f"Validate candidates at common {batch*24}-slot checkpoint")
        study.save()
        write_candidates(study, seed)
        print(f"Seed {seed}, {batch*24} slots per method: "
              + ", ".join(f"{method} {value['passed']} feasible" for method, value in metrics.items()), flush=True)


def science_status(result, baseline_result, contract):
    if not result["physical_pass"]:
        return "INCONCLUSIVE"
    b, l = paired_delta(result, baseline_result, contract)
    eb, el = contract["epsilon_B"], contract["epsilon_L"]
    if b < -eb and l < -el:
        return "JOINT_GAIN"
    if (b < -eb and l > el) or (b > eb and l < -el):
        return "TRADEOFF"
    return "NO_GAIN"


def validate(study, args):
    seed = args.seed
    summaries = load_search(study, seed)
    if not summaries:
        raise ValueError("A complete common search checkpoint is required")
    last = summaries[-1]
    checkpoint = last["checkpoint_slots"]
    contract = physical.load_json(study.path / "controls_frozen.json")
    base = study.result("B0_full")
    short_base = study.result("B0_short")
    active = {method: [] for method in METHODS}
    selected = {"B0": base}
    tried = {method: [] for method in METHODS}
    prior_ids = {method: {ident for ident in study.progress["attempts"]
                           if ident.startswith(f"verify_s{seed:02d}_b") and f"_{method}_" in ident}
                 for method in METHODS}

    for method in METHODS:
        ids = last["methods"][method]["next_validation"]
        active[method] = [study.result(name) for name in ids]
    for attempt in range(3):
        suite = []
        for method in METHODS:
            if attempt >= len(active[method]) or (method in selected and science_status(selected[method], base, contract) == "JOINT_GAIN"):
                continue
            item = active[method][attempt]
            validation_id = f"verify_{item['id']}"
            if validation_id not in prior_ids[method] and len(prior_ids[method]) >= SELECTION["full_maximum"]:
                continue
            if method in selected:
                best = selected[method]["short_score"]
                if (science_status(item, short_base, contract) != "JOINT_GAIN"
                        or abs(score(item, contract)["J"] - best) > contract["epsilon_J"]):
                    continue
            suite.append(dict(id=validation_id, plan=item["plan"], horizon="post20",
                              validation=True, method=method, candidate=item["id"]))
            prior_ids[method].add(validation_id)
        if not suite:
            continue
        # Full validation is sequential so decision timing remains separately interpretable.
        trials = execute_many(study, suite, 1)
        for item, full in zip(suite, trials):
            method = item["method"]
            parent = study.result(item["candidate"])
            score_at_checkpoint = score(parent, contract)
            tried[method].append(dict(search_id=parent["id"], validation_id=full["id"], status=full["status"]))
            if full["physical_pass"]:
                db, dl = paired_delta(full, parent, contract)
                if abs(db) > contract["epsilon_B"] or abs(dl) > contract["epsilon_L"]:
                    raise ValueError(f"Complete validation disagrees with matched short physical prefix: {full['id']}")
                selected[method] = dict(full, search_id=parent["id"], short_score=score_at_checkpoint["J"])
    earlier = sorted(study.path.glob(f"seed{seed}_checkpoint*_validation.json"),
                     key=lambda path: int(path.stem.split("checkpoint")[1].split("_")[0]))
    for method in METHODS:
        if method in selected:
            continue
        previous = next((row for path in reversed(earlier)
                         for row in [physical.load_json(path)["selected"][method]]
                         if not row["used_baseline"]), None)
        selected[method] = base if previous is None else dict(study.result(previous["id"]), search_id=previous["short_id"])

    tiers = {method: science_status(run, base, contract) for method, run in selected.items()}
    gains = [method for method in METHODS if tiers[method] == "JOINT_GAIN"]
    default = min(gains, key=lambda method: score(selected[method], contract)["J"]) if gains else "B0"
    plan = selected[default]["plan"]
    summary = dict(seed=seed, checkpoint=checkpoint, baseline="B0_full", default_method=default,
                   selected={key: dict(id=run["id"], short_id=run.get("search_id"), used_baseline=(
                       key != "B0" and run["id"] == base["id"]), score=score(run, contract),
                       delta_B_L=paired_delta(run, base, contract), scientific_status=tiers[key])
                             for key, run in selected.items()}, validation_attempts=tried,
                   costs=last["methods"], parameters=plan)
    validation_path = study.path / f"seed{seed}_checkpoint{checkpoint}_validation.json"
    physical.write_atomic(validation_path, summary)
    if seed == 1:
        physical.write_atomic(study.path / f"frozen_plan_seed1_checkpoint{checkpoint}.json", plan)
        study.progress.update(best_feasible_plan=plan, physical_status="PASS", scientific_status=tiers["B3"],
                              phase="P4", next_action="Review B0–B3 evidence, complete matched replays and robustness")
        key = f"P2_seed1_checkpoint{checkpoint}"
        if key not in study.progress["completed_tasks"]:
            study.progress["completed_tasks"].append(key)
        study.save()
    print(f"Seed {seed}: B1={tiers['B1']} B2={tiers['B2']} B3={tiers['B3']}; default={default}", flush=True)


P5_PROTOCOL = dict(
    fixed_cases=["nominal", "public2ms", "delay10", "inertia25", "com_inertia",
                 *[f"BT{i:02d}" for i in range(1, 11)]],
    historical_cases="BT01–BT10, previously observed, retained as a historical regression set",
    paired_reference="B0 and the same frozen seed-1 plan, same archived sensor configuration per case",
    longhold_selection="Nominal and the passing nonnominal fixed-plan run with the highest full peak port utilization. Ties use the listed case order.",
    instance_selection=dict(ids=["BT01", "BT06"], rule="First ID in each consecutive five-instance block of the fixed historical registry; independent of outcomes.",
                            release="Only if evidence supports testing a claim about observation-conditioned replanning."),
    holdout="No new holdout was released; historical regression yields no holdout inference.",
)


def predeclare_p5(study, args):
    path = study.path / "p5_protocol.json"
    if path.exists() and physical.digest(physical.load_json(path)) != physical.digest(P5_PROTOCOL):
        raise ValueError("P5 protocol was already frozen")
    if not path.exists():
        physical.write_atomic(path, P5_PROTOCOL)


def latest_validation(study):
    snapshots = sorted(study.path.glob("seed1_checkpoint*_validation.json"),
                       key=lambda path: int(path.stem.split("checkpoint")[1].split("_")[0]))
    if not snapshots:
        raise ValueError("Complete the seed-1 B0–B3 validation first")
    return physical.load_json(snapshots[-1])


def replay_record(study, source):
    from unittest.mock import patch

    physical.legacy()
    from .adapter import Step2Adapter
    from tools import symmetric_dual_replay as referee

    name = "replay_v2_" + source["id"]
    plan = Plan(**source["plan"])
    prior, job = study.reserve(name, plan, source["case"], source["horizon"], validation=True, replicate=True)
    if job is None:
        return prior
    path = Path(job["directory"])
    run = Path(source["attempt_dir"]) / "runs/capture"
    trace = trial_trace(source)
    config = physical.load_json(run / "config.json")
    xml = (run / "model.xml").read_bytes().decode("utf-8")
    adapter = Step2Adapter(plan, physical.case_config(source["case"], plan))
    original = physical.mujoco.mj_step
    count = 0
    start = perf_counter()

    def counted_step(model, data, nstep=1):
        nonlocal count
        if count + nstep > job["budget"]["max_steps"] or perf_counter() - start > job["budget"]["timeout_s"]:
            raise TimeoutError("Replay exceeded its registered resource allocation")
        count += nstep
        return original(model, data, nstep)

    def no_integration(*args, **kwargs):
        raise RuntimeError("Public-input readback may not integrate the physical plant")

    def fixed_input_plant(xml, *args, **kwargs):
        return adapter.truth_plant(xml)

    report = dict(id=name, input_sha256=job["input_sha256"], source_id=source["id"],
                  raw_index_sha256=source["raw_index_sha256"], replay_source=str(run / "raw"),
                  status="REPLAY_FAIL", physical_pass=False, attempt_dir=str(path))
    try:
        with patch.object(referee, "Plant", fixed_input_plant), patch.object(physical.mujoco, "mj_step", counted_step):
            fixed, dynamics = referee.fixed_input(xml, config, trace)
        with patch.object(referee, "Policy", adapter.policy_factory), patch.object(physical.mujoco, "mj_step", no_integration):
            public = referee.control_time(xml, config, trace)
        actual = [{"time_s": row["time_s"], "port": row["port"]} for row in source["qualification"]["latches"]]
        if fixed["activated_ports"] != actual:
            raise ValueError("Independent replay changed latch events")
        report.update(status="REPLAY_PASS", physical_pass=True, fixed=fixed, dynamics=dynamics, public=public,
                      q_hold_rad=adapter.policy.app.q_hold)
    except Exception as exc:
        import traceback
        report.update(error=repr(exc), exception_traceback=traceback.format_exc())
    report.update(steps=count, replay_wall_s=perf_counter() - start)
    physical.write_atomic(path / "result.json", dict(result=report, sha256=physical.digest(report)))
    checked = study.settle(job, report)
    print(f"{name}: {checked['status']} ({count} independently integrated steps)", flush=True)
    return checked


def replays(study, args):
    core = latest_validation(study)
    ids = [core["baseline"], core["selected"][core["default_method"]]["id"]]
    if args.include_joint:
        ids.append(core["selected"]["B3"]["id"])
    if args.include_long:
        path = study.path / "longhold.json"
        ids.extend(row["id"] for row in physical.load_json(path)["runs"] if row["physical_pass"])
    old_path = study.path / "replay_summary.json"
    if old_path.exists():
        previous = physical.load_json(old_path)
        preserved = study.path / "replay_v1_summary.json"
        if not preserved.exists() and any(
            Path(row["result"]).name.startswith("replay_") and not Path(row["result"]).name.startswith("replay_v2_")
            for row in previous
        ):
            physical.write_atomic(preserved, previous)
    records = [replay_record(study, study.result(name)) for name in dict.fromkeys(ids)]
    physical.write_atomic(study.path / "replay_summary.json", [
        dict(source=record["source_id"], status=record["status"], steps=record["steps"],
             result=str(study.result_path(record["id"]).relative_to(study.path))) for record in records])
    if any(record["status"] != "REPLAY_PASS" for record in records):
        raise ValueError("An independent replay failed; inspect the preserved replay result")
    if "replays" not in study.progress["completed_tasks"]:
        study.progress["completed_tasks"].append("replays")
    study.save()


def ablations(study, args):
    from dataclasses import replace

    core = latest_validation(study)
    joint = study.result(core["selected"]["B3"]["id"])
    plan = Plan(**joint["plan"])
    status = "APPLICABLE" if any(coef for arm in plan.coefficients for coef in arm) else "ZERO_SHAPE_AT_SELECTED_B3"
    controls = physical.load_json(study.path / "controls_frozen.json")
    table = []
    if status == "APPLICABLE":
        anchor = Plan()
        deletions = dict(drop_shape=replace(plan, left_shape_coefficients=(0., 0.), right_shape_coefficients=(0., 0.)),
                         drop_timing_order=replace(plan, mode_order=anchor.mode_order,
                             approach_duration_s=anchor.approach_duration_s, port_stagger_s=anchor.port_stagger_s))
        for label, altered in deletions.items():
            row = study.execute(f"ablation_{core['checkpoint']}_{label}", altered, horizon="post20", validation=True)
            table.append(dict(deletion=label, id=row["id"], status=row["status"],
                              metrics=row["metrics"], plan=row["plan"], score=score(row, controls)))
    physical.write_atomic(study.path / "p4_ablation.json", dict(
        seed=1, checkpoint=core["checkpoint"], status=status, joint_plan_id=joint["id"], frozen_plan_deletions=table,
        equal_budget_reoptimizations={method: core["selected"][method] for method in ("B1", "B2")},
        scope="Fixed-plan deletions answer dependence at the selected solution; B1/B2 reoptimize under restricted spaces."))
    if "P4" not in study.progress["completed_tasks"]:
        study.progress["completed_tasks"].append("P4")
    study.save()


def extend_validation_reserve(study, required, reason):
    progress = study.progress
    increase = required - progress["validation_reserve_remaining_steps"]
    if increase <= 0:
        return
    if progress["used_physics_steps"] + progress["reserved_inflight_steps"] + required > progress["approved_physics_step_cap"]:
        raise RuntimeError("STUDY_VALIDATION_RESERVE_UNAVAILABLE")
    progress["validation_reserve_remaining_steps"] += increase
    progress.setdefault("validation_reserve_adjustments", []).append(dict(extra_steps=increase, reason=reason))
    study.save()


def robustness(study, args):
    protocol = physical.load_json(study.path / "p5_protocol.json")
    core = latest_validation(study)
    plan = core["parameters"]
    plan_ID = physical.digest(plan)
    path = study.path / "p5a_fixed_plan.json"
    if path.exists() and physical.load_json(path)["frozen_plan_sha256"] != plan_ID:
        raise ValueError("A different seed-1 plan already owns the fixed-plan test suite")
    cases = protocol["fixed_cases"]
    jobs = [dict(id=f"P5A_{case}_{method}", case=case, plan=current, horizon="post20", validation=True)
            for case in cases for method, current in (("B0", Plan().as_dict()), ("fixed", plan))]
    remaining = sum(job["id"] not in study.progress["results"] for job in jobs)
    extend_validation_reserve(study, remaining*13_000 + 2*33_000 + 2*33_000 + 3*13_000,
                              "Fixed-plan paired pressure suite, two long holds, and checked replays")
    physical.write_atomic(study.path / "p5a_manifest.json", dict(frozen_plan_sha256=plan_ID, jobs=jobs))
    rows = execute_many(study, jobs, study.progress["workers"])
    table = []
    scientific = physical.load_json(study.path / "controls_frozen.json")
    for i, case in enumerate(cases):
        b0, fixed = rows[2*i:2*i+2]
        cases_meta = physical.case_config(case, Plan(**plan))
        def short_ref(run):
            return dict(id=run["id"], physical_pass=run["physical_pass"], status=run["status"],
                        stop_status=run["stop_status"], cached_from=run.get("cached_from"), steps=run["steps"],
                        L=None if run["metrics"] is None else run["metrics"]["L"],
                        full_peak_rho=max(run["safety"]["max_rho"]),
                        B=None if score(run, scientific) is None else score(run, scientific)["B"])
        table.append(dict(case=case, archived_case=cases_meta["case"], observation=cases_meta["measurement"],
                          published_sensor_contract=cases_meta["sensors"], B0=short_ref(b0), fixed=short_ref(fixed)))
    physical.write_atomic(path, dict(protocol="P5-A fixed plan", plan=plan, frozen_plan_sha256=plan_ID,
                                    default_method=core["default_method"], cases=len(cases), rows=table))
    if "P5-A" not in study.progress["completed_tasks"]:
        study.progress["completed_tasks"].append("P5-A")
    study.progress.update(phase="P5", next_action="Run the declared nominal and pressure 60 s checks")
    study.save()
    print(f"P5-A fixed plan: {sum(pair['fixed']['physical_pass'] for pair in table)}/{len(cases)}; "
          f"B0: {sum(pair['B0']['physical_pass'] for pair in table)}/{len(cases)}", flush=True)


def longhold(study, args):
    table = physical.load_json(study.path / "p5a_fixed_plan.json")
    paired = [row for row in table["rows"] if row["case"] != "nominal" and row["fixed"]["physical_pass"]]
    pressure = max(paired, key=lambda row: row["fixed"]["full_peak_rho"]) if paired else None
    cases = ["nominal"] + ([] if pressure is None else [pressure["case"]])
    plan = Plan(**table["plan"])
    facts = []
    for case in cases:
        record = study.execute(f"long60_{case}", plan, case, "post60", validation=True)
        facts.append(dict(case=case, id=record["id"], status=record["status"], end_s=record["end_s"],
                          physical_pass=record["physical_pass"], relative=record["qualification"]["relative"],
                          diagnostics=record["diagnostics"]))
    physical.write_atomic(study.path / "longhold.json", dict(
        source="P5-A", protocol=P5_PROTOCOL["longhold_selection"], runs=facts,
        absence_reason="No passing nonnominal P5-A case" if pressure is None else None))
    if "60 s checks" not in study.progress["completed_tasks"]:
        study.progress["completed_tasks"].append("60 s checks")
    study.save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=DEFAULT_STUDY)
    commands = parser.add_subparsers(dest="command", required=True)
    cli = commands.add_parser("baseline")
    cli.add_argument("--only", choices=("full", "short", "both"), default="both")
    cli.set_defaults(action=baseline)
    cli = commands.add_parser("probes")
    cli.add_argument("--workers", type=int, choices=range(1, 13), default=1)
    cli.add_argument("--first-only", action="store_true")
    cli.set_defaults(action=probes)
    cli = commands.add_parser("optimize")
    cli.add_argument("--seed", type=int, choices=(1, 2, 3), default=1)
    cli.add_argument("--batches", type=int, choices=(0, 1, 2, 3, 4), default=1,
                     help="Use zero to rebuild the checkpoint index from committed results")
    cli.add_argument("--resume", type=Path, help="Resume the manifest and ledger in this study directory")
    cli.add_argument("--workers", type=int, choices=range(1, 13))
    cli.set_defaults(action=optimize)
    cli = commands.add_parser("validate")
    cli.add_argument("--seed", type=int, choices=(1, 2, 3), default=1)
    cli.set_defaults(action=validate)
    commands.add_parser("predeclare-p5").set_defaults(action=predeclare_p5)
    commands.add_parser("ablations").set_defaults(action=ablations)
    commands.add_parser("robustness").set_defaults(action=robustness)
    commands.add_parser("longhold").set_defaults(action=longhold)
    cli = commands.add_parser("replay")
    cli.add_argument("--include-joint", action="store_true")
    cli.add_argument("--include-long", action="store_true")
    cli.set_defaults(action=replays)
    cli = commands.add_parser("evaluate")
    cli.add_argument("--plan", type=Path, required=True)
    cli.add_argument("--id", required=True)
    cli.add_argument("--case", default="nominal")
    cli.add_argument("--horizon", choices=physical.HORIZONS, default="short")
    cli.set_defaults(action=lambda study, args: study.execute(args.id, Plan.read(args.plan), args.case, args.horizon,
                                                             validation=args.horizon != "short"))
    cli = commands.add_parser("fusion", help="Run the state-triggered, full nominal capture")
    cli.add_argument("--settings", type=Path, default=CONFIG / "fusion.json")
    cli.add_argument("--id", default="fusion_nominal")
    cli = commands.add_parser("optimal-sync", help="Run or resume synchronous capture and coordinated braking")
    cli.add_argument("--settings", type=Path, default=CONFIG / "optimal_sync_detumbling.json")
    cli.add_argument("--nominal-only", action="store_true", help="Skip the paired public delay case")
    args = parser.parse_args()
    if args.command == "fusion":
        from .fusion_run import run_nominal
        directory = ROOT / "output/dual_capture_fusion" if args.study == DEFAULT_STUDY else args.study
        run_nominal(directory.resolve(), args.settings, args.id)
        return
    if args.command == "optimal-sync":
        from .optimal_run import OUTPUT, run_study
        directory = OUTPUT if args.study == DEFAULT_STUDY else args.study
        run_study(directory.resolve(), args.settings, nominal_only=args.nominal_only)
        return
    if getattr(args, "resume", None) is not None:
        args.study = args.resume
    with own_file(args.study / "study.lock"):
        study = Study(args.study)
        study.recover()
        try:
            args.action(study, args)
        except RuntimeError as error:
            if str(error).startswith("STUDY_"):
                study.progress.update(execution_status="BUDGET_EXHAUSTED", stop_reason=str(error))
                study.save()
            raise


if __name__ == "__main__":
    main()
