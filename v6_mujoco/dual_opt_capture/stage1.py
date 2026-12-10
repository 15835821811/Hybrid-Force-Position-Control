"""Execute the isolated Stage 1 study from the repository root."""

import os

# Set the numerical contract before NumPy imports, including in spawned workers.
for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[variable] = "1"

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from dataclasses import asdict
from itertools import product
from pathlib import Path
from time import perf_counter, time
from unittest.mock import patch

import numpy as np
from scipy.stats import qmc

from . import evaluate as physical
from .run import own_file, receipt
from .stage1_plan import (
    BASELINE, BOUNDS, COST_TOLERANCE, FLOORS, LABELS, METRICS, NOMINAL_RUN, NOMINAL_Z, OUTPUT,
    SHAPE_LIMITS, SOURCES, WEIGHTS, Stage1Settings, measure, objectives, scenario_spins, settings_for,
)
from .synchronized import OptimalAdapter

STEP_CAP = 2_500_000
WALL_CAP = 4 * 3600
PHASE_CAPS = dict(preflight=200_000, S1_nominal=500_000, S2_skew_axis=500_000, S3_faster_tumble=500_000,
                  validation=650_000)
SCENES = tuple(key for key in PHASE_CAPS if key.startswith("S"))
METHODS = ("P0", "P1", "P2", "P3", "P3_no_post")
FULL, SHORT, FAILED, SKIPPED = "FULL_FEASIBLE", "SHORT_FEASIBLE", "INFEASIBLE", "NOT_EVALUATED"
REPRO_TOL = dict(qpos=1e-10, qvel=1e-9, actuator_torque_nm=1e-10, capture_si=1e-10,
                 rho_left=1e-10, rho_ports=1e-10, K_relative_J=1e-10, time_s=5e-10)
EPS_GAIN = .05
EPS_LOSS = .10
SEED = 61813
PROBE_DELTA = (.35, .045, .10, .10, .10, .10)
HORIZON_SECONDS = dict(short=240., post20=720., replay=720.)


def canonical(z):
    return tuple(round(float(value), 12) for value in z)


def scientific_change(reference, candidate, floor):
    if reference is None or candidate is None:
        return None
    return (reference - candidate) / max(abs(reference), floor)


def compare_science(methods):
    keys = ("E_at_lock2_J", "E_at_2s_J", "stable_after_lock2_s", "stable_from_start_s")
    p3 = methods["P3"]
    paired, paired_class = {}, {}
    for name in ("P0", "P3_no_post"):
        other = methods[name]
        if not (p3 and other):
            paired[name] = None
            paired_class[name] = "INCONCLUSIVE"
            continue
        candidate, reference = (row["stage1_metrics"] for row in (p3, other))
        values = {key: [reference[key], candidate[key]] for key in keys}
        values["E_integral_Js"] = [reference["raw"]["E_integral_Js"], candidate["raw"]["E_integral_Js"]]
        changes = {key: None if None in pair else pair[0] - pair[1] for key, pair in values.items()}
        energy_gain = scientific_change(*values["E_integral_Js"], FLOORS[-1])
        onset = reference["stable_after_lock2_s"]
        stable_change = changes["stable_after_lock2_s"]
        stable_gate = None if onset is None else max(.1, .05 * onset)
        good_stable = stable_gate is not None and stable_change is not None and stable_change > stable_gate
        bad_stable = stable_gate is not None and stable_change is not None and stable_change < -stable_gate
        if (energy_gain >= EPS_GAIN and bad_stable) or (energy_gain <= -EPS_LOSS and good_stable):
            paired_class[name] = "TRADEOFF"
        elif energy_gain >= EPS_GAIN and good_stable:
            paired_class[name] = "GAIN"
        elif energy_gain >= EPS_GAIN or good_stable:
            paired_class[name] = "PARTIAL_GAIN"
        else:
            paired_class[name] = "NO_GAIN"
        paired[name] = dict(reference_candidate=values, improvement_absolute=changes, energy_integral_gain=energy_gain,
                            stable_after_lock2_gain=scientific_change(*values["stable_after_lock2_s"], .1),
                            stable_from_start_gain=scientific_change(*values["stable_from_start_s"], .1))

    scores = {key: row["objective"]["J_co"] if row else None for key, row in methods.items()}
    p0, p1, p2, joint, no_post = [scores[name] for name in METHODS]

    def difference(a, b):
        return None if a is None or b is None else a - b

    gains = dict(shape_gain=difference(p0, p1), timing_gain=difference(p0, p2),
                 joint_gain=difference(p0, joint),
                 interaction_gain=None if None in (p0, p1, p2, joint) else p1 + p2 - p0 - joint,
                 post_capture_aware_gain=difference(no_post, joint),
                 feasibility_improvement=p0 is None and joint is not None)
    linkage = paired_class["P3_no_post"]
    losses = {}
    if p3:
        for name, other in methods.items():
            if name == "P3" or not other:
                continue
            p3_metrics, other_metrics = (r["stage1_metrics"] for r in (p3, other))
            degraded = {}
            for metric, floor in zip(METRICS[:-1], FLOORS[:-1]):
                a, b = other_metrics["raw"][metric], p3_metrics["raw"][metric]
                if b - a > max(floor, EPS_LOSS * abs(a)):
                    degraded[metric] = (a, b)
            a, b = (m["stable_from_start_s"] for m in (other_metrics, p3_metrics))
            if a is not None and b is not None and b - a > max(.1, EPS_LOSS * abs(a)):
                degraded["stable_from_start_s"] = (a, b)
            if degraded:
                losses[name] = degraded
    scientific = "INCONCLUSIVE"
    if all(r is not None for r in methods.values()):
        versus = [scientific_change(score, joint, COST_TOLERANCE) for score in (p0, p1, p2)]
        post_gain = linkage in ("GAIN", "PARTIAL_GAIN", "TRADEOFF")
        if (max(versus) >= EPS_GAIN or post_gain) and (losses or linkage == "TRADEOFF"):
            scientific = "TRADEOFF"
        elif min(versus) >= EPS_GAIN and post_gain and no_post - joint > COST_TOLERANCE:
            scientific = "JOINT_GAIN"
        else:
            scientific = "NO_GAIN"
    return dict(scientific_status=scientific, detumbling_linkage_status=linkage, **gains,
                linkage_by_comparator=paired_class, post_capture_comparisons=paired, major_degradations=losses)


def replay(job):
    from tools import symmetric_dual_replay as referee
    from tools.dual_capture_fusion_report import load_trial

    result, folder, cfg, trace = load_trial(Path(job["source_path"]))
    adapter = OptimalAdapter(physical.Plan(), cfg, Stage1Settings(**result["plan"]))
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    original = physical.mujoco.mj_step
    started = perf_counter()
    steps = 0

    def counted_step(model, data, nstep=1):
        nonlocal steps
        if steps + nstep > job["budget"]["max_steps"] or perf_counter() - started > job["budget"]["timeout_s"]:
            raise TimeoutError("Independent replay exhausted its reservation")
        steps += nstep
        return original(model, data, nstep)

    def no_step(*args, **kwargs):
        raise RuntimeError("Public observation replay may not integrate")

    def replay_plant(content, *args, **kwargs):
        # The adapter restores the full recorded truth configuration, including the home keyframe.
        return adapter.truth_plant(content)

    evidence = dict(id=job["id"], source=result["id"], input_sha256=job["input_sha256"],
                    raw_index_sha256=result["raw_index_sha256"])
    try:
        with patch.object(referee, "Plant", replay_plant), patch.object(physical.mujoco, "mj_step", counted_step):
            fixed, dynamics = referee.fixed_input(xml, cfg, trace)
        event_fields = ("port", "time_s")
        events = [{key: e[key] for key in event_fields} for e in result["qualification"]["latches"]]
        if fixed["activated_ports"] != events or steps != result["steps"]:
            raise ValueError("State replay changed the recorded event or step record")
        evidence.update(fixed_input=fixed, dynamics=dynamics)
    except Exception as exc:
        evidence.update(fixed_input=dict(status="FAIL", error=repr(exc)), dynamics=dict(status="NOT_AUDITED"))

    try:
        with patch.object(referee, "Policy", adapter.policy_factory), patch.object(physical.mujoco, "mj_step", no_step):
            evidence["public_packet"] = referee.control_time(xml, cfg, trace)
    except Exception as exc:
        evidence["public_packet"] = dict(status="FAIL", error=repr(exc))
    success = all(evidence[key]["status"] == "PASS" for key in ("fixed_input", "dynamics", "public_packet"))
    return dict(evidence, status="PASS" if success else "FAIL", steps=steps, wall_s=perf_counter() - started)


def worker(job):
    directory = Path(job["directory"])
    with own_file(directory / "worker.lock"), (directory / "worker.log").open("w", encoding="utf-8") as stream:
        with redirect_stdout(stream):
            budget = job["budget"]
            budget["timeout_s"] = min(budget["timeout_s"], max(.001, budget["deadline_unix_s"] - time()))
            if job["horizon"] == "replay":
                result = replay(job)
                physical.write_atomic(directory / "result.json", dict(result=result, sha256=physical.digest(result)))
                return result
            return physical.evaluate_candidate(physical.Plan(), "nominal", job["horizon"], budget, directory,
                                               fusion=settings_for(job["z"]), target_spin=job["spin"],
                                               extra_measurements=measure, extra_lite_fields=SOURCES)


class Study:
    def __init__(self, directory, pool, workers, inherited, *, replay_only=False):
        self.directory = directory
        self.pool = pool
        self.workers = workers
        self.path = directory / "run_ledger.json"
        self.scales = None
        self.scene = physical.scene_contract()
        self.spins = scenario_spins(self.scene)
        self.code = physical.code_identity()
        if self.path.is_file():
            self.ledger = physical.load_json(self.path)
            if self.ledger["environment"] != self.scene["environment"]:
                raise ValueError("Preserved runs belong to a different numerical environment")
            if self.ledger["code_sha256"] != self.code and not replay_only:
                raise ValueError("Preserved runs belong to a different physical implementation")
        elif replay_only:
            raise ValueError("Independent replay requires an existing formal study")
        else:
            self.ledger = dict(started_unix_s=time(), code_sha256=self.code, base_commit=BASELINE,
                               environment=self.scene["environment"], total_cap_steps=STEP_CAP, wall_cap_s=WALL_CAP,
                               phase_step_caps=PHASE_CAPS, entries=[], phase="preflight")
            if inherited:
                result = receipt(inherited)
                self.ledger["started_unix_s"] = min(time(), inherited.stat().st_mtime - result["timing"]["total_s"])
                self.ledger["entries"].append(dict(
                    id=result["id"], role="inherited_P0_regression", scenario=SCENES[0], horizon="post20",
                    z=NOMINAL_Z, status=FULL if result["physical_pass"] else FAILED, phase="preflight",
                    steps=result["steps"], reserved_steps=physical.HORIZONS["post20"][1],
                    wall_s=result["timing"]["total_s"], result=inherited.relative_to(directory).as_posix(),
                ))
        for row in self.ledger["entries"]:
            if row["status"] == "RESERVED":
                self.settle(row)
        self.cache = {(row["scenario"], row["horizon"], tuple(row["z"])): row for row in self.ledger["entries"]
                      if "input_sha256" in row and row["horizon"] != "replay"}
        self.save()

    def save(self):
        settled = [row for row in self.ledger["entries"] if row["status"] != "RESERVED"]
        self.ledger["used_steps"] = sum(row["steps"] for row in settled)
        self.ledger["reserved_steps"] = sum(row["reserved_steps"] for row in self.ledger["entries"]
                                            if row["status"] == "RESERVED")
        self.ledger["elapsed_wall_s"] = time() - self.ledger["started_unix_s"]
        physical.write_atomic(self.path, self.ledger)

    def path_for(self, row):
        return self.directory / row["result"]

    def settle(self, row):
        path = self.path_for(row)
        if not path.is_file():
            row.update(status=SKIPPED, reason="Interrupted reservation without a completed result",
                       steps=row["reserved_steps"])
            return
        result = receipt(path)
        if result["input_sha256"] != row["input_sha256"] or result["steps"] > row["reserved_steps"]:
            raise ValueError(f"Result differs from the reserved physical identity: {path}")
        if row["horizon"] == "replay":
            row.update(status=result["status"], steps=result["steps"], wall_s=result["wall_s"])
        elif row["horizon"] == "balance_diagnostic":
            row.update(status="DIAGNOSTIC_COMPLETE", steps=result["steps"], wall_s=result["wall_s"])
        else:
            status = SHORT if row["horizon"] == "short" else FULL
            if not result["physical_pass"]:
                status = SKIPPED if result["status"] == "INFRA_INTERRUPTED" else FAILED
            row.update(status=status, physical_reason=result.get("stop_status"), reason=result.get("error"),
                       steps=result["steps"], wall_s=result["timing"]["total_s"])

    def reserve(self, row, steps):
        deadline = self.ledger["started_unix_s"] + WALL_CAP - 300.
        remaining = deadline - time()
        phase = row["phase"]
        entries = self.ledger["entries"]
        used = [r["reserved_steps"] if r["status"] == "RESERVED" else r["steps"] for r in entries]
        subtotal = sum(n for r, n in zip(entries, used) if r["phase"] == phase)
        reason = None
        if sum(used) + steps > STEP_CAP or subtotal + steps > PHASE_CAPS[phase]:
            reason = "Physical step budget"
        elif remaining < HORIZON_SECONDS[row["horizon"]]:
            reason = "Wall-clock reserve for clean stop and reporting"
        if reason:
            row.update(status=SKIPPED, reason=reason, steps=0, reserved_steps=0)
            return None
        row.update(status="RESERVED", steps=0, reserved_steps=steps)
        return dict(id=row["id"], max_steps=steps, timeout_s=HORIZON_SECONDS[row["horizon"]],
                    deadline_unix_s=deadline)

    def batch(self, scene, role, horizon, points, phase):
        points = list(dict.fromkeys(canonical(point) for point in points))
        queued, rows = [], []
        for z in points:
            key = (scene, horizon, z)
            if key in self.cache:
                rows.append(self.cache[key])
                continue
            settings = settings_for(z)
            identity = physical.physical_identity(physical.Plan(), "nominal", horizon, fusion=settings,
                                                  target_spin=self.spins[scene])
            candidate = len(self.ledger["entries"])
            identifier = f"{scene[:2]}_{role}_{candidate:04d}-{identity[:10]}"
            peaks = settings.shape_peaks()
            folder = self.directory / "runs" / identifier
            row = dict(id=identifier, scenario=scene, role=role, horizon=horizon, z=z, phase=phase,
                       input_sha256=identity, shape_peaks_si=peaks,
                       result=(folder / "result.json").relative_to(self.directory).as_posix())
            if np.any(np.asarray(peaks) > np.asarray(SHAPE_LIMITS) + 1.e-12):
                row.update(status=FAILED, physical_reason="SHAPE_REFERENCE_ENVELOPE", steps=0, reserved_steps=0)
            else:
                budget = self.reserve(row, physical.HORIZONS[horizon][1])
                if budget:
                    queued.append((row, dict(directory=str(folder), z=z, horizon=horizon,
                                             spin=self.spins[scene], budget=budget)))
            self.ledger["entries"].append(row)
            self.cache[key] = row
            rows.append(row)
        self.dispatch(queued, role, scene)
        return rows

    def dispatch(self, queued, role, scene):
        started = perf_counter()
        self.save()
        if not queued:
            return
        print(f"{scene} {role}: dispatching {len(queued)} physical runs", flush=True)
        futures = [self.pool.submit(worker, job) for _, job in queued]
        for (row, _), future in zip(queued, futures):
            try:
                future.result()
            except Exception as exc:
                row["worker_error"] = repr(exc)
            self.settle(row)
            print(f"{row['id']} {row['status']} {row['steps']} steps", flush=True)
            self.save()
        elapsed = perf_counter() - started
        self.ledger.setdefault("batches", []).append(dict(
            scenario=scene, role=role, workers=self.workers, count=len(queued), wall_s=elapsed,
            attempted_steps=sum(row["steps"] for row, _ in queued),
            settled_trials_per_minute=60 * len(queued) / elapsed))
        self.save()

    def record(self, row):
        result = receipt(self.path_for(row)) if self.path_for(row).is_file() else {}
        fields = ("events", "safety", "stage1_metrics", "timing", "stop_status", "end_s", "raw_index_sha256")
        view = dict(row, **{key: result[key] for key in fields if key in result})
        view["objective"] = (objectives(view["stage1_metrics"], self.scales)
                             if self.scales and view.get("stage1_metrics") else None)
        return view

    def verify_inheritance(self, p0):
        prior = next((row for row in self.ledger["entries"] if row["role"] == "inherited_P0_regression"), None)
        if prior is None:
            return dict(status="NOT_AUDITED", evidence="No separately recorded inherited P0")
        if prior["status"] != FULL or p0["status"] != FULL:
            return dict(status="FAIL", source=prior["id"], stage1=p0["id"])
        actual, inherited = (receipt(self.path_for(row)) for row in (p0, prior))
        old, new = [physical.read(self.path_for(row).parent / "runs/capture/raw") for row in (prior, p0)]
        differences = {key: float(np.max(abs(new[key] - old[key]))) for key in REPRO_TOL}
        events = actual["qualification"]["latches"] == inherited["qualification"]["latches"]
        masks = all(np.array_equal(new[key], old[key]) for key in ("latch_applied", "eq_active", "command_executed"))
        ok = all(differences[key] <= REPRO_TOL[key] for key in differences) and events and masks
        return dict(status="PASS" if ok else "FAIL", source=prior["id"], stage1=p0["id"],
                    maximum_differences_si=differences, latch_events_match=events,
                    active_weld_and_command_flags_match=masks)

    def preflight(self):
        scene = SCENES[0]
        p0, = self.batch(scene, "P0", "post20", [NOMINAL_Z], "preflight")
        baseline = self.record(p0)
        consistency = self.verify_inheritance(p0)
        self.ledger.update(baseline_consistency=consistency)
        self.save()
        if p0["status"] != FULL or consistency["status"] == "FAIL":
            raise RuntimeError("S1 P0 did not establish a physically valid, reproducible baseline")
        self.scales = {key: max(abs(baseline["stage1_metrics"]["raw"][key]), floor)
                       for key, floor in zip(METRICS, FLOORS)}

        points = []
        for axis, sign in product(range(len(LABELS)), (-1., 1.)):
            z = list(NOMINAL_Z)
            z[axis] += sign * PROBE_DELTA[axis]
            points.append(z)
        rows = self.batch(scene, "sensitivity", "short", points, "preflight")
        studies = []
        for index, row in enumerate(rows):
            item = self.record(row)
            studies.append(dict(item, variable=LABELS[index // 2], direction=(-1, 1)[index % 2],
                                perturbation=points[index][index // 2] - NOMINAL_Z[index // 2]))
        probe = dict(baseline=self.record(p0), probes=studies, bounds=BOUNDS, shape_limits_si=SHAPE_LIMITS,
                     frozen_domain_reason="The probes only establish local effects. The original ±0.10 s and "
                                          "±0.25 rad bounds cover both directions without extending the controller.")
        physical.write_atomic(self.directory / "sensitivity_probe.json", probe)
        return p0, probe

    def rank(self, rows, objective):
        # Stable point identity is the only tie-breaker. No post metric enters J_pre ordering.
        valid = []
        for row in rows:
            if row["status"] in (SHORT, FULL):
                score = objectives(receipt(self.path_for(row))["stage1_metrics"], self.scales)[objective]
                valid.append((float(score), tuple(row["z"]), row))
        return [row for _, _, row in sorted(valid, key=lambda e: (e[0], e[1]))]

    def overlap(self, short, full):
        small, long = (receipt(self.path_for(row)) for row in (short, full))
        s, l = (r["stage1_metrics"] for r in (small, long))
        for key in METRICS:
            np.testing.assert_allclose(s["raw"][key], l["raw"][key], rtol=1e-8, atol=1e-10)
        for key in ("first_contact_s", "lock_s", "E_at_lock2_J", "E_at_2s_J", "load_0_to_lock2_plus_2s"):
            np.testing.assert_allclose(s[key], l[key], rtol=1e-8, atol=1e-10)
        np.testing.assert_allclose(s["angular_impulse"]["net_Nms"], l["angular_impulse"]["net_Nms"],
                                   rtol=1e-8, atol=1e-10)
        full["short_window_consistency"] = dict(status="PASS", source=short["id"])
        self.save()

    def full_checks(self, scene, role, short, reference, order):
        ranked = self.rank(short, order)
        pending = [row for row in ranked if (scene, "post20", tuple(row["z"])) not in self.cache]
        checks = self.batch(scene, role, "post20", [row["z"] for row in pending[:2]], "validation")
        if checks and all(row["status"] == FAILED for row in checks):
            self.batch(scene, role, "post20", [row["z"] for row in pending[2:4]], "validation")
        for row in ranked:
            check = self.cache.get((scene, "post20", tuple(row["z"])))
            if check:
                reference.append(check)
                if check["status"] == FULL:
                    self.overlap(row, check)
        return unique(reference)

    def audit(self, row, *, retry_replays=False):
        source = self.path_for(row)
        result = receipt(source)
        identity = physical.digest(dict(input=result["input_sha256"], raw=result["raw_index_sha256"]))
        prior = [r for r in self.ledger["entries"] if r["horizon"] == "replay" and r["input_sha256"] == identity]
        if prior:
            latest = prior[-1]
            previous = receipt(self.path_for(latest)) if self.path_for(latest).exists() else {}
            signature_error = "unexpected keyword argument" in previous.get("fixed_input", {}).get("error", "")
            if not (retry_replays and len(prior) == 1 and latest["status"] == "FAIL"
                    and latest["steps"] == 0 and signature_error):
                return latest, None
        suffix = f"-attempt-{len(prior) + 1:02d}" if prior else ""
        identifier = "replay_" + row["id"] + suffix
        folder = self.directory / "replays" / (row["id"] + suffix)
        entry = dict(id=identifier, source=row["id"], scenario=row["scenario"], role="independent_replay",
                     horizon="replay", phase="validation", input_sha256=identity, replay_code_sha256=self.code,
                     previous_attempts=[previous["result"] for previous in prior],
                     result=(folder / "result.json").relative_to(self.directory).as_posix())
        budget = self.reserve(entry, result["steps"])
        self.ledger["entries"].append(entry)
        job = dict(id=identifier, source_path=str(source), directory=str(folder),
                   horizon="replay", input_sha256=identity, budget=budget)
        return entry, (entry, job) if budget else None


def unique(rows):
    return list({row["id"]: row for row in rows}.values())


def sobol(dimensions, count_power, seed, *, local=None):
    dim = len(dimensions)
    unit = qmc.Sobol(dim, seed=seed).random_base2(count_power)
    low, high = np.asarray(BOUNDS).T
    if local is not None:
        center, radius = np.asarray(local)
        low, high = np.maximum(low, center - radius), np.minimum(high, center + radius)
    values = np.broadcast_to(NOMINAL_Z, (len(unit), 6)).copy()
    values[:, dimensions] = qmc.scale(unit, low[dimensions], high[dimensions])
    return values


def finalize_scene(study, scene, p0, probe):
    scene_index = SCENES.index(scene)
    seed = SEED + 100 * scene_index
    start = perf_counter()
    p0_short, = study.batch(scene, "P0_prefix", "short", [NOMINAL_Z], scene)
    if p0["status"] == FULL and p0_short["status"] == SHORT:
        study.overlap(p0_short, p0)
    low = {}
    selected = {"P0": p0 if p0["status"] == FULL else None}
    for idx, (name, dims) in enumerate((("P1", [2, 3, 4, 5]), ("P2", [0, 1]))):
        radius = (.48, .04, .10, .10, .10, .10)
        initial = [*sobol(dims, 4, seed + 4 * idx),
                   *sobol(dims, 4, seed + 4 * idx + 1, local=(NOMINAL_Z, radius))]
        if scene_index == 0:
            initial.extend(row["z"] for row in probe["probes"] if LABELS.index(row["variable"]) in dims)
        prefix = study.batch(scene, name, "short", initial, scene)
        full = study.full_checks(scene, name + "_full", prefix, [p0], "J_co")
        rankings = study.rank(full, "J_co")
        selected[name] = rankings[0] if rankings else None
        low[name] = dict(short=prefix, full=full)

    dims = list(range(6))
    common = [*sobol(dims, 4, seed + 8),
              *sobol(dims, 4, seed + 9, local=(NOMINAL_Z, (.48, .04, .10, .10, .10, .10)))]
    prefix = study.batch(scene, "P3_global", "short", common, scene)
    inherited = [p0_short]
    for search in low.values():
        for order in ("J_co", "J_pre"):
            inherited.extend(study.rank(search["short"], order)[:2])
        for row in search["full"]:
            match = study.cache.get((scene, "short", tuple(row["z"])))
            if match and row["status"] == FULL:
                inherited.append(match)
    prefix = unique(prefix + inherited)
    local_points = []
    for i, order in enumerate(("J_co", "J_pre")):
        ranking = study.rank(prefix, order)
        center = ranking[0]["z"] if ranking else NOMINAL_Z
        points = sobol(dims, 3, seed + 10 + i, local=(center, (.20, .024, .065, .065, .065, .065)))
        local_points.append((order, center, points))
    # Both local designs are fixed using the same initial pool.
    for order, _, points in local_points:
        prefix = unique(prefix + study.batch(scene, "P3_local_" + order, "short", points, scene))
    inherited_full = unique([p0, *(row for search in low.values() for row in search["full"])])
    full_co = study.full_checks(scene, "P3_full_co", prefix, inherited_full, "J_co")
    full = study.full_checks(scene, "P3_full_pre", prefix, full_co, "J_pre")

    for name, order in (("P3", "J_co"), ("P3_no_post", "J_pre")):
        ranking = study.rank(full, order)
        selected[name] = ranking[0] if ranking else None

    formal = {method: study.record(row) if row else None for method, row in selected.items()}
    return dict(methods=formal, p0_attempt=study.record(p0), science=compare_science(formal),
                low_dimensional={name: {kind: [row["id"] for row in rows] for kind, rows in search.items()}
                                 for name, search in low.items()},
                same_pool=dict(inherited_ids=[row["id"] for row in unique(inherited)],
                               initial_global_added=len(common),
                               local_centers={order: center for order, center, _ in local_points},
                               short=[study.record(row) for row in prefix],
                               full=[study.record(row) for row in full]),
                search_wall_s=perf_counter() - start)


def freeze(study, probe):
    from .adapter import Step2Adapter

    registrations = {}
    for name, spin in study.spins.items():
        config = physical.case_config("nominal", physical.Plan(), target_spin=spin)
        plant = Step2Adapter(physical.Plan(), config).truth_plant(physical.SCENE.read_text(encoding="utf-8"))
        registrations[name] = dict(qpos=plant.data.qpos, qvel=plant.data.qvel, target_omega_body_rad_s=spin,
                                   target_omega_norm_rad_s=float(np.linalg.norm(spin)))
    config = dict(base_commit=BASELINE, original_nominal_reference=NOMINAL_RUN,
                  implementation_sha256=study.code, numerical_scene=study.scene, scenarios=registrations,
                  controller=asdict(settings_for(NOMINAL_Z)), variable_names=LABELS, bounds=BOUNDS,
                  shape_limits_si=SHAPE_LIMITS, scales=study.scales,
                  floors_si=dict(zip(METRICS, FLOORS)), weights=WEIGHTS, seed=SEED,
                  step_limits=PHASE_CAPS, total_step_limit=STEP_CAP, wall_limit_s=WALL_CAP,
                  score_tolerance=COST_TOLERANCE, replay_regression_tolerance=REPRO_TOL,
                  improvement_threshold=EPS_GAIN, deterioration_threshold=EPS_LOSS)
    path = study.directory / "contract.json"
    if path.exists() and physical.digest(config) != physical.digest(physical.load_json(path)):
        raise ValueError("The formal experiment contract differs from the archived registration")
    if path.exists():
        return
    physical.write_atomic(path, config)
    lines = [
        "# Stage 1 正式实验契约", "",
        f"固定代码起点为 {BASELINE}。物理实现指纹为 {study.code}。",
        "P0 使用零臂形偏移和 3.7 s 共同参考终点。三个场景使用相同的冻结物理模型和闭链消旋控制器。",
        "完整 qpos、qvel、模型、布局及所有继承安全条件见 [contract.json](contract.json)。", "",
        "| 场景 | 目标本体系初始角速度（rad/s） | 模长（rad/s） |",
        "|---|---|---:|",
    ]
    for name, record in registrations.items():
        spin = ", ".join(f"{x:.12f}" for x in record["target_omega_body_rad_s"])
        lines.append(f"| {name} | {spin} | {record['target_omega_norm_rad_s']:.2f} |")
    lines += [
        "", "## 规划域", "",
        "变量顺序为 T_ref、delta_t、a_L、b_L、a_R、b_R。中心时刻在 [2.6, 5.0] s，时差在 "
        "[-0.10, 0.10] s，每个臂形系数在 [-0.25, 0.25] rad。",
        "T_L = T_ref + delta_t / 2，T_R = T_ref - delta_t / 2。共同对准时间为 (2 / 3.7) T_ref。",
        "左右采用各自接近时间和寻触起点。锁紧由原有实际状态资格判定。",
        "每臂相对初始几何臂形的变化为 a h(s) + b g(s)，其中 s = clip(t / T_i, 0, 1)，"
        "h = 10s³ - 15s⁴ + 6s⁵，g = 64s³(1 - s)³。",
        "解析检查全域轨迹峰值 0.25 rad、0.55 rad/s、1.2 rad/s²。时序与臂形在段边界满足 C²。",
        "12 次一维探测沿两个方向考察六个变量，结果记录在 [sensitivity_probe.json](sensitivity_probe.json)。"
        "正式搜索采用登记范围。实际关节和碰撞可行性由逐拍原裁判评价。", "",
        "## 安全资格", "",
        "2 ms RK4。捕获前连续 40 ms 内至少 21 个实际合格样本。位置 0.1 mm，姿态 0.05°，"
        "线速度 1 mm/s，角速度 0.2°/s，法向力在 (0, 2] N。预测利用率 ≤ 0.8，实际利用率 ≤ 1，"
        "实际关节角加速度 ≤ 4 rad/s²。继承关节限位与速度、力矩、闭链和碰撞判据。",
        "6 s 捕获截止。短评运行至 max(6 s, 第二锁 + 2 s)，完整评价运行至第二锁 + 20 s，"
        "最后 18–20 s 采用原保持窗。完整重放复用原固定输入、公开观测与受力平衡实现。", "",
        "## 目标与归一化", "",
        "B 为 0 至第二锁的基座角速度 RMS 和 SO(3) 峰值偏差。L 为同窗左右工程载荷峰值，"
        "包含两次锁紧的入侧与出侧。C 为各臂到自身锁紧前的法向冲量，E 为第二锁后 2 s 相对动能积分。",
        "用 S1 P0 与继承物理下限的较大值作三个场景统一分母。逐项平方，B、L、C 各内部取等权平均。",
        "J_co = 0.30 B + 0.30 L + 0.15 C + 0.25 E。J_pre = (0.30 B + 0.30 L + 0.15 C) / 0.75。", "",
        "| 指标 | S1 P0 实测 | 物理下限 | 归一化尺度 |", "|---|---:|---:|---:|",
    ]
    base = probe["baseline"]["stage1_metrics"]["raw"]
    for name, floor in zip(METRICS, FLOORS):
        lines.append(f"| {name} | {base[name]:.10g} | {floor:.10g} | {study.scales[name]:.10g} |")
    lines += [
        "", "## 采样、升格与停止", "",
        f"固定种子 {SEED}，场景间步增 100。P1 与 P2 各采样 16 条全域与 16 条 P0 邻域 Sobol 候选，"
        "S1 同时复用同空间探测。邻域半径为 (0.48, 0.04, 0.10, 0.10, 0.10, 0.10)。",
        "共同六维池加入同样的 16 + 16 条候选，继承 P0、低维双目标代表及低维完整可行解。"
        "按各自目标从同一初池选中心，各加密 8 条，半径 (0.20, 0.024, 0.065, 0.065, 0.065, 0.065)。",
        "J_pre 以该目标和决策向量字典序决胜。每种排序优先核验两条尚未完整评价的候选，"
        "若本轮没有通过则最多追加两条。共同全资格池用于 P3 和 P3_no_post。"
        "P1/P2 保留各自子空间内已完整可行的 P0。短评和完整重叠窗需通过数值一致性检查。",
        "每场景短评额度 500,000 步，前置 200,000 步，完整资格和重放 650,000 步。总上限 2,500,000 步及 4 h。"
        "预留每次评价最坏积分步数和至少 300 s 的收尾时间。用尽冻结候选、预算不足或出现未解释物理异常时停止。",
        "用 5% 综合代价或动能积分改善、max(0.1 s, 5%) 锁后稳定时间改善、"
        "超过 10% 且超过物理下限的主要物理退化作工程判据。代价改善容差为 1e-6。"
        "未双锁、短评通过、全任务通过及未执行均在账本保留。", "",
    ]
    (study.directory / "EXPERIMENT_PLAN.md").write_text("\n".join(lines), encoding="utf-8")


def replay_selected(study, results, *, retry_replays=False):
    study.ledger["phase"] = "replay"
    candidates, work = {}, []
    for scene, evidence in results.items():
        for method in ("P0", "P3", "P3_no_post"):
            selected = evidence["methods"][method]
            if selected is None:
                continue
            candidates.setdefault(selected["id"], dict(row=selected, methods=[]))["methods"].append(
                dict(scene=scene, method=method))
    for group in candidates.values():
        entry, job = study.audit(group["row"], retry_replays=retry_replays)
        if job is not None:
            work.append(job)
        group["replay"] = entry
    study.dispatch(work, "independent_replay", "Stage 1")
    replays = {}
    for identifier, group in candidates.items():
        entry = group["replay"]
        audit_path = study.path_for(entry)
        result = receipt(audit_path) if audit_path.is_file() else dict(status="NOT_AUDITED")
        replays[identifier] = dict(result, methods=group["methods"], result_path=entry["result"],
                                   previous_attempts=entry.get("previous_attempts", []))
    physical.write_atomic(study.directory / "replay_audit.json", replays)
    study.ledger["phase"] = "complete"
    study.save()


def run(directory, workers, preflight_only, *, replay_only=False, formal_commit=None):
    inherited = directory / "runs/S1_P0_inherited_regression/result.json"
    with own_file(directory / "study.lock"), ProcessPoolExecutor(max_workers=workers) as pool:
        study = Study(directory, pool, workers, inherited if inherited.exists() else None, replay_only=replay_only)
        try:
            comparison_path = directory / "comparison_p0_p3.json"
            results = physical.load_json(comparison_path) if comparison_path.exists() else {}
            if replay_only:
                if set(results) != set(SCENES):
                    raise ValueError("All three formal comparisons must exist before a replay-only retry")
                if formal_commit is not None:
                    study.ledger["formal_search_commit"] = formal_commit
            else:
                p0, probe = study.preflight()
                freeze(study, probe)
                if preflight_only:
                    return
                for name in SCENES:
                    if name in results:
                        continue
                    study.ledger["phase"] = name
                    study.save()
                    base = p0 if name == SCENES[0] else study.batch(name, "P0", "post20", [NOMINAL_Z], "validation")[0]
                    results[name] = finalize_scene(study, name, base, probe)
                    physical.write_atomic(comparison_path, results)
            replay_selected(study, results, retry_replays=replay_only)
        except Exception as exc:
            study.ledger.update(phase="interrupted", error=repr(exc))
            study.save()
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", default=6, type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preflight-only", action="store_true")
    mode.add_argument("--replay-only", action="store_true", help="Audit already selected formal trajectories")
    parser.add_argument("--formal-commit", help="Git revision that archived the completed formal search code")
    args = parser.parse_args()
    run(OUTPUT, args.workers, args.preflight_only, replay_only=args.replay_only, formal_commit=args.formal_commit)


if __name__ == "__main__":
    main()
