"""Bounded, checked P0–P4 trials, physical repeats and held-out scenarios."""

from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
from pathlib import Path

import numpy as np

from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.run import own_file

from .constraints import qualified, failure_label
from .objective import METHODS, components, nondominated, normalization, objective
from .optimization import ANCHOR, design, poll, rank, representative
from .scenarios import Scenario
from .simulation import simulate
from .trajectory import CaptureReference


def registered_result(directory, job):
    path = directory / "analysis.json"
    if not path.is_file():
        return None
    row = physical.load_json(path)
    if row["job"] != job:
        raise ValueError(f"Retained physical run has a different registration: {job['id']}")
    if row.get("physical_result_sha256"):
        if physical.sha(directory / "result.json") != row["physical_result_sha256"]:
            raise ValueError(f"Retained physical receipt changed: {job['id']}")
    if row.get("raw_index_sha256"):
        if physical.sha(directory / "runs/capture/raw/index.json") != row["raw_index_sha256"]:
            raise ValueError(f"Retained physical index changed: {job['id']}")
    return row


def run_registered(directory, job):
    with own_file(directory / "worker.lock"):
        row = registered_result(directory, job)
        if row is not None:
            return row
        if (directory / "runs/capture").exists():
            # Reserve the entire amount if the integration has no final receipt.
            row = dict(job=job, status="INTERRUPTED_RESERVATION", physical_pass=False, steps=job["step_cap"],
                       qualified_capture=False, qualified_hold=False, stop_status=None,
                       analysis_error="An unfinished raw capture directory was retained")
            physical.write_atomic(directory / "analysis.json", row)
            return row
        return simulate(directory, job)


class Campaign:
    def __init__(self, directory, cfg, controller, anchor, revision, workers):
        self.directory = Path(directory)
        self.workers = workers
        self.cfg = cfg
        self.controller = controller
        if not qualified(anchor):
            raise ValueError("A qualified planning-interface reference regression is required")
        if not controller["detumble"]:
            raise ValueError("P0 through P4 require the frozen active policy")
        self.anchor = dict(anchor)
        self.scales = normalization(anchor)
        self.anchor["objective"] = objective(anchor, self.scales)
        self.case_list = [Scenario(**item) for item in cfg["validation_cases"]]
        if len({case.name for case in self.case_list}) != len(self.case_list):
            raise ValueError("Held-out scenario names must be unique")
        self.manifest = self.directory / "campaign.json"
        self.ledger_path = self.directory / "ledger.json"
        self.registration = dict(protocol=cfg, controller=controller, environment=physical.environment(),
                                 frozen_model_sha256=physical.MODEL_SHA, code_sha256=physical.code_identity(),
                                 r02_raw_index_sha256=anchor["raw_index_sha256"], source_git=revision,
                                 normalization=self.scales)
        self.ledger = dict(batches={}, trials={})
        if self.manifest.is_file():
            previous = physical.load_json(self.manifest)
            self.registration["source_git"] = previous["source_git"]
            if physical.digest(previous) != physical.digest(self.registration):
                raise ValueError("Study identity changed; use a separate registered campaign")
        else:
            physical.write_atomic(self.manifest, self.registration)
        if self.ledger_path.is_file():
            self.ledger = physical.load_json(self.ledger_path)

    def job(self, role, reference, scenario):
        vector = asdict(reference) if reference is not None else None
        payload = dict(role=role, reference=vector, scenario=asdict(scenario), controller=self.controller,
                       step_cap=self.cfg["step_cap"], timeout_s=self.cfg["timeout_s"],
                       source_git=self.registration["source_git"])
        identity = physical.digest(payload)[:12]
        return physical.plain(dict(payload, id=f"{role}-{scenario.name}-{identity}"))

    def execute(self, name, jobs):
        """Register the entire batch, then settle each distinct simulation receipt."""
        manifest = self.directory / "batches" / (name + ".json")
        if manifest.is_file():
            if physical.digest(physical.load_json(manifest)) != physical.digest(jobs):
                raise ValueError(f"Frozen batch {name} changed")
        else:
            physical.write_atomic(manifest, jobs)
        trials = self.ledger["trials"]
        self.ledger["batches"][name] = [job["id"] for job in jobs]
        available = {}
        pending = {}
        for job in jobs:
            folder = self.directory / "runs" / job["id"]
            if job["id"] in available or job["id"] in pending:
                continue
            row = registered_result(folder, job)
            if row is not None:
                available[job["id"]] = row
            else:
                if not (folder / "job.json").is_file():
                    physical.write_atomic(folder / "job.json", job)
                elif physical.load_json(folder / "job.json") != job:
                    raise ValueError(f"Trial registration changed: {folder}")
                pending[job["id"]] = (folder, job)
            trials[job["id"]] = dict(role=job["role"], status="RESERVED", reserved_steps=job["step_cap"])
        self._check_budget()
        physical.write_atomic(self.ledger_path, self.ledger)

        def record(row):
            job = row["job"]
            if not 0 <= row["steps"] <= job["step_cap"]:
                raise ValueError(f"Trial used more than its allowance: {job['id']}")
            fits = objective(row, self.scales)
            available[job["id"]] = dict(row, objective=fits)
            trials[job["id"]].update(status=row["status"], charged_steps=row["steps"],
                                      capture=row["qualified_capture"], hold=row["qualified_hold"],
                                      analysis_error=row["analysis_error"])
            physical.write_atomic(self.ledger_path, self.ledger)

        for row in tuple(available.values()):
            record(row)
        if pending:
            print(f"{name}: {len(pending)} physical rollouts; {len(available)} retained", flush=True)
        if self.workers == 1:
            for folder, job in pending.values():
                row = run_registered(folder, job)
                record(row)
                print(f"  {job['id']}: {row['status']} [{row['steps']}]", flush=True)
        elif pending:
            with ProcessPoolExecutor(max_workers=self.workers) as pool:
                futures = {pool.submit(run_registered, folder, job): job for folder, job in pending.values()}
                for future in as_completed(futures):
                    job = futures[future]
                    row = future.result()
                    record(row)
                    print(f"  {job['id']}: {row['status']} [{row['steps']}]", flush=True)
        return [available[job["id"]] for job in jobs]

    def _check_budget(self):
        bounds = self.cfg["trial_caps"]
        reservations = {role: 0 for role in bounds}
        for row in self.ledger["trials"].values():
            reservations[row["role"]] += 1
        if any(count > bounds[role] for role, count in reservations.items()):
            raise ValueError(f"The batch would exceed the preregistered trial cap: {reservations}")
        self.ledger["reserved_slots"] = reservations

    def nominal(self):
        base = Scenario()
        references = design(self.cfg["design_seed"])
        if references[0] != ANCHOR:
            raise ValueError("The deterministic design must start at the equivalence anchor")
        explored = self.execute("initial_design", [self.job("nominal", p, base) for p in references[1:]])
        points = [self.anchor, *explored]
        pools = {method: [row for row in points if qualified(row)] for method in METHODS}
        search = {}
        for round_index in range(2):
            jobs = []
            search[str(round_index+1)] = provenance = {}
            for method, pool in pools.items():
                centers = rank(pool, method)
                incumbent = centers[0]
                best = incumbent
                if round_index:
                    # Explore a second seed when the deterministic design supplied one.
                    best = next((row for row in centers[1:] if row["job"]["id"] != incumbent["job"]["id"]),
                                incumbent)
                center = CaptureReference(**best["job"]["reference"])
                pair = [self.job("nominal", p, base) for p in poll(center, round_index, self.cfg["poll_seed"])]
                provenance[method] = dict(incumbent=incumbent["job"]["id"], starting_seed=best["job"]["id"],
                                         probes=[job["id"] for job in pair])
                jobs.extend(pair)
            rows = self.execute(f"continuous_poll_{round_index+1}", jobs)
            for method, pool in pools.items():
                chosen = [row for row in rows if row["job"]["id"] in provenance[method]["probes"]]
                combined = {row["job"]["id"]: row for row in [*pool, *chosen] if qualified(row)}
                pools[method] = list(combined.values())
            points.extend(rows)

        selected = {method: representative(pool, method) for method, pool in pools.items()}
        solutions = {"P0": None, **{method: row["job"]["reference"] for method, row in selected.items()}}
        physical.write_atomic(self.directory / "selected_references.json", solutions)
        repeats = self.execute("independent_nominal", [
            self.job("verify", None if ref is None else CaptureReference(**ref), base)
            for ref in solutions.values()
        ])
        unique = {row["job"]["id"]: row for row in points}
        front = nondominated([row for row in unique.values() if qualified(row)],
                             lambda row: row["objective"]["measured_axes"])
        evidence = dict(reference_scales=self.scales, nominal_design=[row["job"]["id"] for row in explored],
                        continuous_search=search,
                        candidates=[nominal_record(row) for row in unique.values()],
                        selected={method: nominal_record(row) for method, row in selected.items()},
                        measured_pareto=[nominal_record(row) for row in front],
                        verification={
                            method: repeat_comparison(self.anchor if method == "P0" else selected[method], row)
                            for method, row in zip(solutions, repeats)
                        })
        physical.write_atomic(self.directory / "nominal.json", evidence)
        return evidence

    def validation(self, selection_directory):
        selection = Path(selection_directory)
        refs = physical.load_json(selection / "selected_references.json")
        nominal = physical.load_json(selection / "nominal.json")
        physical.write_atomic(self.directory / "nominal_selection_source.json", dict(
            directory=str(selection), references_sha256=physical.sha(selection / "selected_references.json"),
            verification_sha256=physical.sha(selection / "nominal.json")))
        if not all(entry["repeat_pass"] for entry in nominal["verification"].values()):
            raise ValueError("Selected references require an independent nominal qualification")
        registered = {case.name: {method: self.job(
            "validation", None if ref is None else CaptureReference(**ref), case)
            for method, ref in refs.items()} for case in self.case_list}
        physical.write_atomic(self.directory / "validation_pairs.json", registered)
        runs = []
        for band, joint in (("single_factor", False), ("joint_random", True)):
            jobs = [job for case, pairing in registered.items() if case.startswith("joint_random_") == joint
                    for job in pairing.values()]
            runs.extend(self.execute("heldout_" + band, jobs))
        by_id = {row["job"]["id"]: row for row in runs}
        table = {case: {method: nominal_record(by_id[job["id"]]) for method, job in pairing.items()}
                 for case, pairing in registered.items()}
        report = dict(cases=table, aggregates={method: aggregate(table, method) for method in refs})
        physical.write_atomic(self.directory / "validation.json", report)
        return report


def nominal_record(row):
    ok = qualified(row)
    return dict(id=row["job"]["id"], role=row["job"]["role"], reference=row["job"]["reference"],
                status=row["status"], stop_status=row["stop_status"], qualified=ok, reason=failure_label(row),
                captured=row["qualified_capture"], hold=row["qualified_hold"], physical_steps=row["steps"],
                raw_index_sha256=row.get("raw_index_sha256"), wall_s=(row.get("timing") or {}).get("total_s"),
                physical_metrics=components(row) if ok else None, events=row.get("events"),
                objective=row.get("objective"), analysis_error=row["analysis_error"])


def repeat_comparison(source, replica):
    record = nominal_record(replica)
    record.update(source=source["job"]["id"], repeat_pass=False)
    if qualified(source) and qualified(replica):
        orig, repeat = components(source), components(replica)
        gaps = {key: float(np.max(np.abs(np.asarray(orig[key]) - repeat[key]))) for key in orig}
        old_events, new_events = source["events"], replica["events"]
        discrete = ("port", "first_contact_s", "first_positive_contact_s", "first_requested_s",
                    "first_approved_s", "actual_latch_s", "requests", "approvals", "confirmation_start_s",
                    "actual_confirmation_start_s", "confirmation_samples", "confirmation_positive",
                    "pre_latch_detachments")
        exact_events = (len(old_events) == len(new_events) == 2
                        and all(old[key] == new[key] for old, new in zip(old_events, new_events)
                                for key in discrete))
        numeric_fields = set(old_events[0]) - set(discrete)
        numeric_differences = {}
        for key in sorted(numeric_fields):
            numeric_differences[key] = max(float(np.max(abs(np.asarray(old[key])-new[key])))
                                           for old, new in zip(old_events, new_events))
        numeric_same = all(np.allclose(old[key], new[key], rtol=1.e-6, atol=1.e-10)
                           for old, new in zip(old_events, new_events) for key in numeric_fields)
        tolerances = all(np.allclose(orig[key], repeat[key], rtol=1.e-6, atol=1.e-10) for key in orig)
        record.update(maximum_repeat_difference=gaps, exact_events=exact_events,
                      maximum_continuous_event_difference=numeric_differences,
                      repeat_pass=bool(tolerances and exact_events and numeric_same))
    return record


def aggregate(table, method):
    rows = [pair[method] for pair in table.values()]
    success = [row for row in rows if row["qualified"]]
    stats = {}
    if success:
        for name in success[0]["physical_metrics"]:
            data = np.array([row["physical_metrics"][name] for row in success])
            stats[name] = dict(median=np.median(data, axis=0), minimum=np.min(data, axis=0),
                               maximum=np.max(data, axis=0))
    return dict(cases=len(rows), captured=sum(row["captured"] for row in rows), complete=len(success),
                success_conditioned_metrics=stats,
                failures={case: pair[method]["reason"] for case, pair in table.items()
                          if not pair[method]["qualified"]})


def recheck_qualification(directory, reference_directory):
    """Re-score replica evidence without scheduling further physical integration."""
    directory, reference_directory = Path(directory), Path(reference_directory)
    current = directory / "nominal.json"
    previous = directory / "nominal_initial_recheck.json"
    report = physical.load_json(current)
    if not previous.is_file():
        previous.write_bytes(current.read_bytes())
    for method, row in report["verification"].items():
        source = reference_directory if method == "P0" else directory / "runs" / row["source"]
        replica = directory / "runs" / row["id"]
        before = physical.load_json(source / "analysis.json")
        rerun = physical.load_json(replica / "analysis.json")
        for folder, receipt in ((source, before), (replica, rerun)):
            if (physical.sha(folder / "result.json") != receipt["physical_result_sha256"]
                    or physical.sha(folder / "runs/capture/raw/index.json") != receipt["raw_index_sha256"]):
                raise ValueError("Nominal qualification receipt changed")
        rerun["objective"] = objective(rerun, report["reference_scales"])
        report["verification"][method] = repeat_comparison(before, rerun)
    physical.write_atomic(current, report)
    return report
