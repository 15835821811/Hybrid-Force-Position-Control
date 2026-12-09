"""Read-only evidence extraction for the capture-planning research report."""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

from v6_mujoco.dual_capture_planning.run import OUTPUT
from v6_mujoco.dual_opt_capture import evaluate as physical


METHODS = ("P0", "P1", "P2", "P3", "P4")
SCIENTIFIC_METRICS = ("base_rate", "base_angle", "impulse", "capture_load", "capture_time",
                      "lock_energy", "post_energy", "task_time")


def candidate_facts(row):
    events = row.get("events") or []
    by_side = {event["port"]: event for event in events}
    start = [by_side[i]["first_contact_s"] for i in range(2) if i in by_side]
    latch = [by_side[i]["actual_latch_s"] for i in range(2) if i in by_side]
    metrics = row["physical_metrics"]
    return dict(id=row["id"], reference=row["reference"], status=row["status"],
                reason=row["reason"], raw_index_sha256=row["raw_index_sha256"],
                first_contact_left_right_s=start, latch_left_right_s=latch, metrics=metrics)


def safe_relative(new, base):
    return 100. * (np.asarray(new) / np.asarray(base) - 1.)


def calibration(samples):
    report = {}
    for welds in (0, 1, None):
        group = [r for r in samples if (welds is None or r["prior_welds"] == welds)
                 and r["duration_10ms"] >= .009999]
        if not group:
            continue
        pred = np.array([r["predicted"] for r in group])
        observed = np.array([r["actual_10ms"] for r in group])
        error = pred - observed
        mass = np.array([r["actual_direction_mass"]/r["free_direction_mass"] for r in group])
        report["both_modes" if welds is None else str(welds)] = dict(
            samples=len(error), bias_Ns=np.mean(error), MAE_Ns=np.mean(abs(error)),
            RMSE_Ns=np.sqrt(np.mean(error**2)),
            measured_short_median_Ns=np.median(observed), prediction_median_Ns=np.median(pred),
            constrained_to_free_mass_ratio=[np.min(mass), np.median(mass), np.max(mass)])
    return report


def findings(study, reference_check):
    nominal = physical.load_json(study / "nominal.json")
    ledger = physical.load_json(study / "ledger.json")
    verification = nominal["verification"]
    p0 = verification["P0"]["physical_metrics"]
    p4 = verification["P4"]["physical_metrics"]
    rows = nominal["candidates"]
    qualified = [row for row in rows if row["qualified"]]
    fit = physical.load_json(study / "figures/impulse_samples.json")

    matched_timing = []
    matched_shape = []
    anchor = physical.load_json(reference_check / "job.json")["reference"]
    for row in rows:
        changed = {key for key in anchor if row["reference"][key] != anchor[key]}
        if not changed or changed == {"stagger_s"}:
            matched_timing.append(candidate_facts(row))
        if not changed or changed <= {"left_shape_end_rad", "right_shape_end_rad"}:
            fact = candidate_facts(row)
            directory = reference_check if not changed else study / "runs" / row["id"]
            summary = physical.load_json(directory / "analysis.json").get("observed")
            if summary:
                fact["equivalent_mass_kg"] = {
                    port: event["direction_mass_kg"][i] for event in summary["impact"]["predictions"]
                    for i, port in enumerate(event["ports"])
                }
                fact["joint_authority_rank"] = summary.get("double_lock", {}).get("ideal_internal_joint_rank")
            matched_shape.append(fact)

    validation = physical.load_json(study / "heldout/validation.json")
    boundary_study = physical.load_json(study / "boundaries/validation.json")
    cases = {**validation["cases"], **boundary_study["cases"]}
    spin_cases = ("spin_060", "spin_080", "nominal", "spin_120", "spin_165",
                  "boundary_spin_200", "boundary_spin_275", "boundary_spin_400")
    rates = [.048, .064, .080, .096, .132, .160, .220, .320]
    delays = [0, 2, 4, 6, 8, 10, 14]
    delay_cases = ["nominal", "delay2", *[f"boundary_delay_{ms:02d}" for ms in delays[2:]]]
    scope = {}
    for method in METHODS:
        passes = [verification[method]["qualified"] if name == "nominal" else cases[name][method]["qualified"]
                  for name in spin_cases]
        boundaries = [[rates[i], rates[i+1]] for i in range(len(rates)-1) if passes[i] != passes[i+1]]
        delay_passes = [verification[method]["qualified"] if name == "nominal" else cases[name][method]["qualified"]
                        for name in delay_cases]
        delay_brackets = [[delays[i], delays[i+1]] for i in range(len(delays)-1)
                          if delay_passes[i] != delay_passes[i+1]]
        scope[method] = dict(rates_rad_s=rates, complete=passes, transition_brackets_rad_s=boundaries,
                             pure_delay_ms=delays, pure_delay_complete=delay_passes,
                             transition_brackets_delay_ms=delay_brackets,
                             genuine_delay0=verification[method]["qualified"],
                             genuine_delay2=cases["delay2"][method]["qualified"],
                             archived_delay10=cases["delay10"][method]["qualified"],
                             failure_modes=Counter(validation["aggregates"][method]["failures"].values()),
                             joint_random_complete=sum(pair[method]["qualified"] for case, pair in cases.items()
                                                       if case.startswith("joint_random_")))
    certification = physical.load_json(study / "certified_nominal.json")
    validated_source = certification["validation_reference_transfer"]["P4"]
    certified_p4 = verification[validated_source]["physical_metrics"]
    shared = [pair for pair in validation["cases"].values()
              if pair["P0"]["qualified"] and pair[validated_source]["qualified"]]
    paired = {}
    for name in ("impulse", "post_energy", "task_time", "base_rate"):
        ratios = []
        for pair in shared:
            reference = pair["P0"]["physical_metrics"][name]
            proposal = pair[validated_source]["physical_metrics"][name]
            ratios.append(float(safe_relative(np.sum(proposal), np.sum(reference))))
        if ratios:
            paired[name] = dict(median_percent=np.median(ratios), min_percent=np.min(ratios),
                                max_percent=np.max(ratios), decreases=sum(value < 0. for value in ratios))
    correlations = {}
    if len(qualified) > 2:
        score = spearmanr([row["physical_metrics"]["lock_energy"] for row in qualified],
                          [row["physical_metrics"]["post_energy"] for row in qualified]).statistic
        correlations["nominal_lock_energy_and_post_integral_spearman"] = float(score) if np.isfinite(score) else None
    front_ids = [row["id"] for row in nominal["measured_pareto"]]
    all_trials = {**ledger["trials"], **physical.load_json(study / "heldout/ledger.json")["trials"]}
    all_trials.update(physical.load_json(study / "boundaries/ledger.json")["trials"])
    spent = Counter()
    for row in all_trials.values():
        spent[row["role"]] += row.get("charged_steps", 0)
    nominal_run_count = Counter(row["role"] for row in all_trials.values())
    timing = [row["wall_s"] for row in rows if row["wall_s"] is not None]
    return dict(verified={method: candidate_facts(verification[method]) for method in METHODS},
                original_P4_nomination_vs_P0_percent={key: safe_relative(p4[key], p0[key]) for key in SCIENTIFIC_METRICS},
                certified_P4_vs_P0_percent={key: safe_relative(certified_p4[key], p0[key]) for key in SCIENTIFIC_METRICS},
                certified_P4_heldout_source=validated_source,
                nominal_qualified=len(qualified), nominal_candidates=len(rows), measured_pareto=front_ids,
                matched_reference_stagger=matched_timing, matched_terminal_shape=matched_shape,
                nominal_failures=[candidate_facts(row) for row in rows if not row["qualified"]],
                heldout_aggregates=validation["aggregates"], boundary_aggregates=boundary_study["aggregates"],
                feasibility=scope,
                impact_fit_nominal=calibration(fit["nominal"]),
                impact_fit_heldout_distinct=calibration(fit["heldout"]),
                heldout_paired_certified_P4_P0=dict(cases=len(shared), deltas=paired),
                correlations=correlations, trial_counts=nominal_run_count, integration_steps=spent,
                nominal_candidate_wall_s=dict(median=np.median(timing), maximum=np.max(timing)),
                independent_nominal_repeats_exact=all(
                    all(v == 0. for v in row["maximum_repeat_difference"].values())
                    for row in verification.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=OUTPUT / "campaign")
    parser.add_argument("--reference-check", type=Path, default=OUTPUT / "reference_regression")
    options = parser.parse_args()
    result = findings(options.study, options.reference_check)
    physical.write_atomic(options.study / "findings.json", result)


if __name__ == "__main__":
    main()
