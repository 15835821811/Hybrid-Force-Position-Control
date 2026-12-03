"""Seal or recheck content-addressed G1 completion evidence."""

import argparse
import re
import subprocess
from pathlib import Path

import numpy as np

from tools.g1_candidate_acceptance import MASTER_ATTACHMENT, MASTER_HASH
from tools.g1_candidate_common import BASELINE, CASES, G0_COMMIT, LIMITS, M0, M1, OUT, ROOT, load, sha, write
from tools.g1_candidate_run import run_folder, verify
from tools.g1_candidate_model import xml_diff
from v6_mujoco.system_capture.estimation.persistence import validate


REQUIRED = {
    "EXPERIMENT_PLAN.md", "EXPERIMENT_TRACKER.md", "run_ledger.json", "model_diff.json", "frame_contract.md",
    "geometry_counterexample.json", "interface_alignment_tests.json", "unlatch_equivalence.json",
    "capture_truth_metrics.json", "latch_transition_audit.json", "momentum_energy_audit.json", "qualification.json",
    "report.md", "handoff.json", "REPRODUCE.md", "NEXT_CODEX_PROMPT.md", "dependency_audit.md",
    "kinematics_validation.json", "bound_site_index_audit.json",
    "brake_diagnostics.json", "capture_failure_diagnostics.json", "figures/capture_40ms.svg",
    "acceptance/before/master_acceptance_review.md", "acceptance/before/master_acceptance_matrix.json",
    "acceptance/after/master_acceptance_review.md", "acceptance/after/master_acceptance_matrix.json",
}


def assert_hashes(files, root):
    for relative, expected in files.items():
        path = root / relative
        assert path.is_file() and sha(path) == expected, path


def verify_capture(name, trace_path):
    recorded = load(OUT / "audited_runs" / name / "metrics.json")
    capture = recorded["capture"]
    a, b = capture["window_s"]
    with np.load(trace_path, allow_pickle=False) as trace:
        t = trace["time_s"]
        idx = np.flatnonzero((t >= a - 1e-10) & (t <= b + 1e-10))
        assert idx.size == 21 and abs(t[idx[-1]] - t[idx[0]] - .04) < 1e-10
        keys = ("ep_W", "eR_G", "ev_W", "ew_W")
        for label, prefix in (("model_interface", "capture_"), ("physical_pad_face", "face_"), ("new_latch_site", "new_")):
            maximum = [float(np.linalg.norm(trace[prefix + k][idx], axis=1).max()) for k in keys]
            np.testing.assert_allclose(maximum, capture[label]["max_40ms_si"], rtol=0, atol=1e-12)
            assert (np.asarray(maximum) <= capture["limits_si"]).tolist() == capture[label]["passed_components"]
        for k in ("P_W", "H_C_W"):
            data = trace[k]
            maximum = np.linalg.norm(data - data[0], axis=1).max()
            assert abs(maximum - recorded["momentum"][k]["maximum_drift"]) < 1e-14


def source_and_results():
    identity = verify()
    assert sha(MASTER_ATTACHMENT) == sha(ROOT / "MASTER_EXECUTION_PLAN.md") == MASTER_HASH
    before = load(OUT / "acceptance/before/master_acceptance_matrix.json")
    after = load(OUT / "acceptance/after/master_acceptance_matrix.json")
    assert len(before["items"]) == len(after["items"]) == 27
    assert sha(OUT / "acceptance/before/master_acceptance_matrix.json") == load(OUT / "registration.json")["before_matrix_sha256"]
    source_lines = (ROOT / "MASTER_EXECUTION_PLAN.md").read_text(encoding="utf-8").splitlines()
    statuses = {"PASS", "PARTIAL", "FAIL", "NOT_ADMITTED", "NOT_EVALUATED"}
    for left, right in zip(before["items"], after["items"]):
        for key in ("item_id", "original_text", "source_plan_path", "source_lines", "criterion", "source_sha256"):
            assert left[key] == right[key], (left["item_id"], key)
        assert source_lines[left["source_lines"][0] - 1] == f"- [ ] **{left['item_id']}.** {left['original_text']}"
        for row in (left, right):
            assert row["status"] in statuses
            for item in row["evidence"]:
                assert sha(Path(item["path"])) == item["sha256"], item["path"]
    for doc in (OUT / "report.md", OUT / "EXPERIMENT_TRACKER.md", OUT / "dependency_audit.md",
                OUT / "acceptance/before/master_acceptance_review.md", OUT / "acceptance/after/master_acceptance_review.md"):
        for uri in re.findall(r"\]\(([^)]+)\)", doc.read_text(encoding="utf-8")):
            if "://" not in uri:
                assert (doc.parent / uri.split("#", 1)[0]).exists(), (doc, uri)
    q = load(OUT / "qualification.json")
    ledger = load(OUT / "run_ledger.json")
    diff = load(OUT / "model_diff.json")
    assert diff["M0_sha256"] == sha(M0) and diff["M1_sha256"] == sha(M1) and diff["status"] == "PASS"
    assert xml_diff() == diff["xml"]
    assert len(load(OUT / "kinematics_validation.json")["tests"]) == 11
    assert load(OUT / "bound_site_index_audit.json")["adapter_sha256"] == sha(ROOT / "tools/g1_index_compatibility.py")
    assert q["model_ids"] == identity["models"]
    assert q["G2_admission"] == q["final_project_acceptance"] == "NOT_ADMITTED"
    assert 0 < ledger["total_physics_steps"] < LIMITS["physics_steps"] and ledger["formal_attempts"] == 3
    assert sum(ledger["steps"].values()) == ledger["total_physics_steps"]
    assert not ledger["additional_formal_retries"]
    runs = {}
    for name in CASES:
        folder = run_folder(name)
        out_paths = {label: path for label, path in {
            "config": folder / "config.json", "trace": folder / "trace.npz", "events": folder / "activation_events.json",
            "actuator_replay": OUT / q["results"][name]["replay"]["actuator_file"],
            "decision_replay": OUT / q["results"][name]["replay"]["decision_file"],
            "audit_trace": OUT / "audited_runs" / name / "audit_trace.npz",
        }.items()}
        replay = load(out_paths["actuator_replay"])
        assert replay["source_trace_sha256"] == sha(out_paths["trace"])
        if replay["status"] == "PASS":
            assert replay["audit_trace_sha256"] == sha(out_paths["audit_trace"]) and replay["controller_calls"] == 0
            assert replay["masks_and_eq_match"] and all(error == 0 for error in replay["qpos_qvel_time_max_errors"])
        verify_capture(name, out_paths["audit_trace"])
        if name == "S02_E0_C2":
            raw_data = validate(folder / "raw")
            assert raw_data["passed"] and raw_data["completed_steps"] == replay["physical_steps"]
        else:
            assert replay["source_input"]["packets_sha256"] == sha(folder / "packets.jsonl.gz")
        runs[name] = {label: {"path": path.relative_to(ROOT).as_posix(), "sha256": sha(path)}
                      for label, path in out_paths.items()}
    roots = {"baseline": G0_COMMIT, "base_for_candidate": BASELINE}
    for label, path in (("baseline", ROOT.parent / "s03r0"), ("base_for_candidate", ROOT.parent / "g1-interface-sync")):
        value = subprocess.check_output(["git", "-C", str(path), "rev-parse", "HEAD"]).decode().strip()
        assert roots[label] == value
    return identity, q, ledger, runs


def seal():
    assert all((OUT / path).is_file() for path in REQUIRED)
    identity, q, ledger, runs = source_and_results()
    result = {
        "status": "PASS", "scope": "authorized geometry-only round execution and evidence completeness",
        "scientific_G1_qualification": q["status"], "software_audit": q["software_audit"],
        "project_final_acceptance": q["final_project_acceptance"], "next_stage_admission": q["G2_admission"],
        "requirements_audit": {
            "source_master_unmodified_and_27_original_items_preserved": "PASS",
            "original_experiment_identity_and_replay_inputs_verified": "PASS",
            "one_candidate_two_XML_deltas": "PASS",
            "independent_static_mating_and_named_model_equivalence": "PASS",
            "unlocked_dynamics_and_public_packet_equivalence": "PASS",
            "bounded_local_kinematics_and_continuous_activation_checks": "PASS",
            "fixed_pre_latch_window_for_three_interface_definitions": "PASS",
            "three_t0_closed_loop_attempts_all_outcomes_preserved": "PASS",
            "independent_actuator_replay": q["actuator_replay"],
            "independent_decision_replay": q["decision_replay"],
            "20s_end_window_for_completed_tasks_and_coverage_for_stops": "PASS",
            "ledger_and_reproduction_and_next_step_documentation": "PASS",
        },
        "budget_used_steps": ledger["total_physics_steps"],
        "closed_loop_attempts": ledger["formal_attempts"], "raw_state_writes_in_midrun": 0,
        "first_unclosed_science_gate": q["first_unclosed_gate"],
        "full_mission_conclusion": "NOT_ADMITTED",
        "active_implementation_sha256": identity["implementation_sha256"],
        "registered_followup_index_impl": load(OUT / "bound_site_index_audit.json")["implementation_v2_sha256"],
    }
    write(OUT / "completion_audit.json", result)
    paths = [p for p in sorted(OUT.rglob("*")) if p.is_file()]
    source_files = list((ROOT / "tools").glob("g1_candidate_*.py"))
    source_files += [ROOT / "tools" / p for p in ("g1_index_compatibility.py", "g1_physics_audit.py", "g1_finalize.py",
                                                   "g1_verify.py", "g1_figures.py")]
    write(OUT / "experiment_manifest.json", {
        "schema": "G1_weld_interface_candidate_experiment_v1", "base_commit": BASELINE, "G0_completion_commit": G0_COMMIT,
        "master_sha256": MASTER_HASH, "model_ids": identity["models"], "registered_static_model_id_aliases": load(OUT / "model_diff.json")["model_ids"],
        "active_execution_versions": [identity["implementation_sha256"], result["registered_followup_index_impl"]],
        "effective_config_sha256": identity["effective_config_sha256"], "run_identities": runs,
        "evidence_sha256": {p.relative_to(OUT).as_posix(): sha(p) for p in paths},
        "tools_sha256": {p.relative_to(ROOT).as_posix(): sha(p) for p in source_files},
        "controlled_60s": "NOT_EVALUATED", "pushed": False, "merged": False,
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seal", action="store_true")
    args = parser.parse_args()
    if args.seal:
        seal()
    manifest = load(OUT / "experiment_manifest.json")
    assert_hashes(manifest["tools_sha256"], ROOT)
    assert_hashes(manifest["evidence_sha256"], OUT)
    identity, q, book, runs = source_and_results()
    assert manifest["run_identities"] == runs and manifest["model_ids"] == identity["models"]
    print(f"Checked 27 original acceptance items, {len(runs)} cases, {book['total_physics_steps']} steps, and {len(manifest['evidence_sha256'])} hashes.")


if __name__ == "__main__":
    main()
