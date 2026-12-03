"""Replay the ordered S02 runner boundary using original observations and proposals."""

from dataclasses import dataclass

import numpy as np

from tools.g1_online_common import OUT, historical, load, operation, register, sha, write
from tools.g1_candidate_common import plant
from v6_mujoco.adaptive_capture.evaluation import capture, safety
from v6_mujoco.model import default_model_spec
from v6_mujoco.system_capture.contracts import decode
from v6_mujoco.system_capture.estimation.persistence import records


VERSION = "S02_TERMINATION_EVENT_CHAIN_V2"


def observation(row):
    return {key: np.asarray(value) if isinstance(value, list) else value
            for key, value in row["observation"].items()}


@dataclass(frozen=True)
class RunnerFacts:
    safety_reason: tuple = (None, None)
    invalid_proposal: str | None = None
    task_failed: bool = False
    command_violated: bool = False
    false_capture: bool = False
    deadline: bool = False
    completed: bool = False

    def resolve(self):
        """Inherited S02 pre-application precedence, not a label translation."""
        safety_code, detail = self.safety_reason
        if safety_code:
            return safety_code, detail, "plant_safety"
        if self.invalid_proposal:
            return self.invalid_proposal, None, "controller"
        if self.task_failed:
            return "HQP_FAILED", None, "current_task"
        if self.command_violated:
            return "INTERFACE_COMMAND_LIMIT", "proposal exceeds unchanged actuator limits", "command_limit"
        if self.false_capture:
            return "FALSE_CAPTURE", "estimated approval fails independent actual gate", "capture_truth"
        if self.deadline:
            return "APPROACH_TIMEOUT", None, "clock"
        if self.completed:
            return "COMPLETED", None, "clock"
        return "RUNNING", None, None


def reconstruct(rows, cfg, tasks, model, plant_safety=safety, truth_capture=capture, inspect_stop=None):
    def take(kind):
        try:
            row = next(rows)
        except StopIteration as error:
            raise ValueError(f"Missing committed {kind} event") from error
        if row["kind"] != kind:
            raise ValueError(f"Expected {kind}, got {row['kind']}")
        return row

    initial = take("initial_state")
    first = observation(initial)
    state = first
    time = initial["time"]
    completed = 0
    last_application = None
    seen_latch = None
    cfg_mission = cfg["mission"]
    torque_limit = default_model_spec().torque_limits_nm
    current_tasks = {row["time"]: row for row in tasks}
    while True:
        packet_row = take("packet_received")
        proposal_row = take("proposal")
        if not (packet_row["step"] == proposal_row["step"] == completed and
                abs(packet_row["time"] - time) < 1e-10 and abs(proposal_row["time"] - time) < 1e-10):
            raise ValueError("Packet/proposal not at the completed physical endpoint")
        packet = decode(packet_row["packet"])
        p = decode(proposal_row["proposal"])
        assert abs(packet.t_control - time) < 1e-10 and abs(p.t_control - time) < 1e-10
        obs = observation(proposal_row)
        if not all(np.array_equal(obs[k], state[k]) for k in ("qpos", "qvel", "eq_active")):
            raise ValueError("Proposal physical state differs from last completed observation")
        task = current_tasks.get(time)
        if p.latch_request:
            if seen_latch is not None:
                raise ValueError("Repeated latch request")
            seen_latch = time
        facts = RunnerFacts(
            safety_reason=plant_safety(obs, first, model),
            invalid_proposal=p.decision if not p.actuation_valid else None,
            task_failed=bool(task and (not task["success"] or any(task["bound_conflicts"]))),
            command_violated=bool(np.any(abs(p.tau7) > torque_limit + 1e-8)),
            false_capture=p.latch_request and not truth_capture(obs),
            deadline=seen_latch is None and time >= cfg_mission["approach_deadline_s"] - 1e-9,
            completed=seen_latch is not None and time >= seen_latch + cfg_mission["post_duration_s"] - 1e-9,
        )
        status, detail, origin = facts.resolve()
        if status != proposal_row["status"] or (detail is not None and detail != proposal_row["reason"]):
            raise ValueError(f"First different event at {time:.12f}: {status}, {detail}, recorded {proposal_row['status']}")
        if status != "RUNNING":
            if next(rows, None) is not None:
                raise ValueError("Events exist after the terminal proposal")
            extra = inspect_stop(obs, first, facts) if inspect_stop else {}
            return dict(time_s=time, step_index=completed, first_trigger=status, cause=detail,
                        public_decision=p.decision, origin=origin, recorded_reason=proposal_row["reason"],
                        packet_sequence=packet_row["sequence"], proposal_sequence=proposal_row["sequence"],
                        last_completed_application=last_application, terminal_input_applied=False,
                        terminal_integration_completed=False, prior_latch_time_s=seen_latch, **extra)
        applied = take("input_applied")
        after = take("step_completed")
        if (applied["step"] != completed or after["step"] != completed or
                abs(applied["time"] - time) >= 1e-10 or abs(after["time"] - time - cfg["dt"]) >= 1e-10 or
                not np.array_equal(applied["tau"], p.tau7) or applied["latch"] != p.latch_request):
            raise ValueError("Applied input/completion pair differs from proposal")
        completed += 1
        time = after["time"]
        state = observation(after)
        last_application = dict(input_sequence=applied["sequence"], completion_sequence=after["sequence"],
                                applied_time_s=applied["time"], completion_time_s=time, latch=applied["latch"],
                                applied_tau_nm=applied["tau"])


def regression_tests():
    assert RunnerFacts(safety_reason=("POSTGRASP_SAFETY_FAILED", "actual rho > 1"),
        invalid_proposal="NO_VERIFIED_CONTROL", task_failed=True, completed=True).resolve() == (
        "POSTGRASP_SAFETY_FAILED", "actual rho > 1", "plant_safety")
    assert RunnerFacts(invalid_proposal="NO_VERIFIED_CONTROL", false_capture=True).resolve()[0] == "NO_VERIFIED_CONTROL"
    assert RunnerFacts(safety_reason=("MOMENTUM_OR_NUMERICS_FAILED", "solver residual"), completed=True).resolve()[0] == "MOMENTUM_OR_NUMERICS_FAILED"
    assert RunnerFacts(completed=True).resolve()[0] == "COMPLETED"
    assert RunnerFacts().resolve()[0] == "RUNNING"
    try:
        reconstruct(iter(()), {}, (), None)
    except ValueError as exc:
        assert "Missing committed" in str(exc)
    else:
        raise AssertionError("Missing record accepted")
    return ["simultaneous measured overload vs prediction", "prediction rejection", "measured numeric gate",
            "normal completion", "continues", "missing committed event"]


def original_case():
    name = "S02_E0_C2"
    prior = historical(name)
    cfg, completion = load(prior / "config.json"), load(prior / "completion.json")
    result = load(prior / "decision_replay.json")
    raw = prior / "raw"
    assert not result["passed"] and result["proposals_and_snapshots_match"] and result["max_intermediate_error"] == 0.
    assert result["raw_validation"]["index_sha256"] == sha(raw / "index.json")
    assert result["packets"] == completion["physical_steps"] + 1

    def stop_data(obs, first, facts):
        return dict(legacy_moment_residual_Nm=obs["action_reaction_moment_geometry_error_nm"],
                    actual_rho=obs["load_fraction"], simultaneous_proposal_invalid=facts.invalid_proposal)

    event = reconstruct(iter(records(raw)), cfg, load(prior / "tasks.json"), plant(cfg).model, inspect_stop=stop_data)
    assert event["first_trigger"] == completion["status"] and event["cause"] == completion["reason"]
    assert event["step_index"] == completion["physical_steps"] and event["time_s"] == completion["end_time_s"]
    assert event["public_decision"] == result["terminal_decision"] == "CONTROL"
    assert event["last_completed_application"]["latch"]
    latch, = load(prior / "activation_events.json")
    assert latch["time_s"] == event["last_completed_application"]["applied_time_s"]
    assert latch["qpos_before"] == latch["qpos_after"] and latch["qvel_before"] == latch["qvel_after"]
    return dict(status="PASS", verifier_version=VERSION, original_combined_validation="FAIL",
                original_control_replay="PASS", independently_reconstructed_termination=event,
                cause_of_verifier_discrepancy="The original checker compared the controller output to the runner's higher-priority independently applied plant safety stop.",
                original_paths_sha256={str(p): sha(p) for p in (raw / "index.json", prior / "completion.json",
                     prior / "decision_replay.json", prior / "activation_events.json", prior / "tasks.json")},
                tests=regression_tests(), integration_steps=0)


def main():
    if not (OUT / "registration.json").exists():
        register()
    first = "01_s02_terminal_chain"
    name = first + "_decoded_arrays" if (OUT / "operations" / first).exists() else first
    with operation(name, "diagnostic"):
        result = original_case()
        write(OUT / "replay_termination_audit.json", result)
        event = result["independently_reconstructed_termination"]
        markdown = (
            "# S02 原始终止事件复核\n\n"
            f"原决策验证保留 FAIL。版本 `{VERSION}` 重建了 {event['step_index']} 个已完成积分步，逐步核对公开提案、实际施加和完成记录。\n\n"
            f"最后施加输入于 {event['last_completed_application']['applied_time_s']:.3f} s 伴随锁紧。"
            f"在 {event['time_s']:.3f} s，公开提案仍为 `{event['public_decision']}`，"
            f"外置安全检查率先触发 `{event['first_trigger']}`，原因为 `{event['cause']}`。"
            f"原力偶残差 {event['legacy_moment_residual_Nm']:.9g} N·m。该样点的提案与后继积分均未执行。\n\n"
            "新核验比较时标、优先级、实际施加及终止义务，并保留公共决策与安全事件两个标签。"
            "缺少已提交的原始记录时停止验证。独立模型索引适配审计沿用原残差门限。"
            "[原始哈希及回归](replay_termination_audit.json)\n"
        )
        (OUT / "replay_termination_audit.md").write_text(markdown, encoding="utf-8")
    print(result["status"], result["verifier_version"])


if __name__ == "__main__":
    main()
