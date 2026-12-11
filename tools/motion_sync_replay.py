"""Replay the policy with the recorded causal measurements and check its decisions."""

import argparse
from pathlib import Path
from time import perf_counter

import numpy as np

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_opt_capture.evaluate import sha, write_atomic
from v6_mujoco.dual_opt_capture.motion_state import Motion, TargetState
from v6_mujoco.dual_opt_capture.motion_sync import KnownTargetPacket, MotionSync, MotionSyncAdapter
from v6_mujoco.dual_opt_capture.plan import Plan
from v6_mujoco.dual_opt_capture.synchronized import OptimalSettings
from v6_mujoco.symmetric_dual.sensing import Packet


def replay(path):
    started = perf_counter()
    result, folder, config, trace = load_trial(path)
    motion = MotionSync(**config["motion_sync"])
    adapter = MotionSyncAdapter(Plan(), config, OptimalSettings(**config["fusion"]), motion)
    xml = (folder / "model.xml").read_text(encoding="utf-8")
    policy = adapter.policy_factory(xml, trace["joint_q_rad"][0, :7], None)
    decisions = np.flatnonzero(trace["control_decided"])
    max_difference = 0.
    for i in decisions:
        base = Packet.from_record(trace, i, True)
        state = Motion(trace["target_com_position_in_W"][i], trace["target_rotation_in_W"][i],
                       trace["target_twist_in_W"][i], trace["target_acceleration_in_W"][i])
        target = TargetState(float(trace["target_sample_time_s"][i]), state)
        measured = KnownTargetPacket(base.telemetry, base.contact, base.normal_N, base.wrench_W,
                                     base.latched, None, None, target)
        decision = policy.decide(measured)
        original = trace["proposed_ctrl_nm"][i]
        if decision.command is None:
            assert np.isnan(original).all(), f"Unexpected proposal at sample {i}"
        else:
            np.testing.assert_allclose(decision.command, original, atol=1e-9, rtol=0.,
                                       err_msg=f"Motor torque at sample {i}")
            max_difference = max(max_difference, float(np.max(abs(decision.command - original))))
        assert (int(decision.phase), decision.request, decision.approved) == (
            trace["policy_phase"][i], trace["latch_requested"][i], trace["latch_approved"][i]), i
    return dict(run_id=result["id"], status="PASS", samples=len(decisions), max_difference_Nm=max_difference,
                raw_index_sha256=result["raw_index_sha256"], result_sha256=sha(path), replay_wall_s=perf_counter() - started)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = replay(args.result)
    write_atomic(args.output, result)
    print(result, flush=True)


if __name__ == "__main__":
    main()
