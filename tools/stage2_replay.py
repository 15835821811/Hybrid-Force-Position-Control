"""Independent physical reintegration and public-packet controller replay."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from time import perf_counter, time
from unittest.mock import patch
import warnings

import mujoco
import numpy as np

from tools import symmetric_dual_replay as referee
from v6_mujoco.dual_opt_capture.synchronized import OptimalSettings
from v6_mujoco.dual_robust_capture.adapter import Stage2Adapter
from v6_mujoco.dual_robust_capture.run import STEP_CAP, WALL_CAP_S, compile_ledger, load_run, result_receipt
from v6_mujoco.dual_robust_capture.scenes import baseline
from v6_mujoco.dual_robust_capture.sensing import PublicPacket


ACTUAL_STOPS = {
    "JOINT_OR_ACTUATOR_LIMIT", "JOINT_ACCELERATION_LIMIT", "INTERFACE_LOAD_LIMIT", "CLOSED_PORT_POSE_LIMIT",
    "CONTACT_GEOMETRY_FAILURE", "P_W_DRIFT_LIMIT", "H_C_W_DRIFT_LIMIT", "WHEEL_SPEED_LIMIT",
    "EXTERNAL_FORCE_OR_SOLVER_WARNING", "NONFINITE",
}


def public_replay(adapter, xml, cfg, trace, stop):
    result = {}
    t = trace["time_s"]
    valid = trace["sensor_pose_present"]
    np.testing.assert_allclose(t[valid], trace["pose_arrival_s"][valid], atol=1e-9, rtol=0.)
    dt = cfg["dt_s"]
    for channel, stamps, arrivals, ticks, period, delay in (
        ("pose", trace["sensor_pose_stamp_s"], trace["pose_arrival_s"], valid,
         cfg["sensors"]["pose_period_s"], cfg["sensors"]["delay_s"]),
        ("force", trace["force_stamp_s"], trace["force_arrival_s"], trace["force_fresh"],
         dt, cfg["sensors"]["force_delay_s"]),
    ):
        observed = arrivals[ticks] - stamps[ticks]
        quantized = np.ceil(delay / dt - 1e-10) * dt
        np.testing.assert_allclose(observed, quantized, atol=1e-9, rtol=0.)
        np.testing.assert_allclose(np.diff(stamps[ticks]), period, atol=1e-9, rtol=0.)
        if len(observed):
            result[channel] = dict(samples=int(ticks.sum()), configured_delay_s=delay,
                                   measured_delay_s=[float(observed.min()), float(observed.max())])
    np.testing.assert_array_equal(trace["force_id"][trace["force_fresh"]],
                                  np.arange(np.count_nonzero(trace["force_fresh"])))
    assert np.isnan(trace["sensor_ideal_pose"]).all() and np.isnan(trace["sensor_ideal_velocity"]).all()
    control = adapter.policy_factory(xml, cfg["home_left_joints_rad"], None)
    error = 0.
    steps = 0
    for i in np.flatnonzero(trace["control_decided"]):
        packet = PublicPacket.from_record(trace, i, True)
        decision = control.decide(packet)
        assert (decision.request, decision.approved, int(decision.phase)) == (
            trace["latch_requested"][i], trace["latch_approved"][i], trace["policy_phase"][i])
        if decision.command is None:
            assert i == len(t) - 1 and np.isnan(trace["proposed_ctrl_nm"][i]).all()
            assert decision.reason == stop
        else:
            error = max(error, float(np.max(abs(decision.command - trace["proposed_ctrl_nm"][i]))))
        for name, value in control.prediction.estimate_record().items():
            if not name.endswith("_ns"):
                np.testing.assert_allclose(value, trace[name][i], atol=1e-12, rtol=0., equal_nan=True)
        if adapter.robust_post and control.both_since is not None and control.prediction.latest.valid:
            for name, value in control.app.braking.robust_diagnostics.items():
                if not name.endswith("_ns"):
                    np.testing.assert_allclose(value, trace[name][i], atol=1e-10, rtol=0., equal_nan=True)
        steps += 1
    if error >= 1e-10:
        raise ValueError(f"Public replay torque error: {error:.3g} N m")
    return dict(status="PASS", telemetry_packets=len(t), control_decisions=steps,
                maximum_command_difference_Nm=error, physical_truth_fields_supplied=False,
                **result)


def replay_one(job):
    path, directory, deadline = job
    result, cfg, xml, trace = load_run(path)
    adapter = Stage2Adapter(baseline.Plan(), cfg, OptimalSettings(**cfg["fusion"]))
    directory.mkdir(parents=True, exist_ok=False)
    original = mujoco.mj_step
    started = perf_counter()
    steps = 0

    def counted_step(model, data, nstep=1):
        nonlocal steps
        if steps + nstep > result["steps"] or time() >= deadline:
            raise TimeoutError("Replay exceeded its trajectory or wall-time reservation")
        steps += nstep
        return original(model, data, nstep)

    def no_integration(*unused):
        raise RuntimeError("Public-only replay attempted physical integration")

    def restore_plant(content, *unused, **unused_keywords):
        return adapter.truth_plant(content)

    fixed, dynamics, public = (dict(status="NOT_AUDITED") for _ in range(3))
    try:
        stop = result["stop_status"]
        actual = stop if stop in ACTUAL_STOPS or stop.startswith("UNINTENDED_CLEARANCE:") else None
        with patch.object(referee, "Plant", restore_plant), patch.object(mujoco, "mj_step", counted_step):
            fixed, dynamics = referee.fixed_input(xml, cfg, trace, require_dual_lock=result["physical_pass"],
                                                  terminal_verdict=actual)
        expect = [{k: e[k] for k in ("port", "time_s")} for e in result["qualification"]["latches"]]
        if fixed["activated_ports"] != expect or steps != result["steps"]:
            raise ValueError("Replay did not reproduce the recorded lock events and physical steps")
        for event in expect:
            window = np.abs(trace["time_s"] - (event["time_s"] - .020)) <= .020 + 1e-9
            force = trace["contact_normal_N"][window, event["port"]]
            assert len(force) == 21 and np.all((force > 0.) & (force <= 2.))
    except Exception as error:
        import traceback
        fixed = dict(status="FAIL", error=repr(error), detail=traceback.format_exc())
    try:
        with patch.object(mujoco, "mj_step", no_integration), warnings.catch_warnings(record=True) as messages:
            public = public_replay(adapter, xml, cfg, trace, result["stop_status"])
        if messages:
            counts = {}
            for entry in messages:
                message = str(entry.message)
                counts[message] = counts.get(message, 0) + 1
            public["diagnostic_warning_counts"] = counts
    except Exception as error:
        import traceback
        public = dict(status="FAIL", error=repr(error), detail=traceback.format_exc())
    success = all(data["status"] == "PASS" for data in (fixed, dynamics, public))
    receipt = dict(id=result["id"], path=str(path), status="PASS" if success else "FAIL",
                   source_index_sha256=result["raw_index_sha256"], steps=steps, wall_s=perf_counter() - started,
                   fixed=fixed, dynamics=dynamics, public=public)
    baseline.write_atomic(directory / "replay.json", receipt)
    return receipt


def execute(root, paths, workers, *, retries=()):
    ledger = compile_ledger(root)
    deadline = ledger["started_unix_s"] + WALL_CAP_S
    jobs = []
    reservation = 0
    previous = {}
    replays = root / "replays"
    for receipt in sorted(replays.glob("*/replay.json"), key=lambda path: path.stat().st_mtime):
        row = baseline.load_json(receipt)
        previous[row["id"]] = row
    for path in paths:
        result = result_receipt(path)
        label = result["id"]
        if label in previous and (previous[label]["status"] == "PASS" or label not in retries):
            continue
        dest = replays / label
        attempt = 1
        while dest.exists():
            if not (dest / "replay.json").exists():
                raise RuntimeError(f"Replay source has an unsettled attempt: {dest}")
            attempt += 1
            dest = replays / f"{label}_attempt{attempt}"
        jobs.append((path, dest, deadline))
        reservation += result["steps"]
    if ledger["steps"] + reservation > STEP_CAP or time() >= deadline:
        raise RuntimeError("Independent replay does not fit the Stage 2 reservation")
    with ProcessPoolExecutor(max_workers=workers) as executor:
        runs = [executor.submit(replay_one, job) for job in jobs]
        for future in as_completed(runs):
            row = future.result()
            print(row["id"], row["status"], row["steps"], flush=True)
    for receipt in sorted(replays.glob("*/replay.json"), key=lambda path: path.stat().st_mtime):
        row = baseline.load_json(receipt)
        previous[row["id"]] = row
    rows = list(previous.values())
    baseline.write_atomic(root / "replay_audit.json", dict(case_count=len(rows), cases=rows))
    baseline.write_atomic(root / "run_ledger.json", compile_ledger(root))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("paths", nargs="+", type=Path)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--retry", nargs="+", default=())
    args = parser.parse_args()
    baseline.environment()
    execute(args.output.resolve(), [path.resolve() for path in args.paths], args.workers, retries=args.retry)


if __name__ == "__main__":
    main()
