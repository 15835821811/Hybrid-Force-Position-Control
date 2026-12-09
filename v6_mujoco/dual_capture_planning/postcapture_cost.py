"""Observed fixed-policy return, using event-aligned time and power windows."""

import numpy as np

from v6_mujoco.dual_opt_capture.evaluate import DT, integrate_pair
from v6_mujoco.mission_audit.metrics import window_indices


def absolute_motor_work(trace, use):
    torque = trace["actuator_torque_nm"][use][:-1]
    velocity = trace["joint_dq_rad_s"][use]
    before = np.sum(abs(torque * velocity[:-1]), axis=1)
    after = np.sum(abs(torque * velocity[1:]), axis=1)
    return float(np.diff(trace["time_s"][use]) @ (.5 * (before + after)))


def capture_motion(trace, second):
    t = trace["time_s"]
    _, stop = window_indices(t, 0., second)
    if not stop:
        raise ValueError("The capture motion window is incomplete")
    ticks = slice(0, round(second / DT) + 1)
    a_right, a_left = (trace[key][ticks] for key in ("joint_ddq_rad_s2", "qacc_left_rad_s2"))
    accel_integral = integrate_pair(np.mean(a_right**2, axis=1), np.mean(a_left**2, axis=1), t[ticks])
    return dict(capture_joint_acceleration_rms_rad_s2=float(np.sqrt(accel_integral / second)),
                capture_motor_absolute_work_J=absolute_motor_work(trace, ticks),
                task_motor_absolute_work_J=absolute_motor_work(trace, slice(None)))


def fixed_policy_return(result, trace):
    """Return observations only when dual lock and the complete window exist."""
    events = result["qualification"]["latches"]
    if len(events) != 2:
        return None
    second = events[-1]["time_s"]
    points, complete = window_indices(trace["time_s"], second, second + 20.)
    if not complete or not result["diagnostics"]:
        return None
    energy = trace["K_relative_J"][points]
    time = trace["time_s"][points]
    duration = result["diagnostics"]["stable_after_latch_s"]
    rho = np.maximum(trace["rho_left"][points], trace["rho_ports"][points])
    return dict(second_lock_s=second, dual_lock_interval_s=second-events[0]["time_s"],
                relative_energy_at_lock_J=energy[0], relative_energy_integral_Js=np.trapz(energy, time),
                relative_energy_final_J=energy[-1],
                stable_from_dual_lock_s=duration,
                stability_exit_s=result["diagnostics"]["subsequent_exit_s"],
                task_time_s=None if duration is None else second+duration,
                load_fraction_by_port=np.max(rho, axis=0),
                absolute_motor_work_J=absolute_motor_work(trace, points),
                qualified_hold=bool(result["qualification"]["qualified_relative"]))
