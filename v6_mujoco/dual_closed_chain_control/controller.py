"""Torque-only dual-lock controller, predictive certificate and fallback."""

from time import perf_counter_ns

import mujoco
import numpy as np

from v6_mujoco.dual_opt_capture.detumbling import detumble_record, load_utilization

from .constrained_dynamics import ideal_kinematics, soft_weld_response
from .grasp_matrix import carried_preload, grasp_matrix, preload_wrench
from .inverse_dynamics import solve
from .object_dynamics import corotation_error
from .relative_energy import locked_motion, relative_power
from .safety import check_next_clearance, predict
from .tasks import ENERGY_RATE_PER_S, PRELOAD_DECAY_S, SOLVER_TIMEOUT_S, tracking_tasks


STATUS_CODES = {name: i for i, name in enumerate(
    ("INACTIVE", "OPTIMAL", "COMMON", "PREVIOUS", "EMERGENCY_COMMON", "STOP", "ZERO_ORDER_HOLD"))}
REASON_CODES = {name: i for i, name in enumerate(
    ("", "EMPTY_TORQUE_BOX", "QP_UNCERTIFIED", "SOLVER_TIMEOUT", "FINAL_SAFETY_CHECK",
     "RESPONSE_OR_STATE_REJECTED", "MEASUREMENT_OR_MARGIN_REJECTED", "HOLD_UNCERTIFIED"))}


def record_defaults():
    return dict(cc_active=False, cc_status=0, cc_reason=0, cc_solve_ns=0,
                cc_controller_ns=0, cc_solve_requested=False, cc_iterations=0, cc_rate_waived=False, cc_slew_Nm=0.,
                cc_normalized_condition=np.nan, cc_peak_rho=np.nan, cc_energy_J=np.nan,
                cc_geom_power_W=np.nan, cc_relative_power_W=np.nan, cc_energy_bound_W=np.nan,
                cc_energy_slack_W=np.nan, cc_int_reference_W=np.zeros(12),
                cc_predicted_wrench_W=np.full(12, np.nan),
                cc_object_error_W=np.full(6, np.nan), cc_base_error_W=np.full(6, np.nan))


class ClosedChainController:
    def __init__(self, settings, modes):
        self.settings = settings
        self.modes = modes
        self.start = None
        self.preload = None
        self.scratch = None
        self.record = record_defaults()
        self.diagnostics = detumble_record()

    def command(self, plant, data, ports, loads, mass, common, hold_position):
        start = perf_counter_ns()
        self.record = record_defaults()
        self.record["cc_active"] = True
        try:
            return self._command(plant, data, ports, loads, mass, common, hold_position)
        except (ValueError, FloatingPointError, np.linalg.LinAlgError):
            # Without a trustworthy response there is no certificate for any
            # candidate. Returning None stops the frozen runner before mj_step.
            self.record.update(cc_status=STATUS_CODES["STOP"], cc_reason=REASON_CODES["RESPONSE_OR_STATE_REJECTED"])
            return None
        finally:
            self.record["cc_controller_ns"] = perf_counter_ns() - start

    def _command(self, plant, data, ports, loads, mass, common, hold_position):
        response = soft_weld_response(plant, data, mass, ports)
        observed = loads["wrench_W"].reshape(12)
        jacobian, drift = ideal_kinematics(plant, data, ports)
        try:
            safe = predict(plant, data, ports, observed, response, jacobian, drift,
                           self.settings.torque_slew_Nm_s)
        except ValueError:
            self.record.update(cc_status=STATUS_CODES["STOP"], cc_reason=REASON_CODES["MEASUREMENT_OR_MARGIN_REJECTED"])
            return None
        model = plant.model
        if self.scratch is None:
            self.scratch = mujoco.MjData(model)
        if self.start is None:
            self.start = data.time

        def certified(delta, *, rate=True):
            return (safe.verify(delta, rate=rate)
                    and check_next_clearance(plant, data, response, delta, safe.clearance_pairs, self.scratch))

        positions = np.array([port.target_p for port in ports])
        motion = locked_motion(plant, data, mass)
        grasp = grasp_matrix(positions, data.xipos[plant.target])
        object_error = corotation_error(model, data, plant.target, data.xipos[plant.target], motion)
        base_error = corotation_error(model, data, plant.base, data.xpos[plant.base], motion)
        if self.preload is None:
            self.preload = carried_preload(positions, observed.reshape(2, 6), self.settings.preload_N)
        reference = preload_wrench(positions, self.preload * np.exp(-(data.time - self.start) / PRELOAD_DECAY_S))

        offset, slope = relative_power(plant, data, motion, response)
        bound = -ENERGY_RATE_PER_S * motion.energy
        self.record.update(cc_normalized_condition=response.condition, cc_energy_J=motion.energy,
                           cc_geom_power_W=motion.geometry_power, cc_energy_bound_W=bound,
                           cc_int_reference_W=reference if self.modes.internal else np.zeros(12),
                           cc_object_error_W=object_error.error, cc_base_error_W=base_error.error)

        status, delta = "OPTIMAL", None
        reason = ""
        rate_waived = False
        previous = np.zeros(model.nu)
        tick = round((data.time - self.start) / model.opt.timestep)
        if tick % self.modes.stride:
            if certified(previous):
                status, delta = "ZERO_ORDER_HOLD", previous
            else:
                reason = "HOLD_UNCERTIFIED"
        else:
            task, target = tracking_tasks(plant, data, response, self.modes, object_error, base_error,
                                          grasp, observed, reference, hold_position)
            then = perf_counter_ns()
            energy = (offset, slope, bound) if self.modes.energy else None
            result, reason = solve(task, target, safe, energy, SOLVER_TIMEOUT_S)
            self.record.update(cc_solve_ns=perf_counter_ns() - then, cc_solve_requested=True)
            if result is not None:
                if certified(result.delta):
                    delta = result.delta
                    self.record.update(cc_iterations=result.iterations)
                else:
                    reason = "FINAL_SAFETY_CHECK"

        if delta is None:
            fallback = () if common is None else (("COMMON", common - response.origin),)
            for name, candidate in (*fallback, ("PREVIOUS", previous)):
                if certified(candidate):
                    status, delta = name, candidate
                    break
            if delta is None and common is not None and certified(common - response.origin, rate=False):
                status, delta, rate_waived = "EMERGENCY_COMMON", common - response.origin, True

        if delta is None:
            self.record.update(cc_status=STATUS_CODES["STOP"], cc_reason=REASON_CODES[reason])
            return None
        power = float(offset + slope @ delta)
        load = safe.load_offsets + safe.load_maps @ delta
        peak = max(np.max(load_utilization(row)) for row in load)
        self.record.update(cc_status=STATUS_CODES[status], cc_reason=0 if status in ("OPTIMAL", "ZERO_ORDER_HOLD") else REASON_CODES[reason],
                           cc_rate_waived=rate_waived, cc_slew_Nm=float(np.max(abs(delta))),
                           cc_peak_rho=float(peak), cc_relative_power_W=power,
                           cc_energy_slack_W=max(0., power - bound) if self.modes.energy else np.nan,
                           cc_predicted_wrench_W=load[0])
        return response.origin + delta
