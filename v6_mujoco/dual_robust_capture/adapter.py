"""Assemble the four Stage 2 methods without crossing the sensor boundary."""

from time import perf_counter_ns

import numpy as np

from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter, SynchronizedApproach
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS, PREDICTED_LOAD
from v6_mujoco.symmetric_dual.policy import Phase

from .sensing import Stage2Frontend, Stage2Prediction


METHODS = {"R0": (False, False), "R1": (True, False), "R2": (False, True), "R3": (True, True)}
MAX_PRELOAD_N = .42


class RobustApproach(SynchronizedApproach):
    def normal_preload(self, i, port, loads):
        force = loads["normal_N"][i]
        uncertainty = loads.get("force_bound_N", np.zeros(2))[i]
        remaining = MAX_PRELOAD_N - self.settings.preload_N
        # Increase a bounded reference only for inadequate lower force margin.
        # The inherited ramp, stroke, speed and unloading limits remain active.
        increment = np.clip(2. * uncertainty - max(0., force), 0., remaining)
        return self.settings.preload_N + float(increment)


class Stage2Adapter(OptimalAdapter):
    def __init__(self, plan, config, settings):
        super().__init__(plan, config, settings)
        self.robust_capture, self.robust_post = METHODS[config["stage2_method"]]
        self.frontend = Stage2Frontend
        base_approach = RobustApproach if self.robust_capture else SynchronizedApproach

        class TimedApproach(base_approach):
            command_ns = 0

            def command(self, data, ports, loads, mass, response, relative, both_since):
                started = perf_counter_ns()
                try:
                    return super().command(data, ports, loads, mass, response, relative, both_since)
                finally:
                    self.command_ns = perf_counter_ns() - started

        self.approach_type = TimedApproach
        estimator = self.policy_config["estimator"]
        # A 4 ms acquisition period on the 2 ms grid adds at most one tick
        # of age beyond the maximum registered rounded-up pose latency.
        estimator["stale_limit_s"] = .022 + 1e-9

    def policy_type_for_run(self):
        fusion = super().policy_type_for_run()
        robust_capture, robust_post = self.robust_capture, self.robust_post
        settings = self.settings

        class Stage2Policy(fusion):
            def __init__(self, content, joints, config):
                super().__init__(content, joints, config)
                self.prediction = Stage2Prediction(self.plant, config["estimator"],
                                                   robust_capture=robust_capture, robust_post=robust_post)
                if robust_post:
                    from .detumbling import RobustBraking
                    self.app.braking = RobustBraking(settings, self.prediction)

            def phase(self, observation, observed):
                if not robust_capture or np.all(observation.latched):
                    return super().phase(observation, observed)
                confirmed = np.isin(self.prediction.state, (1, 2, 3))
                if np.any(observation.latched):
                    return Phase.SECOND_CONTACT if np.any(confirmed) else Phase.FIRST_LATCH
                if np.any(confirmed):
                    return Phase.FIRST_CONTACT
                return super().phase(observation, observed)

            def latch_candidates(self, data, ports, loads):
                if not robust_capture:
                    return super().latch_candidates(data, ports, loads)
                packet = self.prediction.packet
                ready = []
                for i, port in enumerate(ports):
                    upper = loads["normal_N"][i] + loads["force_bound_N"][i]
                    eligible = (not packet.latched[i] and loads["confirmed"][i] and upper <= 2.
                                and loads["rho"][i] < PREDICTED_LOAD
                                and np.all(port.values() + self.capture_margins[i] <= CAPTURE_LIMITS))
                    if self.app.confirmation[i].update(data.time, eligible):
                        ready.append(i)
                return tuple(ready)

        return Stage2Policy

    def extra_record(self, policy, plant, loads_left, decided):
        record = super().extra_record(policy, plant, loads_left, decided)
        from .detumbling import robust_record
        valid = decided and policy.prediction.latest.valid
        record["stage2_capture_command_ns"] = policy.app.command_ns if valid and policy.both_since is None else 0
        if self.robust_post and decided and policy.both_since is not None and policy.prediction.latest.valid:
            record.update(policy.app.braking.robust_diagnostics)
        else:
            record.update(robust_record())
        return record
