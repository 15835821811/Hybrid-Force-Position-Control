"""Dispatch research control after both welds appear in the public packet."""

from v6_mujoco.dual_opt_capture.fusion import FusionApproach
from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter, SynchronizedApproach

from .controller import ClosedChainController, record_defaults


class PostCaptureAdapter(OptimalAdapter):
    def __init__(self, plan, config, settings, modes):
        super().__init__(plan, config, settings)

        class PostCaptureApproach(SynchronizedApproach):
            def __init__(self, plant, config, settings):
                super().__init__(plant, config, settings)
                self.braking = ClosedChainController(settings, modes)

            def command(self, data, ports, loads, mass, response, relative, both_since):
                if both_since is None:
                    return super().command(data, ports, loads, mass, response, relative, both_since)
                # The inherited common command updates the original hold latch
                # and supplies a fallback candidate. The QP chooses total torque.
                common = FusionApproach.command(self, data, ports, loads, mass, response, relative, both_since)
                return self.braking.command(self.plant, data, ports, loads, mass, common, self.q_hold)

        self.approach_type = PostCaptureApproach

    def extra_record(self, policy, plant, loads_left, decided):
        result = super().extra_record(policy, plant, loads_left, decided)
        result.update(record_defaults())
        if decided and policy.both_since is not None and policy.prediction.latest.valid:
            result.update(policy.app.braking.record)
        return result
