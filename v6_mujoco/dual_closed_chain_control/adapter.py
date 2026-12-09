"""Use the same capture and logging path for every paired trial."""

from v6_mujoco.dual_opt_capture.fusion import FusionApproach
from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter, SynchronizedApproach

from .controller import ClosedChainController, record_defaults
from .measurement import PostLockMeasurement


class PostCaptureAdapter(OptimalAdapter):
    def __init__(self, plan, config, settings, modes):
        super().__init__(plan, config, settings)
        if "post_lock_measurement" in config:
            original_frontend = self.frontend

            def frontend(sensors, *, public):
                return PostLockMeasurement(original_frontend(sensors, public=public), config["post_lock_measurement"])

            self.frontend = frontend

        class PostCaptureApproach(SynchronizedApproach):
            def __init__(self, plant, config, settings):
                super().__init__(plant, config, settings)
                self.post_capture = None

            def command(self, data, ports, loads, mass, response, relative, both_since):
                if both_since is None or modes is None:
                    return super().command(data, ports, loads, mass, response, relative, both_since)
                if self.post_capture is None:
                    self.post_capture = ClosedChainController(settings, modes)
                # Keep the inherited state machine's hold latch and provide a
                # fallback regardless of the solution selected by the QP.
                common = FusionApproach.command(self, data, ports, loads, mass, response, relative, both_since)
                return self.post_capture.command(self.plant, data, ports, loads, mass, common, self.q_hold)

        self.approach_type = PostCaptureApproach

    def extra_record(self, policy, plant, loads_left, decided):
        result = super().extra_record(policy, plant, loads_left, decided)
        result.update(record_defaults())
        controller = policy.app.post_capture
        if decided and controller is not None and policy.prediction.latest.valid:
            result.update(controller.record)
        return result
