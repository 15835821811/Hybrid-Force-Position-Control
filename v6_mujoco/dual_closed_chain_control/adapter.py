"""Install a post-capture controller at the existing dual-lock dispatch."""

from v6_mujoco.dual_opt_capture.synchronized import OptimalAdapter, SynchronizedApproach


class PostCaptureAdapter(OptimalAdapter):
    def __init__(self, plan, config, settings, braking_factory, record_defaults=None):
        super().__init__(plan, config, settings)
        self.record_defaults = record_defaults

        class PostCaptureApproach(SynchronizedApproach):
            def __init__(self, plant, config, settings):
                super().__init__(plant, config, settings)
                self.braking = braking_factory(settings)

        self.approach_type = PostCaptureApproach

    def extra_record(self, policy, plant, loads_left, decided):
        result = super().extra_record(policy, plant, loads_left, decided)
        if self.record_defaults is not None:
            result.update(self.record_defaults())
            if decided and policy.both_since is not None and policy.prediction.latest.valid:
                result.update(policy.app.braking.record)
        return result
