"""Versioned S02 composition; archived control, shaping and capture stay intact."""
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController, NoVerifiedControl
from .filter import AccelerationEstimator
from .governor import SnapshotProgressGovernor

class AccelerationController(FeasibleController):
    def __init__(self,prior,cfg):
        super().__init__(prior,cfg)
        self.state_filter=AccelerationEstimator(cfg)
        self.predictor=SnapshotProgressGovernor(self)
        self.guard_calls=[]

    def gate(self,packet,e):
        import copy
        passed=super().gate(packet,e)
        self.guard_calls.append(dict(time=packet.time,passed=passed,**copy.deepcopy(self.last_gate)))
        return passed

    def update(self,packet,task_tick,servo_tick=True):
        result=super().update(packet,task_tick,servo_tick)
        # S02 consumes validity on its proposal rather than polling the
        # legacy ABORT flag as N209's runner does.
        if self.interface is not None and self.phase=="ABORT" and self.abort_reason:
            raise NoVerifiedControl("NO_VERIFIED_CONTROL")
        return result
