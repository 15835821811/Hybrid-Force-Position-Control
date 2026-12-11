"""Integrate the known target state without changing the physical evaluator."""

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np

from v6_mujoco.symmetric_dual.sensing import Frontend, Packet, Prediction

from .motion_state import TargetState, point_motion, read_target, transported_motion
from .synchronized import OptimalAdapter


@dataclass(frozen=True)
class MotionSync:
    method: str = "A"
    linear_acceleration_limit_m_s2: float = .0125
    angular_acceleration_limit_rad_s2: float = .04363
    simultaneous_window_s: float = .040
    gains: tuple = (196., 28., 144., 24.)
    rank_tolerance: float = 1.e-6
    damping: float = .0004
    contact_damping: float = .04
    contact_slew_Nm_s: float = 8.
    interface_distance_m: float = .00002
    transfer_s: float = .12
    closed_linear_damping: float = 28.
    closed_angular_damping: float = 1.8
    closed_position_gain: float = 6.
    closed_attitude_gain: float = 4.
    closed_internal_force: float = .02
    closed_shape_duration: float = 2.
    closed_shape_offsets_rad: tuple = (.015, -.015)
    closed_shape_weight: float = .2
    closed_capture_shape_s: float = 0.
    closed_internal_feedback: bool = True
    closed_shape_control: bool = True

    def __post_init__(self):
        if self.method not in ("A", "B", "C", "D"):
            raise ValueError("Expected a registered method A–D")
        if len(self.gains) != 4:
            raise ValueError("Expected position, linear rate, attitude and angular rate gains")
        values = (self.linear_acceleration_limit_m_s2, self.angular_acceleration_limit_rad_s2,
                  self.simultaneous_window_s, *self.gains, self.rank_tolerance, self.damping,
                  self.contact_damping, self.contact_slew_Nm_s, self.interface_distance_m, self.transfer_s,
                  self.closed_linear_damping, self.closed_angular_damping, self.closed_position_gain,
                  self.closed_attitude_gain, self.closed_internal_force, self.closed_shape_duration,
                  self.closed_shape_weight)
        if not np.all(np.isfinite(values)) or min(values) <= 0.:
            raise ValueError("Synchronization limits and window must be positive")
        if len(self.closed_shape_offsets_rad) != 2 or not np.all(np.isfinite(self.closed_shape_offsets_rad)):
            raise ValueError("Expected two finite geometric arm-shape offsets")
        if self.closed_capture_shape_s and self.closed_capture_shape_s < self.closed_shape_duration:
            raise ValueError("The finite shape adjustment must precede the hold transition")


@dataclass(frozen=True)
class KnownTargetPacket(Packet):
    target_state: TargetState

    def record(self):
        row = super().record()
        state = self.target_state
        row.update(target_sample_time_s=state.stamp, target_com_position_in_W=state.center.position,
                   target_rotation_in_W=state.center.rotation, target_twist_in_W=state.center.twist,
                   target_acceleration_in_W=state.center.acceleration)
        return row


class KnownTargetFrontend(Frontend):
    """Keep the encoder and port measurements and sample the target before the decision."""

    def __init__(self, sensors, *, public):
        if sensors["force_sigma_n"] or sensors["moment_sigma_nm"]:
            raise ValueError("This study registers noise-free port measurements")
        super().__init__(sensors, public=False)

    def sample(self, plant, measured_load):
        packet = super().sample(plant, measured_load)
        return KnownTargetPacket(packet.telemetry, packet.contact, packet.normal_N, packet.wrench_W,
                                 packet.latched, None, None, read_target(plant))


class KnownTargetInput:
    """Provide the original prediction interface with the declared state fields."""

    def __init__(self, center_from_origin):
        self.center_from_origin = center_from_origin
        self.state = None

    def update(self, telemetry):
        if telemetry.time != self.state.stamp:
            raise ValueError("Target and encoder timestamps differ")
        origin = transported_motion(self.state.center, -self.center_from_origin)
        return SimpleNamespace(valid=True, measurement_time=self.state.stamp, p=origin.position, R=origin.rotation,
                               v=origin.twist[:3], w=origin.twist[3:], covariance=np.zeros((12, 12)))


class KnownTargetPrediction(Prediction):
    def __init__(self, plant):
        super().__init__(plant, None, public=False)
        self.estimator = KnownTargetInput(plant.model.body_ipos[plant.target].copy())

    def update(self, observation):
        self.estimator.state = observation.target_state
        return super().update(observation)


class MotionSyncAdapter(OptimalAdapter):
    def __init__(self, plan, config, settings, motion_sync):
        super().__init__(plan, config, settings)
        self.frontend = KnownTargetFrontend
        self.motion_sync = motion_sync
        published_policy = self.policy_type

        class KnownTargetPolicy(published_policy):
            def __init__(self, xml, home, config):
                super().__init__(xml, home, config)
                self.prediction = KnownTargetPrediction(self.plant)

            def decide(self, packet):
                self.app.target_state = packet.target_state
                decision = super().decide(packet)
                if motion_sync.method in ("C", "D") and decision.approved >= 0:
                    limit = motion_sync.contact_slew_Nm_s * self.plant.model.opt.timestep
                    jump = float(np.max(abs(decision.command - packet.telemetry.actuator_torque)))
                    if jump > limit + 1e-9:
                        decision.approved = -1
                        decision.command = self.app.last_safe_open_torque
                        decision.proof = dict(decision.proof, transfer_slew_limit=limit, transfer_slew_actual=jump)
                    elif motion_sync.method == "D" and np.count_nonzero(packet.latched) == 1:
                        data = self.plant.data
                        target_rotations = data.site_xmat[self.plant.goal].reshape(2, 3, 3)
                        self.app.closed.register_prelock(target_rotations, packet.wrench_W)
                return decision

        self.policy_type = KnownTargetPolicy

    def create_approach(self, plant, config):
        if self.motion_sync.method != "A":
            from .acceleration_sync import AccelerationApproach
            return AccelerationApproach(plant, config, self.settings, self.motion_sync)
        return super().create_approach(plant, config)

    def extra_record(self, policy, plant, loads_left, decided):
        record = super().extra_record(policy, plant, loads_left, decided)
        if self.motion_sync.method != "A":
            record.setdefault("sync_reference_acceleration_W", np.full((2, 6), np.nan))
            record.setdefault("sync_shape_authority_rank", 0)
            record.setdefault("sync_shape_jdot_qdot_rad_s2", np.full(2, np.nan))
            record.setdefault("sync_acceleration_residual", np.full(12, np.nan))
            record["sync_admitted"] = policy.app.sync_admitted
        if self.motion_sync.method == "D":
            from .closed_chain_fps import closed_record
            closed = policy.app.closed.diagnostics if decided and policy.both_since is not None else closed_record()
            record.update(closed)
            if closed["closed_active"]:
                record["arm_shape_reference_rad"] = closed["closed_shape_reference_rad"]
        record["target_acceleration_out_W"] = read_target(plant).center.acceleration
        model, data = plant.model, plant.data
        for label, sites in (("tip", plant.tool), ("goal", plant.goal)):
            position = record[f"{label}_position_W"]
            rotation = record[f"{label}_rotation_W"]
            acceleration = [point_motion(model, data, model.site_bodyid[site], p, R).acceleration
                            for site, p, R in zip(sites, position, rotation)]
            record[f"{label}_acceleration_out_W"] = np.array(acceleration)
        return record
