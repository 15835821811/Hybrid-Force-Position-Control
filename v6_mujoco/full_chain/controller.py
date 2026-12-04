"""Approach, physical-frame tracking, compliant contact and internal braking."""

from dataclasses import replace
from enum import IntEnum

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.controller import DAMPING
from v6_mujoco.adaptive_capture.known_model import set_measured
from v6_mujoco.adaptive_capture.physical_interface import transport_point
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController, NoVerifiedControl
from v6_mujoco.mission_audit.common import G5
from v6_mujoco.postgrasp.physics import body_jacobian
from v6_mujoco.run import servo_torque

from .acceleration import WeldAccelerationGovernor


class Stage(IntEnum):
    APPROACH = 0
    SYNC_TRACK = 1
    SOFT_CONTACT = 2
    LATCH_TRANSITION = 3
    DETUMBLE = 4
    HOLD = 5
    ABORT = 6


class FullChainController(FeasibleController):
    """Only the public packet and its causal estimate enter control decisions."""

    def __init__(self, prior, cfg):
        super().__init__(prior, cfg)
        if self.interface is None or self.governor is None or self.predictor is None:
            raise ValueError("Full-chain control requires the physical task site, approach and brake models")
        if "s02_estimator" in cfg:
            from v6_mujoco.system_capture.estimation.filter import AccelerationEstimator
            from v6_mujoco.system_capture.estimation.governor import SnapshotProgressGovernor
            self.state_filter=AccelerationEstimator(cfg)
            self.predictor=SnapshotProgressGovernor(self)
        self.stage=Stage.APPROACH
        self.settings=cfg["full_chain"]
        limit = self.settings.get("joint_acceleration_design_rad_s2")
        self.weld_acceleration = None
        if limit is not None:
            self.run = replace(self.run, servo_acceleration_limit_rad_s2=limit)
            self.weld_acceleration = WeldAccelerationGovernor(self.governor.models, self.spec, limit)
            self.governor.command_filter = self.weld_acceleration.project
        self.sync_start=None
        self.seek_gap=0.
        self.normal_rate=0.
        self.contact_force=0.
        self.hold_q=None
        self.hold_start=None

    def stop(self, reason):
        self.phase="ABORT"
        self.stage=Stage.ABORT
        self.abort_reason=reason
        raise NoVerifiedControl(reason)

    def update(self, packet, task_tick, servo_tick=True):
        if self.stage==Stage.APPROACH and self.reference.progress<self.settings["sync_progress_s"]:
            try:
                result=super().update(packet,task_tick,servo_tick)
            except NoVerifiedControl:
                self.stage=Stage.ABORT
                raise
            if result[1]:
                raise RuntimeError("Approach returned an out-of-stage latch")
            return result

        estimate=self.state_filter.update(packet)
        self.estimate=estimate
        if not estimate.valid:
            self.stop("ESTIMATE_UNRELIABLE")
        self.reference.estimate=estimate
        set_measured(self.model,self.data,packet,estimate)
        if self.latch_time is not None:
            return self.brake(packet,estimate,task_tick),False

        p,R=self.interface.target_pose(estimate.p,estimate.R)
        normal=-R[:,2]
        position=self.data.site_xpos[self.interface.tool]
        gap=float(normal@(position-p))
        if self.sync_start is None:
            self.sync_start=packet.time
            self.seek_gap=max(gap,0.)
        self.stage=Stage.SOFT_CONTACT if packet.contact else Stage.SYNC_TRACK
        self.phase="CAPTURE_WINDOW"
        self.contact_force=max(0.,float(-normal@packet.wrench_target_at_grasp_world[:3]))
        allowed=self.gate(packet,estimate)
        allowed=allowed and self.contact_force<=self.settings["max_latch_normal_force_n"]
        self.last_gate["compression_force_N"]=self.contact_force
        confirmed=self.confirm_capture(packet.time,allowed)
        if confirmed and task_tick:
            pi=self.information_gate.model_pi
            if pi is None:
                from v6_mujoco.adaptive_capture.momentum_regressor import parameters
                pi=parameters(self.prior["mass_kg"],self.prior["com_m"],self.prior["inertia_com_kg_m2"])
            if self.governor.choose(packet,estimate,pi):
                tau = self.damping(packet)
                self.latch_time=packet.time
                self.stage=Stage.LATCH_TRANSITION
                self.phase="GRASP_VERIFY"
                return tau,True
        if packet.contact:
            rate=self.settings["force_admittance_m_s_n"]*(self.contact_force-self.settings["contact_force_N"])
            max_speed=self.settings["contact_speed_m_s"]
            desired_rate=float(np.clip(rate,-max_speed,max_speed))
            # The controller's position error has no normal component when
            # force feedback owns that direction.
            desired_gap=gap
        else:
            dt=self.cfg["servo_s"]
            speed=self.settings["contact_speed_m_s"]
            self.seek_gap=max(-self.settings["max_seek_compression_m"],min(gap,self.seek_gap)-speed*dt)
            desired_rate=-speed if self.seek_gap>-self.settings["max_seek_compression_m"] else 0.
            desired_gap=self.seek_gap
        blend=1-np.exp(-self.cfg["servo_s"]/self.settings["normal_velocity_tau_s"])
        self.normal_rate+=(desired_rate-self.normal_rate)*blend
        offset=p+normal*desired_gap-estimate.p
        accelerations=self.reference.target_accelerations(estimate)
        v,a=transport_point(estimate.v,estimate.w,*accelerations,offset)
        v+=normal*self.normal_rate
        template=self.reference.sample(packet.time)
        reference=replace(template,position_world_m=estimate.p+offset,rotation_world=R,
            linear_velocity_world_m_s=v,angular_velocity_world_rad_s=estimate.w,linear_acceleration_world_m_s2=a,
            angular_acceleration_world_rad_s2=accelerations[1])
        return self.servo(packet,estimate,reference,task_tick),False

    def servo(self, packet, estimate, reference, task_tick):
        m,d=self.model,self.data
        if task_tick:
            self.latest_reference=reference
            self.hqp.margin_estimate=estimate
            mapping,_=self.hqp.reaction_velocity_map(d)
            drift=d.qvel-mapping@d.qvel[self.vids]
            sid=self.hqp.task_site
            twist=body_jacobian(m,d,int(m.site_bodyid[sid]),d.site_xpos[sid])@drift
            result=self.hqp.solve_fpmfc(
                d, target_position=reference.position_world_m,target_rotation=reference.rotation_world,
                target_velocity=reference.linear_velocity_world_m_s-twist[:3],
                target_angular_velocity=reference.angular_velocity_world_rad_s-twist[3:],
                target_arm_angle_rad=reference.arm_angle_rad,
                target_arm_angle_velocity_rad_s=reference.arm_angle_velocity_rad_s)
            conflicts=self.hqp.last_bound_conflicts
            self.tasks.append(dict(time=packet.time,success=result.success,bound_conflicts=conflicts.tolist(),
                position_error_m=result.position_error_m,rotation_error_rad=result.orientation_error_rad,
                minimum_slack=result.minimum_constraint_slack))
            if not result.success or np.any(conflicts):
                self.stop("HQP_FAILED")
            self.start=self.vel.copy()
            self.vel=result.joint_velocity.copy()
            self.substep=0
        dt=self.cfg["servo_s"]
        ratio=min((self.substep+1)*dt/self.cfg["task_s"],1.)
        dq=self.start+ratio*(self.vel-self.start)
        ddq=(self.vel-self.start)/self.cfg["task_s"]
        band=self.run.reference_tracking_band_rad
        self.qref=np.clip(self.qref+dq*dt,self.hqp.joint_lower,self.hqp.joint_upper)
        self.qref=np.clip(self.qref,packet.joint_position-band,packet.joint_position+band)
        tau,_=servo_torque(m,d,self.vids,self.base,self.qids,self.qref,dq,ddq,self.spec.torque_limits_nm,
                          self.run.servo_natural_frequency_rad_s,self.run.servo_acceleration_limit_rad_s2,self.mass)
        self.substep+=1
        return tau

    def damping(self, packet):
        command = np.clip(-self.governor.alpha*DAMPING*packet.joint_velocity,
                          -self.spec.torque_limits_nm,self.spec.torque_limits_nm)
        if self.weld_acceleration is not None:
            command = self.weld_acceleration.project(self.data, command)
            if command is None:
                self.stop("ACCELERATION_PREDICTION_REJECTED")
        return command

    def brake(self, packet, estimate, task_tick):
        elapsed=packet.time-self.latch_time
        if elapsed>=self.cfg["grasp_verify_s"] and self.stage==Stage.LATCH_TRANSITION:
            self.stage=Stage.DETUMBLE
            self.phase="DAMP_TRANSFER"
        if self.stage==Stage.DETUMBLE:
            R=Rotation.from_quat(np.roll(packet.base_pose[3:7],-1)).as_matrix()
            w=R@packet.base_velocity[3:]
            rel_v=estimate.v-packet.base_velocity[:3]-np.cross(w,estimate.p-packet.base_pose[:3])
            rel_w=estimate.w-w
            settled=(np.linalg.norm(rel_v)<=G5["relative_linear_m_s"] and
                     np.linalg.norm(rel_w)<=G5["relative_angular_rad_s"] and
                     np.max(abs(packet.joint_velocity))<=G5["joint_speed_rad_s"])
            if settled and self.hold_start is None:
                self.hold_start=packet.time
            if not settled:
                self.hold_start=None
            if self.hold_start is not None and packet.time-self.hold_start>=.1:
                self.stage=Stage.HOLD
                self.phase="HOLD"
                self.hold_q=packet.joint_position.copy()
        if task_tick and not self.governor.choose(packet,estimate,self.governor.center):
            self.stop("BRAKE_PREDICTION_REJECTED")
        return self.damping(packet)
