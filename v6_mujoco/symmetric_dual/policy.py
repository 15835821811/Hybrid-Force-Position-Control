"""Ordered bilateral capture, load balancing and fixed-reference inertial control."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.allocation import allocate
from v6_mujoco.dual_chain.control import DualController
from v6_mujoco.dual_chain.dynamics import closed_response
from v6_mujoco.dual_chain.engine import preview_latch
from v6_mujoco.mission_audit.physics import point_jacobian, relative_motion

from .contract import ABSOLUTE_RATE, PREDICTED_LOAD, SETTLE_SECONDS
from .home_layout import alignment_reference
from .model import Plant
from .sensing import Prediction


class Phase(IntEnum):
    APPROACH = 0
    DUAL_SYNC = 1
    FIRST_CONTACT = 2
    FIRST_LATCH = 3
    SECOND_CONTACT = 4
    DUAL_LATCH = 5
    LOAD_BALANCE = 6
    ABS_DETUMBLE = 7
    TARGET_INERTIAL_HOLD = 8
    RELATIVE_HOLD = 9


@dataclass
class Decision:
    phase: Phase
    command: np.ndarray | None = None
    request: int = -1
    approved: int = -1
    proof: dict = field(default_factory=dict)
    reason: str | None = None


def relative_observation(plant, d):
    b,t = plant.base,plant.target
    pB,pT = d.xpos[b],d.xipos[t]
    vB,vT = [point_jacobian(plant.model,d,k,p)@d.qvel for k,p in ((b,pB),(t,pT))]
    return relative_motion(pB,d.xmat[b].reshape(3,3),vB[:3],vB[3:],pT,d.xmat[t].reshape(3,3),vT[:3],vT[3:])


class HomeApproachController(DualController):
    """Track the certified home alignment with the same free-base joint map."""

    def __init__(self, plant, gap, **settings):
        super().__init__(plant, gap, **settings)
        self.home_position = plant.data.site_xpos[plant.tool].copy()
        self.home_rotation = plant.data.site_xmat[plant.tool].reshape(2, 3, 3).copy()

    def desired_velocity(self, data, ports, loads, M):
        if data.time >= self.approach_start_s:
            return super().desired_velocity(data, ports, loads, M)

        position, attitude, velocity, omega, twist = self.alignment_motion(data, ports)
        tip = data.site_xpos[self.plant.tool]
        tip_R = data.site_xmat[self.plant.tool].reshape(2, 3, 3)
        error = Rotation.from_matrix(attitude @ tip_R.transpose(0, 2, 1)).as_rotvec()
        desired = np.column_stack((velocity+22.*(position-tip), omega+18.*error))-twist
        G, drift = self.task_velocity_map(data, ports, M)
        return self.joint_velocity(data, G, drift, desired.ravel())

    def alignment_motion(self, data, ports):
        goals = np.array([port.target_p for port in ports])
        rotations = np.array([port.target_R for port in ports])
        twist = np.array([port.target_J @ data.qvel for port in ports])

        def reference(offset):
            shifted = Rotation.from_rotvec(offset*twist[:, 3:]).as_matrix() @ rotations
            return alignment_reference(data.time+offset, self.approach_start_s,
                                       self.home_position, self.home_rotation,
                                       goals+offset*twist[:, :3], shifted, self.gap)

        position, attitude = reference(0.)
        h = 1e-4
        before_p, before_R = reference(-h)
        after_p, after_R = reference(h)
        velocity = (after_p-before_p)/(2.*h)
        omega = Rotation.from_matrix(after_R @ before_R.transpose(0, 2, 1)).as_rotvec()/(2.*h)
        return position, attitude, velocity, omega, twist


class Policy:
    def __init__(self, xml, home, cfg):
        self.cfg = cfg
        self.plant = Plant(xml,home,omega_body=np.zeros(3))
        self.prediction = Prediction(self.plant,cfg["estimator"],public=cfg["sensing"]=="public")
        self.align_s = cfg.get("alignment_s", 0.)
        controller = HomeApproachController if self.align_s else DualController
        self.app = controller(self.plant,cfg["gap_m"], shape_coordinate="geometric",approach_start_s=self.align_s,
            first_port=cfg["first_port"],approach_seconds=cfg["approach_s"],port_stagger_s=cfg["stagger_s"],
            initial_joints=self.plant.data.qpos[self.plant.qj])
        self.both_since = None
        self.reference = None
        self.reference_time = None
        self.last_phase = Phase.APPROACH
        self.measured_capture = np.full((2,4),np.nan)
        self.capture_margins = np.full((2,4),np.nan)

    def phase(self, observation, observed):
        time = observation.telemetry.time
        first,second = self.cfg["first_port"],1-self.cfg["first_port"]
        if not observation.latched[first]:
            if observation.contact[first]:
                return Phase.FIRST_CONTACT
            return Phase.APPROACH if time<self.align_s+self.cfg["approach_s"]*.8 else Phase.DUAL_SYNC
        if not observation.latched[second]:
            return Phase.SECOND_CONTACT if observation.contact[second] else Phase.FIRST_LATCH
        if self.reference is not None:
            rate = np.linalg.norm(observed.qvel[self.plant.tv[3:]])
            return Phase.TARGET_INERTIAL_HOLD if rate<=ABSOLUTE_RATE else Phase.ABS_DETUMBLE
        if self.cfg["mode"]=="relative" and self.app.q_hold is not None:
            return Phase.RELATIVE_HOLD
        return Phase.LOAD_BALANCE

    def latch_candidates(self, data, ports, loads):
        request = self.app.nominal_weld_request(data, ports, loads, margins=self.capture_margins)
        return () if request is None else (request,)

    def decide(self, observation):
        control = self.prediction.update(observation)
        time = observation.telemetry.time
        if control is None:
            self.measured_capture.fill(np.nan)
            self.capture_margins.fill(np.nan)
            return Decision(self.last_phase, np.zeros(14) if time<=.030 else None,
                            reason=None if time<=.030 else "ESTIMATE_UNRELIABLE")

        d,ports,loads,M = control
        plant = self.plant
        self.measured_capture = np.array([port.values() for port in ports])
        self.capture_margins = self.prediction.bounds(ports)
        if self.both_since is None and np.all(observation.latched):
            self.both_since = time - plant.model.opt.timestep
        if (self.cfg["mode"]=="absolute" and self.reference is None and self.both_since is not None
                and time-self.both_since >= SETTLE_SECONDS-1e-9):
            self.reference = d.xmat[plant.target].reshape(3,3).copy()
            self.reference_time = time

        self.last_phase = self.phase(observation,d)
        response = closed_response(plant,d,M)
        if self.reference is None:
            command = self.app.command(d,ports,loads,M,response[0],relative_observation(plant,d),self.both_since)
        else:
            command = allocate(plant,d,ports,loads,response,self.app.q_hold,
                               target_attitude_W=self.reference,attitude_gain=self.cfg["attitude_gain"])
        decision = Decision(self.last_phase,command)
        if command is None:
            decision.reason = "PREDICTED_ACCELERATION_OR_LOAD_INFEASIBLE"
            return decision

        if np.all(observation.latched):
            return decision
        for request in self.latch_candidates(d, ports, loads):
            candidate,proof = preview_latch(plant,d,request,command,rho_limit=PREDICTED_LOAD)
            if decision.request < 0 or candidate is not None:
                decision.request, decision.proof = request, proof
            if candidate is not None:
                decision.command,decision.approved = candidate,request
                break
        return decision
