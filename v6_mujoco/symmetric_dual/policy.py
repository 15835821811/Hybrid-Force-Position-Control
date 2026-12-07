"""Ordered bilateral capture, load balancing and fixed-reference inertial control."""

from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np

from v6_mujoco.dual_chain.allocation import allocate
from v6_mujoco.dual_chain.control import DualController
from v6_mujoco.dual_chain.dynamics import closed_response
from v6_mujoco.dual_chain.engine import preview_latch
from v6_mujoco.mission_audit.physics import point_jacobian, relative_motion

from .contract import ABSOLUTE_RATE, PREDICTED_LOAD, SETTLE_SECONDS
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


class Policy:
    def __init__(self, xml, home, cfg):
        self.cfg = cfg
        self.plant = Plant(xml,home,omega_body=np.zeros(3))
        self.prediction = Prediction(self.plant,cfg["estimator"],public=cfg["sensing"]=="public")
        self.app = DualController(self.plant,cfg["gap_m"], shape_coordinate="geometric",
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
            return Phase.APPROACH if time<self.cfg["approach_s"]*.8 else Phase.DUAL_SYNC
        if not observation.latched[second]:
            return Phase.SECOND_CONTACT if observation.contact[second] else Phase.FIRST_LATCH
        if self.reference is not None:
            rate = np.linalg.norm(observed.qvel[self.plant.tv[3:]])
            return Phase.TARGET_INERTIAL_HOLD if rate<=ABSOLUTE_RATE else Phase.ABS_DETUMBLE
        if self.cfg["mode"]=="relative" and self.app.q_hold is not None:
            return Phase.RELATIVE_HOLD
        return Phase.LOAD_BALANCE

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
        request = self.app.nominal_weld_request(d,ports,loads,margins=self.capture_margins)
        if request is not None:
            decision.request = request
            candidate,decision.proof = preview_latch(plant,d,request,command,rho_limit=PREDICTED_LOAD)
            if candidate is not None:
                decision.command,decision.approved = candidate,request
        return decision
