"""Synchronized 12-axis tracking and coordinated closed-chain braking."""

import numpy as np
from scipy.optimize import LinearConstraint, minimize

from v6_mujoco.adaptive_capture.controller import DAMPING
from v6_mujoco.adaptive_capture.physical_interface import ConfirmationWindow
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS, G5

from .dynamics import closed_response, generalized_velocity
from .model import SEED_JOINTS
from .shape import DualArmShape


def bounded_acceleration(plant, data, response, command, limit=3.65):
    """Least torque change satisfying the local joint-acceleration bounds."""
    B = response[plant.vj]
    a = data.qacc[plant.vj] + B@(-data.ctrl)
    if np.max(abs(a+B@command)) <= limit:
        return command
    torque=plant.torque.copy()
    torque[14:]=0.
    result = minimize(lambda t: .5*np.sum((t-command)**2), command,
                      jac=lambda t: t-command, method="SLSQP",
                      constraints=LinearConstraint(B,-limit-a,limit-a),
                      bounds=list(zip(-torque, torque)),
                      options={"ftol": 1e-9, "maxiter": 60})
    if not result.success or np.any(abs(a+B@result.x)>limit+1e-8):
        return None
    return result.x


def damped_inverse(matrix, damping):
    U, s, Vh = np.linalg.svd(matrix, full_matrices=False)
    return (Vh.T*(s/(s*s+damping*damping)))@U.T


class DualController:
    """Ideal public rigid-body measurements for the first development scenario."""

    def __init__(self, plant, gap, *, shape_enabled=True, force_enabled=True, shape_coordinate="posture",
                 first_port=0, approach_seconds=1.7, port_stagger_s=.16, initial_joints=None,
                 approach_start_s=0.):
        self.plant = plant
        self.gap = gap
        self.shape_enabled = shape_enabled
        self.force_enabled = force_enabled
        self.first_port = first_port
        self.approach_seconds = approach_seconds
        self.approach_start_s = approach_start_s
        self.port_stagger_s = port_stagger_s
        self.initial_joints = np.tile(SEED_JOINTS, 2) if initial_joints is None else initial_joints.copy()
        self.arm_angles=DualArmShape(plant) if shape_enabled and shape_coordinate=="geometric" else None
        self.confirmation = [ConfirmationWindow(plant.model.opt.timestep, .04) for _ in range(2)]
        self.q_hold = None
        self.hold_since = None
        self.last_rank = 0

    def weld_readiness(self, data, ports, loads, margins=None, *, positive_force=False):
        plant = self.plant
        active = data.eq_active[plant.welds]
        ready = []
        for i, port in enumerate(ports):
            values=port.values() if margins is None else port.values()+margins[i]
            eligible = (not active[i] and loads["contacts"][i] and loads["normal_N"][i]<=2.
                        and (not positive_force or loads["normal_N"][i]>0.)
                        and loads["rho"][i]<.8 and np.all(values<=CAPTURE_LIMITS))
            ready.append(self.confirmation[i].update(data.time, eligible))
        return ready

    def nominal_weld_request(self, data, ports, loads, margins=None):
        ready = self.weld_readiness(data, ports, loads, margins)
        active = data.eq_active[self.plant.welds]
        first, second = self.first_port, 1 - self.first_port
        if ready[first]:
            return first
        if active[first] and ready[second]:
            return second
        return None

    def desired_velocity(self,data,ports,loads,M):
        plant = self.plant
        G, drift = self.task_velocity_map(data,ports,M)
        desired = []
        for i, port in enumerate(ports):
            n = port.target_R[:,2]
            gap, rate = self.approach_reference(data.time, i)
            if data.eq_active[plant.welds[i]]:
                gap, rate = 0.,0.
            if self.force_enabled and loads["contacts"][i]:
                gap = float(n@port.p_error)
                rate = np.clip(.001*(loads["normal_N"][i]-.045),-.00025,.00025)
            linear = 22.*(port.p_error-n*gap)-rate*n-gap*np.cross(port.target_J[3:]@data.qvel,n)
            desired.extend(np.r_[linear, 18.*port.r_error])
        return self.joint_velocity(data, G, drift, np.asarray(desired))

    def approach_reference(self, time, port):
        start = self.approach_start_s + self.port_stagger_s*(port != self.first_port)
        t = float(np.clip((time - start) / self.approach_seconds, 0., 1.))
        gap = self.gap-(self.gap+.000055)*t*t*(3-2*t)
        rate = -(self.gap+.000055)*6*t*(1-t)/self.approach_seconds
        return gap, rate

    def task_velocity_map(self, data, ports, M):
        return generalized_velocity(self.plant,M,ports,data)

    def joint_velocity(self, data, G, drift, desired):
        self.last_rank = int(np.linalg.matrix_rank(G))
        inverse = damped_inverse(G, .001)
        v = inverse@(desired-drift)
        if self.arm_angles is not None:
            correction,_,_=self.arm_angles.correction(data,G,v)
            v+=correction
        elif self.shape_enabled:
            q = data.qpos[self.plant.qj]
            posture = 1.2*(self.initial_joints-q)
            v += (np.eye(14)-inverse@G)@posture
        return np.clip(v, -self.plant.speed, self.plant.speed)

    def command(self, data, ports, loads, M, response, relative, both_since):
        plant = self.plant
        if both_since is None:
            dq = data.qvel[plant.vj]
            requested = np.clip(34.*(self.desired_velocity(data,ports,loads,M)-dq),-3.2,3.2)
            A = response[plant.vj,:14]
            correction = damped_inverse(A,.008)@(requested-data.qacc[plant.vj])
            arm = np.clip(data.ctrl[:14]+correction,-plant.torque[:14],plant.torque[:14])
            nominal = np.r_[arm,np.zeros(plant.model.nu - len(arm))]
        else:
            dq = data.qvel[plant.vj]
            settled = (np.linalg.norm(relative["v_rel_B"])<=G5["relative_linear_m_s"] and
                       np.linalg.norm(relative["w_rel_B"])<=G5["relative_angular_rad_s"] and
                       np.max(abs(dq))<=G5["joint_speed_rad_s"])
            if self.hold_since is None and settled:
                self.hold_since = data.time
            if not settled:
                self.hold_since = None
            if self.q_hold is None and self.hold_since is not None and data.time-self.hold_since>=.10:
                self.q_hold = data.qpos[plant.qj].copy()
            error = 0. if self.q_hold is None else self.q_hold-data.qpos[plant.qj]
            arm = np.clip(-np.tile(DAMPING,2)*dq+2.*error,-plant.torque[:14],plant.torque[:14])
            nominal = np.r_[arm, np.zeros(plant.model.nu - len(arm))]
        return bounded_acceleration(plant,data,response,nominal)
