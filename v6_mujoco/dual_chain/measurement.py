"""Timestamped measurement path and independently advanced rigid-body estimate."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import SensorPacket, skew
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.feasible_capture.estimator_adapter import TimedEstimator

from .dynamics import grasp_block, interfaces, mass_matrix, port_loads
from .model import DualPlant


PUBLIC_SENSOR_SETTINGS = dict(pose_period_s=.004,delay_s=.002,position_sigma_m=1.5e-7,
                              rotation_sigma_rad=4e-7,position_bias_m=[0.,0.,0.],rotation_bias_rad=[0.,0.,0.],
                              force_sigma_n=3.e-6,moment_sigma_nm=1.e-7,seed=61813)
ESTIMATOR_SETTINGS = dict(stale_limit_s=.022,process_linear_accel=.00035,process_angular_accel=.0012,
                          contact_process_multiplier=2.5)


@dataclass(frozen=True)
class DualPacket:
    telemetry: SensorPacket
    port_contact: np.ndarray
    port_normal_N: np.ndarray
    port_wrench_W: np.ndarray
    welds: np.ndarray
    wheel_q: np.ndarray
    wheel_dq: np.ndarray


def q_address(model, velocity_address):
    return int(model.jnt_qposadr[np.flatnonzero(model.jnt_dofadr==velocity_address).item()])


class DualFrontend(SensorFrontend):
    def sample(self,plant):
        m,d = plant.model,plant.data
        t = float(d.time)
        index=int(round(t/m.opt.timestep))
        poses = self.pose_measurements(d,plant.target)
        load = port_loads(plant,d,interfaces(plant,d))
        scale = np.r_[np.full(3,self.cfg["force_sigma_n"]),np.full(3,self.cfg["moment_sigma_nm"])]
        port_wrench=load["wrench_W"]+scale*self.noise(index,3,(2,6))
        base_q = q_address(m,plant.bv[0])
        wheels_q = np.array([q_address(m,v) for v in plant.wj],dtype=int)
        packet = SensorPacket(t,d.qpos[base_q:base_q+7].copy(),d.qvel[plant.bv].copy(),d.qpos[plant.qj].copy(),
                              d.qvel[plant.vj].copy(),d.actuator_force.copy(),port_wrench.sum(axis=0),
                              bool(np.any(load["contacts"])),poses)
        return DualPacket(packet,load["contacts"],load["normal_N"]+self.cfg["force_sigma_n"]*self.noise(index,4,2),
                          port_wrench,d.eq_active[plant.welds].copy(),d.qpos[wheels_q].copy(),d.qvel[plant.wj].copy())


class PublicPrediction:
    def __init__(self, xml, settings):
        self.model=DualPlant(xml,[0.,0.,0.])
        self.estimator=TimedEstimator(settings)
        self.latest=None

    def update(self, public):
        packet=public.telemetry
        e=self.latest=self.estimator.update(packet)
        if not e.valid:
            return None
        plant=self.model
        m,d=plant.model,plant.data
        base_q=q_address(m,plant.bv[0])
        target_q=q_address(m,plant.tv[0])
        wheels_q=np.array([q_address(m,v) for v in plant.wj],dtype=int)
        d.time=packet.time
        d.qpos[base_q:base_q+7]=packet.base_pose
        d.qpos[target_q:target_q+7]=np.r_[e.p,np.roll(Rotation.from_matrix(e.R).as_quat(),1)]
        d.qpos[plant.qj]=packet.joint_position
        d.qpos[wheels_q]=public.wheel_q
        d.qvel[plant.bv]=packet.base_velocity
        d.qvel[plant.tv]=np.r_[e.v,e.R.T@e.w]
        d.qvel[plant.vj]=packet.joint_velocity
        d.qvel[plant.wj]=public.wheel_dq
        d.ctrl[:]=packet.actuator_torque
        for i in np.flatnonzero(public.welds):
            if not d.eq_active[plant.welds[i]]:
                plant.latch(i)
        d.qacc_warmstart[:]=0.
        mujoco.mj_forward(m,d)
        ports=interfaces(plant,d)
        if np.any(public.welds):
            # Replace the estimated weld's spring-force bias with the measured
            # wrench pair at the same datum. The torque sensitivity still comes
            # from the known bilateral model. No plant acceleration is supplied.
            generalized=np.zeros(m.nv)
            for port,wrench in zip(ports,public.port_wrench_W):
                relative=port.relative_J.copy()
                tool_angular=relative[3:]+port.target_J[3:]
                relative[:3]-=skew(port.p_error)@tool_angular
                generalized-=relative.T@wrench
            d.qacc[:]=np.linalg.solve(mass_matrix(m,d),d.qfrc_actuator+d.qfrc_passive-d.qfrc_bias+generalized)
        G=np.hstack([grasp_block(p.target_p-e.p) for p in ports])
        rho=np.linalg.norm(public.port_wrench_W[:,:3],axis=1)/50+np.linalg.norm(public.port_wrench_W[:,3:],axis=1)/2
        measurements=dict(contacts=public.port_contact,normal_N=public.port_normal_N,
                          rho=rho,wrench_W=public.port_wrench_W,grasp=G)
        return d,ports,measurements

    def bounds(self, ports):
        e=self.latest
        sigma=[3.*np.sqrt(max(np.linalg.eigvalsh(e.covariance[i:i+3,i:i+3]))) for i in (0,3,6,9)]
        return np.array([np.array(sigma)+np.array([sigma[1],0.,sigma[3],0.])*np.linalg.norm(p.target_p-e.p)
                         for p in ports])
