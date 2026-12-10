"""Value-only telemetry and a private prediction plant with fourteen joint encoders."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.adaptive_capture.contracts import PoseObservation, SensorPacket, skew
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.dual_chain.dynamics import grasp_block, interfaces, mass_matrix
from v6_mujoco.feasible_capture.estimator_adapter import TimedEstimator


@dataclass(frozen=True)
class Packet:
    telemetry: SensorPacket
    contact: np.ndarray
    normal_N: np.ndarray
    wrench_W: np.ndarray
    latched: np.ndarray
    ideal_pose: np.ndarray | None
    ideal_velocity: np.ndarray | None

    def record(self):
        sensor = self.telemetry
        assert len(sensor.poses) <= 1
        pose = sensor.poses[0] if sensor.poses else None
        return dict(sensor_base_pose=sensor.base_pose, sensor_base_velocity=sensor.base_velocity,
                    sensor_joint_q=sensor.joint_position, sensor_joint_dq=sensor.joint_velocity,
                    sensor_torque=sensor.actuator_torque, sensor_contact=self.contact,
                    sensor_normal_N=self.normal_N, sensor_wrench_W=self.wrench_W,
                    sensor_latched=self.latched, sensor_pose_present=pose is not None,
                    sensor_pose_stamp_s=pose.stamp if pose else np.nan,
                    sensor_pose_position_W=pose.position if pose else np.full(3,np.nan),
                    sensor_pose_rotation_W=pose.rotation if pose else np.full((3,3),np.nan),
                    sensor_pose_covariance=pose.covariance if pose else np.full((6,6),np.nan),
                    sensor_ideal_pose=self.ideal_pose if self.ideal_pose is not None else np.full(7,np.nan),
                    sensor_ideal_velocity=self.ideal_velocity if self.ideal_velocity is not None else np.full(6,np.nan))

    @classmethod
    def from_record(cls, trace, index, public):
        poses = ()
        if trace["sensor_pose_present"][index]:
            poses = (PoseObservation(float(trace["sensor_pose_stamp_s"][index]),
                       trace["sensor_pose_position_W"][index], trace["sensor_pose_rotation_W"][index],
                       trace["sensor_pose_covariance"][index]),)
        contact = trace["sensor_contact"][index]
        wrench = trace["sensor_wrench_W"][index]
        telemetry = SensorPacket(float(trace["time_s"][index]), trace["sensor_base_pose"][index],
            trace["sensor_base_velocity"][index], trace["sensor_joint_q"][index], trace["sensor_joint_dq"][index],
            trace["sensor_torque"][index], wrench.sum(axis=0), bool(np.any(contact)), poses)
        return cls(telemetry, contact, trace["sensor_normal_N"][index], wrench, trace["sensor_latched"][index],
                   None if public else trace["sensor_ideal_pose"][index],
                   None if public else trace["sensor_ideal_velocity"][index])


class Frontend:
    def __init__(self, sensors, *, public):
        self.sensor = SensorFrontend(sensors) if public else None

    def sample(self, plant, measured_load):
        d = plant.data
        time = float(d.time)
        wrench = measured_load["wrench_W"].copy()
        normal = measured_load["normal_N"].copy()
        contact = measured_load["contacts"].copy()
        poses = ()
        ideal_pose = ideal_velocity = None
        if self.sensor is not None:
            cfg = self.sensor.cfg
            index = round(time/plant.model.opt.timestep)
            poses = self.sensor.pose_measurements(d,plant.target)
            channel_sigma = np.repeat([cfg["force_sigma_n"],cfg["moment_sigma_nm"]],3)
            wrench += channel_sigma*self.sensor.noise(index,3,(2,6))
            normal += cfg["force_sigma_n"]*self.sensor.noise(index,4,2)
        else:
            ideal_pose, ideal_velocity = d.qpos[plant.tq].copy(),d.qvel[plant.tv].copy()
        telemetry = SensorPacket(time,d.qpos[plant.bq].copy(),d.qvel[plant.bv].copy(),d.qpos[plant.qj].copy(),
            d.qvel[plant.vj].copy(),d.actuator_force.copy(),wrench.sum(axis=0),bool(np.any(contact)),poses)
        return Packet(telemetry,contact,normal,wrench,d.eq_active[plant.welds].astype(bool),ideal_pose,ideal_velocity)


class Prediction:
    def __init__(self, plant, estimator, *, public):
        self.plant = plant
        self.estimator = TimedEstimator(estimator) if public else None
        self.latest = None

    def estimate(self, observation):
        return self.estimator.update(observation.telemetry)

    def update(self, observation):
        packet = observation.telemetry
        if self.estimator is not None:
            assert observation.ideal_pose is None and observation.ideal_velocity is None
            e = self.latest = self.estimate(observation)
            if not e.valid:
                return None
            target_pose = np.r_[e.p,np.roll(Rotation.from_matrix(e.R).as_quat(),1)]
            target_velocity = np.r_[e.v,e.R.T@e.w]
        else:
            target_pose,target_velocity = observation.ideal_pose,observation.ideal_velocity

        plant = self.plant
        m,d = plant.model,plant.data
        d.time = packet.time
        d.qpos[plant.bq],d.qvel[plant.bv] = packet.base_pose,packet.base_velocity
        d.qpos[plant.qj],d.qvel[plant.vj] = packet.joint_position,packet.joint_velocity
        d.qpos[plant.tq],d.qvel[plant.tv] = target_pose,target_velocity
        d.ctrl[:] = packet.actuator_torque
        for i in np.flatnonzero(observation.latched):
            if not d.eq_active[plant.welds[i]]:
                plant.latch(i)
        d.qacc_warmstart[:] = 0.
        mujoco.mj_forward(m,d)
        ports = interfaces(plant,d)
        M = mass_matrix(m,d)
        if self.estimator is not None and np.any(observation.latched):
            # Transport the observed load pair to the estimated tool datum.
            generalized = np.zeros(m.nv)
            for port,wrench in zip(ports,observation.wrench_W):
                relative = port.relative_J.copy()
                relative[:3] -= skew(port.p_error)@(relative[3:]+port.target_J[3:])
                generalized -= relative.T@wrench
            d.qacc[:] = np.linalg.solve(M,d.qfrc_actuator+d.qfrc_passive-d.qfrc_bias+generalized)
        wrench = observation.wrench_W
        G = np.hstack([grasp_block(p.target_p-target_pose[:3]) for p in ports])
        rho = np.linalg.norm(wrench[:,:3],axis=1)/50+np.linalg.norm(wrench[:,3:],axis=1)/2
        loads = dict(contacts=observation.contact,normal_N=observation.normal_N,rho=rho,wrench_W=wrench,grasp=G)
        return d,ports,loads,M

    def bounds(self, ports):
        e = self.latest
        if e is None:
            return np.zeros((2,4))
        sigma = np.array([3.*np.sqrt(max(np.linalg.eigvalsh(e.covariance[i:i+3,i:i+3]))) for i in (0,3,6,9)])
        lever = np.array([sigma[1],0.,sigma[3],0.])
        return np.array([sigma+lever*np.linalg.norm(p.target_p-e.p) for p in ports])

    def estimate_record(self):
        e = self.latest
        d = self.plant.data
        p = self.plant
        return dict(estimate_valid=True if e is None else e.valid,
                    estimate_measurement_time_s=float(d.time) if e is None else e.measurement_time,
                    estimate_position_W=d.xpos[p.target] if e is None else e.p,
                    estimate_orientation_W=d.xmat[p.target].reshape(3,3) if e is None else e.R,
                    estimate_velocity_W=d.qvel[p.tv[:3]] if e is None else e.v,
                    estimate_omega_W=d.xmat[p.target].reshape(3,3)@d.qvel[p.tv[3:]] if e is None else e.w,
                    estimate_covariance=np.zeros((12,12)) if e is None else e.covariance)
