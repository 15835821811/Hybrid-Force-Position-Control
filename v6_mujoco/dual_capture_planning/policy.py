"""Independent reference interface to the frozen compliant and braking controllers."""

from dataclasses import replace

import numpy as np

from v6_mujoco.dual_opt_capture.synchronized import (
    NormalCompliance, OptimalAdapter, SynchronizedApproach, offset_motion, reference_record,
)
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS


class PlannedApproach(SynchronizedApproach):
    def __init__(self, plant, config, settings, reference):
        super().__init__(plant, config, settings)
        self.reference = reference
        # Change the alignment schedule and per-port seek clocks only. The
        # inherited contact and braking classes receive their frozen gains.
        self.approach_start_s = reference.alignment_s
        self.approach_seconds = reference.approach_s
        self.compliance = [
            NormalCompliance(replace(settings, approach_s=reference.terminal_s(i) - settings.alignment_s))
            for i in range(2)
        ]

    def shape_reference(self, time):
        angle, rate = np.array([self.reference.arm_reference(i, time) for i in range(2)]).T
        return self.arm_angles.geometry_reference + angle, rate

    def desired_velocity(self, data, ports, loads, M):
        if data.time < self.approach_start_s:
            return super().desired_velocity(data, ports, loads, M)

        dt = self.plant.model.opt.timestep
        G, drift = self.task_velocity_map(data, ports, M)
        desired = np.zeros((2, 6))
        recorded = reference_record()
        for i in self.open_ports:
            port = ports[i]
            gap0, speed0, tangent, tangent_rate = self.reference.approach_reference(
                i, data.time, self.gap, self.settings.waiting_gap_m)
            twist = port.target_J @ data.qvel
            normal = port.target_R[:, 2]
            measured_gap = float(normal @ port.p_error)
            contact = loads["contacts"][i]
            approach_speed = 22. * (measured_gap - gap0) + speed0 if contact else speed0
            relief = None
            if self.relief is not None and contact:
                _, _, relief = self.preload_relief(data.time, data.time, port, loads["normal_N"][i])
            gap, normal_speed, closure_rate, force = self.compliance[i].update(
                data.time, dt, gap0, approach_speed, port, contact, loads["normal_N"][i], relief,
                bool(np.all(port.values() <= CAPTURE_LIMITS)),
            )
            position, ref_twist = offset_motion(port.target_p, port.target_R, twist, gap, -closure_rate)
            transport = ref_twist[:3] - twist[:3] - closure_rate * normal
            if tangent or tangent_rate:
                direction = port.target_R[:, 0]
                offset = tangent * direction
                tangent_velocity = np.cross(twist[3:], offset) + tangent_rate * direction
                position += offset
                ref_twist[:3] += tangent_velocity
                transport += tangent_velocity + 22. * offset
            linear = 22. * (port.p_error - measured_gap * normal) + normal_speed * normal + transport
            desired[i] = np.r_[linear, 18. * port.r_error]
            recorded["sync_reference_position_W"][i] = position
            recorded["sync_reference_rotation_W"][i] = port.target_R
            recorded["sync_reference_twist_W"][i] = ref_twist
            recorded["sync_requested_twist_rel_W"][i] = desired[i]
            recorded["sync_normal_reference_N"][i] = force
            recorded["sync_normal_gap_reference_m"][i] = gap
            recorded["sync_admittance_displacement_m"][i] = self.compliance[i].displacement
        self.diagnostics.update(recorded)
        return self.joint_velocity(data, G, drift, desired.ravel())


class PlanningAdapter(OptimalAdapter):
    def __init__(self, plan, config, settings, reference):
        super().__init__(plan, config, settings)
        if reference is not None:
            def construct(plant, policy_config, frozen):
                return PlannedApproach(plant, policy_config, frozen, reference)
            self.approach_type = construct
