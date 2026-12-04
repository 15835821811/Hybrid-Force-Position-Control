"""Actuator torque projection for the original joint acceleration limit."""

import mujoco
import numpy as np
from scipy.optimize import LinearConstraint, minimize

from v6_mujoco.mission_audit.physics import constraint_jacobian


JOINT_ACCELERATION_LIMIT = 4.0


def weld_torque_mapping(model, data, joint_velocity_ids):
    """Return d(qdd_joint)/d(tau) with a fixed bilateral weld and state."""
    if data.nefc != 6 or np.any(data.efc_type != mujoco.mjtConstraint.mjCNSTR_EQUALITY):
        raise ValueError("Acceleration projection requires one active weld and no other constraint")
    mass = np.empty((model.nv, model.nv))
    mujoco.mj_fullM(model, mass, data.qM)
    jacobian = constraint_jacobian(model, data)
    selection = np.eye(model.nv)[:, joint_velocity_ids]
    inverse_inputs = np.linalg.solve(mass, np.column_stack((selection, jacobian.T)))
    free, reactions = np.split(inverse_inputs, [len(joint_velocity_ids)], axis=1)
    compliance = jacobian @ reactions + np.diag(data.efc_R)
    constrained = free - reactions @ np.linalg.solve(compliance, jacobian @ free)
    return constrained[joint_velocity_ids]


class WeldAccelerationGovernor:
    """Project one proposed torque against all sampled prior models."""

    def __init__(self, models, spec, design_limit):
        if not 0 < design_limit < JOINT_ACCELERATION_LIMIT:
            raise ValueError("Acceleration reserve requires a design limit below the original limit")
        self.design_limit = design_limit
        self.torque_limits = spec.torque_limits_nm
        self.samples = [
            (m, mujoco.MjData(m), spec.joint_addresses(m)[1]) for m, _ in models
        ]

    def project(self, state, nominal):
        accelerations = []
        for model, probe, vj in self.samples:
            probe.time = state.time
            probe.qpos[:] = state.qpos
            probe.qvel[:] = state.qvel
            probe.qacc_warmstart[:] = 0.0
            probe.eq_active[:] = True
            probe.ctrl[:] = nominal
            mujoco.mj_forward(model, probe)
            accelerations.append(probe.qacc[vj].copy())

        free = np.concatenate(accelerations)
        if np.max(abs(free)) <= self.design_limit:
            return nominal
        mapping = np.vstack([weld_torque_mapping(m, d, vj) for m, d, vj in self.samples])
        constraint = LinearConstraint(mapping, -self.design_limit - free, self.design_limit - free)
        result = minimize(
            lambda x: 0.5 * x @ x,
            np.zeros_like(nominal),
            method="SLSQP",
            jac=lambda x: x,
            bounds=list(zip(-self.torque_limits - nominal, self.torque_limits - nominal)),
            constraints=constraint,
            options={"ftol": 1e-10, "maxiter": 60},
        )
        command = nominal + result.x
        if (not result.success or not np.all(np.isfinite(command))
                or np.any(abs(command) > self.torque_limits + 1e-9)
                or np.any(abs(free + mapping @ result.x) > self.design_limit + 1e-8)):
            return None
        return command
