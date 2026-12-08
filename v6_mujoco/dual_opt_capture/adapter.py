"""Step 2 compatibility and an additive, mode-aware arm-shape reference."""
from contextlib import contextmanager
from functools import lru_cache
from importlib import import_module
import sys
from time import perf_counter_ns
from unittest.mock import patch

from .plan import quintic, wrap_angle

# Import the historical compatibility loader before the Python 3.9 policy/sensing
# modules. These legacy implementation modules use unqualified sibling imports.
from v6_mujoco.model import PROJECT_ROOT

ARCHIVE = PROJECT_ROOT / "output/dual_arm_home079_step2"
STEP2 = ARCHIVE / "implementation"


@lru_cache(maxsize=1)
def legacy():
    sys.path.insert(0, str(STEP2))
    try:
        common = import_module("common")
        if common.__file__ != str(STEP2 / "common.py"):
            raise ImportError("Step 2 common module resolved outside the frozen implementation")
        from cases import controller_config
        from controller import Step2Frontend, Step2Policy, truth_plant
        return Step2Frontend, Step2Policy, truth_plant, controller_config
    finally:
        sys.path.remove(str(STEP2))


import mujoco
import numpy as np

from v6_mujoco.adaptive_capture.contracts import skew
from v6_mujoco.dual_chain.dynamics import mass_matrix
from v6_mujoco.dual_chain.shape import DualArmShape
from v6_mujoco.mission_audit.physics import constraint_jacobian

PORT_LEVER_M = .1
TWIST_SCALE = np.array([1., 1., 1., PORT_LEVER_M, PORT_LEVER_M, PORT_LEVER_M])


def shape_tasks(plant, data, free_task, ports):
    """Return independent port rows and eliminated weld rows in joint coordinates."""
    locked = data.eq_active[plant.welds].astype(bool)
    if not np.any(locked):
        return free_task, np.empty((0, 14))
    if np.all(locked):
        raise ValueError("Dual-lock mode belongs to the common post-capture controller")

    # Variations conserve total spatial momentum about the base origin. Its
    # covectors are K.T @ M, with K spanning common-world rigid-body motion.
    rigid = np.zeros((plant.model.nv, 6))
    origin = data.xpos[plant.base]
    for body, velocity in ((plant.base, plant.bv), (plant.target, plant.tv)):
        rigid[velocity[:3], :3] = np.eye(3)
        rigid[velocity[:3], 3:] = -skew(data.xpos[body] - origin)
        rigid[velocity[3:], 3:] = data.xmat[body].reshape(3, 3).T
    equality = data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    weld = constraint_jacobian(plant.model, data)[equality]
    if weld.shape != (6, plant.model.nv):
        raise ValueError("Expected six active weld rows for the single-lock mode")
    momentum = rigid.T @ mass_matrix(plant.model, data)
    rows = np.vstack((momentum, weld))
    free = np.r_[plant.bv, plant.tv]
    Q = np.zeros((plant.model.nv, 14))
    Q[plant.vj] = np.eye(14)
    Q[free] = np.linalg.solve(rows[:, free], -rows[:, plant.vj])
    open_port = ports[int(np.flatnonzero(~locked)[0])]
    return open_port.relative_J @ Q, weld @ Q


class ReferenceAngles(DualArmShape):
    """Keep the Step 2 primary command and add a bounded task-null correction."""

    def __init__(self, plant, plan, inherited):
        self.plant = plant
        self.plan = plan
        self.arms = inherited.arms
        self.geometry_reference = inherited.geometry_reference
        self.ports = None
        self.single_since = None
        self.previous_delta = np.zeros(14)
        self.switch_delta = np.zeros(14)
        self.diagnostics = None

    def correction(self, data, task_jacobian, primary):
        inherited, angles, shape_J = super().correction(data, task_jacobian, primary)
        task, eliminated = shape_tasks(self.plant, data, task_jacobian, self.ports)
        scaled = np.tile(TWIST_SCALE, len(task) // 6)[:, None] * task
        _, singular, right = np.linalg.svd(scaled, full_matrices=True)
        rank = int(np.count_nonzero(singular > max(scaled.shape) * np.finfo(float).eps * singular[0]))
        Z = right[rank:].T
        offsets, rates = np.array([self.plan.reference(port, data.time) for port in range(2)]).T
        desired = self.geometry_reference + offsets
        error = wrap_angle(desired - angles)
        old_error = wrap_angle(self.geometry_reference - angles)
        # Difference of the new and inherited proportional terms plus feedforward.
        increment = rates + 2. * wrap_angle(error - old_error)
        joint_speed = self.plant.speed
        base = np.clip(primary + inherited, -joint_speed, joint_speed)
        reduced = shape_J @ Z
        coeff = np.linalg.lstsq(np.vstack((reduced, .02 * np.eye(Z.shape[1]))),
                                np.r_[increment, np.zeros(Z.shape[1])], rcond=None)[0]
        delta = Z @ coeff

        if len(eliminated):
            if self.single_since is None:
                self.single_since = data.time
                self.switch_delta = self.previous_delta.copy()
            u = quintic(min(1., max(0., (data.time - self.single_since) / .04)))
            delta = (1. - u) * (Z @ (Z.T @ self.switch_delta)) + u * delta
        # Uniformly scale only the additive term to preserve the task nullspace.
        # Intersect its feasible interval with the original shape-correction cap.
        lower = np.maximum(-joint_speed - base, -.25 - inherited)
        upper = np.minimum(joint_speed - base, .25 - inherited)
        nonzero = np.abs(delta) > 1e-14
        alpha = 1.
        if np.any(nonzero):
            bound = np.where(delta > 0., upper, lower)
            alpha = float(np.clip(np.min(bound[nonzero] / delta[nonzero]), 0., 1.))
        adjusted = np.clip(base + alpha * delta, -joint_speed, joint_speed)
        self.previous_delta = adjusted - base
        spectrum = np.full(12, np.nan)
        spectrum[:len(singular)] = singular
        self.diagnostics = dict(
            shape_rank=rank, shape_singular_values=spectrum, shape_scale=alpha,
            shape_task_residual_m_s=float(np.linalg.norm(scaled @ self.previous_delta)),
            shape_primary_residual_m_s=float(np.linalg.norm(scaled @ (base - primary))),
            shape_weld_residual_si=float(np.linalg.norm(eliminated @ self.previous_delta)),
            shape_ref_rate_rad_s=rates, shape_tracking_error_rad=error,
        )
        return adjusted - primary, angles, shape_J


class Step2Adapter:
    def __init__(self, plan, raw_config):
        frontend, policy, truth_plant, controller_config = legacy()
        self.plan = plan
        self.config = raw_config
        self.policy_type = policy
        self.frontend = frontend
        self._truth_factory = truth_plant
        self.policy_config = controller_config(raw_config)
        self.plant = None
        self.policy = None
        self.decision_times_ns = []

    def truth_plant(self, xml, *unused):
        self.plant = self._truth_factory(xml, self.config)
        return self.plant

    def policy_factory(self, xml, home, ignored):
        plan = self.plan
        clock = self.decision_times_ns

        class ReferencePolicy(self.policy_type):
            def __init__(self, content, joints, policy_config):
                super().__init__(content, joints, policy_config)
                if any(value for coeff in plan.coefficients for value in coeff):
                    inherited = self.app
                    self.app = ReferenceApproach(inherited.plant, policy_config)
                    self.app.arm_angles = ReferenceAngles(self.plant, plan, self.app.arm_angles)

            def decide(self, packet):
                start = perf_counter_ns()
                try:
                    return super().decide(packet)
                finally:
                    clock.append(perf_counter_ns() - start)

        from controller import HomeIntervention

        class ReferenceApproach(HomeIntervention):
            def desired_velocity(self, data, ports, loads, M):
                self.arm_angles.ports = ports
                return super().desired_velocity(data, ports, loads, M)

        self.policy = ReferencePolicy(xml, home, self.policy_config)
        return self.policy

    def extra_record(self, policy, plant, loads_left, decided):
        app = policy.app
        clock = plant.data.time
        angles = app.arm_angles
        active = decided and policy.both_since is None and isinstance(angles, ReferenceAngles)
        diagnostics = None if not active else angles.diagnostics
        if isinstance(angles, ReferenceAngles):
            angles.diagnostics = None
        moving = not np.all(plant.data.eq_active[plant.welds])
        offset = np.array([self.plan.reference(i, clock)[0] for i in range(2)])
        base = angles.geometry_reference
        if not moving:
            # No shape reference is used after the second lock.
            base = np.full(2, np.nan)
        return dict(
            load_left_local=loads_left["wrench_local"],
            arm_shape_reference_rad=base + offset,
            shape_mode=int(np.count_nonzero(policy.plant.data.eq_active[policy.plant.welds])),
            **(diagnostics or dict(
                shape_rank=-1, shape_singular_values=np.full(12, np.nan), shape_scale=np.nan,
                shape_task_residual_m_s=np.nan, shape_primary_residual_m_s=np.nan, shape_weld_residual_si=np.nan,
                shape_ref_rate_rad_s=np.full(2, np.nan), shape_tracking_error_rad=np.full(2, np.nan))),
        )

    @contextmanager
    def engine_factories(self, engine):
        with patch.multiple(engine, Policy=self.policy_factory, Frontend=self.frontend,
                            open_at_home=self.truth_plant):
            yield
