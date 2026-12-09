"""Focused closed-chain dynamics, safety, energy and mode-switch regressions."""

import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
import numpy as np

from tools.dual_capture_fusion_report import load_trial
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_closed_chain_control import benchmark as study
from v6_mujoco.dual_closed_chain_control.constrained_dynamics import bilateral_inverse, ideal_acceleration, ideal_kinematics, soft_weld_response
from v6_mujoco.dual_closed_chain_control.controller import ClosedChainController, REASON_CODES, STATUS_CODES
from v6_mujoco.dual_closed_chain_control.grasp_matrix import PORT_SCALE, grasp_matrix, preload_wrench
from v6_mujoco.dual_closed_chain_control.internal_wrench import realizability
from v6_mujoco.dual_closed_chain_control.inverse_dynamics import solve
from v6_mujoco.dual_closed_chain_control.safety import joint_limits, predict
from v6_mujoco.dual_closed_chain_control.tasks import METHODS


class InverseDynamicsTests(unittest.TestCase):
    def test_bilateral_elimination_and_rank_loss(self):
        mass = np.array([[3., .2, .3], [.2, 2., .1], [.3, .1, 1.]])
        jac = np.array([[1., .8, 0.]])
        mobility, _ = bilateral_inverse(mass, jac)
        np.testing.assert_allclose(jac @ mobility, 0., atol=1.e-15)
        np.testing.assert_allclose(mobility, mobility.T, atol=1.e-15)
        force, drift = np.array([1., -.5, .1]), np.array([.1])
        acc, multiplier = ideal_acceleration(mass, jac, force, drift)
        np.testing.assert_allclose(jac @ acc, -drift, atol=1.e-15)
        np.testing.assert_allclose(mass@acc, force+jac.T@multiplier, atol=1.e-15)
        with self.assertRaises(ValueError):
            bilateral_inverse(mass, np.vstack((jac, jac)))

    def test_wrench_transport_and_metric_projection(self):
        ports = np.array([[.02, -.1, .02], [.10, .08, -.03]])
        center = np.array([.01, .02, .003])
        grasp = grasp_matrix(ports, center)
        wrench = np.arange(1., 13.).reshape(2, 6)
        net, motion, internal = grasp.split(wrench.ravel())
        expected = np.r_[np.sum(wrench[:, :3], axis=0),
                         np.sum(wrench[:, 3:] + np.cross(ports-center, wrench[:, :3]), axis=0)]
        np.testing.assert_allclose(net, expected)
        np.testing.assert_allclose(grasp.matrix@internal, 0., atol=1.e-13)
        np.testing.assert_allclose(internal+motion, wrench.ravel())
        self.assertAlmostEqual((internal/PORT_SCALE) @ (motion/PORT_SCALE), 0.)
        np.testing.assert_allclose(grasp.matrix @ preload_wrench(ports, .24), 0., atol=1.e-15)

    def test_conditional_internal_rank_can_be_zero(self):
        grasp = grasp_matrix(np.array([[.02, 0., 0.], [.10, .08, -.03]]), np.zeros(3))
        actuator_norm = np.column_stack((np.linalg.pinv(grasp.scaled), np.zeros((12,8))))
        maps = realizability(grasp, actuator_norm * PORT_SCALE[:, None], np.ones(14))
        self.assertEqual(maps["joint"]["rank"], 6)
        self.assertEqual(maps["fixed_net_internal"]["rank"], 0)

    def test_qp_energy_slack_retains_hard_bound(self):
        gate = SimpleNamespace(lower_torque=np.array([-.1]), upper_torque=np.array([.1]), rate=.01,
                               matrix=np.array([[1.]]), limit=np.array([.004]))
        answer, status = solve(np.array([[1.]]), np.array([.02]), gate,
                               (.02, np.array([0.]), 0.), 1.)
        self.assertEqual(status, "OPTIMAL")
        np.testing.assert_allclose(answer.delta, [.004], atol=1.e-8)
        self.assertAlmostEqual(answer.slack, .02, places=9)

    def test_qp_hard_infeasibility(self):
        gate = SimpleNamespace(lower_torque=np.array([-.1]), upper_torque=np.array([.1]), rate=.01,
                               matrix=np.array([[1.]]), limit=np.array([-.02]))
        answer, status = solve(np.array([[1.]]), np.array([0.]), gate, None, 1.)
        self.assertIsNone(answer)
        self.assertEqual(status, "QP_UNCERTIFIED")

    def test_joint_braking_margin_detects_impossible_speed(self):
        plant = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.002)),
                                qj=[0], vj=[0], range=np.array([[-1., 1.]]), speed=np.array([2.]))
        data = SimpleNamespace(qpos=np.array([.99999]), qvel=np.array([.1]))
        lower, upper = joint_limits(plant, data)
        self.assertGreater(lower[0], upper[0])


class PhysicalControllerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        archived = study.ARCHIVE / "runs" / study.FROZEN_RUNS["D1"] / "result.json"
        result, folder, cls.config, trace = load_trial(archived)
        cls.settings = study.OptimalSettings(**result["plan"])
        cls.xml = (folder/"model.xml").read_text(encoding="utf-8")
        cls.state = tuple(trace[key][-1] for key in ("qpos", "qvel", "ctrl_nm", "time_s"))

    def setUp(self):
        self.plant = study.adapter_for(self.config, self.settings, "D1").truth_plant(self.xml)
        for port in range(2):
            self.plant.latch(port)
        data = self.plant.data
        data.qpos[:], data.qvel[:], data.ctrl[:], data.time = self.state
        mujoco.mj_forward(self.plant.model, data)
        self.data = data
        self.ports = interfaces(self.plant, data)
        self.mass = mass_matrix(self.plant.model, data)
        self.load = port_loads(self.plant, data, self.ports)

    def command(self, control, common=None):
        return control.command(self.plant, self.data, self.ports, self.load, self.mass, common, None)

    def test_gap_after_second_lock_and_qp_recovery(self):
        controller = ClosedChainController(self.settings, METHODS["D5"])
        command = self.data.ctrl.copy() + .001
        target = "v6_mujoco.dual_closed_chain_control.controller.solve"
        with patch(target, return_value=(None, "SOLVER_TIMEOUT")):
            np.testing.assert_allclose(self.command(controller, command), command)
            self.assertEqual(controller.record["cc_status"], STATUS_CODES["COMMON"])
            self.assertEqual(controller.record["cc_reason"], REASON_CODES["SOLVER_TIMEOUT"])
        self.assertIsNotNone(self.command(controller))
        self.assertEqual(controller.record["cc_status"], STATUS_CODES["OPTIMAL"])

    def test_overload_never_uses_uncertified_common(self):
        self.load["wrench_W"][0, 0] = 55.
        controller = ClosedChainController(self.settings, METHODS["D5"])
        self.assertIsNone(self.command(controller, self.data.ctrl))
        self.assertEqual(controller.record["cc_status"], STATUS_CODES["STOP"])

    def test_4ms_phase_holds_previous_certified_command(self):
        controller = ClosedChainController(self.settings, METHODS["D5_4ms"])
        current = self.command(controller)
        self.assertIsNotNone(current)
        self.data.time += self.plant.model.opt.timestep
        self.data.ctrl[:] = current
        mujoco.mj_forward(self.plant.model, self.data)
        self.load = port_loads(self.plant, self.data, self.ports)
        np.testing.assert_array_equal(self.command(controller), current)
        self.assertEqual(controller.record["cc_status"], STATUS_CODES["ZERO_ORDER_HOLD"])
        self.assertFalse(controller.record["cc_solve_requested"])

    def test_rejected_previous_then_emergency_rate_waiver(self):
        controller = ClosedChainController(self.settings, METHODS["D5"])
        response = soft_weld_response(self.plant, self.data, self.mass, self.ports)
        jac, drift = ideal_kinematics(self.plant, self.data, self.ports)
        gate = predict(self.plant, self.data, self.ports, self.load["wrench_W"].ravel(),
                       response, jac, drift, self.settings.torque_slew_Nm_s)
        row = np.eye(14)[:1]
        emergency_gate = replace(gate, exact_matrix=np.vstack((gate.exact_matrix, row)),
                                 exact_limit=np.r_[gate.exact_limit, -.020])
        common = self.data.ctrl.copy()
        common[0] -= .025
        prefix = "v6_mujoco.dual_closed_chain_control.controller."
        with patch(prefix+"predict", return_value=emergency_gate), patch(
                prefix+"solve", return_value=(None, "QP_UNCERTIFIED")):
            np.testing.assert_allclose(self.command(controller, common), common)
            self.assertEqual(controller.record["cc_status"], STATUS_CODES["EMERGENCY_COMMON"])
            self.assertTrue(controller.record["cc_rate_waived"])


if __name__ == "__main__":
    unittest.main()
