from dataclasses import replace
from types import SimpleNamespace
import unittest

import mujoco
import numpy as np

from v6_mujoco.dual_chain.dynamics import grasp_block, interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.detumbling import ClosedChainBraking, locked_motion, nominal_weld_response
from v6_mujoco.dual_opt_capture.plan import Plan
from v6_mujoco.dual_opt_capture.synchronized import NormalCompliance, OptimalAdapter, OptimalSettings, offset_motion


class OptimalSyncContract(unittest.TestCase):
    def setUp(self):
        self.settings = OptimalSettings()
        plan = Plan()
        cfg = physical.case_config("nominal", plan)
        cfg.update(first_port=None, stagger_s=0.)
        adapter = OptimalAdapter(plan, cfg, self.settings)
        xml = physical.SCENE.read_text(encoding="utf-8")
        self.truth = adapter.truth_plant(xml)
        self.policy = adapter.policy_factory(xml, self.truth.data.qpos[self.truth.qj[:7]], None)
        self.plant = self.policy.plant

    def test_world_transport_and_wrench_reference_point(self):
        twist = np.array([1., 0., 0., 0., 2., 0.])
        center = np.array([0., 0., 0.])
        sites = np.array([[.25, 0., 0.], [-.25, 0., 0.]])
        left_right = np.array([twist + np.r_[np.cross(twist[3:], r), np.zeros(3)] for r in sites])
        for site, site_twist in zip(sites, left_right):
            p, v = offset_motion(site, np.eye(3), site_twist, .05, -.02)
            np.testing.assert_allclose(p, site - [0., 0., .05])
            np.testing.assert_allclose(v, site_twist + [-.1, 0., .02, 0., 0., 0.])
            p, v = offset_motion(site, np.eye(3), site_twist, 0., 0.)
            np.testing.assert_array_equal(p, site)
            np.testing.assert_array_equal(v, site_twist)
        self.assertNotEqual(left_right[0, 2], left_right[1, 2])
        wrenches = np.array([[0., 1., 0., 0., 0., 2.], [0., -1., 0., 0., 0., 1.]])
        grasp = np.hstack([grasp_block(site - center) for site in sites])
        np.testing.assert_allclose(grasp @ wrenches.ravel(), [0., 0., 0., 0., 0., 3.5])

    def test_shape_changes_and_braking_disabled_recovers_common_command(self):
        app = self.policy.app
        home = app.arm_angles.geometry_reference.copy()
        for t in (0., 1.5, self.settings.terminal_s, 5.):
            shape, rate = app.shape_reference(t)
            np.testing.assert_array_equal(shape, home)
            np.testing.assert_array_equal(rate, [0., 0.])
        app.settings = replace(self.settings, shape_offsets_rad=(.05, -.05))
        end, rate = app.shape_reference(self.settings.terminal_s)
        np.testing.assert_allclose(end - home, [.05, -.05], atol=1.e-15)
        np.testing.assert_array_equal(rate, [0., 0.])
        self.assertGreater(app.shape_reference(1.)[1][0], 0.)
        common = np.linspace(-1., 1., 14)
        self.assertIs(ClosedChainBraking(self.settings).command(
            self.plant, self.plant.data, None, None, None, common, False), common)

    def test_gradual_contact_and_release(self):
        cfg = self.settings
        normal = NormalCompliance(cfg)
        port = SimpleNamespace(target_R=np.eye(3), p_error=np.zeros(3), relative_twist=np.zeros(6))
        start = cfg.terminal_s
        self.assertEqual(normal.update(start, .002, cfg.waiting_gap_m, 0., port, False, 0., None, True)[0],
                         cfg.waiting_gap_m)
        end, _, rate, desired = normal.update(start + cfg.seek_s, .002, cfg.waiting_gap_m, 0.,
                                               port, False, 0., None, True)
        self.assertAlmostEqual(end, 0., places=14)
        self.assertAlmostEqual(rate, 0., places=14)
        self.assertEqual(desired, 0.)
        contact = start + cfg.seek_s + .002
        references = []
        for i in range(80):
            gap, speed, _, wanted = normal.update(contact + .002 * i, .002, 0., 0., port, True, .02, None, True)
            self.assertLessEqual(abs(speed), cfg.normal_speed_m_s)
            self.assertLessEqual(abs(gap), cfg.compliance_m)
            references.append(wanted)
        self.assertEqual(references[0], 0.)
        self.assertGreaterEqual(min(np.diff(references)), -1.e-15)
        self.assertAlmostEqual(references[-1], cfg.preload_N)
        gap_after_loss, speed_after_loss, _, force_after_loss = normal.update(
            contact + .160, .002, 0., 0., port, False, 0., None, True)
        self.assertEqual((gap_after_loss, speed_after_loss), (gap, speed))
        self.assertEqual(force_after_loss, 0.)

    def test_nominal_response_sign_and_corotation_without_truth_inputs(self):
        plant, data = self.plant, self.plant.data
        self.assertIsNot(data, self.truth.data)
        self.assertFalse(any(key.startswith("truth_") for key in self.policy.cfg))
        data.qvel[:] = .01 * np.cos(np.arange(plant.model.nv))
        for i in range(2):
            plant.latch(i)
        mujoco.mj_forward(plant.model, data)
        mass = mass_matrix(plant.model, data)
        velocity, _ = locked_motion(plant, data, mass)
        truth_at_nominal = Truth(plant).observe(data)
        np.testing.assert_allclose(velocity[3:], truth_at_nominal["omega_locked_W"], atol=1.e-14, rtol=0.)
        np.testing.assert_allclose(velocity[:3], truth_at_nominal["P_W"] / truth_at_nominal["mass_kg"]
                                   + np.cross(velocity[3:], data.xipos[plant.target] - truth_at_nominal["center_W"]),
                                   atol=1.e-14, rtol=0.)
        ports = interfaces(plant, data)
        a, w, w0 = nominal_weld_response(plant, data, mass, ports)
        np.testing.assert_allclose(w0, port_loads(plant, data, ports)["wrench_W"].ravel(), atol=1.e-8)
        qacc = data.qacc.copy()
        delta = np.linspace(-.015, .017, 14)
        data.ctrl[:] = delta
        mujoco.mj_forward(plant.model, data)
        np.testing.assert_allclose(w0 + w @ delta, port_loads(plant, data, ports)["wrench_W"].ravel(), atol=1.e-8)
        np.testing.assert_allclose(qacc + a @ delta, data.qacc, atol=1.e-8)


if __name__ == "__main__":
    unittest.main()
