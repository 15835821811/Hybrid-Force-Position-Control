"""Check the symmetric readiness rule and the two active task mappings."""

from types import SimpleNamespace
import unittest

from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.fusion import FusionAdapter, FusionSettings
from v6_mujoco.dual_opt_capture.plan import Plan
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix

import mujoco
import numpy as np


class FusionContract(unittest.TestCase):
    def setUp(self):
        plan = Plan()
        config = physical.case_config("nominal", plan)
        config.update(first_port=None, stagger_s=0.)
        self.adapter = FusionAdapter(plan, config, FusionSettings())
        xml = physical.SCENE.read_text(encoding="utf-8")
        truth = self.adapter.truth_plant(xml)
        self.policy = self.adapter.policy_factory(xml, truth.data.qpos[truth.qj[:7]], None)
        self.plant = self.policy.plant
        self.assertIsNot(self.plant.data, truth.data)
        self.assertFalse(any(key.startswith("truth_") for key in self.policy.cfg))

    def test_common_reference_and_right_only_confirmation(self):
        app, data = self.policy.app, self.plant.data
        for time in (2., 2.7, 3.7):
            self.assertEqual(app.approach_reference(time, 0), app.approach_reference(time, 1))
        ports = [SimpleNamespace(values=lambda: np.zeros(4)) for _ in range(2)]
        loads = dict(contacts=np.ones(2, dtype=bool), normal_N=np.array([0., .05]), rho=np.zeros(2))
        self.policy.capture_margins[:] = 0.
        for tick in range(20):
            data.time = .002 * tick
            self.assertEqual(self.policy.latch_candidates(data, ports, loads), ())
        data.time = .04
        self.assertEqual(self.policy.latch_candidates(data, ports, loads), (1,))
        loads["normal_N"][0] = .05
        for tick in range(21, 42):
            data.time = .002 * tick
            ready = self.policy.latch_candidates(data, ports, loads)
        self.assertEqual(ready, (0, 1))

    def test_affine_twist_and_single_weld_elimination(self):
        plant, app = self.plant, self.policy.app
        data = plant.data
        data.qvel[:] = .03 * np.cos(np.arange(plant.model.nv))
        for locked_port in (None, 1):
            if locked_port is not None:
                plant.latch(locked_port)
            mujoco.mj_forward(plant.model, data)
            ports = interfaces(plant, data)
            G, drift = app.task_velocity_map(data, ports, mass_matrix(plant.model, data))
            expected = np.concatenate([ports[i].relative_twist for i in app.open_ports])
            np.testing.assert_allclose(G @ data.qvel[plant.vj] + drift, expected, rtol=0., atol=1e-14)
            if locked_port is None:
                self.assertEqual(G.shape, (12, 14))
                self.assertGreater(np.linalg.norm(G[:6, 7:]), 1e-3)
                self.assertGreater(np.linalg.norm(G[6:, :7]), 1e-3)
            else:
                self.assertEqual(G.shape, (6, 14))
                np.testing.assert_allclose(app.weld @ app.Q, 0., atol=1e-13)


if __name__ == "__main__":
    unittest.main()
