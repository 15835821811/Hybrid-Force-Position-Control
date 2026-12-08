"""Fast checks plus readback of the physical P0/P1 regression evidence."""
import math
from pathlib import Path
import unittest

from v6_mujoco.dual_opt_capture.run import CONFIG, DEFAULT_STUDY, receipt
from v6_mujoco.dual_opt_capture import evaluate as e
from v6_mujoco.dual_opt_capture.plan import Plan, wrap_angle


class PlanContract(unittest.TestCase):
    def test_polynomial_endpoints_midpoint_and_derivative(self):
        p = Plan(left_shape_coefficients=(.15, .15), right_shape_coefficients=(-.02, .04))
        for i, end in enumerate(map(p.duration, range(2))):
            self.assertEqual(p.reference(i, 0.), (0., 0.))
            self.assertEqual(p.reference(i, end), (p.coefficients[i][1], 0.))
            self.assertEqual(p.reference(i, end + 1.), p.reference(i, end))
            t, dt = .37 * end, 1e-5
            numerical = (p.reference(i, t + dt)[0] - p.reference(i, t - dt)[0]) / (2*dt)
            self.assertAlmostEqual(numerical, p.reference(i, t)[1], places=8)
        self.assertAlmostEqual(p.reference(0, p.duration(0) / 2)[0], .225)
        self.assertEqual(Plan(mode_order="RIGHT_FIRST").first_port, 1)
        self.assertGreater(p.duration(1), p.duration(0))

    def test_wrap_at_pi_and_invalid_physical_inputs(self):
        self.assertAlmostEqual(wrap_angle(-math.pi + .01 - (math.pi - .01)), .02)
        self.assertAlmostEqual(wrap_angle(math.pi - .01 - (-math.pi + .01)), -.02)
        for update in (dict(mode_order="SIMULTANEOUS"), dict(approach_duration_s=0.),
                       dict(alignment_s=1.), dict(left_shape_coefficients=(float("nan"), 0.)),
                       dict(right_shape_coefficients=(0., .301)), dict(postcapture_policy_id="new-gains"),
                       dict(contact_reference_parameters=(.001,))):
            with self.subTest(update=update), self.assertRaises(ValueError):
                Plan(**update)

    def test_b0_uses_exact_legacy_controller_and_truth_stays_separate(self):
        plan = Plan()
        adapter = e.Step2Adapter(plan, e.case_config("nominal", plan))
        xml = e.SCENE.read_text(encoding="utf-8")
        physical = adapter.truth_plant(xml)
        policy = adapter.policy_factory(xml, physical.data.qpos[physical.qj[:7]], None)
        self.assertEqual(type(policy.app).__name__, "HomeIntervention")
        self.assertFalse(set(policy.cfg) & {"sensors", "target_linear_velocity_W_m_s", "target_omega_body_rad_s"})
        self.assertFalse(any(key.startswith("truth_") for key in policy.cfg))
        self.assertIsNot(policy.plant.model, physical.model)
        self.assertIsNot(policy.plant.data, physical.data)
        e.np.testing.assert_array_equal(policy.plant.data.qvel[policy.plant.tv], e.np.zeros(6))
        self.assertGreater(e.np.linalg.norm(physical.data.qvel[physical.tv]), 0.)


class PhysicalReadback(unittest.TestCase):
    @unittest.skipUnless((DEFAULT_STUDY / "controls_frozen.json").exists(), "Requires P0 study")
    def test_frozen_scene_and_zero_increment_regression(self):
        current = e.scene_contract()
        archive = e.load_json(CONFIG / "scene_contract.json")
        self.assertEqual(e.digest(current), e.digest(archive))
        contract = e.load_json(DEFAULT_STUDY / "controls_frozen.json")
        for key, error in contract["trajectory_error"].items():
            self.assertLessEqual(error, 2e-10 if key.endswith("_short_vs_full") else 2e-8)
        b0 = receipt(DEFAULT_STUDY / "results/B0_full.json")
        self.assertTrue(b0["qualification"]["qualified_relative"])
        self.assertTrue(all(port["confirmation_positive"] and port["confirmation_samples"] == 21
                            for port in b0["events"]))

    @unittest.skipUnless((DEFAULT_STUDY / "ranges_frozen.json").exists(), "Requires P1 study")
    def test_both_arms_and_single_lock_residuals(self):
        data = e.load_json(DEFAULT_STUDY / "ranges_frozen.json")
        self.assertEqual(len(data["probe_trials"]), 8)
        for k in range(4):
            self.assertGreater(max(r["actual_delta_peak_rad"][k//2] for r in data["probe_trials"][2*k:2*k+2]), 1e-5)
        self.assertTrue(any("M1" in trial["shape"] for trial in data["probe_trials"]))
        for trial in data["probe_trials"]:
            for mode in trial["shape"].values():
                self.assertLess(mode["peak_scaled_task_error_m_s"], 2e-12)
                self.assertLess(mode["peak_weld_twist_residual_si"], 2e-12)
        check = e.load_json(DEFAULT_STUDY / "parallel_check.json")
        self.assertEqual(check["status"], "PASS")

    @unittest.skipUnless((DEFAULT_STUDY / "batches/s01_b01_summary.json").exists(), "Requires P2 study")
    def test_matched_slots_and_distinct_method_designs(self):
        from collections import Counter

        folder = DEFAULT_STUDY / "batches"
        for mapping in sorted(folder.glob("s01_b*_manifest.json")):
            source = e.load_json(mapping)
            self.assertEqual(len({job["id"] for job in source["jobs"]}), 72)
            self.assertEqual({job["sensor_seed"] for job in source["jobs"]}, {61813})
            for method in ("B1", "B2", "B3"):
                plans = [Plan(**job["plan"]) for job in source["jobs"] if job["method"] == method]
                expected = {"LEFT_FIRST": 24} if method == "B2" else {"LEFT_FIRST": 12, "RIGHT_FIRST": 12}
                self.assertEqual(Counter(plan.mode_order for plan in plans), expected)
                if method == "B1":
                    self.assertTrue(all(plan.vector[2:] == (0., 0., 0., 0.) for plan in plans))
                if method == "B2":
                    self.assertTrue(all(plan.vector[:2] == Plan().vector[:2] for plan in plans))


if __name__ == "__main__":
    unittest.main()
