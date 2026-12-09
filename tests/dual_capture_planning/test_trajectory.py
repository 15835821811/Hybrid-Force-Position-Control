"""Analytic endpoint, continuity and scenario contract checks."""

from dataclasses import asdict, replace
import unittest

import numpy as np

from v6_mujoco.dual_capture_planning.scenarios import Scenario
from v6_mujoco.dual_capture_planning.trajectory import CaptureReference, smooth_basis


class Parameterization(unittest.TestCase):
    def test_basis_is_stationary_to_second_order_at_knots(self):
        self.assertEqual(smooth_basis(0., 2.), (0., 0., 0., 0.))
        self.assertEqual(smooth_basis(2., 2.), (1., 0., 0., 0.))
        h = 1e-5
        for t in (h, 2.-h):
            _, ds, _, db = smooth_basis(t, 2.)
            self.assertLess(abs(ds/h), 1e-3)
            self.assertLess(abs(db/h), 1e-3)

    def test_signed_stagger_and_warped_approach(self):
        r = replace(CaptureReference(), wait_s=.026, stagger_s=.050, progress_warp=.12, lateral_m=.002)
        self.assertAlmostEqual(r.terminal_s(1) - r.terminal_s(0), .050)
        for port in (0, 1):
            points = np.array([r.approach_reference(port, t, .035, .00008)
                               for t in np.linspace(r.alignment_s, r.terminal_s(port), 201)])
            np.testing.assert_allclose(points[[0, -1], 0], [.035, .00008], atol=1e-15)
            np.testing.assert_allclose(points[[0, -1], 1:], 0., atol=1e-15)
            self.assertTrue(np.all(np.diff(points[:, 0]) <= 1e-15))
            self.assertTrue(np.all(points[:, 1] >= 0.))
        self.assertAlmostEqual(r.arm_reference(1, r.terminal_s(1))[0], -.05)

    def test_contact_layout_and_physical_validation_inputs(self):
        with self.assertRaises(ValueError):
            Scenario(inertia_factors=(2., .2, .3))
        delay = Scenario(name="delay10", archive_case="delay10")
        self.assertEqual(Scenario(**{**asdict(delay), "spin_axis_body": []}), delay)
        with self.assertRaises(ValueError):
            Scenario(name="delay10", archive_case="delay10", delay_s=.001)

    def test_out_of_bounds_reference_rejected(self):
        with self.assertRaises(ValueError):
            CaptureReference(stagger_s=.2)
        with self.assertRaises(ValueError):
            CaptureReference(alignment_s=1.86, approach_s=1.44)


if __name__ == "__main__":
    unittest.main()
