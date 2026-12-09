"""Numerical consistency checks for the independent impact calculation."""

import unittest

import numpy as np

from v6_mujoco.dual_capture_planning.impact_dynamics import constrained_inverse_mass, normal_impact


class ImpactProjection(unittest.TestCase):
    def test_mass_projection_is_tangent_and_works_with_dependent_rows(self):
        mass = np.array([[3., .7, 0.], [.7, 2., .2], [0., .2, 1.]])
        rows = np.array([[1., 1., 0.], [2., 2., 0.]])
        projected = constrained_inverse_mass(mass, rows)
        np.testing.assert_allclose(rows @ projected, 0., atol=1e-13)
        np.testing.assert_allclose(projected @ mass @ projected, projected, atol=1e-13)
        self.assertEqual(np.linalg.matrix_rank(projected), 2)

    def test_coupled_contacts_and_restitution(self):
        inverse = np.array([[1., .3], [.3, 1.]])
        normal = np.eye(2)
        speed = np.array([-.4, -.5])
        result = normal_impact(inverse, normal, speed, .1)
        self.assertTrue(np.all(result.impulse_Ns > 0.))
        np.testing.assert_allclose(result.separating_after_m_s, -.1 * speed, atol=1e-12)

    def test_opening_interface_is_not_forced_into_contact(self):
        result = normal_impact(np.eye(2), np.eye(2), np.array([-.2, .3]))
        np.testing.assert_allclose(result.impulse_Ns, [.2, 0.])
        np.testing.assert_allclose(result.separating_after_m_s, [0., .3])


if __name__ == "__main__":
    unittest.main()
