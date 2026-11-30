"""S03R0/G0 analytic audit oracles; no simulator, trace, or artifact inputs.

Positions and linear velocities below refer to body COMs.  Angular velocities
and COM inertia tensors are expressed in world coordinates.  Expected values
are hand-derived, rather than obtained from another decomposition algorithm.
Armature energy belongs to K_relative_J and K_total_J, but not K_body_J.
"""

from __future__ import annotations

import unittest

import numpy as np
from numpy.testing import assert_allclose

from v6_mujoco.mission_audit.physics import (
    body_decomposition,
    relative_motion,
    transport_velocity,
)


class S03R0AnalyticTests(unittest.TestCase):
    def _assert_fields(self, actual: dict, expected: dict) -> None:
        """Check contract keys, exact shapes, and tight numerical agreement."""
        for key, value in expected.items():
            with self.subTest(field=key):
                self.assertIn(key, actual)
                self.assertEqual(np.shape(actual[key]), np.shape(value))
                assert_allclose(
                    actual[key], value, rtol=1.0e-12, atol=1.0e-12,
                    equal_nan=False,
                )

    @staticmethod
    def _asymmetric_pair() -> tuple:
        # M=3, C=(3,-2,5), V_C=(1,0,0), and COM offsets (-1,0,0),(2,0,0).
        return (
            np.array([2.0, 1.0]),
            np.array([[2.0, -2.0, 5.0], [5.0, -2.0, 5.0]]),
            np.array([[1.0, 1.0, 0.0], [1.0, -2.0, 0.0]]),
            np.array([[0.0, 0.0, 1.0], [0.0, 0.0, -2.0]]),
            np.stack([np.diag([1.0, 2.0, 3.0])] * 2),
        )

    @staticmethod
    def _asymmetric_expected() -> dict:
        # H_orbital,z=-6, H_spin,z=-3.  Parallel-axis inertia adds (0,6,6).
        # K_body=9/2+15/2=12; K_locked=(-9)^2/(2*12)=27/8.
        return {
            "mass_kg": 3.0,
            "center_W": [3.0, -2.0, 5.0],
            "P_W": [3.0, 0.0, 0.0],
            "H_C_W": [0.0, 0.0, -9.0],
            "I_locked_W": np.diag([2.0, 10.0, 12.0]),
            "omega_locked_W": [0.0, 0.0, -0.75],
            "K_translation_J": 1.5,
            "K_locked_J": 27.0 / 8.0,
            "K_relative_J": 57.0 / 8.0,
            "K_body_J": 12.0,
            "K_armature_J": 0.0,
            "K_total_J": 12.0,
            "decomposition_residual_J": 0.0,
        }

    @staticmethod
    def _symmetric_pair(velocities: list, omegas: list) -> tuple:
        # Two unit masses at +/-x with COM inertia diag(1,2,3) each.
        # Thus I_locked=diag(2,6,8), including the orbital inertia.
        return (
            np.ones(2),
            np.array([[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]),
            np.array(velocities, dtype=float),
            np.array(omegas, dtype=float),
            np.stack([np.diag([1.0, 2.0, 3.0])] * 2),
        )

    def test_transport_velocity_uses_com_offset_and_omega_cross_r(self) -> None:
        v_com = np.array([1.0, -2.0, 3.0])
        omega = np.array([2.0, -3.0, 4.0])
        offset_com_to_point = np.array([-1.0, 2.0, 3.0])
        # omega x offset=(-17,-10,1), not offset x omega.
        v_point = transport_velocity(v_com, omega, offset_com_to_point)
        self.assertEqual(np.shape(v_point), (3,))
        assert_allclose(v_point, [-16.0, -12.0, 4.0], rtol=1e-12, atol=1e-12)
        assert_allclose(
            transport_velocity(v_point, omega, -offset_com_to_point),
            [1.0, -2.0, 3.0], rtol=1e-12, atol=1e-12,
        )
        assert_allclose(
            transport_velocity(v_com, omega, np.zeros(3)),
            [1.0, -2.0, 3.0], rtol=1e-12, atol=1e-12,
        )

    def test_corotation_has_zero_relative_velocity_but_nonzero_naive(self) -> None:
        rotation_b = np.array([[0.0, -1.0, 0.0],
                               [1.0, 0.0, 0.0],
                               [0.0, 0.0, 1.0]])
        rotation_t = np.array([[0.0, 0.0, 1.0],
                               [1.0, 0.0, 0.0],
                               [0.0, 1.0, 0.0]])
        # r_W=(2,1,-1), omega_W=(0,0,2), so v_T-v_B=(-2,4,0).
        result = relative_motion(
            np.array([3.0, -4.0, 2.0]), rotation_b,
            np.array([1.0, 2.0, 3.0]), np.array([0.0, 0.0, 2.0]),
            np.array([5.0, -3.0, 1.0]), rotation_t,
            np.array([-1.0, 6.0, 3.0]), np.array([0.0, 0.0, 2.0]),
        )
        self._assert_fields(result, {
            "T_BT": [[1.0, 0.0, 0.0, 1.0],
                     [0.0, 0.0, -1.0, -2.0],
                     [0.0, 1.0, 0.0, -1.0],
                     [0.0, 0.0, 0.0, 1.0]],
            "v_rel_B": [0.0, 0.0, 0.0],
            "w_rel_B": [0.0, 0.0, 0.0],
            "v_naive_B": [4.0, 2.0, 0.0],
        })
        self.assertGreater(np.linalg.norm(result["v_naive_B"]), 0.0)

    def test_relative_motion_preserves_linear_angular_argument_order(self) -> None:
        rotation_b = np.array([[0.0, -1.0, 0.0],
                               [1.0, 0.0, 0.0],
                               [0.0, 0.0, 1.0]])
        # Distinct, non-axis-aligned v_B,w_B,v_T,w_T catch v/w swaps.
        # w_B x r=(-5,7,-3), dv=(7,2,-4), dw=(-3,3,4), all in W.
        result = relative_motion(
            np.array([1.0, -2.0, 3.0]), rotation_b,
            np.array([3.0, -2.0, 1.0]), np.array([1.0, 2.0, 3.0]),
            np.array([3.0, -1.0, 2.0]), np.eye(3),
            np.array([10.0, 0.0, -3.0]), np.array([-2.0, 5.0, 7.0]),
        )
        self._assert_fields(result, {
            "T_BT": [[0.0, 1.0, 0.0, 1.0],
                     [-1.0, 0.0, 0.0, -2.0],
                     [0.0, 0.0, 1.0, -1.0],
                     [0.0, 0.0, 0.0, 1.0]],
            "v_rel_B": [-5.0, -12.0, -1.0],
            "w_rel_B": [3.0, 3.0, 4.0],
            "v_naive_B": [2.0, -7.0, -4.0],
        })

    def test_asymmetric_pair_matches_all_analytic_decomposition_fields(self) -> None:
        result = body_decomposition(*self._asymmetric_pair())
        self._assert_fields(result, self._asymmetric_expected())

    def test_galilean_boost_preserves_centroidal_angular_momentum(self) -> None:
        masses, positions, velocities, omegas, inertias = self._asymmetric_pair()
        result = body_decomposition(
            masses, positions, velocities + [4.0, -3.0, 2.0], omegas, inertias,
        )
        expected = self._asymmetric_expected()
        # V_C'=(5,-3,2): K_translation'=3*(25+9+4)/2=57.
        # Boost work is P.u + M|u|^2/2 = 12 + 43.5 = 55.5.
        expected.update({
            "P_W": [15.0, -9.0, 6.0],
            "K_translation_J": 57.0,
            "K_body_J": 67.5,
            "K_total_J": 67.5,
        })
        self._assert_fields(result, expected)

    def test_origin_translation_preserves_centroidal_angular_momentum(self) -> None:
        masses, positions, velocities, omegas, inertias = self._asymmetric_pair()
        result = body_decomposition(
            masses, positions + [13.0, -7.0, 11.0], velocities, omegas, inertias,
        )
        expected = self._asymmetric_expected()
        expected["center_W"] = [16.0, -9.0, 16.0]
        # P is nonzero, so using angular momentum about the world origin fails.
        self._assert_fields(result, expected)

    def test_global_rotation_is_vector_and_tensor_covariant(self) -> None:
        masses, positions, velocities, omegas, inertias = self._asymmetric_pair()
        # Proper rotation with all axes mixed; anisotropic tensors become dense.
        rotation = np.array([[1.0, -2.0, 2.0],
                             [2.0, 2.0, 1.0],
                             [-2.0, 1.0, 2.0]]) / 3.0
        result = body_decomposition(
            masses, positions @ rotation.T, velocities @ rotation.T,
            omegas @ rotation.T,
            np.stack([rotation @ inertia @ rotation.T for inertia in inertias]),
        )
        expected = self._asymmetric_expected()
        expected.update({
            "center_W": [17.0 / 3.0, 7.0 / 3.0, 2.0 / 3.0],
            "P_W": [1.0, 2.0, -2.0],
            "H_C_W": [-6.0, -3.0, -6.0],
            "I_locked_W": [[10.0, -4.0 / 3.0, 8.0 / 3.0],
                           [-4.0 / 3.0, 20.0 / 3.0, 4.0],
                           [8.0 / 3.0, 4.0, 22.0 / 3.0]],
            "omega_locked_W": [-0.5, -0.25, -0.5],
        })
        self._assert_fields(result, expected)

    def test_nonzero_linear_momentum_does_not_imply_relative_motion(self) -> None:
        masses, positions, _, omegas, inertias = self._asymmetric_pair()
        velocities = np.array([[2.0, -1.0, 3.0], [2.0, -1.0, 3.0]])
        result = body_decomposition(
            masses, positions, velocities, np.zeros_like(omegas), inertias,
        )
        expected = self._asymmetric_expected()
        expected.update({
            "P_W": [6.0, -3.0, 9.0],
            "H_C_W": [0.0, 0.0, 0.0],
            "omega_locked_W": [0.0, 0.0, 0.0],
            "K_translation_J": 21.0,
            "K_locked_J": 0.0,
            "K_relative_J": 0.0,
            "K_body_J": 21.0,
            "K_total_J": 21.0,
        })
        self._assert_fields(result, expected)
        self.assertGreater(np.linalg.norm(result["P_W"]), 0.0)

    def test_radial_motion_has_positive_internal_energy_and_spd_locked_inertia(self) -> None:
        result = body_decomposition(*self._symmetric_pair(
            [[-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
        ))
        # Equal/opposite radial velocities have neither P nor H_C, but K=4.
        self._assert_fields(result, {
            "mass_kg": 2.0,
            "center_W": [0.0, 0.0, 0.0],
            "P_W": [0.0, 0.0, 0.0],
            "H_C_W": [0.0, 0.0, 0.0],
            "I_locked_W": np.diag([2.0, 6.0, 8.0]),
            "omega_locked_W": [0.0, 0.0, 0.0],
            "K_translation_J": 0.0,
            "K_locked_J": 0.0,
            "K_relative_J": 4.0,
            "K_body_J": 4.0,
            "K_armature_J": 0.0,
            "K_total_J": 4.0,
            "decomposition_residual_J": 0.0,
        })
        eigenvalues = np.linalg.eigvalsh(result["I_locked_W"])
        assert_allclose(eigenvalues, [2.0, 6.0, 8.0], rtol=1e-12, atol=1e-12)
        self.assertTrue(np.all(eigenvalues > 0.0))
        self.assertGreater(result["K_relative_J"], 0.0)

    def test_two_body_rigid_rotation_is_entirely_locked(self) -> None:
        result = body_decomposition(*self._symmetric_pair(
            [[0.0, -2.0, 0.0], [0.0, 2.0, 0.0]],
            [[0.0, 0.0, 2.0], [0.0, 0.0, 2.0]],
        ))
        # omega=2*z: orbital K=4 and spin K=12; H_C,z=4+12=16.
        # Nonzero angular momentum is compatible with zero relative energy.
        self._assert_fields(result, {
            "mass_kg": 2.0,
            "center_W": [0.0, 0.0, 0.0],
            "P_W": [0.0, 0.0, 0.0],
            "H_C_W": [0.0, 0.0, 16.0],
            "I_locked_W": np.diag([2.0, 6.0, 8.0]),
            "omega_locked_W": [0.0, 0.0, 2.0],
            "K_translation_J": 0.0,
            "K_locked_J": 16.0,
            "K_relative_J": 0.0,
            "K_body_J": 16.0,
            "K_armature_J": 0.0,
            "K_total_J": 16.0,
            "decomposition_residual_J": 0.0,
        })

    def test_two_free_spinning_bodies_include_parallel_axis_locked_inertia(self) -> None:
        result = body_decomposition(*self._symmetric_pair(
            [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            [[0.0, 0.0, 2.0], [0.0, 0.0, 2.0]],
        ))
        # Centers are stationary: equal spins do NOT constitute rigid rotation.
        # H_C,z=12; omega_locked,z=12/8; K_locked=12^2/(2*8)=9.
        self._assert_fields(result, {
            "mass_kg": 2.0,
            "center_W": [0.0, 0.0, 0.0],
            "P_W": [0.0, 0.0, 0.0],
            "H_C_W": [0.0, 0.0, 12.0],
            "I_locked_W": np.diag([2.0, 6.0, 8.0]),
            "omega_locked_W": [0.0, 0.0, 1.5],
            "K_translation_J": 0.0,
            "K_locked_J": 9.0,
            "K_relative_J": 3.0,
            "K_body_J": 12.0,
            "K_armature_J": 0.0,
            "K_total_J": 12.0,
            "decomposition_residual_J": 0.0,
        })

    def test_counterspinning_bodies_include_armature_in_relative_energy(self) -> None:
        # Opposed spins cancel H_C, not their positive rotational energies.
        # Armature belongs to internal energy, not a fictitious body inertia.
        for armature in (0.0, 1.75):
            with self.subTest(armature_energy=armature):
                result = body_decomposition(
                    *self._symmetric_pair(
                        [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                        [[0.0, 0.0, 2.0], [0.0, 0.0, -2.0]],
                    ),
                    armature_energy=armature,
                )
                self._assert_fields(result, {
                    "mass_kg": 2.0,
                    "center_W": [0.0, 0.0, 0.0],
                    "P_W": [0.0, 0.0, 0.0],
                    "H_C_W": [0.0, 0.0, 0.0],
                    "I_locked_W": np.diag([2.0, 6.0, 8.0]),
                    "omega_locked_W": [0.0, 0.0, 0.0],
                    "K_translation_J": 0.0,
                    "K_locked_J": 0.0,
                    "K_relative_J": 12.0 + armature,
                    "K_body_J": 12.0,
                    "K_armature_J": armature,
                    "K_total_J": 12.0 + armature,
                    "decomposition_residual_J": 0.0,
                })


if __name__ == "__main__":
    unittest.main()
