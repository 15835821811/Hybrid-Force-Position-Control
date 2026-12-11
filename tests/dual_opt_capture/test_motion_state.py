import unittest

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix
from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.acceleration_sync import constraint_response
from v6_mujoco.dual_opt_capture.adapter import Step2Adapter
from v6_mujoco.dual_opt_capture.closed_chain_fps import grasp_maps
from v6_mujoco.dual_opt_capture.motion_state import (
    Motion, alignment_motion, point_derivative, point_motion, quintic_state, read_target, transported_motion,
)
from v6_mujoco.dual_opt_capture.plan import Plan


class MotionStateTest(unittest.TestCase):
    def test_transport_and_alignment_against_centered_derivatives(self):
        p, v, a = np.array([[.3, -.1, .2], [.02, .01, -.03], [.04, .05, -.02]])
        w, alpha = np.array([[.3, -.4, .5], [-.2, .1, .3]])
        offset, offset_rate, offset_acc = np.array([[.1, .05, -.08], [0., 0., -.04], [0., 0., .01]])
        R = Rotation.from_euler("xyz", [.2, .1, -.3]).as_matrix()
        home_R = Rotation.from_euler("xyz", [-.2, .1, .25]).as_matrix()
        home_p = np.array([.1, -.2, .05])
        clock = .72

        def exact_pose(t):
            center_R = Rotation.from_rotvec(t*w + .5*t*t*alpha).as_matrix() @ R
            point = p + t*v + .5*t*t*a + center_R @ (offset + t*offset_rate + .5*t*t*offset_acc)
            theta = Rotation.from_matrix(center_R @ home_R.T).as_rotvec()
            s, _, _ = quintic_state(clock + t, 2.)
            return home_p + s * (point - home_p), Rotation.from_rotvec(s * theta).as_matrix() @ home_R

        center = Motion(p, R, np.r_[v, w], np.r_[a, alpha])
        moving = transported_motion(center, offset, local_velocity=offset_rate, local_acceleration=offset_acc)
        ref, _ = alignment_motion(home_p, home_R, moving, np.eye(6), quintic_state(clock, 2.))
        h = .0001
        minus_p, minus_R = exact_pose(-h)
        zero_p, zero_R = exact_pose(0.)
        plus_p, plus_R = exact_pose(h)
        turn_plus = Rotation.from_matrix(plus_R @ zero_R.T).as_rotvec()
        turn_minus = Rotation.from_matrix(minus_R @ zero_R.T).as_rotvec()
        np.testing.assert_allclose(ref.position, zero_p, atol=1e-13, rtol=0.)
        np.testing.assert_allclose(ref.rotation, zero_R, atol=1e-13, rtol=0.)
        numerical_twist = np.r_[plus_p - minus_p, turn_plus - turn_minus] / (2. * h)
        numerical_acceleration = np.r_[plus_p + minus_p - 2. * zero_p, turn_plus + turn_minus] / h**2
        np.testing.assert_allclose(ref.twist, numerical_twist, atol=2.e-8, rtol=0.)
        np.testing.assert_allclose(ref.acceleration, numerical_acceleration, atol=8.e-8, rtol=0.)

    def nominal_plant(self):
        plan = Plan()
        config = physical.case_config("nominal", plan)
        return Step2Adapter(plan, config).truth_plant(physical.SCENE.read_text(encoding="utf-8"))

    def test_nonnominal_case_only_varies_mass_and_inertia(self):
        nominal = physical.case_config("nominal", Plan(), ideal_motion=True)
        changed = physical.case_config("inertia25", Plan(), ideal_motion=True)
        differences = {key for key in nominal if nominal[key] != changed[key]}
        self.assertEqual(differences, {"truth_mass_factor", "truth_inertia_factor"})
        self.assertEqual(changed["truth_mass_factor"], 1.25)
        self.assertEqual(changed["truth_inertia_factor"], [1.25] * 3)

    def test_weighted_grasp_and_internal_projector(self):
        G, right_inverse, internal = grasp_maps(np.array([[.02, .15, -.03], [-.01, -.15, .04]]))
        np.testing.assert_allclose(G @ right_inverse, np.eye(6), atol=1e-12, rtol=0.)
        np.testing.assert_allclose(G @ internal, 0., atol=1e-12, rtol=0.)
        np.testing.assert_allclose(internal @ internal, internal, atol=1e-12, rtol=0.)

    def test_target_site_transport_matches_mujoco_including_centripetal_acceleration(self):
        plant = self.nominal_plant()
        m, d = plant.model, plant.data
        target = read_target(plant)
        for site in plant.goal:
            p, R, J = plant.site(d, site)
            measured = point_motion(m, d, plant.target, p, R, J)
            local = target.center.rotation.T
            computed = transported_motion(target.center, local @ (p - target.center.position), local @ R)
            np.testing.assert_allclose(computed.twist, measured.twist, atol=1.e-12, rtol=0.)
            np.testing.assert_allclose(computed.acceleration, measured.acceleration, atol=1.e-12, rtol=0.)
            self.assertGreater(np.linalg.norm(measured.acceleration[:3]), 1.e-5)

    def test_full_relative_jacobian_derivative(self):
        plant = self.nominal_plant()
        m, d = plant.model, plant.data
        d.qvel[:] += .04 * np.cos(np.arange(m.nv))
        mujoco.mj_forward(m, d)

        def relative_jacobians(simulation):
            return np.array([port.relative_J for port in interfaces(plant, simulation)])

        h = 1.e-6
        shifted = []
        for step in (-h, h):
            probe = mujoco.MjData(m)
            probe.qpos[:] = d.qpos
            mujoco.mj_integratePos(m, probe.qpos, d.qvel, step)
            mujoco.mj_fwdPosition(m, probe)
            shifted.append(relative_jacobians(probe))
        direct = (shifted[1] - shifted[0]) @ d.qvel / (2. * h)
        analytic = []
        for tool, goal in zip(plant.tool, plant.goal):
            derivatives = [point_derivative(m, d, m.site_bodyid[site], d.site_xpos[site]) for site in (tool, goal)]
            analytic.append((derivatives[0] - derivatives[1]) @ d.qvel)
        np.testing.assert_allclose(analytic, direct, atol=3.e-9, rtol=0.)

    def test_acceleration_response_against_private_model_forward(self):
        plant = self.nominal_plant()
        m, d = plant.model, plant.data
        for locked in (0, 1, 2):
            if locked:
                plant.latch(locked - 1)
            d.ctrl[:] = 0.
            mujoco.mj_forward(m, d)
            ports = interfaces(plant, d)
            change, _ = constraint_response(plant, d, mass_matrix(m, d), ports)
            nominal = d.qacc.copy()
            increment = .002 * np.cos(np.arange(m.nu))
            d.ctrl[:] = increment
            mujoco.mj_forward(m, d)
            # Compare torque increments in a model with potentially large weld preload.
            np.testing.assert_allclose(change @ increment, d.qacc - nominal, atol=2.e-7, rtol=0.)


if __name__ == "__main__":
    unittest.main()
