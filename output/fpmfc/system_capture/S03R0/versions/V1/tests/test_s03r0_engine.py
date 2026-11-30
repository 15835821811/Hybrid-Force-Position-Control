"""Small engine-contract tests; synthetic initialization is not a mission run."""
import copy
import unittest

import mujoco
import numpy as np
from numpy.testing import assert_allclose

from v6_mujoco.mission_audit.pipeline import make_plant
from v6_mujoco.mission_audit.physics import Observer, point_jacobian
from v6_mujoco.mission_audit.metrics import window_indices, relative_window

PHYSICS_STEPS = 0


class S03R0EngineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plant, _, _ = make_plant('N209_R04')
        cls.observer = Observer(cls.plant.model)

    def test_positive_mocap_mass_excluded_and_target_included(self):
        m = self.plant.model; o = self.observer
        mocap = np.flatnonzero(m.body_mocapid >= 0)
        self.assertGreater(float(m.body_mass[mocap].sum()), 0)
        self.assertFalse(any(b in o.bodies for b in mocap))
        self.assertIn(o.target, o.bodies)
        self.assertEqual(m.body_mass[o.base], 500)
        self.assertEqual(m.nu, 7)
        self.assertEqual(len(o.bodies), 11)

    def test_observer_does_not_mutate_running_state_or_model(self):
        m = self.plant.model; d = self.plant.data
        state = np.empty(mujoco.mj_stateSize(m,mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(m,d,state,mujoco.mjtState.mjSTATE_INTEGRATION)
        before = {k:getattr(m,k).copy() for k in ['body_mass','body_inertia','geom_contype','geom_conaffinity','eq_data']}
        self.observer.observe(d)
        after=np.empty_like(state);mujoco.mj_getState(m,d,after,mujoco.mjtState.mjSTATE_INTEGRATION)
        assert_allclose(after,state,atol=0,rtol=0)
        for k in before:assert_allclose(getattr(m,k),before[k],atol=0,rtol=0)

    def test_world_site_velocity_matches_engine_and_transport(self):
        m = self.plant.model; d=copy.copy(self.plant.data)
        d.qvel[:]=np.linspace(-.12,.17,m.nv)  # Synthetic t=0 kinematic unit state.
        mujoco.mj_forward(m,d)
        o=self.observer;row=o.observe(d)
        site=o.sites['target_grasp_site']
        engine=np.zeros(6);mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_SITE,site,engine,0)
        assert_allclose(row['twist_G_W'],np.r_[engine[3:],engine[:3]],atol=1e-12,rtol=1e-12)
        self.assertLess(row['target_transport_identity_error'],1e-12)
        self.assertGreater(np.linalg.norm(m.body_ipos[o.target]),0)
        self.assertGreater(np.linalg.norm(row['target_transport_W']),1e-4)

    def test_com_inertial_axes_and_armature_close_engine_energy(self):
        m=self.plant.model;d=copy.copy(self.plant.data)
        d.qvel[:]=np.linspace(-.2,.3,m.nv)
        row=self.observer.observe(d)
        self.assertLess(abs(row['kinetic_engine_body_residual_J']),1e-11)
        self.assertLess(abs(row['decomposition_residual_J']),1e-11)
        self.assertGreater(row['K_armature_J'],0)
        self.assertGreater(row['K_relative_J'],0)
        self.assertGreater(np.min(np.linalg.eigvalsh(row['I_locked_W'])),0)
        self.assertEqual(np.count_nonzero(m.dof_armature),7)

    def test_relative_velocity_matches_finite_difference_of_pose(self):
        m=self.plant.model;d=copy.copy(self.plant.data)
        d.qvel[:]=np.linspace(-.03,.05,m.nv);row=self.observer.observe(d)
        eps=1e-6;poses=[]
        for sign in [-1,1]:
            s=copy.copy(d);mujoco.mj_integratePos(m,s.qpos,s.qvel,sign*eps)
            poses.append(self.observer.observe(s)['T_BT'][:3,3])
        assert_allclose((poses[1]-poses[0])/(2*eps),row['v_rel_B'],atol=3e-9,rtol=1e-7)

    def test_separate_model_and_physical_interface_transforms(self):
        c=self.observer.model_contract(self.plant.data)
        self.assertGreater(np.linalg.norm(c['T_FE_model'][:3,3]),.01)
        self.assertGreater(np.linalg.norm(c['E_model_to_face'][:3,3]),1e-6)
        assert_allclose(c['T_FE_model']@c['E_model_to_face'],c['T_FE_face'],atol=1e-12,rtol=1e-12)

    def test_velocity_energy_projection_tracks_current_not_initial_H(self):
        d=copy.copy(self.plant.data)
        row=self.observer.observe(d)
        different_H=row['H_C_W']+np.array([.1,-.2,.3])
        altered=self.observer.observe(d,H0=different_H)
        assert_allclose(altered['K_locked_J'],row['K_locked_J'],rtol=0,atol=0)
        self.assertGreater(np.linalg.norm(altered['omega_prediction_H0_W']-row['omega_locked_W']),1e-4)
        self.assertLess(abs(altered['decomposition_residual_J']),1e-12)

    def test_observing_between_steps_does_not_change_dynamics(self):
        global PHYSICS_STEPS
        one,_,_=make_plant('S02_E0_C2');two,_,_=make_plant('S02_E0_C2')
        obs=Observer(one.model,collision_audit=False)
        for _ in range(10):
            obs.observe(one.data)
            one.step(np.zeros(7));PHYSICS_STEPS+=1
            two.step(np.zeros(7));PHYSICS_STEPS+=1
        assert_allclose(one.data.qpos,two.data.qpos,atol=0,rtol=0)
        assert_allclose(one.data.qvel,two.data.qvel,atol=0,rtol=0)


class S03R0WindowTests(unittest.TestCase):
    def test_40ms_requires_21_endpoints(self):
        _,complete=window_indices(np.arange(21)*.002,0.,.04)
        self.assertTrue(complete)
        _,complete=window_indices(np.arange(20)*.002,0.,.04)
        self.assertFalse(complete)

    def test_missing_pre_endpoint_or_interior_gap_is_not_complete(self):
        t=np.arange(21)*.002
        self.assertFalse(window_indices(t[1:],0.,.04)[1])
        self.assertFalse(window_indices(np.delete(t,9),0.,.04)[1])

    def test_missing_long_window_is_not_evaluated(self):
        result=relative_window({'time_s':np.arange(21)*.002},20.,60.,long=True)
        self.assertEqual(result['status'],'NOT_EVALUATED')

    def test_repeated_or_reversed_time_rejected(self):
        with self.assertRaises(ValueError):window_indices([0.,0.,.002],0.,.002)
        with self.assertRaises(ValueError):window_indices([.002,0.],0.,.002)


class S03R0FailureClosedTests(unittest.TestCase):
    def test_nan_source_comparison_is_rejected(self):
        from v6_mujoco.mission_audit.pipeline import finite_error
        with self.assertRaises(ValueError):finite_error([float('nan')],[0.])
        with self.assertRaises(ValueError):finite_error([0.,1.],[0.])

    def test_nan_npz_and_bad_time_rejected(self):
        import tempfile
        from pathlib import Path
        from v6_mujoco.mission_audit.pipeline import load_trace
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'bad.npz'
            np.savez(p,time_s=[0.,.002],qpos=[[0.],[np.nan]])
            with self.assertRaises(ValueError):load_trace(p)
            np.savez(p,time_s=[0.,0.],qpos=[[0.],[0.]])
            with self.assertRaises(ValueError):load_trace(p)

    def test_force_work_uses_interval_limits_not_terminal_proposal(self):
        from v6_mujoco.mission_audit.metrics import energy_summary
        a=dict(time_s=np.array([0.,1.,2.]),ctrl_nm=np.zeros((3,7)),joint_dq_rad_s=np.zeros((3,7)),
            actuator_power_W=np.array([1.,100.,999.]),interval_end_actuator_power_W=np.array([1.,100.]),
            passive_power_W=np.zeros(3),constraint_power_W=np.zeros(3),weld_power_W=np.zeros(3),
            K_total_J=np.array([0.,1.,101.]),kinetic_engine_body_residual_J=np.zeros(3),
            decomposition_residual_J=np.zeros(3),K_relative_J=np.zeros(3))
        r=energy_summary(a)
        self.assertEqual(r['actuator_work_J'],101.)
        self.assertEqual(r['balance_residual_J'],0.)

    def test_force_endpoint_matches_same_input_full_observer(self):
        plant,_,_=make_plant('S02_E0_C2');obs=Observer(plant.model,collision_audit=False)
        tau=np.linspace(-.02,.02,7)
        a=obs.observe(plant.data,ctrl=tau);b=obs.dynamics(plant.data,tau)
        for key in ['joint_ddq_rad_s2','actuator_power_W','constraint_power_W','weld_power_W','rho_load','contact_peak_force_N']:
            assert_allclose(a[key],b[key],atol=0,rtol=0)
        self.assertGreater(np.max(abs(a['joint_ddq_rad_s2']-obs.observe(plant.data,ctrl=np.zeros(7))['joint_ddq_rad_s2'])),1e-5)

    def test_capture_needs_pre_event_evidence_and_jump_is_fail(self):
        from v6_mujoco.mission_audit.metrics import capture_summary
        a={'time_s':np.arange(21)*.002}
        for p in ['capture_','face_']:
            for k in ['ep_W','eR_G','ev_W','ew_W']:a[p+k]=np.zeros((21,3))
        self.assertEqual(capture_summary(a,.04)['status'],'NOT_EVALUATED')
        event=dict(time_s=.04,qpos_jump=1e-3,qvel_jump=0.)
        self.assertEqual(capture_summary(a,.04,[event])['status'],'FAIL')

    def test_symmetric_capture_norms_do_not_hide_estimation_error(self):
        from v6_mujoco.mission_audit.pipeline import add_estimates,stack
        plant,_,_=make_plant('S02_E0_C2');obs=Observer(plant.model,collision_audit=False)
        a=stack([obs.observe(plant.data)]);point=np.array([.001,0.,0.])
        a['T_WE'][0,:3,3]=0.;a['T_WG'][0,:3,3]=point
        offset=plant.model.site_pos[obs.sites['target_grasp_site']]
        z=dict(estimated_p=np.array([-point-offset]),estimated_R=np.eye(3)[None],
            estimated_v=np.zeros((1,3)),estimated_w=np.zeros((1,3)),
            estimated_capture_values=np.zeros((1,4)),estimated_capture_margins=np.zeros((1,4)),
            estimate_valid=np.array([True]),measurement_age_s=np.zeros(1),
            estimate_output_time_s=np.zeros(1),time_s=np.zeros(1),phase_code=np.zeros(1))
        add_estimates(a,z,plant.model,obs)
        self.assertAlmostEqual(a['estimated_interface_values'][0,0],np.linalg.norm(point))
        assert_allclose(a['interface_estimation_p_error_W'][0],-2*point,atol=1e-15)

    def test_precontact_force_and_postlatch_pose_gates_are_not_lost(self):
        from v6_mujoco.mission_audit.pipeline import stack
        from v6_mujoco.mission_audit.metrics import safety_summary
        plant,_,_=make_plant('S02_E0_C2');obs=Observer(plant.model)
        a=stack([obs.observe(plant.data)]);a['contact_peak_force_N'][0]=25.;a['rho_load'][0]=.5
        contract=obs.model_contract(plant.data)
        r=safety_summary(a,contract)
        self.assertEqual(r['counts']['prelatch_contact_over20N'],1)
        self.assertEqual(r['checked_safety_subset'],'FAIL')
        a['eq_active'][0]=1;a['capture_ep_W'][0]=[.0006,0,0]
        r=safety_summary(a,contract)
        self.assertEqual(r['counts']['postlatch_interface_position'],1)
        self.assertEqual(r['archived_physical_gates'],'NOT_EVALUATED_FULL_LEGACY_CONTRACT')

    def test_three_state_aggregation_preserves_missing_evidence(self):
        from v6_mujoco.mission_audit.report import aggregate_status
        self.assertEqual(aggregate_status(['PASS','NOT_EVALUATED']),'NOT_EVALUATED')
        self.assertEqual(aggregate_status(['PASS','FAIL']),'FAIL')
