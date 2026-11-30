"""Fixed-window evaluations; missing coverage never becomes a passing gate."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation
from .common import CAPTURE_LIMITS, G5


def window_indices(time, start, end, dt=.002):
    t = np.asarray(time)
    if t.ndim != 1 or len(t) == 0 or not np.all(np.isfinite(t)) or end < start:
        raise ValueError('invalid time axis or window')
    if len(t) > 1 and np.any(np.diff(t) <= 0):
        raise ValueError('time must be strictly increasing')
    i = np.flatnonzero((t >= start-1e-9) & (t <= end+1e-9))
    expected = int(round((end-start)/dt))+1
    complete = bool(len(i) == expected and len(i) > 0 and
                    abs(t[i[0]]-start) < 1e-8 and abs(t[i[-1]]-end) < 1e-8 and
                    (len(i) == 1 or np.max(abs(np.diff(t[i])-dt)) < 1e-8))
    return i, complete


def capture_values(a, face=False):
    prefix = 'face_' if face else 'capture_'
    return np.column_stack([np.linalg.norm(a[prefix+k], axis=-1) for k in
                            ['ep_W', 'eR_G', 'ev_W', 'ew_W']])


def capture_summary(a, latch_time, events=None):
    if latch_time is None:
        return dict(status='NOT_EVALUATED', reason='No verified latch event')
    t = a['time_s']; idx, complete = window_indices(t, latch_time-.04, latch_time)
    matching = [e for e in (events or []) if abs(e['time_s']-latch_time)<1e-10]
    pre_event_verified = bool(len(matching)==1 and matching[0]['qpos_jump']==0 and matching[0]['qvel_jump']==0)
    complete = bool(complete and pre_event_verified)
    result = dict(window_s=[latch_time-.04, latch_time], sample_count=len(idx),
                  intervals=max(0, len(idx)-1), coverage_complete=complete,
                  pre_activation_endpoint_verified=pre_event_verified,
                  limits_si=CAPTURE_LIMITS, latch_time_s=latch_time,
                  interpretation='Sampled 21-endpoint confirmation; not a continuous-time interval-bound proof')
    k = int(np.argmin(abs(t-latch_time)))
    for face, label in [(False, 'model_interface'), (True, 'physical_pad_face')]:
        values = capture_values(a, face)
        maxima = np.max(values[idx], axis=0) if len(idx) else None
        pass_each = complete and maxima is not None
        passes = maxima <= CAPTURE_LIMITS if pass_each else np.zeros(4, dtype=bool)
        first_bad = np.flatnonzero(np.any(values[idx] > CAPTURE_LIMITS, axis=1))
        result[label] = dict(status=('PASS' if np.all(passes) else 'FAIL') if complete else 'NOT_EVALUATED',
            max_40ms_si=maxima, at_latch_si=values[k], passed_components=passes,
            strictly_pre_activation_sample_max_si=np.max(values[idx[:-1]], axis=0) if len(idx)>1 else None,
            first_failing_time_s=float(t[idx[first_bad[0]]]) if len(first_bad) else None,
            max_ratio_to_limit=maxima/CAPTURE_LIMITS if maxima is not None else None)
    if pre_event_verified:
        event=matching[0]
        # The array's endpoint has post-activation force semantics but exactly
        # the same pre-activation pose/velocity, verified at this very event.
        for label,field in [('model_interface','capture'),('physical_pad_face','face')]:
            if not np.allclose(event['pre_activation_'+field+'_si'],result[label]['at_latch_si'],atol=1e-12,rtol=0):
                raise RuntimeError('Capture endpoint differs from verified t_latch^-')
    result['truth_at_latch_vectors']={key:a[key][k] for key in
        ['capture_ep_W','capture_eR_G','capture_ev_W','capture_ew_W','face_ep_W','face_eR_G','face_ev_W','face_ew_W']}
    if 'estimated_interface_values' in a:
        result['estimated_at_latch_si'] = a['estimated_interface_values'][k]
        result['gate_norm_discrepancy_at_latch_si'] = a['estimated_interface_values'][k]-capture_values(a)[k]
        result['estimated_at_latch_vectors']={key:a[key][k] for key in
            ['estimated_capture_ep_W','estimated_capture_eR_Ghat','estimated_capture_eR_W',
             'estimated_capture_ev_W','estimated_capture_ew_W']}
        errors=['interface_estimation_p_error_W','interface_estimation_R_error_W',
                'interface_estimation_v_error_W','interface_estimation_w_error_W']
        result['actual_interface_estimation_error_vectors_at_latch_W']={key:a[key][k] for key in errors}
        result['actual_interface_estimation_error_norms_at_latch_si']=[float(np.linalg.norm(a[key][k])) for key in errors]
        result['max_actual_interface_estimation_error_norms_40ms_si']=[float(np.max(np.linalg.norm(a[key][idx],axis=1))) for key in errors] if len(idx) else None
        result['target_geometric_origin_estimation_error_vectors_at_latch_W']={key:a[key][k] for key in
            ['target_body_estimation_p_error_W','target_body_estimation_R_error_W','target_body_estimation_v_error_W','target_body_estimation_w_error_W']}
        result['stored_online_gate_at_latch_si'] = a['stored_gate_values'][k]
        result['stored_online_gate_margins_si'] = a['stored_gate_margins'][k]
        result['estimate_valid_at_latch'] = bool(a['estimate_valid'][k])
        result['estimate_age_at_latch_s'] = float(a['estimate_measurement_age_s'][k])
        result['estimate_output_time_error_at_latch_s'] = float(a['estimate_time_error_s'][k])
        valid = a['estimate_valid'][idx] & (abs(a['estimate_time_error_s'][idx]) < 1e-9)
        result['estimate_window_valid_and_synchronous'] = bool(complete and np.all(valid))
        result['max_abs_gate_norm_discrepancy_40ms_si'] = np.max(abs(a['estimated_interface_values'][idx]-capture_values(a)[idx]),axis=0) if len(idx) else None
    result['status'] = result['model_interface']['status']
    if any(e['qpos_jump']!=0 or e['qvel_jump']!=0 for e in matching):
        result['status']='FAIL'
        result['failure_reason']='Observed same-time state jump; capture confirmation is not admissible'
        result['model_interface']['status']='FAIL';result['physical_pad_face']['status']='FAIL'
    return result


def pose_drift(T):
    p = T[:, :3, 3]
    angles = Rotation.from_matrix(np.einsum('ij,njk->nik', T[0, :3, :3].T, T[:, :3, :3])).magnitude()
    return np.linalg.norm(p-p[0], axis=1), angles


def relative_window(a, start, end, long=False):
    idx, complete = window_indices(a['time_s'], start, end)
    if not complete:
        return dict(status='NOT_EVALUATED', window_s=[start, end], coverage_complete=False,
                    available_end_s=float(a['time_s'][-1]))
    pdrift, Rdrift = pose_drift(a['T_BT'][idx])
    qdrift = np.max(abs(a['joint_q_rad'][idx]-a['joint_q_rad'][idx[0]]), axis=1)
    maxima = dict(relative_linear_m_s=float(np.max(np.linalg.norm(a['v_rel_B'][idx], axis=1))),
        relative_angular_rad_s=float(np.max(np.linalg.norm(a['w_rel_B'][idx],axis=1))),
        naive_velocity_difference_m_s=float(np.max(np.linalg.norm(a['v_naive_B'][idx],axis=1))),
        joint_speed_rad_s=float(np.max(abs(a['joint_dq_rad_s'][idx]))),
        position_drift_m=float(max(pdrift)), rotation_drift_rad=float(max(Rdrift)),
        joint_drift_from_window_start_rad=float(max(qdrift)),
        corotation_base_rad_s=float(np.max(np.linalg.norm(a['corotation_B_residual_W'][idx],axis=1))),
        corotation_target_rad_s=float(np.max(np.linalg.norm(a['corotation_T_residual_W'][idx],axis=1))),
        load_fraction=float(max(a['rho_load'][idx])),
        relative_energy_J=float(max(a['K_relative_J'][idx])))
    suffix = '60' if long else '20'
    checks = dict(relative_linear=maxima['relative_linear_m_s'] <= G5['relative_linear_m_s'],
        relative_angular=maxima['relative_angular_rad_s'] <= G5['relative_angular_rad_s'],
        joint_speed=maxima['joint_speed_rad_s'] <= G5['joint_speed_rad_s'],
        position_drift=maxima['position_drift_m'] <= G5[f'position_drift_{suffix}_m'],
        rotation_drift=maxima['rotation_drift_rad'] <= G5[f'rotation_drift_{suffix}_rad'],
        joint_drift_diagnostic=maxima['joint_drift_from_window_start_rad'] <= G5[f'joint_drift_{suffix}_rad'],
        load=maxima['load_fraction'] <= 1.)
    return dict(status='PASS' if all(checks.values()) else 'FAIL', coverage_complete=True,
        window_s=[start, end], samples=len(idx), maxima=maxima, checks=checks,
        strict_linear_0_1mm_s_passed=maxima['relative_linear_m_s']<=G5['relative_linear_strict_m_s'],
        reference_time_s=float(a['time_s'][idx[0]]), q_reference_rad=a['joint_q_rad'][idx[0]],
        T_BT_reference=a['T_BT'][idx[0]], historical_q_star_latch='NOT_EVALUATED',
        corotation_threshold_qualification='NOT_EVALUATED',
        scope='Fixed-window relative motion diagnostic, not a G5 controller/60s qualification')


def momentum_window(a, end):
    idx, complete = window_indices(a['time_s'], 0., end)
    if not complete:
        return dict(status='NOT_EVALUATED', window_s=[0., end])
    result = dict(status='PASS', window_s=[0., end], samples=len(idx))
    for k, label in [('P_W', 'P'), ('H_C_W', 'H')]:
        delta = a[k][idx]-a[k][0]
        norms = np.linalg.norm(delta,axis=1)
        result[label] = dict(rms_delta=float(np.sqrt(np.mean(norms**2))),
                             max_delta=float(max(norms)), final_delta=float(norms[-1]),
                             vector_final_delta=delta[-1])
    return result


def energy_summary(a):
    t = a['time_s']
    h = np.diff(t)
    tau = a.get('applied_ctrl_nm', a['ctrl_nm'])[:-1]
    # Each interval has its own constant applied torque and pre-next-event
    # endpoint. Do not integrate a terminal proposal or average across a latch.
    def work(key):
        endpoint=a.get('interval_end_'+key,a[key][1:])
        if len(endpoint)!=len(h):raise ValueError('Incomplete interval power coverage')
        return float(np.sum(.5*(a[key][:-1]+endpoint)*h))
    actuator_work = work('actuator_power_W')
    commanded_work = float(np.sum(.5*(a['joint_dq_rad_s'][:-1]+a['joint_dq_rad_s'][1:])*tau*h[:,None]))
    passive = work('passive_power_W')
    constraints = work('constraint_power_W')
    weld = work('weld_power_W')
    delta = float(a['K_total_J'][-1]-a['K_total_J'][0])
    return dict(kinetic_initial_J=float(a['K_total_J'][0]), kinetic_final_J=float(a['K_total_J'][-1]),
        kinetic_change_J=delta, actuator_work_J=actuator_work, applied_command_work_J=commanded_work,
        actual_minus_applied_command_work_J=actuator_work-commanded_work,passive_work_J=passive,
        constraint_work_J=constraints, weld_constraint_work_J=weld,
        balance_residual_J=delta-actuator_work-passive-constraints,
        max_engine_body_energy_error_J=float(max(abs(a['kinetic_engine_body_residual_J']))),
        max_decomposition_error_J=float(max(abs(a['decomposition_residual_J']))),
        minimum_K_relative_J=float(min(a['K_relative_J'])),
        energy_balance_threshold_status='NOT_EVALUATED',
        numerical_work_rule='Actual forces: each constant-input interval start/right and end/left trapezoid; zero-control continuous case uses adjacent samples',
        elastic_potential_status='NOT_EVALUATED',
        elastic_potential_reason='MuJoCo soft constraint work is not a uniquely identified stored elastic potential')


def safety_summary(a, model_contract):
    bounds = np.asarray(model_contract['joint_position_limits_rad'])
    velocities = np.array([2.0944,2.0944,2.4435,2.4435,4.8869,4.8869,4.8869])
    torques = np.array([123,123,64,64,39,39,39])
    counts = dict(joint_position=int(np.count_nonzero(np.any((a['joint_q_rad']<bounds[:,0]-1e-8)|(a['joint_q_rad']>bounds[:,1]+1e-8),axis=1))),
        joint_velocity=int(np.count_nonzero(np.any(abs(a['joint_dq_rad_s'])>velocities+1e-8,axis=1))),
        applied_torque=int(np.count_nonzero(np.any(abs(a.get('applied_ctrl_nm',a['ctrl_nm']))>torques+1e-8,axis=1))),
        actual_actuator_torque=int(np.count_nonzero(np.any(abs(a['actuator_torque_nm'])>torques+1e-8,axis=1))),
        acceleration_4rad_s2=int(np.count_nonzero(np.any(abs(a['joint_ddq_rad_s2'])>4.+1e-8,axis=1))),
        interface_overload=int(np.count_nonzero(a['rho_load']>1)),
        unintended_contact_samples=int(np.count_nonzero(a['unintended_contact_count'])),
        external_force_samples=int(np.count_nonzero(a['external_force_max'])),
        solver_warning_samples=int(np.count_nonzero(np.any(a['solver_warnings']>0,axis=1))))
    if a['collision_margins_m'].shape[1]:
        counts['archived_collision_margin_samples'] = int(np.count_nonzero(np.any(a['collision_margins_m']<-1e-10,axis=1)))
    else:
        counts['archived_collision_margin_samples'] = None
    active=np.any(a['eq_active'],axis=1)
    counts.update(prelatch_contact_over20N=int(np.count_nonzero((~active)&(a['contact_peak_force_N']>20))),
        prelatch_penetration_over2mm=int(np.count_nonzero((~active)&(a['contact_penetration_m']>.002))),
        postlatch_interface_position=int(np.count_nonzero(active&(np.linalg.norm(a['capture_ep_W'],axis=1)>.0005))),
        postlatch_interface_rotation=int(np.count_nonzero(active&(np.linalg.norm(a['capture_eR_G'],axis=1)>np.deg2rad(.1)))),
        linear_momentum_fixed=int(np.count_nonzero(np.linalg.norm(a['P_W']-a['P_W'][0],axis=1)>1e-4)),
        angular_momentum_fixed=int(np.count_nonzero(np.linalg.norm(a['H_C_W']-a['H_C_W'][0],axis=1)>1e-5)))
    max_acc=np.max(abs(a['joint_ddq_rad_s2']),axis=0);max_rho=float(max(a['rho_load']))
    if 'interval_end_rho_load' in a:
        prefix='interval_end_';end_active=np.any(a[prefix+'eq_active'],axis=1)
        counts.update(interval_end_overload=int(np.count_nonzero(a[prefix+'rho_load']>1)),
            interval_end_acceleration_4rad_s2=int(np.count_nonzero(np.any(abs(a[prefix+'joint_ddq_rad_s2'])>4.+1e-8,axis=1))),
            interval_end_actuator_torque=int(np.count_nonzero(np.any(abs(a[prefix+'actuator_torque_nm'])>torques+1e-8,axis=1))),
            interval_end_precontact_over20N=int(np.count_nonzero((~end_active)&(a[prefix+'contact_peak_force_N']>20))),
            interval_end_precontact_penetration=int(np.count_nonzero((~end_active)&(a[prefix+'contact_penetration_m']>.002))),
            interval_end_unintended_contact=int(np.count_nonzero(a[prefix+'unintended_contact_count'])))
        max_acc=np.maximum(max_acc,np.max(abs(a[prefix+'joint_ddq_rad_s2']),axis=0))
        max_rho=max(max_rho,float(max(a[prefix+'rho_load'])))
    physical = {k:v for k,v in counts.items() if 'acceleration' not in k}
    return dict(status='PASS' if all(v==0 for v in counts.values()) else 'FAIL',
        checked_safety_subset='PASS' if all(v==0 for v in physical.values()) else 'FAIL',
        archived_physical_gates='NOT_EVALUATED_FULL_LEGACY_CONTRACT',
        omitted_legacy_recomputations=['solver residual','interface action-reaction reconstruction','Newton-Euler residual'],
        counts=counts, max_abs_joint_acceleration_rad_s2=max_acc,
        max_load_fraction=max_rho,
        sampling='State geometry plus both start/right and end/left force limits of each actual interval; counts are sampled violations, not disjoint events',
        collision_scope='Actual frozen named pairs; not a new uniform 40mm target-geometry contract',
        acceleration_scope='Independent true acceleration; historical acceptance did not enforce this 4rad/s2 gate')


def latch_neighbourhood(a, latch_time, events):
    if latch_time is None:
        return dict(status='NOT_EVALUATED')
    idx, complete = window_indices(a['time_s'], latch_time-.01, latch_time+.01)
    jump=any(e['qpos_jump']!=0 or e['qvel_jump']!=0 for e in events)
    matched=bool(len(events)==1 and abs(events[0]['time_s']-latch_time)<1e-10)
    work=None
    if len(idx)>1:
        starts=idx[:-1];ends=a.get('interval_end_constraint_power_W',a['constraint_power_W'][1:])
        work=float(np.sum(.5*(a['constraint_power_W'][starts]+ends[starts])*np.diff(a['time_s'][idx])))
    return dict(status='FAIL' if jump else ('PASS' if complete and matched else 'NOT_EVALUATED'),
        window_s=[latch_time-.01,latch_time+.01], coverage_complete=complete,
        event_checks=events, samples=len(idx),
        max_sample_delta_P=float(max(np.linalg.norm(np.diff(a['P_W'][idx],axis=0),axis=1))) if len(idx)>1 else None,
        max_sample_delta_H=float(max(np.linalg.norm(np.diff(a['H_C_W'][idx],axis=0),axis=1))) if len(idx)>1 else None,
        max_sample_delta_K_J=float(max(abs(np.diff(a['K_total_J'][idx])))) if len(idx)>1 else None,
        constraint_work_J=work,
        interpretation='Same-time event proves no direct state write in replay; finite-step changes are NOT instantaneous impulses')
