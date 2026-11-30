"""Historical torque/event replay and zero-control numerical calibration only."""
from __future__ import annotations

import copy
import gzip
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .common import (PROJECT, OUT, RUNS, Operation, read_json, save_new, sha,
                     verify_inputs, verify_implementation, digest_map)
from .physics import Observer
from .metrics import (capture_summary, relative_window, momentum_window,
                      energy_summary, safety_summary, latch_neighbourhood)

ESTIMATE_KEYS = ['estimated_p','estimated_R','estimated_v','estimated_w','estimate_valid',
                 'estimated_capture_values','estimated_capture_margins','measurement_age_s',
                 'estimate_output_time_s']
SOURCE_KEYS = ['time_s','qpos','qvel','ctrl_nm','eq_active','interface_geom_masks',
               'integration_state','qfrc_applied','xfrc_applied','phase_code']+ESTIMATE_KEYS


def load_trace(path, keys=None):
    with np.load(path, allow_pickle=False) as z:
        result = {k:z[k] for k in (z.files if keys is None else keys)}
    for k,a in result.items():
        if not np.issubdtype(a.dtype,np.number) and a.dtype != np.bool_:
            raise ValueError('Non-numeric audit array: '+k)
        if not np.all(np.isfinite(a)):
            raise ValueError('Nonfinite source array: '+k)
    if 'time_s' in result:
        t=result['time_s']
        if t.ndim!=1 or len(t)<2 or np.any(np.diff(t)<=0):
            raise ValueError('Invalid strictly increasing source time')
        for k,a in result.items():
            if k!='initial_integration_state' and not k.startswith('interval_end_') and a.ndim>0 and len(a)!=len(t):
                raise ValueError('Source array length mismatch: '+k)
    return result


def finite_error(a,b):
    a,b=np.asarray(a,dtype=float),np.asarray(b,dtype=float)
    if a.shape!=b.shape or not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):
        raise ValueError('Invalid/nonfinite source comparison')
    return float(np.max(abs(a-b)))


def save_arrays(path, arrays):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with Path(path).open('xb') as f:
        np.savez_compressed(f, **arrays)


def stack(rows):
    return {k:np.asarray([r[k] for r in rows]) for k in rows[0]}


def make_plant(name):
    from v6_mujoco.adaptive_capture.plant import Plant, TruthConfig
    cfg = read_json(PROJECT/RUNS[name]/'config.json')
    plant = Plant(TruthConfig(**cfg['truth_evaluation_only']), cfg['dt'], cfg['mission']['solver_tolerance'])
    identities = cfg.get('source_identity', cfg['identity'])
    used, mismatches = {}, {}
    # Verify every physical asset/config and every imported legacy project module
    # that the historical implementation recorded. No historical controller runs.
    for rel, h in identities.items():
        if rel.startswith(('models/', 'assets/', 'configs/')):
            used[rel] = sha(PROJECT/rel)
            if used[rel] != h:
                mismatches[rel] = dict(expected=h, actual=used[rel])
    for module in list(sys.modules.values()):
        file = getattr(module, '__file__', None)
        if not file:
            continue
        p = Path(file).resolve()
        if not p.is_relative_to(PROJECT):
            continue
        rel = p.relative_to(PROJECT).as_posix()
        if rel.startswith('v6_mujoco/') and not rel.startswith('v6_mujoco/mission_audit/') and p.suffix == '.py':
            used[rel] = sha(p)
            if rel in identities and used[rel] != identities[rel]:
                mismatches[rel] = dict(expected=identities[rel], actual=used[rel])
    if mismatches:
        raise RuntimeError('Imported historical dependency mismatch: '+json.dumps(mismatches))
    m, d = plant.model, plant.data
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, int(i)) for i in m.actuator_trnid[:,0]]
    if names != [f'joint{i}' for i in range(1,8)] or m.nu != 7 or np.any(m.opt.gravity):
        raise RuntimeError('Actuator/zero-gravity boundary mismatch')
    for name_free in ['base_free_joint','target_free_joint']:
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name_free)
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
            raise RuntimeError('Frozen free-body boundary changed')
    return plant, cfg, dict(verified_used_legacy_files=used, composite_sha256=digest_map(used),
        entire_historical_tree_identical=False, scope='Physical dependencies verified; offline wrappers may differ and are not executed')


def applied_history(name, z):
    """Resolve actually applied inputs, respecting the two archival log clocks."""
    source = PROJECT/RUNS[name]
    n = len(z['time_s'])
    if np.any(z['qfrc_applied']) or np.any(z['xfrc_applied']):
        raise RuntimeError('Historical trace contains external generalized/body forces')
    if name == 'S02_E0_C2':
        raw = source/'raw'; index = read_json(raw/'index.json')
        applied, latch, times = [], [], []
        sequence = 0; pending = None; max_error = 0.; proposals = 0
        for block in index['blocks']:
            path = (raw/block['file']).resolve()
            if not path.is_relative_to(raw.resolve()) or sha(path) != block['sha256']:
                raise RuntimeError('Raw block path/hash mismatch')
            count = 0
            with gzip.open(path, 'rt', encoding='utf-8') as f:
                for line in f:
                    row = json.loads(line); count += 1
                    if row['sequence'] != sequence:
                        raise RuntimeError('Non-contiguous original journal')
                    sequence += 1
                    if row['kind'] == 'input_applied':
                        if pending is not None:
                            raise RuntimeError('Input without completion')
                        pending = row
                    elif row['kind'] == 'step_completed':
                        if pending is None or pending['step'] != row['step']:
                            raise RuntimeError('Unmatched integration completion')
                        applied.append(pending['tau']); latch.append(pending['latch']); times.append(pending['time'])
                        j = len(applied)
                        for key in ['qpos','qvel']:
                            max_error = max(max_error, finite_error(row['observation'][key],z[key][j]))
                        if abs(row['time']-z['time_s'][j]) > 1e-10:
                            raise RuntimeError('Raw/NPZ time mismatch')
                        pending = None
                    elif row['kind'] == 'proposal':
                        j = int(round(row['time']/.002)); proposals += 1
                        for key in ['qpos','qvel']+ESTIMATE_KEYS:
                            max_error = max(max_error, finite_error(row['observation'][key],z[key][j]))
            if count != block['records'] or block['last'] != sequence-1:
                raise RuntimeError('Raw block length mismatch')
        if sequence != index['committed_records'] or len(applied) != n-1 or max_error > 1e-12:
            raise RuntimeError('Raw/NPZ evidence inconsistency')
        if not np.all(np.isfinite(applied)) or finite_error(times,z['time_s'][:-1])>1e-10:
            raise ValueError('Nonfinite or mis-timed raw applied inputs')
        return np.asarray(applied), np.asarray(latch, bool), dict(
            source='checksum-verified raw input_applied / step_completed pairs',
            event_timing='after same-time observation, immediately before step',
            raw_records=sequence, raw_proposals=proposals, raw_trace_max_error=max_error,
            input_times_s=np.asarray(times), latch_times_s=[t for t,l in zip(times,latch) if l],
            raw_index_sha256=sha(raw/'index.json'), terminal_unapplied_proposal_excluded=True)
    packets = source/'packets.jsonl.gz'
    torques, latch, times = [], [], []
    with gzip.open(packets, 'rt', encoding='utf-8') as f:
        for line in f:
            row = json.loads(line)
            torques.append(row['torque']); latch.append(row['latch']); times.append(row['packet']['time'])
    torques = np.asarray(torques)
    if len(times)!=n or finite_error(times,z['time_s'])>1e-10 or finite_error(torques,z['ctrl_nm'])>1e-12:
        raise RuntimeError('N209 packet/NPZ input mismatch')
    events = read_json(source/'events.json')
    times_from_events = [e['time'] for e in events if e['state']=='LATCH_REQUEST']
    latch_times = [t for t,l in zip(times,latch) if l]
    if times_from_events != latch_times or not all(e['true_capture'] for e in events if e['state']=='LATCH_REQUEST'):
        raise RuntimeError('N209 original latch-event mismatch')
    return torques[:-1], np.asarray(latch, bool), dict(
        source='original packets and events cross-checked with 500Hz NPZ',
        event_timing='before same-time observation, before step',
        packets_sha256=sha(packets), input_times_s=np.asarray(times[:-1]),
        latch_times_s=latch_times, terminal_unapplied_proposal_excluded=True)


def event_check(plant, observer, ctrl=None):
    q, v = plant.data.qpos.copy(), plant.data.qvel.copy()
    before = observer.observe(plant.data, ctrl=ctrl)
    plant.latch()
    after = observer.observe(plant.data, ctrl=ctrl)
    return dict(time_s=float(plant.data.time), qpos_jump=float(np.max(abs(plant.data.qpos-q))),
        qvel_jump=float(np.max(abs(plant.data.qvel-v))),
        same_time_P_delta=float(np.linalg.norm(after['P_W']-before['P_W'])),
        same_time_H_delta=float(np.linalg.norm(after['H_C_W']-before['H_C_W'])),
        same_time_K_delta_J=float(after['K_total_J']-before['K_total_J']),
        pre_activation_capture_si=[float(np.linalg.norm(before[k])) for k in
            ['capture_ep_W','capture_eR_G','capture_ev_W','capture_ew_W']],
        post_activation_capture_si=[float(np.linalg.norm(after[k])) for k in
            ['capture_ep_W','capture_eR_G','capture_ev_W','capture_ew_W']],
        pre_activation_face_si=[float(np.linalg.norm(before[k])) for k in
            ['face_ep_W','face_eR_G','face_ev_W','face_ew_W']],
        post_activation_face_si=[float(np.linalg.norm(after[k])) for k in
            ['face_ep_W','face_eR_G','face_ev_W','face_ew_W']],
        post_activation_constraint_power_W=after['constraint_power_W'],
        post_activation_load_fraction=after['rho_load'],
        same_time_state_semantics='Kinematic t_latch^- and t_latch^+ identical; forces need not be',
        original_event_source_required=True)


def add_estimates(a, z, m, observer):
    # Archived estimates refer to target BODY/GEOMETRIC origin, not true COM.
    g = observer.sites['target_grasp_site']
    offset = m.site_pos[g]
    Rlocal = Rotation.from_quat(np.roll(m.site_quat[g], -1)).as_matrix()
    p_hat = z['estimated_p'] + np.einsum('nij,j->ni', z['estimated_R'], offset)
    R_hat = np.einsum('nij,jk->nik', z['estimated_R'], Rlocal)
    v_hat = z['estimated_v'] + np.cross(z['estimated_w'], p_hat-z['estimated_p'])
    rotations = np.einsum('nji,njk->nik', R_hat, a['T_WE'][:,:3,:3])
    a['estimated_capture_ep_W'] = a['T_WE'][:,:3,3]-p_hat
    a['estimated_capture_eR_Ghat'] = Rotation.from_matrix(rotations).as_rotvec()
    a['estimated_capture_eR_W'] = np.einsum('nij,nj->ni', R_hat, a['estimated_capture_eR_Ghat'])
    a['capture_eR_W'] = np.einsum('nij,nj->ni', a['T_WG'][:,:3,:3], a['capture_eR_G'])
    a['estimated_capture_ev_W'] = a['twist_E_W'][:,:3]-v_hat
    a['estimated_capture_ew_W'] = a['twist_E_W'][:,3:]-z['estimated_w']
    a['estimated_interface_values'] = np.column_stack([
        np.linalg.norm(a['estimated_capture_ep_W'],axis=1), np.linalg.norm(a['estimated_capture_eR_W'],axis=1),
        np.linalg.norm(a['estimated_capture_ev_W'],axis=1), np.linalg.norm(a['estimated_capture_ew_W'],axis=1)])
    a['estimated_G_position_W'] = p_hat
    a['estimated_G_rotation_W'] = R_hat
    a['estimated_G_velocity_W'] = v_hat
    a['estimated_target_body_position_W'] = z['estimated_p']
    a['estimated_target_body_rotation_W'] = z['estimated_R']
    a['estimated_target_body_velocity_W'] = z['estimated_v']
    a['estimated_target_omega_W'] = z['estimated_w']
    a['interface_estimation_p_error_W'] = p_hat-a['T_WG'][:,:3,3]
    a['interface_estimation_R_error_W'] = Rotation.from_matrix(np.einsum(
        'nij,nkj->nik',R_hat,a['T_WG'][:,:3,:3])).as_rotvec()
    a['interface_estimation_v_error_W'] = v_hat-a['twist_G_W'][:,:3]
    a['interface_estimation_w_error_W'] = z['estimated_w']-a['twist_G_W'][:,3:]
    a['target_body_estimation_p_error_W'] = z['estimated_p']-a['T_Wtarget_body'][:,:3,3]
    a['target_body_estimation_R_error_W'] = Rotation.from_matrix(np.einsum(
        'nij,nkj->nik',z['estimated_R'],a['T_Wtarget_body'][:,:3,:3])).as_rotvec()
    a['target_body_estimation_v_error_W'] = z['estimated_v']-a['twist_target_body_W'][:,:3]
    a['target_body_estimation_w_error_W'] = z['estimated_w']-a['twist_target_body_W'][:,3:]
    a['stored_gate_values'] = z['estimated_capture_values']
    a['stored_gate_margins'] = z['estimated_capture_margins']
    a['estimate_valid'] = z['estimate_valid']
    a['estimate_measurement_age_s'] = z['measurement_age_s']
    a['estimate_time_error_s'] = z['estimate_output_time_s']-z['time_s']
    a['historical_phase_code'] = z['phase_code']


def audit_history(name):
    verify_implementation(); verify_inputs(name)
    source = PROJECT/RUNS[name]; output = OUT/'runs'/name
    z = load_trace(source/'trace.npz', SOURCE_KEYS)
    with Operation('audit_'+name, len(z['time_s'])-1) as operation:
        plant, cfg, identity = make_plant(name)
        observer = Observer(plant.model)
        contract = observer.model_contract(plant.data)
        inputs, latch, provenance = applied_history(name, z)
        events = []; rows = []; interval_ends = []; H0 = None; qerr = verr = terr = 0.
        masks_ok = True
        output.mkdir(parents=True, exist_ok=False)
        save_new(output/'source_identity.json', dict(config_sha256=sha(source/'config.json'),
            trace_sha256=sha(source/'trace.npz'), historical_source_key=cfg.get('source_key'),
            physical_dependencies=identity, observer_identity=verify_implementation()['composite_sha256']))
        save_new(output/'model_contract.json', contract)
        save_new(output/'input_provenance.json', provenance)
        try:
            for i, t in enumerate(z['time_s']):
                tau_interval = inputs[i] if i < len(inputs) else inputs[-1]
                if name != 'S02_E0_C2' and latch[i]:
                    events.append(event_check(plant,observer,ctrl=tau_interval))
                qerr = max(qerr,float(np.max(abs(plant.data.qpos-z['qpos'][i]))))
                verr = max(verr,float(np.max(abs(plant.data.qvel-z['qvel'][i]))))
                terr = max(terr,abs(float(plant.data.time)-float(t)))
                masks = np.array([plant.model.geom_contype[[observer.pad,observer.plate]],
                                  plant.model.geom_conaffinity[[observer.pad,observer.plate]]])
                masks_ok &= bool(np.array_equal(masks,z['interface_geom_masks'][i]) and
                                 np.array_equal(plant.data.eq_active,z['eq_active'][i]))
                if qerr>=1e-10 or verr>=1e-9 or terr>=1e-10 or not masks_ok:
                    raise RuntimeError(f'Independent replay mismatch at {i}: {qerr}, {verr}, {terr}, masks={masks_ok}')
                # Source mask validation above uses its original before/after
                # event clock. Audit force rows below use the actual outgoing
                # input and post-event right limit, never a terminal proposal.
                if name == 'S02_E0_C2' and i < len(inputs) and latch[i]:
                    events.append(event_check(plant,observer,ctrl=tau_interval))
                row = observer.observe(plant.data,H0,ctrl=tau_interval)
                row['archived_ctrl_nm'] = z['ctrl_nm'][i].copy()
                row['archived_eq_active'] = z['eq_active'][i].copy()
                row['archived_pad_masks'] = z['interface_geom_masks'][i].copy()
                if H0 is None:
                    H0 = row['H_C_W'].copy()
                rows.append(row)
                if i+1<len(z['time_s']):
                    plant.step(inputs[i]); operation.tick()
                    # End force limit at the same input/masks as the executed
                    # interval, before any next control update/latch event.
                    interval_ends.append(observer.dynamics(plant.data,inputs[i]))
                if i%2500==0:
                    print(dict(run=name, t=round(float(t),3), replay_qpos_max=qerr),flush=True)
            plant.assert_frozen()
            a = stack(rows)
            a['applied_ctrl_nm'] = np.vstack((inputs, inputs[-1]))
            for key,value in stack(interval_ends).items():
                a['interval_end_'+key] = value
            add_estimates(a,z,plant.model,observer)
            event_times = provenance['latch_times_s']
            if len(event_times)!=1:
                raise RuntimeError('Exactly one original latch required for baseline audit')
            time_latch = float(event_times[0])
            if abs(read_json(source/'metrics.json')['latch_time_s']-time_latch)>1e-9:
                raise RuntimeError('Original event/summary clock disagreement')
            replay = dict(status='PASS', passed=True, qpos_max_error=qerr,qvel_max_error=verr,
                time_max_error_s=terr,masks_and_equalities_match=masks_ok,physics_steps=operation.steps,
                state_initializations=1, intermediate_state_injections=0,controller_calls=0,
                latch_times_s=event_times, original_trace_sha256=sha(source/'trace.npz'))
            relative = dict(post20=relative_window(a,time_latch+18,time_latch+20),
                mission_absolute20=relative_window(a,18.,20.),
                post60=relative_window(a,time_latch+20,time_latch+60,long=True))
            capture = capture_summary(a,time_latch,events)
            momentum = {key:dict(initial=a[key][0], maximum_drift=float(np.max(np.linalg.norm(a[key]-a[key][0],axis=1))),
                final_drift=float(np.linalg.norm(a[key][-1]-a[key][0]))) for key in ['P_W','H_C_W']}
            result = dict(run=name, status='PARTIAL', audit_completed=True,
                capture=capture, relative=relative, safety=safety_summary(a,contract), momentum=momentum,
                energy=energy_summary(a), weld=latch_neighbourhood(a,time_latch,events),
                target_transport_identity_max_error=float(max(a['target_transport_identity_error'])),
                replay=replay, new_closed_loop_attempt=False)
            save_arrays(output/'audit_trace.npz',a)
            save_new(output/'replay.json',replay)
            save_new(output/'metrics.json',result)
            operation.result = dict(replay_passed=True, capture_status=capture['status'],
                post20_status=relative['post20']['status'], audit_trace_sha256=sha(output/'audit_trace.npz'))
        except Exception:
            if rows:
                save_arrays(output/'partial_audit_trace.npz',stack(rows))
            raise
    verify_inputs(name)
    return result


def source_preflight():
    results={}
    with Operation('source_preflight',0) as operation:
        for name in RUNS:
            verify_inputs(name)
            z=load_trace(PROJECT/RUNS[name]/'trace.npz',SOURCE_KEYS)
            plant,cfg,identity=make_plant(name)
            inputs,latch,provenance=applied_history(name,z)
            observer=Observer(plant.model)
            contract=observer.model_contract(plant.data)
            results[name]=dict(status='PASS',samples=len(z['time_s']),inputs=len(inputs),
                end_time_s=float(z['time_s'][-1]),latch_times_s=provenance['latch_times_s'],
                physical_identity=identity,model_contract=contract,
                initial_qpos_error=float(np.max(abs(plant.data.qpos-z['qpos'][0]))),
                initial_qvel_error=float(np.max(abs(plant.data.qvel-z['qvel'][0]))))
            print(dict(preflight=name,status='PASS',samples=len(z['time_s'])),flush=True)
        save_new(OUT/'entry_acceptance.json',dict(status='PASS_WITH_RETAINED_HISTORICAL_GAPS',runs=results,
            S03='NOT_ADMITTED_FULL_TASK_BENEFIT',S02='ACCURACY_IMPROVED_GUARD_NOT_COMPATIBLE',
            S01='PARTIAL',C1='ORIGINAL_TRACE_GAP_RETAINED',S03R='INCOMPLETE_BUDGET_ZERO_NEW_FULL_TASKS'))
        operation.result=dict(sources_verified=3,new_physics_steps=0)
    return results


CALIBRATION = dict(nominal_free=('S02_E0_C2',False), H1_free=('N209_R04',False),
                   nominal_welded=('S02_E0_C2',True), H1_welded=('N209_R04',True))


def initialize_calibration(name):
    source_name, welded = CALIBRATION[name]
    plant, cfg, identity = make_plant(source_name)
    observer = Observer(plant.model,collision_audit=False)
    provenance = dict(source_run=source_name, kind='zero_actuator_torque_numerical_diagnostic',
        original_config_sha256=sha(PROJECT/RUNS[source_name]/'config.json'),
        original_trace_sha256=sha(PROJECT/RUNS[source_name]/'trace.npz'),
        actual_dependencies=identity, new_capture_success=False,
        passive_damping_preserved=True, joint_velocities_not_zeroed=True, state_projection=False,
        original_task_extension=False, control_calls=0)
    if welded:
        z = load_trace(PROJECT/RUNS[source_name]/'trace.npz',['integration_state','interface_geom_masks','time_s'])
        mujoco.mj_setState(plant.model,plant.data,z['integration_state'][-1],mujoco.mjtState.mjSTATE_INTEGRATION)
        ids = [observer.pad,observer.plate]
        plant.model.geom_contype[ids],plant.model.geom_conaffinity[ids] = z['interface_geom_masks'][-1]
        provenance['source_time_s'] = float(z['time_s'][-1])
        provenance['source_state_index'] = len(z['time_s'])-1
        if not plant.data.eq_active[observer.latch]:
            raise RuntimeError('Registered welded initial state has inactive weld')
    else:
        provenance['source_time_s'] = 0.
        provenance['source_state_index'] = 0
    # A new, explicitly labelled diagnostic initial condition. No edits after t0.
    plant.data.time=0.; plant.data.ctrl[:]=0.
    mujoco.mj_forward(plant.model,plant.data)
    initial = np.empty(mujoco.mj_stateSize(plant.model,mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(plant.model,plant.data,initial,mujoco.mjtState.mjSTATE_INTEGRATION)
    return plant, observer, initial, provenance


def calibrate(name):
    verify_implementation()
    source_name,_ = CALIBRATION[name];verify_inputs(source_name)
    output = OUT/'calibration'/name
    with Operation('calibrate_'+name,30000) as operation:
        plant, observer, initial, provenance = initialize_calibration(name)
        output.mkdir(parents=True,exist_ok=False)
        save_new(output/'provenance.json',provenance)
        save_new(output/'model_contract.json',observer.model_contract(plant.data))
        rows=[];H0=None
        try:
            for i in range(30001):
                row=observer.observe(plant.data,H0)
                if H0 is None:H0=row['H_C_W'].copy()
                rows.append(row)
                if row['external_force_max'] or np.any(row['solver_warnings']):
                    raise RuntimeError('Numerical diagnostic warning/external force')
                if i<30000:plant.step(np.zeros(7));operation.tick()
                if i%10000==0:print(dict(calibration=name,time_s=round(row['time_s'],3)),flush=True)
            plant.assert_frozen()
            a=stack(rows);a['initial_integration_state']=initial
            save_arrays(output/'trace.npz',a)
            result=dict(status='PASS', complete=True,new_closed_loop_task=False,
                momentum20=momentum_window(a,20.),momentum60=momentum_window(a,60.),
                energy=energy_summary(a),max_interface_translation_m=float(max(np.linalg.norm(a['capture_ep_W'],axis=1))),
                max_interface_rotation_rad=float(max(np.linalg.norm(a['capture_eR_G'],axis=1))),
                weld_compliance_fixed_window_20_60=dict(
                    samples=int(np.count_nonzero(a['time_s']>=20-1e-9)),
                    max_translation_m=float(max(np.linalg.norm(a['capture_ep_W'][a['time_s']>=20-1e-9],axis=1))),
                    rms_translation_m=float(np.sqrt(np.mean(np.sum(a['capture_ep_W'][a['time_s']>=20-1e-9]**2,axis=1)))),
                    max_rotation_rad=float(max(np.linalg.norm(a['capture_eR_G'][a['time_s']>=20-1e-9],axis=1))),
                    final_translation_vector_W=a['capture_ep_W'][-1],final_rotation_vector_G=a['capture_eR_G'][-1],
                    interpretation='Actual compliant motion, not error to subtract from G5 gates'),
                max_rho_load=float(max(a['rho_load'])), 
                max_net_constraint_torque_Nm=float(max(np.linalg.norm(a['generalized_constraint_rigid_wrench_W'][:,3:],axis=1))),
                endpoint_relative_position_change_m=float(np.linalg.norm(a['T_BT'][-1,:3,3]-a['T_BT'][0,:3,3])),
                note='Physical unforced joint motion and soft-weld deformation are NOT random numerical noise or G5 qualification',
                trace_sha256=sha(output/'trace.npz'))
            save_new(output/'metrics.json',result);operation.result=result
        except Exception:
            if rows:save_arrays(output/'partial_trace.npz',stack(rows))
            raise
    return result


def replay_calibration(name):
    verify_implementation()
    output=OUT/'calibration'/name
    saved=read_json(output/'metrics.json')
    if sha(output/'trace.npz')!=saved['trace_sha256']:
        raise RuntimeError('Calibration trace identity changed')
    a=load_trace(output/'trace.npz',['initial_integration_state','time_s','qpos','qvel','ctrl_nm','eq_active','pad_masks'])
    with Operation('replay_calibration_'+name,30000) as operation:
        source_name,_ = CALIBRATION[name]
        verify_inputs(source_name)
        plant,_,_ = make_plant(source_name)
        observer = Observer(plant.model,collision_audit=False)
        # Initialize this independent diagnostic from its saved t0 once; no
        # repeated source-state restore and no intermediate state injection.
        ids=[observer.pad,observer.plate]
        plant.model.geom_contype[ids],plant.model.geom_conaffinity[ids]=a['pad_masks'][0]
        mujoco.mj_setState(plant.model,plant.data,a['initial_integration_state'],mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(plant.model,plant.data)
        qerr=verr=terr=0.;masks_ok=True
        for i,t in enumerate(a['time_s']):
            qerr=max(qerr,float(np.max(abs(plant.data.qpos-a['qpos'][i]))))
            verr=max(verr,float(np.max(abs(plant.data.qvel-a['qvel'][i]))))
            terr=max(terr,abs(float(plant.data.time)-float(t)))
            masks=np.array([plant.model.geom_contype[[observer.pad,observer.plate]],plant.model.geom_conaffinity[[observer.pad,observer.plate]]])
            masks_ok &= bool(np.array_equal(masks,a['pad_masks'][i]) and np.array_equal(plant.data.eq_active,a['eq_active'][i]))
            if qerr>=1e-10 or verr>=1e-9 or terr>=1e-10 or not masks_ok:
                raise RuntimeError('Calibration replay diverged')
            if i+1<len(a['time_s']):plant.step(a['ctrl_nm'][i]);operation.tick()
        plant.assert_frozen()
        result=dict(status='PASS',passed=True,qpos_max_error=qerr,qvel_max_error=verr,time_max_error_s=terr,
            masks_match=masks_ok,physics_steps=operation.steps,intermediate_state_injections=0,
            trace_sha256=saved['trace_sha256'],new_closed_loop_task=False)
        save_new(output/'replay.json',result);operation.result=result
    return result
