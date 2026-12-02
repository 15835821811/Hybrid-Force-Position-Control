"""Read-only G1 admission check. No mj_step, latch activation, controller or state write."""
import os
import sys
import json
import time
import hashlib
from pathlib import Path
from datetime import datetime, timezone
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/g1_interface_sync'
G0=ROOT/'output/fpmfc/system_capture/S03R0'
BASELINE='6415dec0a948e9f5c1e6f6b9deccba31cad16add'
sys.path.insert(0,str(ROOT))


def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(p):return json.loads(Path(p).read_text(encoding='utf-8'))


def save(name,value):
    with (OUT/name).open('x',encoding='utf-8',newline='\n') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')


def main():
    started=time.time();cpu=time.process_time()
    if os.environ.get('G1_BASELINE')!=BASELINE:raise RuntimeError('Explicit baseline commit mismatch')
    if (OUT/'registration.json').exists():raise RuntimeError('Append-only evidence: do not rerun here')
    save('registration.json',dict(stage='G1_AUTHORIZATION_PREFLIGHT',baseline_commit=BASELINE,
        created_utc=datetime.now(timezone.utc).isoformat(),created_epoch=started,
        stage_start_iso='2026-11-30T16:21:57+08:00',script_sha256=sha(__file__),
        plan_sha256=sha(OUT/'EXPERIMENT_PLAN.md'),brief_sha256=sha(OUT/'G1_EXECUTION_BRIEF.md'),
        budget=dict(max_scientific_versions=2,max_closed_loop_attempts=6,max_implementation_bug_retries=1,
                    max_cpu_s=21600,max_wall_s=21600),
        authorized_action='Read-only static counterexample; stop if old weld and physical faces disagree',
        g0_runtime_not_reused=True,python_executable=sys.executable,python_version=sys.version,
        entry_cpu_before_registration='NOT_MEASURED: explicitly excluded from claims of complete CPU accounting'))
    status='FAIL';error=None
    try:
        manifest=read(G0/'integrity_manifest.json')['files']
        assert all(sha(G0/p)==h for p,h in manifest.items())
        identity=read(G0/'implementation_V1.json')['files']
        assert all(sha(ROOT/p)==h for p,h in identity.items())
        protected=read(G0/'protected_identity.json')['files']
        assert all(sha(ROOT/p)==h for p,h in protected.items())
        inputs=read(G0/'input_inventory.json')['files']
        assert all(sha(ROOT/p)==h for p,h in inputs.items())
        assert sha(ROOT/'MASTER_EXECUTION_PLAN.md')==read(G0/'registration.json')['master_plan_sha256']
        assert sha(G0/'integrity_manifest.json')==read(G0/'handoff.json')['manifest_sha256']
        import numpy as np
        import scipy
        import mujoco
        from scipy.spatial.transform import Rotation
        from v6_mujoco.model import default_model_spec
        env=dict(python=sys.version,executable=sys.executable,numpy=np.__version__,scipy=scipy.__version__,
            mujoco=mujoco.__version__,numpy_path=np.__file__,mujoco_path=mujoco.__file__,
            PYTHONPATH=os.environ.get('PYTHONPATH'),dynamic_environment_equivalence='NOT_EVALUATED')
        save('environment.json',env)
        assert sys.version_info[:3]==(3,9,18)
        assert (np.__version__,scipy.__version__,mujoco.__version__)==('1.21.6','1.11.2','3.3.2')
        active=ROOT/'models/flexiv_rizon4s_n206_tool_scene.xml'
        legacy=ROOT/'models/flexiv_rizon4s_scene.xml'
        tree=ET.fromstring(active.read_text(encoding='utf-8'))
        oldtree=ET.fromstring(legacy.read_text(encoding='utf-8'))
        def element(kind,name):
            e=tree.find('.//'+kind+'[@name="'+name+'"]')
            if e is None:raise ValueError(name)
            return e
        def transform(e):
            T=np.eye(4);T[:3,3]=np.fromstring(e.get('pos','0 0 0'),sep=' ')
            if e.get('quat'):
                q=np.fromstring(e.get('quat'),sep=' ');T[:3,:3]=Rotation.from_quat(np.roll(q,-1)).as_matrix()
            elif e.get('euler'):
                T[:3,:3]=Rotation.from_euler('XYZ',np.fromstring(e.get('euler'),sep=' ')).as_matrix()
            return T
        def H(p,R=None):
            T=np.eye(4);T[:3,3]=p
            if R is not None:T[:3,:3]=R
            return T
        Rx=np.diag([1.,-1.,-1.]);Tm=H([0.,0.,0.],Rx)
        tool=transform(element('body','n206_rigid_tool'))
        pad=element('geom','gripper_contact_pad');plate=element('geom','target_contact_plate')
        assert pad.get('type')=='cylinder' and plate.get('type')=='box'
        pad_half=np.fromstring(pad.get('size'),sep=' ')[1]
        plate_half=np.fromstring(plate.get('size'),sep=' ')[2]
        FEm=tool@transform(element('site','postgrasp_tool_interface'))
        FEf=tool@transform(pad)@H([0.,0.,pad_half])
        OGm=transform(element('site','target_grasp_site'))
        OGf=transform(plate)@H([0.,0.,-plate_half],Rx)
        delta=np.linalg.inv(FEm)@FEf
        # Algebraic ideal assembly only: no MjData is created or overwritten.
        F_at_physical_mating=OGf@Tm@np.linalg.inv(FEf)
        old_weld_residual_at_physical_mating=np.linalg.inv(OGm)@F_at_physical_mating@FEm
        F_at_old_weld=OGm@np.linalg.inv(FEm)
        face_residual_at_old_weld=np.linalg.inv(OGf@Tm)@F_at_old_weld@FEf
        translation=float(np.linalg.norm(old_weld_residual_at_physical_mating[:3,3]))
        angle=float(Rotation.from_matrix(old_weld_residual_at_physical_mating[:3,:3]).magnitude())
        # Independent compiled local-field cross-check through existing safe byte loader.
        _,assets=default_model_spec()._xml_and_assets()
        m=mujoco.MjModel.from_xml_string(active.read_text(encoding='utf-8').replace('meshdir="../assets/meshes"','meshdir="."'),assets)
        sid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'postgrasp_tool_interface')
        gid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'gripper_contact_pad')
        eqid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_EQUALITY,'postgrasp_latch')
        assert np.allclose(m.site_pos[sid],FEm[:3,3],atol=1e-15,rtol=0)
        assert np.allclose(m.geom_pos[gid]+[0.,0.,m.geom_size[gid,1]],FEf[:3,3],atol=1e-15,rtol=0)
        assert not m.eq_active0[eqid]
        eq=element('weld','postgrasp_latch')
        assert eq.get('site1')=='postgrasp_tool_interface' and eq.get('site2')=='target_grasp_site'
        static_checks=dict(transform_roundtrip=bool(np.max(abs(FEm@np.linalg.inv(FEm)-np.eye(4)))<1e-14),
            target_face_mating_frame_equals_original_target_site=bool(np.max(abs(OGf@Tm-OGm))<1e-14),
            opposed_outward_normals=bool(abs(np.dot((F_at_physical_mating@FEf)[:3,2],OGf[:3,2])+1)<1e-14),
            compiled_xml_fields_agree=True,
            G0_offset_agreement=bool(np.max(abs(delta-np.asarray(read(G0/'frame_contract.json')['runs']['S02_E0_C2']['E_model_to_face'])))<1e-14))
        assert all(static_checks.values()),static_checks
        incompatible=translation>1e-12 or angle>1e-12
        assert incompatible, 'The planned counterexample was not reproduced; do not force the expected conclusion'
        cases={n:read(G0/'runs'/n/'metrics.json') for n in ['S02_E0_C2','N209_R01','N209_R04']}
        com_frames={}
        for n,path in [('S02_E0_C2','output/fpmfc/system_capture/S02/runs/E0_C2'),
                       ('N209_R01','output/fpmfc/n209_paper_system/runs/R01_V2_nominal'),
                       ('N209_R04','output/fpmfc/n209_paper_system/runs/R04_V2_H1')]:
            cfg=read(ROOT/path/'config.json');com=np.asarray(cfg['truth_evaluation_only']['com'])
            com_frames[n]=dict(COM_offset_O_m=com.tolist(),T_TG_model=(H(-com)@OGm).tolist(),
                T_TG_face=(H(-com)@OGf).tolist(),original_config_sha256=sha(ROOT/path/'config.json'))
        source_files=['models/flexiv_rizon4s_scene.xml','models/flexiv_rizon4s_n206_tool_scene.xml',
            'v6_mujoco/model.py','v6_mujoco/adaptive_capture/plant.py','v6_mujoco/geometry_capture/design.py',
            'configs/n206_geometry_capture.yaml','assets/SOURCE_PROVENANCE.md']
        save('entry_acceptance.json',dict(status='PASS_IDENTITY_ONLY',baseline_commit=BASELINE,
            G0_manifest_files=len(manifest),original_input_files=len(inputs),protected_files=len(protected),
            source_files={p:sha(ROOT/p) for p in source_files},
            legacy_model_has_weld=oldtree.find('.//weld') is not None,
            legacy_target_mocap=oldtree.find('.//body[@name="tumbling_target"]').get('mocap'),
            actual_model=str(active.relative_to(ROOT)),actual_dimensions=[m.nq,m.nv,m.nu],
            stage_admission='NOT_ADMITTED_WELD_GEOMETRY_AUTHORIZATION_REQUIRED'))
        save('frame_contract.json',dict(status='STATIC_SIMULATION_GEOMETRY_VERIFIED_NOT_HARDWARE_APPROVAL',
            W='inertial world',B='base_link_0 origin and body axes',F='flange_site',
            E_model='postgrasp_tool_interface calibrated site',E_face='cylinder pad +Z face; +Z outward, X/Y fixed tool axes',
            O='target geometric body origin',T='true target COM, target body axes',
            G_model='target_grasp_site with inward +Z',G_face='plate -Z surface center; +Z outward, +X plate X',
            T_FE_model=FEm.tolist(),T_FE_face=FEf.tolist(),T_OG_model=OGm.tolist(),T_OG_face=OGf.tolist(),
            T_m_Gface_Eface_desired=Tm.tolist(),target_COM_frames=com_frames,
            estimator_origin_warning='Historical estimates are at target geometric body origin; do not relabel them as COM',
            general_mating_rule='D=G_face*T_m; e_p=p_E-p_D, e_v=v_E-v_D; v_D=v_G+omega_G cross R_G*t_m'))
        save('interface_registration.json',dict(status='WELD_INCOMPATIBLE',T_Emodel_Eface=delta.tolist(),
            offset_mm=(delta[:3,3]*1000).tolist(),offset_norm_mm=translation*1000,orientation_offset_deg=float(np.rad2deg(angle)),
            actual_flange_face_length_m=float(np.linalg.norm(FEf[:3,3])),
            XML_sources=dict(tool_site='models/flexiv_rizon4s_n206_tool_scene.xml:82',pad='models/flexiv_rizon4s_n206_tool_scene.xml:83',
                            target_plate='models/flexiv_rizon4s_n206_tool_scene.xml:37',target_site='models/flexiv_rizon4s_n206_tool_scene.xml:39',
                            weld='models/flexiv_rizon4s_n206_tool_scene.xml:108'),
            bias_preservation_source='v6_mujoco/geometry_capture/design.py:35-36 translates site and pad equally',
            fitting_to_trajectories=False,instantaneous_contact_point_used=False,
            tangential_axes='Fixed model/design datum, not a unique hardware key inferred from circular geometry'))
        save('latch_consistency.json',dict(status='FAIL_STATIC_COMPATIBILITY',
            weld_definition=eq.attrib,site_based=True,explicit_body_relpose=eq.get('relpose'),
            old_weld_residual_at_exact_physical_mating=old_weld_residual_at_physical_mating.tolist(),
            physical_face_residual_at_exact_old_weld=face_residual_at_old_weld.tolist(),
            conflicting_translation_m=translation,conflicting_rotation_rad=angle,
            new_latch_activations=0,new_state_writes=0,new_dynamic_trials=0,
            historical_event_evidence={n:dict(source_sha256=sha(G0/'runs'/n/'metrics.json'),evidence=r['weld']) for n,r in cases.items()},
            new_G1_impulse_and_constraint_work='NOT_EVALUATED_NO_AUTHORIZED_LATCH',
            interpretation='Static incompatibility triggers G1.3 pause; it does not by itself prove the cause of historical acceleration peaks'))
        save('kinematics_validation.json',dict(status='NOT_EVALUATED_FULL_11_TEST_GATE',
            static_prerequisite_checks=static_checks,static_checks_passed=5,
            weld_compatibility='FAIL',new_control_chain_tests_run=0,reason='Mandatory authorization pause before G1.4/G1.5'))
        save('acceleration_diagnostics.json',dict(status='NOT_EVALUATED_CAUSAL_DIAGNOSIS_PAUSED',
            historical_G0_summary={n:dict(right_limit_samples=r['safety']['counts']['acceleration_4rad_s2'],
                left_limit_samples=r['safety']['counts']['interval_end_acceleration_4rad_s2'],
                max_abs_joint_acceleration_rad_s2=r['safety']['max_abs_joint_acceleration_rad_s2']) for n,r in cases.items()},
            hypotheses={'H-A':'NOT_TESTED','H-B':'STATIC_INCOMPATIBILITY_CONFIRMED_CAUSAL_EFFECT_NOT_PROVEN','H-C':'NOT_TESTED'},
            full_domain_4rad_s2_diagnostic_retained=True,historical_qualifications_changed=False))
        for filename,key in [('capture_truth_metrics.json','capture'),('relative_motion_metrics.json','relative')]:
            save(filename,dict(status='HISTORICAL_REFERENCE_ONLY_NO_G1_TRIAL',G0_source_preserved=True,
                historical={n:r[key] for n,r in cases.items()},new_G1_results=[]))
        save('momentum_energy_audit.json',dict(status='HISTORICAL_REFERENCE_ONLY_NO_G1_TRIAL',
            historical={n:dict(momentum=r['momentum'],energy=r['energy']) for n,r in cases.items()},
            new_G1_results=[],unique_weld_elastic_potential='NOT_IDENTIFIED'))
        status='PASS_STATIC_COUNTEREXAMPLE_AND_REQUIRED_STOP'
        print(dict(status=status,translation_conflict_mm=translation*1000,rotation_conflict_deg=float(np.rad2deg(angle)),
            new_closed_loop_attempts=0,new_mj_step_calls=0,baseline_commit=BASELINE),flush=True)
    except BaseException as e:
        error=repr(e);raise
    finally:
        save('entry_audit_receipt.json',dict(status=status,error=error,process_cpu_s=time.process_time()-cpu,
            wall_s=time.time()-started,started_epoch=started,physics_steps=0,latch_activations=0,
            new_closed_loop_attempts=0,scientific_control_versions=0,static_diagnostic_version=1,
            script_sha256=sha(__file__),baseline_commit=BASELINE))


if __name__=='__main__':main()
