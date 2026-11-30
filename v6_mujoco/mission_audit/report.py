"""Immutable G0 evidence synthesis. Scientific gaps stay separate from replay PASS."""
from datetime import datetime, timezone
import numpy as np
from .common import (PROJECT, OUT, RUNS, G5, CAPTURE_LIMITS, read_json, save_new, sha,
                     verify_inputs, verify_implementation, protected_files, Operation)
from .plots import build_figures


def text_new(path, text):
    with path.open('x', encoding='utf-8', newline='\n') as f:f.write(text)


def calibration_thresholds():
    names=['nominal_free','H1_free','nominal_welded','H1_welded']
    cases={n:read_json(OUT/'calibration'/n/'metrics.json') for n in names}
    replays={n:read_json(OUT/'calibration'/n/'replay.json') for n in names}
    windows={}
    for seconds, p_gate, h_gate in [(20,1e-4,1e-5),(60,3e-4,3e-5)]:
        item={}
        for key, gate in [('P',p_gate),('H',h_gate)]:
            rms=max(cases[n][f'momentum{seconds}'][key]['rms_delta'] for n in names)
            maximum=max(cases[n][f'momentum{seconds}'][key]['max_delta'] for n in names)
            item[key]=dict(sigma_untrended_vector_rms=rms,maximum_calibration_drift=maximum,
                fixed_gate=gate,formula_candidate=max(gate,5*rms),
                fixed_gate_passed=maximum<=gate,scope='Four registered cases; no probabilistic confidence claim')
        windows[str(seconds)]=item
    quality=(all(x['fixed_gate_passed'] for w in windows.values() for x in w.values())
             and all(r.get('passed',False) for r in replays.values())
             and all(c.get('complete',False) and c['momentum20']['status']=='PASS' and c['momentum60']['status']=='PASS' for c in cases.values()))
    return dict(status='PASS_MODEL_SPECIFIC_CALIBRATION' if quality else 'NOT_ADMITTED',
        windows=windows,cases=cases,replays=replays,
        scientific_gate_policy='Fixed gates remain mandatory; expanded formula candidates cannot rescue failure',
        independent_controlled_60s_trials=0,stage_G5='NOT_EVALUATED')


def aggregate_status(statuses):
    if any(s=='FAIL' for s in statuses):return 'FAIL'
    if all(s=='PASS' for s in statuses):return 'PASS'
    return 'NOT_EVALUATED'


def report():
    verify_implementation();verify_inputs()
    before=read_json(OUT/'protected_identity.json')['files'];after=protected_files()
    changed=[p for p,h in before.items() if after.get(p)!=h]
    if changed:raise RuntimeError('Historical source/model/config changed: '+repr(changed))
    results={n:read_json(OUT/'runs'/n/'metrics.json') for n in RUNS}
    entry=read_json(OUT/'entry_acceptance.json')
    calibration=calibration_thresholds()
    tests=read_json(OUT/'tests/final_preflight/result.json')
    receipts=[read_json(p) for p in sorted((OUT/'receipts').glob('*.json'))]
    with Operation('report',0) as operation:
        frames={n:results_entry['model_contract'] for n,results_entry in entry['runs'].items()}
        capture={n:r['capture'] for n,r in results.items()}
        relative={n:r['relative'] for n,r in results.items()}
        energies={n:dict(momentum=r['momentum'],energy=r['energy'],weld=r['weld']) for n,r in results.items()}
        fixed_conservation={n:dict(P_pass=r['momentum']['P_W']['maximum_drift']<=1e-4,
                                 H_pass=r['momentum']['H_C_W']['maximum_drift']<=1e-5,
                                 scope='Entire archived mission, using unchanged conservative 20s gates') for n,r in results.items()}
        model_status=aggregate_status([c['model_interface']['status'] for c in capture.values()])
        face_status=aggregate_status([c['physical_pad_face']['status'] for c in capture.values()])
        motion_status=aggregate_status([r['post20']['status'] for r in relative.values()])
        model_ok=model_status=='PASS';face_ok=face_status=='PASS';motion_ok=motion_status=='PASS'
        replay_ok=all(r['replay']['passed'] for r in results.values()) and all(r['passed'] for r in calibration['replays'].values())
        if 'NOT_EVALUATED' in [model_status,face_status,motion_status]:
            route='NOT_ADMITTED_MISSING_EVIDENCE';next_action='先补齐缺失证据，不能将未评价当作物理失败路由。'
        elif not model_ok or not face_ok:
            route='B';next_action='先执行G1：统一实际接触面/模型配准接口定义并恢复严格六维同步；不先调规划器。'
        elif not motion_ok:
            route='C';next_action='记录抓后相对运动缺口；按总纲交接S03R1并保留G4/G5保持问题，不在G0调参。'
        else:
            route='A_DIAGNOSTIC_ONLY';next_action='三条历史20s诊断可量化；先审阅契约差异，再决定是否授权S03R1。'
        qualification=dict(phase='S03R0/G0',status='PARTIAL',
            audit_completion='PASS' if tests['passed'] and replay_ok and not changed else 'FAIL',
            unit_tests='PASS' if tests['passed'] else 'FAIL',unit_test_count=tests['tests'],
            independent_actuator_replay='PASS' if replay_ok else 'FAIL',
            model_interface_40ms=model_status,physical_face_40ms=face_status,
            post20_relative_diagnostics=motion_status,
            controlled_60s_holding='NOT_EVALUATED',historical_q_star_latch='NOT_EVALUATED',
            theoretical_C3_universal_drift='NOT_ESTABLISHED_COUNTEREXAMPLE_EXISTS',
            numerical_calibration=calibration['status'],
            historical_sources_models_configs_unchanged=not changed,
            scientific_G1_to_G7='NOT_ADMITTED',next_stage_admission='NOT_ADMITTED',
            recommended_route=route,next_action=next_action,
            new_closed_loop_attempts=0,unique_historical_trajectories=3,B00_independent_sample=False,
            physics_safety={n:r['safety'] for n,r in results.items()},
            fixed_momentum_gates=fixed_conservation,
            retained_history=dict(S03='NO_FULL_TASK_BENEFIT',S03R='INCOMPLETE_BUDGET_ZERO_NEW_TASKS',
                                  S02='ACCURACY_IMPROVED_GUARD_NOT_COMPATIBLE',S01='PARTIAL',C1='ORIGINAL_TRACE_GAP'),
            next_stage_started=False,merged=False,pushed=False)
        save_new(OUT/'mission_contract.json',dict(schema='G0_audit_contract_v1',
            master_plan_status='FROZEN_CANDIDATE_V1_NOT_OWNER_RATIFIED',
            registration_sha256=sha(OUT/'registration.json'),
            frame_contract='frame_contract.json',capture_limits_si=CAPTURE_LIMITS,
            capture_hold_s=.04,capture_window='21 endpoints spanning 40ms ending at t_latch^-',
            G5_nominal_limits=G5,post20_window='[t_latch+18,t_latch+20]',post60_window='[t_latch+20,t_latch+60]',
            guard_estimation='Historical values only; truth never fed back',
            exact_energy='Body mass projection plus joint armature; includes target independent soft-weld DOFs',
            theoretical_qualifications='THEORY_REVIEW.md',
            unresolved=['Owner ratification of master mathematical errata and physical mating frame',
                        'General scalar weld elastic potential not identified',
                        'No historical q-star latch or controlled 60s qualification',
                        'Archived target-distance 1mm and intended contact exceptions are not a blanket 40mm contract'],
            numerical_thresholds='numerical_thresholds.json',numerical_threshold_values=calibration['windows'],
            implementation_sha256=verify_implementation()['composite_sha256']))
        save_new(OUT/'frame_contract.json',dict(status='PASS_MODEL_GEOMETRY_ONLY',runs=frames,
            W='world inertial',B='base_link_0 body origin',T='true target COM with target body axes',
            E_model='postgrasp_tool_interface fixed calibrated mating frame',E_face='gripper_contact_pad positive-Z face center',
            G='target_grasp_site',twist_order='[v_W;omega_W]',
            target_point_velocity='v_G=v_COM+omega_T cross (p_G-p_COM)',
            relative_velocity='R_WB.T @ (v_T-v_B-omega_B cross (p_T-p_B))',
            hardware_interface_qualification='NOT_EVALUATED'))
        save_new(OUT/'capture_truth_metrics.json',capture)
        save_new(OUT/'baseline_relative_motion_audit.json',dict(runs=relative,B00_alias_of='S02_E0_C2',unique_sources=3))
        save_new(OUT/'momentum_energy_audit.json',dict(runs=energies,fixed_conservation=fixed_conservation,
                 numerical_20_60_calibration=calibration,
                 weld_compliance_residual_scope='Geometric/velocity residuals and constraint work sampled in all traces; no invented elastic potential'))
        frame_text=['# G0 坐标系与接口契约','',
            '全部变换T_WA将A系映射到世界系；twist顺序[v;omega]。B是base_link_0原点，T是真实COM（xipos）及目标body轴，G为target_grasp_site。',
            'E_model为既有校准配准site，E_face为圆柱pad正Z表面中心。两者分别冻结，不把法兰、site与物理面混用。',
            'v_G=v_COM+omega_T×(p_G-p_COM)；v_rel_B=R_WB.T@(v_T-v_B-omega_B×(p_T-p_B))。','',
            '精确三维安装变换、目标COM偏置、质量惯量、armature、接触与weld参数见 [frame_contract.json](frame_contract.json)。','']
        for n,c in frames.items():
            frame_text += [f'## {n}', 'T_FE_model：', '```text',np.array2string(np.asarray(c['T_FE_model']),precision=12),'```',
                'T_FE_face：','```text',np.array2string(np.asarray(c['T_FE_face']),precision=12),'```','']
        frame_text += ['硬件接口与强度认证：NOT_EVALUATED。MuJoCo softweld保留目标独立自由度，不采用未经证明的七维能量简化。','']
        text_new(OUT/'frame_contract.md','\n'.join(frame_text))
        save_new(OUT/'numerical_thresholds.json',calibration)
        save_new(OUT/'qualification.json',qualification)
        save_new(OUT/'integrity_checks.json',dict(status='PASS',input_hashes_rechecked=True,
                 protected_files=len(before),changed_files=changed,master_plan_sha256=sha(PROJECT/'MASTER_EXECUTION_PLAN.md')))
        figures=build_figures(results)
        table=['| 基线 | 模型接口40ms | 物理面40ms | 相对线速 mm/s | 相对角速 deg/s | 最大关节速 rad/s | 20s诊断 |',
               '|---|---|---|---:|---:|---:|---|']
        for n,r in results.items():
            w=r['relative']['post20']
            if 'maxima' not in w:
                table.append(f"| {n} | {r['capture']['model_interface']['status']} | {r['capture']['physical_pad_face']['status']} | — | — | — | NOT_EVALUATED |")
                continue
            mx=w['maxima']
            table.append(f"| {n} | {r['capture']['model_interface']['status']} | {r['capture']['physical_pad_face']['status']} | {mx['relative_linear_m_s']*1000:.6g} | {np.rad2deg(mx['relative_angular_rad_s']):.6g} | {mx['joint_speed_rad_s']:.6g} | {w['status']} |")
        lines=['# S03R0 / G0 基线物理审计报告','',
            '## 结论',f"审计完成：**{qualification['audit_completion']}**；阶段资格：**PARTIAL**。建议路由：**{route}**。",'',next_action,'',
            '这不是新控制器成功报告。新闭环任务0条；3条独立历史轨迹重新施加原力矩/锁紧事件，S03/B00只核验其S02/E0_C2复用关系，不增加样本。另执行4条60s零控制数值诊断及其独立重放；这些不是60s保持控制任务。','',
            '## 固定窗口复核','',*table,'',
            '所有抓后20s诊断采用锁紧后[18,20]s，另保留绝对任务[18,20]s；未移动评价窗。历史轨迹缺少锁紧后[20,60]s，因此60s控制资格仍为NOT_EVALUATED。关节漂移参考为固定窗口起点，不冒充已有q*锁存。','',
            '## 接口与理论边界','']
        for n,c in frames.items():
            offset=np.asarray(c['E_model_to_face'])[:3,3]
            lines.append(f'- {n}：E_model到E_face偏置（mm）={np.array2string(offset*1000,precision=6)}；模长={np.linalg.norm(offset)*1000:.6g} mm。')
        lines+=['','模型site、实际pad表面和法兰分别审计。模型设计原文标记为仿真候选，不具备硬件安装/强度认证；不得按结果挑选接口口径。',
            '独立理论核查指出：非零角动量不蕴含必然漂移至限位；移动基座原点动量通常不是常量；软weld不能无条件套用仅七维内部能量公式。原总纲保留原字节与候选状态，修正建议见 [理论核查](THEORY_REVIEW.md)。','',
            '## 动量、功与锁紧','',
            '| 基线 | 最大 ΔP kg·m/s | 最大 ΔH kg·m²/s | 能量分解闭合误差 J | 功积分残差 J | 同时刻锁紧 q/v 跳变 |',
            '|---|---:|---:|---:|---:|---|']
        for n,r in results.items():
            ev=r['weld']['event_checks'][0]
            lines.append(f"| {n} | {r['momentum']['P_W']['maximum_drift']:.6g} | {r['momentum']['H_C_W']['maximum_drift']:.6g} | {r['energy']['max_decomposition_error_J']:.6g} | {r['energy']['balance_residual_J']:.6g} | {ev['qpos_jump']}, {ev['qvel_jump']} |")
        lines+=['','总系统明确包含目标与工具，排除正质量视觉mocap；计入armature。精确分解用实时H_C，初始H_C只作独立共旋预测。被动耗散、全约束功与weld功分列；功积分残差没有未注册的PASS阈值，软weld储能也没有凭空假定。有限步能量/动量差不解释为瞬时非法状态重置。','',
            '## 安全与新旧门限差异','']
        for n,r in results.items():
            lines.append(f"- {n}：已复算安全子集={r['safety']['checked_safety_subset']}；全体旧门={r['safety']['archived_physical_gates']}；含加速度的新诊断={r['safety']['status']}；逐项违规样本数={r['safety']['counts']}。")
        lines+=['','实际加速度4 rad/s²门单列，不能用命令加速度代替。碰撞复用原命名对的40mm、目标1mm及计划接触例外；没有把这些悄悄改写成新的全对40mm合同。旧实验资格文件均未改写。','',
            '## 数值校准','',f"状态：{calibration['status']}。sigma是未去趋势向量RMS，不是统计标准差；5sigma不是置信界。",'',
            '| 窗口 | 量 | 最大校准漂移 | RMS标度 | 固定门 | 公式候选门 |', '|---|---|---:|---:|---:|---:|']
        for window,items in calibration['windows'].items():
            for k,v in items.items():
                lines.append(f"| {window}s | {k} | {v['maximum_calibration_drift']:.6g} | {v['sigma_untrended_vector_rms']:.6g} | {v['fixed_gate']:.6g} | {v['formula_candidate']:.6g} |")
        lines+=['','自由/softweld、nominal/H1四案例全部保留；公式候选不得挽救固定门失败，不能扣除真实构型运动或柔顺挠度。缺少广泛工况与步长收敛证据，因此仅为本模型四案例数值校准。','',
            '## 复现与证据','',
            f"- 最终单测：{tests['tests']}项，状态={tests['status']}；历史3条及数值诊断4条执行器重放合取状态={'PASS' if replay_ok else 'FAIL'}。没有重新运行在线决策重放，不继承或虚构新控制收益。",
            '- 原始数据、配置及全部旧源码/模型/资源哈希执行后复核；只新增独立审计代码和本阶段产物。',
            '- 计算为离线非实时，未认证50Hz/500Hz在线计算期限。',
            '- [机器资格](qualification.json) · [坐标契约](frame_contract.json) · [复现说明](REPRODUCE.md) · [交接](handoff.json)',
            '- [捕获真值/估计](figures/capture_truth_vs_estimate.png) · [相对运动](figures/relative_motion.png) · [动量能量](figures/momentum_energy.png)',
            '- [关节与载荷](figures/joints_loads.png) · [锁紧连续性](figures/weld_continuity.png) · [60s数值校准](figures/numerical_calibration.png)','',
            '## 未做事项','未改控制器/物理参数、未启动G1–G7、未合并main、未推送远端。总纲尚需负责人确认数学勘误和实际抓捕接口口径后正式冻结。','']
        text_new(OUT/'report.md','\n'.join(lines))
        text_new(OUT/'REPRODUCE.md', '''# S03R0 复现说明

本目录是不可覆盖证据集。现有结果上不得重复运行prepare/execute/report；在独立新工作树中复制审计源码及预注册计划后执行，保留原矩阵/预算，不重新调参。

环境：Python3.10.19、MuJoCo3.3.2、NumPy1.26.4、SciPy1.11.2、Matplotlib3.8.0、PyYAML6.0.1及pytest。仓库原requirements中的NumPy1.21.6不是本次实际环境，本阶段不篡改原requirements。历史虚拟环境启动器的原base路径已失效，本次使用相同版本/ABI的现存Python加载原site-packages，完整路径见registration.json。

本机入口（从本工作树根目录）：

```powershell
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit prepare
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit test --label final_preflight
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit source-preflight
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit freeze
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit execute
.\\tools\\run_s03r0.ps1 -m v6_mujoco.mission_audit report
```

实际先执行了preflight01的24项测试（20积分步），再做源核查并完成其余审计代码，最终执行final_preflight再冻结。每次命令的输出/CPU/积分步见receipts和tests。跨机器可用S03R0_PYTHON、S03R0_SITEPACKAGES指定匹配环境，或在正确venv直接用python -m入口并设置OPENBLAS_NUM_THREADS=OMP_NUM_THREADS=1。不存在依赖网络运行控制器的步骤。

execute仅做三个历史原力矩/事件重放、四个零控制校准与四个校准重放，不调用在线控制器。S02从已提交并校验哈希的raw应用/完成事件读取输入，N209从packets/events交叉核对trace；不能把S02 trace中的上一拍ctrl当成下一步命令。

NPZ定义：time_s对应状态时刻；applied_ctrl_nm[i]用于[i,i+1]，终点沿用末次已施加值，不计算终端未施加提案。qpos/qvel保留完整引擎状态；T_WT使用真实COM与目标body轴；T_WE是模型配准site，T_Wface是实际pad面；动量与惯量均W系；能量含armature。校准initial_integration_state只作独立诊断t0初始化，后续不注入状态。

report/plots只读上述数组，不产生新的mj_step。manifest与input_inventory分别追溯新证据和历史证据，原文件SHA256从不因新合同而更新。G0审计通过不等于G1–G7、C3或硬件资格通过。
''')
        operation.result=dict(scientific_status='PARTIAL',audit_completion=qualification['audit_completion'],recommended_route=route,figures=len(figures))
    # The report receipt is now finalized; close resource accounting before hashes.
    receipts=[read_json(p) for p in sorted((OUT/'receipts').glob('*.json'))]
    save_new(OUT/'run_ledger.json',dict(operations=receipts,physics_steps=sum(r['physics_steps'] for r in receipts),
        process_cpu_s=sum(r['cpu_s'] for r in receipts),operation_wall_s=sum(r['wall_s'] for r in receipts),
        new_closed_loop_attempts=0,planning_candidates=0,unique_historical_trajectories=3,
        original_worktree_untouched=True,failed_operations_retained=True))
    manifest={p.relative_to(OUT).as_posix():sha(p) for p in sorted(OUT.rglob('*')) if p.is_file() and p.name not in ['integrity_manifest.json','handoff.json','operation.lock']}
    save_new(OUT/'integrity_manifest.json',dict(files=manifest,created_utc=datetime.now(timezone.utc).isoformat(),
        self_hash_excluded=True,implementation=verify_implementation()['composite_sha256']))
    save_new(OUT/'handoff.json',dict(phase='S03R0/G0',status='PARTIAL',audit_completion=qualification['audit_completion'],
        recommended_route=route,next_action=next_action,report='report.md',qualification='qualification.json',
        manifest_sha256=sha(OUT/'integrity_manifest.json'),registration_sha256=sha(OUT/'registration.json'),
        budget='run_ledger.json',controlled_60s='NOT_EVALUATED',q_star_latch='NOT_EVALUATED',
        next_stage_started=False,merged=False,pushed=False,source_commit='1b9b059a6776686901486416dc1447e264b7e8a4'))
    print(qualification,flush=True)
    return qualification
