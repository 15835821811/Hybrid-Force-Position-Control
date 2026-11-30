# S03R0 / G0 基线物理审计报告

## 结论
审计完成：**PASS**；阶段资格：**PARTIAL**。建议路由：**B**。

先执行G1：统一实际接触面/模型配准接口定义并恢复严格六维同步；不先调规划器。

这不是新控制器成功报告。新闭环任务0条；3条独立历史轨迹重新施加原力矩/锁紧事件，S03/B00只核验其S02/E0_C2复用关系，不增加样本。另执行4条60s零控制数值诊断及其独立重放；这些不是60s保持控制任务。

## 固定窗口复核

| 基线 | 模型接口40ms | 物理面40ms | 相对线速 mm/s | 相对角速 deg/s | 最大关节速 rad/s | 20s诊断 |
|---|---|---|---:|---:|---:|---|
| S02_E0_C2 | PASS | FAIL | 0.000443064 | 3.26845e-05 | 3.31582e-07 | PASS |
| N209_R01 | PASS | FAIL | 0.00101425 | 7.77996e-05 | 7.20405e-07 | PASS |
| N209_R04 | PASS | PASS | 0.00557857 | 0.000519801 | 3.71713e-06 | PASS |

所有抓后20s诊断采用锁紧后[18,20]s，另保留绝对任务[18,20]s；未移动评价窗。历史轨迹缺少锁紧后[20,60]s，因此60s控制资格仍为NOT_EVALUATED。关节漂移参考为固定窗口起点，不冒充已有q*锁存。

## 接口与理论边界

- S02_E0_C2：E_model到E_face偏置（mm）=[-0.001062 -0.05621   0.043188]；模长=0.0708938 mm。
- N209_R01：E_model到E_face偏置（mm）=[-0.001062 -0.05621   0.043188]；模长=0.0708938 mm。
- N209_R04：E_model到E_face偏置（mm）=[-0.001062 -0.05621   0.043188]；模长=0.0708938 mm。

模型site、实际pad表面和法兰分别审计。模型设计原文标记为仿真候选，不具备硬件安装/强度认证；不得按结果挑选接口口径。
独立理论核查指出：非零角动量不蕴含必然漂移至限位；移动基座原点动量通常不是常量；软weld不能无条件套用仅七维内部能量公式。原总纲保留原字节与候选状态，修正建议见 [理论核查](THEORY_REVIEW.md)。

## 动量、功与锁紧

| 基线 | 最大 ΔP kg·m/s | 最大 ΔH kg·m²/s | 能量分解闭合误差 J | 功积分残差 J | 同时刻锁紧 q/v 跳变 |
|---|---:|---:|---:|---:|---|
| S02_E0_C2 | 4.59885e-08 | 7.67806e-07 | 1.11022e-16 | 2.22317e-05 | 0.0, 0.0 |
| N209_R01 | 2.63924e-08 | 4.32438e-07 | 1.11022e-16 | 1.35813e-05 | 0.0, 0.0 |
| N209_R04 | 1.26511e-08 | 6.86938e-07 | 8.32667e-17 | 1.18011e-05 | 0.0, 0.0 |

总系统明确包含目标与工具，排除正质量视觉mocap；计入armature。精确分解用实时H_C，初始H_C只作独立共旋预测。被动耗散、全约束功与weld功分列；功积分残差没有未注册的PASS阈值，软weld储能也没有凭空假定。有限步能量/动量差不解释为瞬时非法状态重置。

## 安全与新旧门限差异

- S02_E0_C2：已复算安全子集=PASS；全体旧门=NOT_EVALUATED_FULL_LEGACY_CONTRACT；含加速度的新诊断=FAIL；逐项违规样本数={'joint_position': 0, 'joint_velocity': 0, 'applied_torque': 0, 'actual_actuator_torque': 0, 'acceleration_4rad_s2': 54, 'interface_overload': 0, 'unintended_contact_samples': 0, 'external_force_samples': 0, 'solver_warning_samples': 0, 'archived_collision_margin_samples': 0, 'prelatch_contact_over20N': 0, 'prelatch_penetration_over2mm': 0, 'postlatch_interface_position': 0, 'postlatch_interface_rotation': 0, 'linear_momentum_fixed': 0, 'angular_momentum_fixed': 0, 'interval_end_overload': 0, 'interval_end_acceleration_4rad_s2': 53, 'interval_end_actuator_torque': 0, 'interval_end_precontact_over20N': 0, 'interval_end_precontact_penetration': 0, 'interval_end_unintended_contact': 0}。
- N209_R01：已复算安全子集=PASS；全体旧门=NOT_EVALUATED_FULL_LEGACY_CONTRACT；含加速度的新诊断=FAIL；逐项违规样本数={'joint_position': 0, 'joint_velocity': 0, 'applied_torque': 0, 'actual_actuator_torque': 0, 'acceleration_4rad_s2': 51, 'interface_overload': 0, 'unintended_contact_samples': 0, 'external_force_samples': 0, 'solver_warning_samples': 0, 'archived_collision_margin_samples': 0, 'prelatch_contact_over20N': 0, 'prelatch_penetration_over2mm': 0, 'postlatch_interface_position': 0, 'postlatch_interface_rotation': 0, 'linear_momentum_fixed': 0, 'angular_momentum_fixed': 0, 'interval_end_overload': 0, 'interval_end_acceleration_4rad_s2': 50, 'interval_end_actuator_torque': 0, 'interval_end_precontact_over20N': 0, 'interval_end_precontact_penetration': 0, 'interval_end_unintended_contact': 0}。
- N209_R04：已复算安全子集=PASS；全体旧门=NOT_EVALUATED_FULL_LEGACY_CONTRACT；含加速度的新诊断=PASS；逐项违规样本数={'joint_position': 0, 'joint_velocity': 0, 'applied_torque': 0, 'actual_actuator_torque': 0, 'acceleration_4rad_s2': 0, 'interface_overload': 0, 'unintended_contact_samples': 0, 'external_force_samples': 0, 'solver_warning_samples': 0, 'archived_collision_margin_samples': 0, 'prelatch_contact_over20N': 0, 'prelatch_penetration_over2mm': 0, 'postlatch_interface_position': 0, 'postlatch_interface_rotation': 0, 'linear_momentum_fixed': 0, 'angular_momentum_fixed': 0, 'interval_end_overload': 0, 'interval_end_acceleration_4rad_s2': 0, 'interval_end_actuator_torque': 0, 'interval_end_precontact_over20N': 0, 'interval_end_precontact_penetration': 0, 'interval_end_unintended_contact': 0}。

实际加速度4 rad/s²门单列，不能用命令加速度代替。碰撞复用原命名对的40mm、目标1mm及计划接触例外；没有把这些悄悄改写成新的全对40mm合同。旧实验资格文件均未改写。

## 数值校准

状态：PASS_MODEL_SPECIFIC_CALIBRATION。sigma是未去趋势向量RMS，不是统计标准差；5sigma不是置信界。

| 窗口 | 量 | 最大校准漂移 | RMS标度 | 固定门 | 公式候选门 |
|---|---|---:|---:|---:|---:|
| 20s | P | 1.17105e-16 | 7.88831e-17 | 0.0001 | 0.0001 |
| 20s | H | 1.06307e-12 | 6.38236e-13 | 1e-05 | 1e-05 |
| 60s | P | 2.72754e-16 | 1.32437e-16 | 0.0003 | 0.0003 |
| 60s | H | 1.51897e-12 | 1.18027e-12 | 3e-05 | 3e-05 |

自由/softweld、nominal/H1四案例全部保留；公式候选不得挽救固定门失败，不能扣除真实构型运动或柔顺挠度。缺少广泛工况与步长收敛证据，因此仅为本模型四案例数值校准。

## 复现与证据

- 最终单测：32项，状态=PASS；历史3条及数值诊断4条执行器重放合取状态=PASS。没有重新运行在线决策重放，不继承或虚构新控制收益。
- 原始数据、配置及全部旧源码/模型/资源哈希执行后复核；只新增独立审计代码和本阶段产物。
- 计算为离线非实时，未认证50Hz/500Hz在线计算期限。
- [机器资格](qualification.json) · [坐标契约](frame_contract.json) · [复现说明](REPRODUCE.md) · [交接](handoff.json)
- [捕获真值/估计](figures/capture_truth_vs_estimate.png) · [相对运动](figures/relative_motion.png) · [动量能量](figures/momentum_energy.png)
- [关节与载荷](figures/joints_loads.png) · [锁紧连续性](figures/weld_continuity.png) · [60s数值校准](figures/numerical_calibration.png)

## 未做事项
未改控制器/物理参数、未启动G1–G7、未合并main、未推送远端。总纲尚需负责人确认数学勘误和实际抓捕接口口径后正式冻结。
