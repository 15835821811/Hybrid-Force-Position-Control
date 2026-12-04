# 双臂捕获、绝对消旋与动量储存

双臂分支以已通过单臂名义闭环的 `f3175b06a50ee7b3c25b47bbda7bb035f78438ed` 为起点。对称近距离开发工况的初始实体间隙为 20 mm，目标以 0.08 rad/s 翻滚。两套 Flexiv 七轴机构连接同一个自由基座，独立目标带两个固定配合口。共用基座、两个机械臂及新目标按独立质量和惯量建模。无轮模型有 14 个内部执行器，飞轮模型有 17 个内部执行器。[模型初检](model_check.json)

## 实际闭环

| 轨迹 | 实际验证结果 |
| --- | --- |
| `DUAL_V1_01_relative` | 左右口分别在 1.796 s 和 1.844 s 锁紧。两侧实体四门和接触连续 40 ms 验证通过。第二侧锁紧后保持 20 s，末两秒最大相对线速度 0.001414 mm/s，最大相对角速度 0.0000726°/s。 |
| `DUAL_V1_10_absolute_60s` | 从 t=0 执行捕获、相对稳定，再由 14 个关节执行绝对消旋。目标连续 59.124 s 低于 0.005°/s，末两秒最大 0.00000992°/s。同期基座最大角速度为 0.11418°/s。 |
| `DUAL_V1_11_public_wheels_60s` | 从有 2 ms 延迟和显式测量噪声的公开测量估计目标，两口分别于 1.798 s 和 1.854 s 锁紧。目标、基座及 14 个臂关节共同满足各自门限 59.116 s，末两秒目标和基座最大角速度分别为 0.00016290°/s 和 0.00000293°/s。 |
| `DUAL_V1_12_geometric_pure_60s` | 左右臂形角联合优化后，两口分别在 1.812 s 和 1.852 s 锁紧。纯双臂目标连续达标 59.122 s，末两秒最大角速度为 0.00000901°/s。 |
| `DUAL_V1_13_geometric_public_60s` | 采用同一臂形角方法和公开估计器，两口分别在 1.814 s 和 1.878 s 锁紧。目标、基座及臂关节共同达标 59.114 s。末两秒目标和基座最大角速度分别为 0.00016350°/s 和 0.00000300°/s。 |

纯双臂的初始总质心角动量为 0.14533 kg·m²/s。无轮短轨迹末端沿初始总角动量方向的投影分配约为基座 88.28%、左臂 6.02%、右臂 5.69%、目标 0.008%。分项包含绕系统质心的平动贡献。纯臂延长轨迹的总质心角动量最大漂移为 4.18×10⁻⁷ kg·m²/s，73.844 s 时达到规定的 60 s 绝对控制观察时域。[纯双臂资格](runs/DUAL_V1_10_absolute_60s/qualification.json) · [核心曲线与完整视频](runs/DUAL_V1_10_absolute_60s/media)

飞轮从纯臂实测动量定容。三个正交铰轴各有 0.00072667 kg·m² 的自转惯量、约 0.202 kg 的实体质量及 300 rad/s 速度上限，每轴设计容量为 0.2180 kg·m²/s。联合臂形角的公开测量延长轨迹中，最高轴速为 155.24 rad/s。飞轮在初始总角动量方向的末端投影比为 1.000024，整段总质心角动量最大漂移为 2.96×10⁻⁷ kg·m²/s。末两秒目标相对基座最大线速度为 0.001324 mm/s，最大臂关节速度为 9.80×10⁻⁶ rad/s。两接口全程峰值载荷比分别为 0.75408 和 0.63005。[有轮公开测量资格](runs/DUAL_V1_13_geometric_public_60s/qualification.json) · [核心曲线与完整视频](runs/DUAL_V1_13_geometric_public_60s/media)

控制同时利用共享基座反作用映射和两口的 12×14 广义雅可比。闭链力矩分配从实际双约束广义力导出分口力矩映射，在关节限位和两口预测载荷约束内求解。关节、目标及基座的全量动力学残差依照 $M\ddot z + h = S^T\tau+J_c^T\lambda$ 复核。物理锁紧采用 MuJoCo 有限顺应约束，复核记录其正则化方程，也计算未正则化的实体闭合加速度 $J_c\ddot z+\dot J_c\dot z$。激活瞬间的 qpos 和 qvel 连续，两条延长轨迹均由原执行器输入独立重放。[纯臂闭链复算](runs/DUAL_V1_10_absolute_60s/dynamics_audit.json) · [有轮闭链复算](runs/DUAL_V1_11_public_wheels_60s/dynamics_audit.json)

## 同工况对照

法向导纳把左右接口在各自锁紧前的峰值力从 0.411 和 1.245 N 降到 0.144 和 0.876 N，右侧锁紧提前 0.110 s。两组都满足实际安全门。加入构型次任务使左侧载荷比由 0.78178 降到 0.77813，右侧由 0.60053 升到 0.63074。两组的锁紧时刻及最小臂间距离一致。[对照结果](qualification.json)

几何臂形角沿用单臂的肩、肘、腕锚点定义。以两侧几何臂形角组成同一个次级最小二乘任务，在实体接口广义雅可比的零空间内求解。用同一 0–1.794 s 接近前缀比较，左、右臂形角最大偏差分别从 8.428°、11.559° 降到 0.160°、0.228°。局部零空间复算得到两个独立臂形自由度，附加速度对一级同步的残差低于 10⁻¹⁰。[几何臂形角资格与对照](qualification.json) · [臂形角曲线](runs/DUAL_V1_12_geometric_pure_60s/media/arm_shape_angles.png)

联合臂形角的纯臂轨迹首次按简化固定输入流程重放，在接触边界出现 3.61×10⁻⁸ 的广义速度差。按原闭环在每步左、右两侧执行实际动力学求值后，从初态再积分的纯臂位置、速度及时间误差均为零。带公开测量的有轮轨迹也按该流程通过整个时域的重放与独立闭链残差检查。[纯臂原序重放](runs/DUAL_V1_12_geometric_pure_60s/replay_actuator_recorded_forwards.json) · [公开测量原序重放](runs/DUAL_V1_13_geometric_public_60s/replay_actuator.json) · [公开测量闭链残差](runs/DUAL_V1_13_geometric_public_60s/dynamics_audit.json)

仅调两星角速度的飞轮对照在末端保留约 0.827 mm/s 相对线速度和 1.15×10⁻³ rad/s 关节速度。锁存目标相对基座的平移参考并加强构型阻尼后，转移的动量由飞轮持续储存。公开估计器第一次尝试在左侧锁紧后的 1.814 s 因实际载荷比 1.14803 停止。模型随后从公开接口力矩估计约束力偏置，两接口的实际载荷均回到门限内。`DUAL_V1_02_absolute` 的接触枚举类型异常保存了实际前缀，修复后的等效任务独立重启。双臂首条相对轨迹写出后曾遇到汇总账本替换错误，原回执与轨迹校验后重建账本，物理积分次数一致。[角速度对照](runs/DUAL_V1_04_wheels) · [公开测量失败](runs/DUAL_V1_06_public) · [账本修复回执](runs/DUAL_V1_01_relative/ledger_export_recovery.json)

公开测量工况登记了 4 ms 位姿采样周期、2 ms 传递时延、0.15 μm 位置标准差及 0.4 μrad 姿态标准差。接口力和力矩也按登记参数注入噪声。编码器和基座遥测使用理想测量值。目标在线状态由带测量时基的 EKF 生成，实际物理状态用于独立评估和安全拒绝。资格覆盖该对称工况及登记测量设置，更宽噪声和时延包络、其他惯量及现场部署仍待验证。[公开测量因果性与资格](qualification.json)

## 论文假设与本实现的对应

- Li 等使用自由漂浮捕获模型，将接近与速度同步分阶段，使用跃度层规划及柔顺捕获机构。本文实现采用实体配合点的持续运输速度和法向导纳，载荷及动量使用实际 MuJoCo 闭环读数。[Soft capture of rotating debris with free-floating space robot](https://www.sciencedirect.com/science/article/pii/S1270963826003366)
- Wang 等通过内部动量交换预测两臂造成的自由基座运动，并以视觉反馈重新规划分阶段顺序抓取。论文含数值仿真和地面平台试验，本文使用广义速度映射直接补偿基座漂移。[Trajectory planning of space robot for target capturing using momentum-based feedforward compensation](https://www.sciencedirect.com/science/article/pii/S0094576526002018)
- Gao 等在双臂已抓取的组合体中把闭链约束作为等式，将关节输入和接触力矩联合优化，并以数值仿真检查相对调节与姿态。可读预览未列全基座驱动和动量初始化；本文的无轮工况以零外力矩和关节执行器作为显式边界。[Nonlinear model predictive control for a dual-arm closed chain](https://www.sciencedirect.com/science/article/pii/S1270963826012319)
- Kojima 等在机械臂和 CMG 的仿真中研究内部角动量转移与基座姿态抑制。本文从实测动量给正交反作用飞轮定容，明确实际惯量与转速上限。[Adaptive Coordinated Control of Space Robot with Robotic Arm and CMG](https://www.sciencedirect.com/science/article/pii/S0273117726013979)
- Zhou 等仅用双臂关节在闭链内建立共同主轴旋转，随后的组合体稳定由推进器作用。本文的相对稳定档同样允许保留共旋，并增加由机械臂承担动量的绝对控制和有轮储存试验。[Fuel-Saving Postcapture Detumbling by Dual-Arm Space Robot](https://onlinelibrary.wiley.com/doi/10.1155/ijae/8667920)
- arXiv:2610.15491 以推进系统完成相对靠拢，使用两侧摩擦夹持，并将推进与反作用执行机构纳入任务模型。本文借鉴按阶段记录安全和持续达标时间，仿真保持自由基座和已知固定配合口。[Phase-Gated Constrained Reinforcement Learning](https://arxiv.org/html/2610.15491v1)
- Aghili 的方法主动驱动基座实现抓前对转与虚拟刚化。其数值例中有推进器平移和由推进器或飞轮实现的基座力矩。本文使用运输速度同步及分口载荷约束，推进器卸载属于另行建模的工况。[Grasping and Stabilizing Tumbling Objects with Rotating-Base Multi-Arm Space Manipulators](https://arxiv.org/html/2611.04176v1)

全部开发轨迹、失败前缀、独立回执与证据表均保存在该分支。[双臂台账](run_ledger.json) · [原 27 项及双臂证据](master_acceptance_matrix.json) · [复现](REPRODUCE.md)
