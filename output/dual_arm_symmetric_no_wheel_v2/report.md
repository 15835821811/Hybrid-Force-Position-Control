# 正方体目标三轴平移、翻滚、双捕获与惯性消旋

在 0.50 m 基座正方体、0.30 m 目标正方体和 14 个关节电机的同一自由漂浮模型上，从目标三轴平移和三轴翻滚的 t=0 初态，完成双捕获、闭链载荷平衡和目标惯性消旋。名义和 2 ms 公开测量都通过了抓后固定的完整 60 s 角速度窗口。右臂优先和相对模式使用同一个六维初态分别运行。 [任务资格](qualification.json)

## 安装与共同工作空间

- 装配点在基座系 `(0.15407, ±0.25, 0) m`，两侧底座的安装面法线分别为 `+Y` 和 `−Y`。实体碰撞网格、连杆质心和惯性张量、关节转轴、肩肘腕和抓捕端在编译模型中按镜像映射核对。右臂为仿真镜像硬件候选。 [模型清单](cube_side_midpoints/model_manifest.json)
- 目标质心在 `B` 系 `(0.54, 0, 0) m`。实体接触板和锁紧点在目标本体系 `(0, ±0.15, 0) m`，板的外表面与原立方体侧面共面。Simulink 的 `system_875.xml` 将其 0.40 m 目标的对应点放在 `(0, ±0.20, 0) m`。本场景迁移侧面中点关系与对称安装比例，尺寸和惯性取仓库原正方体。 [仓库原模型](../../models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml)
- 18 组前方候选通过 15 组，`x=0.44 m` 的三组在翻滚接近中低于 40 mm 箱体间距门。冻结的 `x=0.54 m` 方案在最小任务奇异值与关节余量组合得分最高。初始箱体面间隔 140 mm，两侧工具初始法向间隔约 35 mm。几何筛查使用轴向基准，13 个运输快照的最小箱体间距 119.4 mm，最小任务奇异值 0.215。 [前方筛查](cube_side_midpoints/layout_screening.json)
- 在 `X/Y/Z` 各 `−50、0、+50 mm` 的 27 点网格上，分别组合名义姿态和绕三轴各 `±8°` 的姿态。189/189 组均通过三个接近时刻的双臂位姿、自由基座耦合速度、关节行程及实体间隙检查。全网格最小箱体间距 50.2 mm，剩余关节行程至少 23.8°。 [共同工作空间](cube_side_midpoints/workspace.json)
- 编译模型的 14 个执行器专用于关节，基座与目标是两个自由体，两个实体接口软焊接初始关闭。基座和目标惯量分别为 `(20.8333, 20.8333, 20.8333)` 与 `(0.30, 0.30, 0.30) kg·m²`，外力数组全程为零。 [正视](cube_side_midpoints/figures/initial_front.png) · [俯视](cube_side_midpoints/figures/initial_top.png) · [侧视](cube_side_midpoints/figures/initial_side.png)

## 六维初始运动与目标质量

| 初始量 | 物理值 |
| --- | --- |
| 目标自由体质量 | 20 kg，编译后平移质量矩阵为 `20 I₃` |
| 目标三个主惯量 | `(0.30, 0.30, 0.30) kg·m²` |
| 世界系目标线速度 | `(4, 1, −2) mm/s`，范数 4.583 mm/s |
| 目标本体系角速度 | `(0.020, 0.0759934, −0.015) rad/s`，范数 0.080 rad/s |
| 初始基座线速度和角速度 | 六个分量均为 0 |

捕获期限 4 s 内的自由平移估计在三轴分别为 16、4、8 mm，13 个接近与同步快照的最大接口运输速度为 6.73 mm/s，剩余关节行程至少 0.627 rad，最小非预期碰撞间隙余量 9.20 mm。B02 实际双锁紧前，目标在基座系的最大逐轴位移为 `(8.27, 0.66, 3.08) mm`。 [六维初态与动态筛查](cube_side_midpoints/spatial_initial_state.json) · [实际三轴曲线](cube_side_midpoints/runs/B02_spatial_nominal20/spatial_kinematics.png)

## 闭环结果

锁紧时间为从 t=0 起算。每次锁紧均以 21 帧核对同一 40 ms 窗口的实际接触与位置、姿态、线速度、角速度四门。惯性保持预登记为 `[t_c+20 s, t_c+80 s]`，`t_c` 为第二侧锁紧时间。角速为世界系三轴范数。

| 工况 | 锁紧顺序和时间 | 验收窗口 | 目标角速峰值 | 最长连续达标 | 资格 |
| --- | --- | --- | ---: | ---: | --- |
| 名义抓后 20 s | 左 1.770 s，右 1.970 s | 19.970–21.970 s | 0.001450°/s | 7.358 s | [B02](cube_side_midpoints/runs/B02_spatial_nominal20/qualification.json) |
| 名义长试验 | 左 1.770 s，右 1.970 s | 21.970–81.970 s | 0.000887°/s | 67.358 s | [C02](cube_side_midpoints/runs/C02_spatial_nominal60/qualification.json) |
| 2 ms 公开测量长试验 | 左 1.768 s，右 1.958 s | 21.958–81.958 s | 0.000945°/s | 67.372 s | [D02](cube_side_midpoints/runs/D02_spatial_public60/qualification.json) |
| 右臂先捕获 | 右 1.774 s，左 1.972 s | 19.972–21.972 s | 0.001450°/s | 7.358 s | [E03](cube_side_midpoints/runs/E03_spatial_right_first/qualification.json) |

公开测量从第二锁紧到进入角速门用时 12.628 s，此后直至终点持续达标。固定窗口内姿态相对一次锁存参考最大偏差为 0.003507°，基座角速峰值 0.088183°/s。公开轨迹的峰值实际接口载荷比 0.7960，最大关节加速度 3.6229 rad/s²。 [核心曲线](cube_side_midpoints/runs/D02_spatial_public60/physical_curves.png) · [三轴曲线](cube_side_midpoints/runs/D02_spatial_public60/spatial_kinematics.png) · [名义全程视频](cube_side_midpoints/runs/C02_spatial_nominal60/full_fixed_world.mp4) · [公开测量全程视频](cube_side_midpoints/runs/D02_spatial_public60/full_fixed_world.mp4)

公开测量全程最小箱体间距 120.6 mm，最小剩余关节行程 35.1°。基座系中，目标质心相对其初始位置的最大逐轴偏移为 `(11.87, 0.66, 12.28) mm`。世界系中基座质心 `x` 在 −0.399 至 12.460 mm 之间，目标质心 `x` 在 0.5400 至 0.5530 m 之间。 [任务资格](qualification.json)

相对模式单独从 t=0 运行。抓后 20 s 试验末段 `[19.970, 21.970] s` 的相对角速峰值 `2.20e−7 rad/s`，扣除基座运输项的相对线速峰值 `8.28e−8 m/s`，相对固定关节参考的最大偏差 `2.53e−6 rad`。该模式采用 G5 相对指标。 [相对试验](cube_side_midpoints/runs/R02_spatial_relative20/qualification.json)

## 动量、能量与重放

公开轨迹初始总线动量为 `(0.080, 0.020, −0.040) kg·m/s`，关于系统质心的初始总角动量为 `(0.005828, 0.043443, 0.005479) kg·m²/s`。组合体质心自由平移。下表列出各组以同一系统质心为参考的终点世界 `+Y` 分量。原记录包含三轴。

| 刚体组 | 自旋 | 轨道 | 合计（kg·m²/s） |
| --- | ---: | ---: | ---: |
| 基座 | 0.03172162 | 0.00103954 | 0.03276116 |
| 左臂 | 0.00009441 | 0.00273551 | 0.00282992 |
| 右臂 | 0.00006670 | 0.00283697 | 0.00290368 |
| 目标 | −0.00000028 | 0.00494874 | 0.00494846 |

公开测量总线动量与总质心角动量最大漂移分别为 `4.80e−8 kg·m/s` 和 `3.45e−7 kg·m²/s`，相对漂移分别为 `5.24e−7` 和 `7.81e−6`。电机做功 `+4.067 mJ`，内部被动项 `−5.218 mJ`，软锁紧 `+0.0183 mJ`，接触及限位 `−0.0278 mJ`。动能变化 `−1.1306 mJ`，按区间两端功率积分的余额 `+0.0302 mJ`。 [动量与能量原值](cube_side_midpoints/runs/D02_spatial_public60/qualification.json)

从原初态执行器重放 40,979 步，状态、加速度与时间差均为零。归档的 40,980 个公开测量包包含末帧，重放 40,979 次决策的力矩差和估计差均为零。全动力学广义力残差 `1.95e−11`，正则化闭链残差 `4.44e−16`。有限站点间距产生的软焊接数值力偶峰值为 `2.71e−4 N·m`，合力为零，分解后的剩余力矩最大分量 `1.88e−14 N·m`。早期轴向工况的 F01 附加零合力矩断言及其后续复核 F02 均保留。 [MuJoCo 3.3.2 源码](https://github.com/google-deepmind/mujoco/blob/3.3.2/src/engine/engine_core_constraint.c#L500-L550) · [F01 记录](operations/F01_replay_public/result.json) · [F03 闭链复核](operations/F03_replay_spatial_public/closed_dynamics.json) · [执行器重放](operations/F03_replay_spatial_public/replay_actuator.json) · [控制时序重放](operations/F03_replay_spatial_public/replay_control_time.json)

## 历史证据和预算

原 27 项逐项比对，状态变化为 0。V2 累计 11/12 次正式试验，其中六维初态用 5 次，先前轴向与斜轴工况用 6 次。累计 363,809/3,000,000 步，其中正式闭环 240,844 步、执行器重放 122,965 步。R1/R2 和原总纲证据可追溯，早期后表面布局单独归档。 [原 27 项表](../g1_r2_engineering_closure/acceptance/after/master_acceptance_matrix.json) · [早期布局](rectangular_rear_port_preflight/model_manifest.json) · [轴向与斜轴资格](axial_trial_qualification/qualification.json) · [账本](run_ledger.json)
