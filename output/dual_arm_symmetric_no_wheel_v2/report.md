# 原正方体双臂侧面捕获与惯性消旋

在 0.50 m 基座正方体、0.30 m 目标正方体和 14 个关节电机的同一自由漂浮模型上，从 t=0 完成顺序接触、双侧锁紧、闭链载荷平衡和目标惯性消旋。名义与 2 ms 公开测量试验都通过了抓后固定的完整 60 s 角速度窗口。右臂先捕获、同幅值斜轴翻滚和独立相对消旋也通过。 [任务资格](qualification.json)

## 安装与共同工作空间

- 装配点在基座系 `(0.15407, ±0.25, 0) m`，两侧底座的安装面法线分别为 `+Y` 和 `−Y`。实体碰撞网格、连杆质心和惯性张量、关节转轴、肩肘腕和抓捕端在编译模型中按镜像映射核对。右臂为仿真镜像硬件候选。 [模型清单](cube_side_midpoints/model_manifest.json)
- 目标质心在 `B` 系 `(0.54, 0, 0) m`。实体接触板和锁紧点在目标本体系 `(0, ±0.15, 0) m`，板的外表面与原立方体侧面共面。Simulink 的 `system_875.xml` 将其 0.40 m 目标的对应点放在 `(0, ±0.20, 0) m`。本场景迁移侧面中点关系与对称安装比例，尺寸和惯性取仓库原正方体。 [仓库原模型](../../models/flexiv_rizon4s_n206_g1_physical_latch_scene.xml)
- 18 组前方候选通过 15 组，`x=0.44 m` 的三组在翻滚接近中低于 40 mm 箱体间距门。冻结的 `x=0.54 m` 方案在最小任务奇异值与关节余量组合得分最高。初始箱体面间隔 140 mm，两侧工具初始法向间隔约 35 mm。13 个名义运输快照的最小箱体间距 119.4 mm，最小任务奇异值 0.215。 [前方筛查](cube_side_midpoints/layout_screening.json)
- 在 `X/Y/Z` 各 `−50、0、+50 mm` 的 27 点网格上，分别组合名义姿态和绕三轴各 `±8°` 的姿态。189/189 组均通过三个接近时刻的双臂位姿、自由基座耦合速度、关节行程及实体间隙检查。全网格最小箱体间距 50.2 mm，剩余关节行程至少 23.8°。名义翻滚轴穿过两块板的中心，中心直线运输速度为零，接口姿态仍以 0.08 rad/s 转动。斜轴回归包含非零直线运输。 [共同工作空间](cube_side_midpoints/workspace.json)
- 编译模型的 14 个执行器专用于关节，基座与目标是两个自由体，两个实体接口软焊接初始关闭。基座和目标惯量分别为 `(20.8333, 20.8333, 20.8333)` 与 `(0.30, 0.30, 0.30) kg·m²`，外力数组全程为零。 [正视](cube_side_midpoints/figures/initial_front.png) · [俯视](cube_side_midpoints/figures/initial_top.png) · [侧视](cube_side_midpoints/figures/initial_side.png)

## 闭环结果

锁紧时间为从 t=0 起算。每次锁紧均以 21 帧核对同一 40 ms 窗口的实际接触与位置、姿态、线速度、角速度四门。惯性保持预登记为 `[t_c+20 s, t_c+80 s]`，`t_c` 为第二侧锁紧时间。角速为世界系三轴范数。

| 工况 | 锁紧顺序和时间 | 验收窗口 | 目标角速峰值 | 最长连续达标 | 资格 |
| --- | --- | --- | ---: | ---: | --- |
| 名义抓后 20 s | 左 1.768 s，右 1.976 s | 19.976–21.976 s | 0.000798°/s | 7.464 s | [B01](cube_side_midpoints/runs/B01_cube_nominal20/qualification.json) |
| 名义长试验 | 左 1.768 s，右 1.976 s | 21.976–81.976 s | 0.000488°/s | 67.464 s | [C01](cube_side_midpoints/runs/C01_cube_nominal60/qualification.json) |
| 2 ms 公开测量长试验 | 左 1.772 s，右 1.986 s | 21.986–81.986 s | 0.000576°/s | 67.476 s | [D01](cube_side_midpoints/runs/D01_cube_public60/qualification.json) |
| 右臂先捕获 | 右 1.770 s，左 1.968 s | 19.968–21.968 s | 0.000798°/s | 7.464 s | [E01](cube_side_midpoints/runs/E01_cube_right_first/qualification.json) |
| 翻滚轴偏转 7° | 左 1.770 s，右 1.966 s | 19.966–21.966 s | 0.000798°/s | 7.464 s | [E02](cube_side_midpoints/runs/E02_cube_oblique_spin/qualification.json) |

公开测量从第二锁紧到进入角速门用时 12.524 s，此后直至终点持续达标。固定窗口内姿态相对一次锁存参考最大偏差为 0.001935°，基座角速峰值 0.048601°/s。六条正式轨迹的最大实际接口载荷比 0.7986，最大关节加速度 3.6762 rad/s²。 [核心曲线](cube_side_midpoints/runs/D01_cube_public60/physical_curves.png) · [名义全程视频](cube_side_midpoints/runs/C01_cube_nominal60/full_fixed_world.mp4) · [公开测量全程视频](cube_side_midpoints/runs/D01_cube_public60/full_fixed_world.mp4)

公开测量全程最小箱体间距 114.9 mm，最小关节行程余量 37.6°。基座世界 `x` 坐标范围为 −0.235 至 0.620 mm，目标世界 `x` 坐标范围为 0.5340 至 0.5411 m。三轴位置范围按试验记录。 [任务资格](qualification.json)

相对模式单独从 t=0 运行。抓后 20 s 试验末段 `[19.976, 21.976] s` 的相对角速峰值 `1.75e−7 rad/s`，扣除基座运输项的相对线速峰值 `6.44e−8 m/s`，相对固定关节参考的最大偏差 `7.19e−7 rad`。该模式采用 G5 相对指标。 [相对试验](cube_side_midpoints/runs/R01_cube_relative20/qualification.json)

## 动量、能量与重放

公开测量轨迹初始总角动量为 `(0, 0.024, 0) kg·m²/s`。下表列出各组以同一系统质心为参考的终点世界 `+Y` 分量。原记录包含三轴。

| 刚体组 | 自旋 | 轨道 | 合计（kg·m²/s） |
| --- | ---: | ---: | ---: |
| 基座 | 0.0176691 | 0.0005630 | 0.0182320 |
| 左臂 | 0.0000439 | 0.0015127 | 0.0015565 |
| 右臂 | 0.0000441 | 0.0015183 | 0.0015623 |
| 目标 | 0.00000018 | 0.00264892 | 0.00264910 |

公开测量总线动量与总质心角动量最大漂移分别为 `4.76e−8 kg·m/s` 和 `3.27e−7 kg·m²/s`。角动量相对漂移 `1.36e−5`，零初始线动量的相对比值无定义。电机做功 `+3.892 mJ`，内部被动项 `−4.870 mJ`，软锁紧 `+0.0208 mJ`，接触及限位 `−0.0229 mJ`。动能变化 `−0.9505 mJ`，按区间两端功率积分的余额 `+0.0297 mJ`。 [动量与能量原值](cube_side_midpoints/runs/D01_cube_public60/qualification.json)

F01 在额外的零合力矩断言处结束。有限间距的站点软焊接，其平移雅可比作用于两个略有分离的点，产生短暂数值力偶。F02 独立重算的力偶峰值为 `2.65e−4 N·m`，合力为零，扣除该项后的力矩最大分量 `2.14e−14 N·m`。全动力学广义力残差 `1.57e−11`，正则化焊接约束残差 `7.43e−16`。原输入重放的状态、加速度、时间差为零，公开测量包重决策的力矩和估计差也为零。 [MuJoCo 3.3.2 源码](https://github.com/google-deepmind/mujoco/blob/3.3.2/src/engine/engine_core_constraint.c#L500-L550) · [F01 记录](operations/F01_replay_public/result.json) · [闭链复核](operations/F02_replay_public/closed_dynamics.json) · [执行器重放](operations/F02_replay_public/replay_actuator.json) · [控制时序重放](operations/F02_replay_public/replay_control_time.json)

## 历史证据和预算

原 27 项逐项比对，状态变化为 0。本轮独立的正式试验 6/12 次，共 207,910/3,000,000 个积分步，其中正式闭环 125,924 步、两次执行器重放 81,986 步。R1/R2 和原总纲证据可追溯，早期后表面布局单独归档。 [原 27 项表](../g1_r2_engineering_closure/acceptance/after/master_acceptance_matrix.json) · [早期布局](rectangular_rear_port_preflight/model_manifest.json) · [账本](run_ledger.json)
