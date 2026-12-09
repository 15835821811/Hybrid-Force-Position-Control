# 执行进度

2026-12-09 从冻结提交 7654797f 建立 `research/dual-arm-capture-detumbling-planning`。原仓库的现有研究工作树与未提交资料保持在各自工作树。阶段 1 进行中，R01 已登记。

冻结入口的参考报告在 `output/dual_opt_capture/optimal_sync_detumbling/report.md`。R01 结果和预约使用 `output/dual_capture_planning/p0_reproduction/progress.json`。
## 阶段 1 完成

任务文档 SHA-256 为 `b14b81243d969e2f36d95484a9c4bcc9fe2d0777c9a58a3e2057a1d47bda2632`。检查了冻结实现、物理模型、配置、原报告、归档和重放工具。

| 要素 | 来源与验证 |
| --- | --- |
| 500 kg 基座、20 kg 目标、0.08 rad/s、2 ms RK4 | `configs/dual_opt_capture/scene_contract.json`；冻结 scene 和 layout 摘要与安装环境约束通过 12 项原测试。 |
| 自由漂浮、活动焊消元、臂形 | `dual_chain/dynamics.py`、`dual_opt_capture/fusion.py`、`plan.py`；原仿射广义雅可比、几何臂形参考和关节运动门。 |
| 连续入触、测量和协同消旋 | `dual_opt_capture/synchronized.py`、`detumbling.py`；纯参考曲线、导纳状态和双锁力矩分配区分记录。 |
| 资格门与动力学证据 | `symmetric_dual/engine.py`、`symmetric_dual/evaluate.py`、`dual_chain/engine.py`；捕获 6 s、40 ms 确认、原载荷、力矩、碰撞和保持窗。 |
| 原搜索、报告和独立重放 | `dual_opt_capture/optimal_run.py`、`optimal_evidence.py`、`tools/symmetric_dual_replay.py`；R01 通过 32 项比对并复现 10 ms 失败。 |

下一阶段以 R01 名义原始快照验证统一运动学、冲击及刚体共旋投影。快照只在从未积分的独立分析实例中前向重算。

## 阶段 2 完成

使用 R01 真实轨迹的初态、首锁前一拍、单锁、双锁和保持末端五个快照做独立前向计算。广义受力最大残差 `1.24e-12`，动量分解差 `1.12e-16`，相对能量差 `6.08e-18 J`，接口平移雅可比中心差分最大差 `2.57e-10`。三种模式的理想切空间维数为 26、20、14。两个双锁快照中可激励的共同锁后内部关节秩均为 8。三项合成冲击和活动约束单元检查通过。

第一次闭链诊断发生单口尺度向量与双口矩阵广播错误。复算使用左右口各一套物理尺度，全部断言通过。结果在 `output/dual_capture_planning/p0_reproduction/model_checks.json`。

## 阶段 3 完成

R02 完整执行 11,975 步。新轨迹入口在冻结参考退化下，位置、广义速度和 14 路力矩命令的逐样本最大差均为零，逐口触锁与确认事件完全一致，20 s 保持通过。轨迹端点和两个方向的时差通过单元检查。结果、有效配置和原始索引在 `output/dual_capture_planning/reference_regression`。

## 阶段 4 完成

实际搜索 18 条新名义轨迹，外加复用 R02 等价锚点。确定设计与两轮模式试探均按登记执行，名义搜索新增 206,127 步。实际 18／19 个采样点通过双锁与保持资格。+34 ms 候选在原关节加速度门停止，完整失败记录保存在批次与原始索引中。R03 对三条不同的代表参考完成独立积分。

首次复核程序将连续事件载荷与离散事件一并按浮点完全相等核对，造成 P0 复核误判。采用触锁时间、计数、确认资格完全一致及连续物理量预登记数值容差后，基于同一份归档重算，P0–P4 全部通过。原复核结果保存在 `nominal_initial_recheck.json`，修正复核存于 `nominal.json`。物理资格判定和原始轨迹一致。

## 阶段 5 完成

P0–P4 的代表解、实际指标和经验前沿已登记。P1/P2、P3/P4 各自选择同一参考并复用同一条独立复核，在任务对照中保留五种方法。P4 在名义工况呈现锁前冲量、捕获主窗峰值载荷和抓后积分的减小，同时完整任务时间增加。两侧 ±34 ms 多出实际单锁间隔及失败信息，详见 RESULTS.md。按冻结验证方案进入 R04 的 16 组单因素和 3 组联合随机工况。

## 阶段 6 完成

R04 与 R04-B 的所有登记批次已结算。验证主组 57 条独立轨迹，压力边界组 24 条。依据原始资格复核捕获、保持与硬门；汇总按资格码保留完成积分后仍未通过保持的样本。SLSQP 内部迭代出现原控制器的边界裁切提示，实际资格按同一仿真和力矩／加速度门读取。结果和失败机制详见 RESULTS.md。
