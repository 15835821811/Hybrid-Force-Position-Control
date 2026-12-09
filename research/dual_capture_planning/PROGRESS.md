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
