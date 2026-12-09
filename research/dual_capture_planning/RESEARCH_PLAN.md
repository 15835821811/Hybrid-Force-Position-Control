# 考虑抓后消旋性能的双臂捕获规划

研究对象为自由漂浮双臂空间机器人在合成翻滚目标上的低冲击捕获与抓后相对运动衰减。任务定义见用户提供的《考虑抓后消旋性能的自由漂浮双臂空间机器人低冲击捕获轨迹与构型优化》。冻结提交为 `7654797f5dd051eaade6d20aebb86966914d801e`。

| 阶段 | 交付和判据 |
| --- | --- |
| 1 | 核对物理场景、控制器、原裁判和证据链。用冻结入口完成 P0 重新积分及重放，对照原报告。 |
| 2 | 建立 26 维速度模型、相对雅可比、活动约束投影、冲量与抓后相对动能账，并用数值检验验证。 |
| 3 | 实现独立位姿、时序及臂形参考接口。验证端点连续性和与冻结策略的等价退化。 |
| 4 | 登记预算后实施确定性搜索和连续参数优化。每个正式候选由资格裁判复核。 |
| 5 | 采用同一模型、控制律、尺度和约束进行 P0–P4 对照，报告合格样本的经验 Pareto 前沿。 |
| 6 | 冻结代表方案及验证集，开展单因素、联合随机及 10 ms 延迟配对，记录成功率和失败。 |
| 7 | 复核重放、守恒、预测误差及图表，编写研究报告并对照全部验收条件。 |

初始科学假设见任务文档第 3 节。P4 优于 P0、同步与异步的优劣及多工况外推均待检验。

## 复现入口及数据位置

使用冻结环境 Python 3.9.18 与 `configs/dual_capture_planning/requirements.txt` 列出的依赖。在研究工作树根目录执行以下命令。例中重新积分使用新的目录，已有实验的预约、失败及原始轨迹仍可查证。

```powershell
$capturePython = 'E:\桌面\dual-arm-joint-optimal-capture\.venv\Scripts\python.exe'
& $capturePython -m unittest discover -s tests/dual_opt_capture -v
& $capturePython -m unittest discover -s tests/dual_capture_planning -v
& $capturePython -m v6_mujoco.dual_opt_capture.run --study output/dual_capture_planning/recreated/p0 optimal-sync
& $capturePython -m tools.dual_capture_planning_p0 --study output/dual_capture_planning/recreated/p0
& $capturePython -m v6_mujoco.dual_capture_planning.run --baseline output/dual_capture_planning/recreated/p0 model-check --output output/dual_capture_planning/recreated/model_checks.json
& $capturePython -m v6_mujoco.dual_capture_planning.run --baseline output/dual_capture_planning/recreated/p0 equivalence --output output/dual_capture_planning/recreated/reference
& $capturePython -m v6_mujoco.dual_capture_planning.run --baseline output/dual_capture_planning/recreated/p0 nominal --study output/dual_capture_planning/recreated/campaign --reference-check output/dual_capture_planning/recreated/reference
& $capturePython -m v6_mujoco.dual_capture_planning.run --baseline output/dual_capture_planning/recreated/p0 validation --from-study output/dual_capture_planning/recreated/campaign --study output/dual_capture_planning/recreated/campaign/heldout --reference-check output/dual_capture_planning/recreated/reference
& $capturePython -m v6_mujoco.dual_capture_planning.run --baseline output/dual_capture_planning/recreated/p0 validation --from-study output/dual_capture_planning/recreated/campaign --study output/dual_capture_planning/recreated/campaign/boundaries --reference-check output/dual_capture_planning/recreated/reference --config configs/dual_capture_planning/boundary.json
```

在当前已有的归档上，以下入口使用默认研究目录复核名义结果并生成图表。

```powershell
& $capturePython -m tools.dual_capture_planning_replay
& $capturePython -m tools.dual_capture_planning_certification
& $capturePython -m tools.dual_capture_planning_lock_assay
& $capturePython -m tools.dual_capture_planning_figures
& $capturePython -m tools.dual_capture_planning_analysis
```

`campaign.json` 记录模型、固定控制器、代码内容、环境和归一化尺度。每个物理候选有预登记 `job.json`、有效配置、仿真状态、资格 JSON 和分析收据。完整数值数组保存在本地研究工作树的 `runs/capture/raw/`，其块顺序、类型、维度及 SHA-256 在 Git 跟踪的索引内。读取或独立重放时先校验索引与各数据块。保留提交用于恢复可读的证据与代码，新的仿真目录用于重新生成大块数据。
