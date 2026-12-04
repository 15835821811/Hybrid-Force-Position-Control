# 双臂捕获和绝对消旋复现

使用 `codex/dual-arm-absolute-detumbling-v1` 工作树和 `tools/run_s03r0.ps1` 固定的 Python、MuJoCo、SciPy 环境。LFS 文件包括原始数字轨迹和整段仿真视频。

```powershell
git lfs pull --include='output/dual_arm_v1/**'
.\tools\run_s03r0.ps1 -m tools.dual_arm_replay DUAL_V1_12_geometric_pure_60s --receipt-tag local01
.\tools\run_s03r0.ps1 -m tools.dual_arm_replay DUAL_V1_13_geometric_public_60s --receipt-tag local01
.\tools\run_s03r0.ps1 -m tools.dual_arm_media DUAL_V1_13_geometric_public_60s --output-name media_local01
.\tools\run_s03r0.ps1 -m tools.dual_arm_finalize
```

固定输入重放从每个 `model.xml` 和登记初态构建独立模型，以 `command_executed` 判断实际积分的力矩。按照原始事件激活每个机械接口，比对 `qpos`、`qvel`、时间、双锁状态和碰撞掩码。重放和重新渲染使用独立文件名保留原回执。

新正式尝试使用新的 `--name`。纯双臂绝对控制使用 14 个关节，飞轮模型另加 3 个实际铰轴驱动。飞轮容量由登记的纯双臂轨迹动量计算。对照工况以相同物理模型分别关闭法向导纳或关节构型次任务。

```powershell
.\tools\run_s03r0.ps1 -m tools.dual_arm_v1 run --mode absolute --post 60 --name DUAL_ABSOLUTE_LOCAL_01
.\tools\run_s03r0.ps1 -m tools.dual_arm_v1 run --mode wheels --sensing public --post 60 --momentum-source DUAL_V1_12_geometric_pure_60s --name DUAL_PUBLIC_LOCAL_01
```
