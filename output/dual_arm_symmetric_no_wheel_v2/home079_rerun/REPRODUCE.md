# 复现 0.79 m 镜像起始构型的双臂试验

使用 Python 3.10.19、MuJoCo 3.3.2、FFmpeg 和 FFprobe，从仓库根目录运行。Windows 启动器 `tools/run_s03r0.ps1` 支持以 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指定匹配环境。

获取归档的轨迹块与视频，再核验场景、两个测量入口、五次闭环和公开测量工况的重放交付物。

```powershell
git lfs pull --include "output/dual_arm_symmetric_no_wheel_v2/home079_rerun/**,output/full_chain_v2/runs/R01_V2_02_continuous_sync/raw/block_00000.npz"
.\tools\run_s03r0.ps1 -m tools.dual_arm_home_layout --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 smoke
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign smoke
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_audit --verify-only
```

需要重新积分时，使用以运行源提交 `b568bf7` 为起点的新工作树。每次正式运行均读取同一个模型的 `single_arm_home` 关键帧，并从 `t = 0` 开始。先登记新的独立账本，成功的名义 20 s 工况为后续试验冻结接近时序。

```powershell
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign nominal20
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign nominal60
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign public60
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign swapped20
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign relative20
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign replay
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign media --name C01_home079_nominal60
.\tools\run_s03r0.ps1 -m tools.dual_arm_home079_campaign media --name D01_home079_public60
```

每个 `raw/index.json` 记录所有数值块的行数、类型和 SHA-256。原始数据末行是仿真终点。完整视频覆盖起始构型、接近、双锁紧和整个 60 s 保持窗口。 [资格核验](qualification.json) · [独立账本](run_ledger.json)
