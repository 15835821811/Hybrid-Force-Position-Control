# 复现带三轴平移和翻滚的双捕获

在仓库根目录使用 Python 3.10.19、MuJoCo 3.3.2。Windows 启动器 `tools/run_s03r0.ps1` 可以通过 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指向匹配环境。原始轨迹块和视频使用 Git LFS。

以下命令核验已归档的布局筛查、局部共同工作空间、测量与控制接口，以及全部试验和重放交付物的指纹。

```powershell
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_layout --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_workspace --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_spatial --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 smoke
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_finalize --verify-only
```

正式运行沿用冻结正方体模型，从同一个六维初态的 t=0 开始。下列是本轮实际执行顺序，已有归档可用上面的只读命令复核。完整重跑需要独立于本轮剩余额度的预算，运行编号与账本均按授权登记。 [六维初态](cube_side_midpoints/spatial_initial_state.json) · [账本](run_ledger.json)

```powershell
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 nominal20 --motion spatial --name B02_spatial_nominal20
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 nominal60 --name C02_spatial_nominal60 --seed-trial B02_spatial_nominal20
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 public60 --name D02_spatial_public60 --seed-trial B02_spatial_nominal20
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 swapped20 --name E03_spatial_right_first --seed-trial B02_spatial_nominal20
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 relative20 --name R02_spatial_relative20 --seed-trial B02_spatial_nominal20
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_replay D02_spatial_public60 --receipt F03_replay_spatial_public
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_media D02_spatial_public60
```

渲染使用 MuJoCo OpenGL、FFmpeg 和 FFprobe。每条试验的模型、配置、原始轨迹索引、停止与锁紧事件、资格和媒体位于对应 `runs` 子目录。原始索引逐块核对 SHA-256，末行记录终止状态。 [F03 重放记录](operations/F03_replay_spatial_public)
