# 复现正方体侧面中点双捕获

在仓库根目录使用 Python 3.10.19、MuJoCo 3.3.2。Windows 启动器 `tools/run_s03r0.ps1` 可以通过 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指向匹配环境。原始轨迹块和视频使用 Git LFS。

以下命令核验已归档的布局筛查、局部共同工作空间、测量与控制接口，以及全部试验和重放交付物的指纹。

```powershell
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_layout --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_workspace --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 smoke
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_finalize --verify-only
```

正式运行沿用冻结模型，自 t=0 开始。长试验和换序回归复用 B 的冻结参数。每次运行使用不同任务编号，正式闭环与执行器重放计入账本。

```powershell
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 nominal20 --name B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 nominal60 --name C02_reproduce --seed-trial B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 public60 --name D02_reproduce --seed-trial B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 swapped20 --name E03_reproduce --seed-trial B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 oblique20 --name E04_reproduce --seed-trial B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_v2 relative20 --name R02_reproduce --seed-trial B02_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_replay D02_reproduce --receipt F03_reproduce
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_media D02_reproduce
```

渲染使用 MuJoCo OpenGL、FFmpeg 和 FFprobe。每条试验的模型、配置、原始轨迹索引、停止与锁紧事件、资格和媒体位于对应 `runs` 子目录。原始索引逐块核对 SHA-256，末行记录终止状态。 [F02 重放记录](operations/F02_replay_public)
