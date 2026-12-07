# 复核冻结的物理模型

在仓库根目录运行以下命令。Windows 启动器使用 Python 3.10.19 和 MuJoCo 3.3.2。独立环境可通过 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指向相同版本的解释器及科学计算依赖。

```powershell
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_layout --verify
.\tools\run_s03r0.ps1 -m tools.symmetric_dual_views
```

第一条以零积分步重算候选筛查，核对选中位置、镜像映射和模型及网格哈希，再从层次化 XML 和仓库中的实体网格直接编译。第二条从冻结初态重绘 [三视图](figures)。渲染需要可用的 MuJoCo OpenGL 后端。
