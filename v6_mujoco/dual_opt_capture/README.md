# 双臂联合捕获试验

独立分支以 `d9f5f1db08153aa3d6bee76ae90871a4cbb8b0ca` 为基线。冻结 XML、布局、20 s 共同抓后控制和物理门。控制器通过 Step 2 的公开数据包更新估计。搜索使用真实 MuJoCo 闭环，锁紧由原事件引擎及真值裁判执行。

使用具有 MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2 的可配置 Python 解释器。执行入口在数值库导入前设置候选进程单线程。Python 3.9 使用 Step 2 原有类型注解兼容加载器。

```powershell
python -m v6_mujoco.dual_opt_capture.run baseline
python -m v6_mujoco.dual_opt_capture.run probes --workers 8
python -m unittest discover -s tests/dual_opt_capture -v
python -m v6_mujoco.dual_opt_capture.run optimize --batches 1
python -m v6_mujoco.dual_opt_capture.run validate
```

`optimize` 每次在检查点加入一批或续做已有清单，最多每组、每种子 96 槽位。同一输入的有效缓存照计槽位。先通过两进程的独立一致性检查才会启用并发。默认研究目录为 `output/dual_opt_capture/seed1_v2`。在 `baseline`、`optimize` 等子命令前使用 `--study <directory>` 可指定目录。

```powershell
python -m v6_mujoco.dual_opt_capture.run evaluate --plan configs/dual_opt_capture/baseline_plan.json --id manual_B0 --case nominal --horizon short
```

物理评价在 `t=0` 创建独立真值和名义策略模型。短评覆盖 0–6 s 与第二锁后 2 s。B0 仍走 Step 2 的几何臂形恢复。B2/B3 的平滑参考由原两臂几何臂角定义。在自由阶段用两接口相对任务判秩，单锁时从 12 个漂浮速度分量中消元六维系统动量变化和实际模型六行焊约束，再用未锁接口任务判秩。真值只进入仿真、裁判与记录。臂形增量的零空间只保证该速度层模型下的任务残差，基座扰动和动态可行性由物理闭环评价。双锁后沿用 Step 2 抓后控制。

`progress.json` 记录在途预留、步数与缓存；`batches/` 保存固定批次和随机流。`results/` 是候选摘要，`runs/<id>/attempt_XX/` 保留每次尝试与校验索引。工作树内运行上述命令即可续做。仓库的 Git LFS 规则适用于研究轨迹。

完成选定检查点的名义验证后，可在同一目录复用冻结方案执行配对验证和读回。

```powershell
python -m v6_mujoco.dual_opt_capture.run ablations
python -m v6_mujoco.dual_opt_capture.run robustness
python -m v6_mujoco.dual_opt_capture.run longhold
python -m v6_mujoco.dual_opt_capture.run replay --include-joint --include-long
python -m tools.dual_opt_capture_figures --checkpoint 72
```

已有 72 槽位固定计划及 15 个配对压力试验见 [研究报告](../../output/dual_opt_capture/seed1_v2/report.md)。

## 同步柔顺捕获与末端力矩协调

```powershell
python -m v6_mujoco.dual_opt_capture.run optimal-sync
python -m tools.optimal_sync_detumbling_figures
python -m tools.optimal_sync_capture_media
```

该入口读取同一冻结物理场景，续做共同接近、联合位—形规划与渐进柔顺捕获、闭链末端力矩协调及锁后 20 s 保持。结果和复现环境见 [实验报告](../../output/dual_opt_capture/optimal_sync_detumbling/report.md)。
