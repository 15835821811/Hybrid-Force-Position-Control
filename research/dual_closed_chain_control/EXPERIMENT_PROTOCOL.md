# 仿真与复现协议

## 基线

先从冻结归档核对所选控制配置和模型身份。D0 和 D1 使用相同初态、接近参考、左右臂形、柔顺接触与锁紧条件。

```powershell
$taskPython = 'C:/Users/admin/.conda/envs/rltoorch/python.exe'
$frozenDeps = 'C:/Users/admin/.codex/worktrees/dual-arm-closed-chain-control/numerical-deps'
uv pip install --python $taskPython --target $frozenDeps 'numpy==1.26.4'
$env:PYTHONPATH = $frozenDeps
git lfs checkout 'output/dual_opt_capture/optimal_sync_detumbling/runs/shape_full_1-f5ee898d3e/**' 'output/dual_opt_capture/optimal_sync_detumbling/runs/coordinated_1-a7b3651180/**'
& $taskPython -m v6_mujoco.dual_closed_chain_control.run trial D0_nominal --method D0
& $taskPython -m v6_mujoco.dual_closed_chain_control.run trial D1_nominal --method D1
& $taskPython -m v6_mujoco.dual_closed_chain_control.run replay D0_nominal --check-frozen
& $taskPython -m v6_mujoco.dual_closed_chain_control.run replay D1_nominal --check-frozen
```

新归档位于 `output/dual_closed_chain_control`。全程记录力矩、事件、状态、约束、功率和传感包。原软焊和资格程序采用 2 ms RK4，保持资格检查第二锁后 18–20 s。账本逐次记录提交、代码散列、运行环境、积分步数和状态。
