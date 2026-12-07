# Step 2 复现与只读验收

工作树根目录为 `dual-arm-home079-step2-loadfix-ablation-robust`。结果位于 `output/dual_arm_home079_step2`。同级两个历史工作树分别提供原基线和 Step 1 的已水合 Git LFS 数据。环境变量 `HOME079_STEP1_BASE_PROJECT` 和 `HOME079_STEP2_STEP1_PROJECT` 可指定其他只读核验位置。

## 已封存结果核验

使用指定的 `rltoorch` Python 3.9 和模拟依赖 NumPy 1.26.4、SciPy 1.11.2、MuJoCo 3.3.2。下例在命令局部设置数值依赖版本。

```powershell
$python = 'C:\Users\admin\.conda\envs\rltoorch\python.exe'
$step = 'output/dual_arm_home079_step2'
$runtime = Join-Path $env:TEMP 'home079-step2-runtime-cp39'
& $python -m pip install --target $runtime --only-binary=:all: --no-deps numpy==1.26.4 scipy==1.11.2
$env:PYTHONPATH = $runtime
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:PYTHONIOENCODING = 'utf-8'
& $python -B "$step/implementation/finalize.py" --verify
```

核验读取真实的原始块、输入配置、既有模型和冻结源码，并检查序列、三重回执、最后窗口、盲测哈希、总预算以及图表本体。该命令使用 0 个积分步。 [完成审计](completion_audit.json)

## 执行入口

`implementation/execute.py` 提供 `register`、`run CASE`、`replay CASE`、`--enable-second-latch-preload-relief` 和 `--controller-variant`。配置开关须与预注册案例匹配。`implementation/campaign.py phase2a|phase2b|phase2c` 按硬门推进，读取已有的操作回执避免重复积分。A03 的技术重试使用 `implementation/observer_retry.py` 入口，记录器修复摘要和原始失败回执在对应门目录。阶段依赖及 10 个固定盲测的实际参数见下列文件。 [计划](EXPERIMENT_PLAN.md) · [盲测冻结](blind_test_manifest.json) · [账本](run_ledger.json)

正式积分及重放的预算只用于本次独立实验。后续受控复现需另立隔离工作树和账本，并由人工确认。论文 Table II、Fig. 6 和 Table III 的中间数据与审计报告在本目录。 [报告](report.md)
