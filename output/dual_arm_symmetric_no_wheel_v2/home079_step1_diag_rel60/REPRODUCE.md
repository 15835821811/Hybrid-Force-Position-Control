# Step 1 复现说明

当前结果存放于独立工作树 `dual-arm-home079-step1-diag-rel60`。所有命令均从该工作树的仓库根目录执行。已有历史轨迹的读取位置默认为同级 `dual-arm-home079-rerun` 工作树，可用 `HOME079_STEP1_BASE_PROJECT` 指定包含 `7fcdfcc` 原始 LFS 数据的基线工作树。环境依照此轮预注册使用指定的 `rltoorch` Python 可执行文件。 [注册](registration.json) · [完成审计](completion_audit.json)

## 对现有结果执行只读验收

```powershell
$python = 'C:\Users\admin\.conda\envs\rltoorch\python.exe'
$step = 'output/dual_arm_symmetric_no_wheel_v2/home079_step1_diag_rel60'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
& $python -B "$step/reproduce/finalize_step1.py" --verify
```

该命令复查基线文件 SHA-256 与 Git LFS OID、冻结源码指纹、E01 原始块索引与内容、资格与重放回执、预算和图文交付物，共用仓库原始校验函数，耗用 0 个积分步。图由逐帧数据生成，PNG 为 300 dpi。

## 在新工作树复现分析或正式试验

在新试验获准后，从 `7fcdfcc` 创建新的 `codex/` 分支及工作树，把当前 `reproduce/` 中的脚本复制到新工作树相同的结果路径，准备已经检出的基线数据。将 `HOME079_STEP1_BRANCH` 设为新分支，`HOME079_STEP1_BASE_PROJECT` 设为基线工作树。下面的时间登记从复现命令实际开始计时。阶段 A 使用指定解释器原有 NumPy 1.21.6、SciPy 1.11.2、MuJoCo 3.3.2 和 Matplotlib 3.8.0。

```powershell
$python = 'C:\Users\admin\.conda\envs\rltoorch\python.exe'
$step = 'output/dual_arm_symmetric_no_wheel_v2/home079_step1_diag_rel60'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:MPLBACKEND = 'Agg'
$env:HOME079_STEP1_SCRIPT_DIR = (Resolve-Path "$step/reproduce").Path
"import os,sys,time; sys.path.insert(0,os.environ['HOME079_STEP1_SCRIPT_DIR']); from audit_common import snapshot_baseline; snapshot_baseline(time.time())" | & $python -B -
& $python -B "$step/reproduce/audit_latch.py"
& $python -B "$step/reproduce/audit_inertial.py"
```

阶段 A 的载荷重建只对记录状态求值。A1 回放估计器的输入是原数据包，推进的是数据时间戳。机器人轨迹全程使用已有原始样本。

阶段 B 的 NumPy/SciPy 版本与基线解算环境对齐。将其安装为命令局部依赖，指定解释器继续使用同一路径。两个源码模块的类型注解由进程内载入器延迟求值，模型编译仍由仓库的 `MjModel.from_xml_string` 入口负责。`register` 会先读回 R01 的历史捕获指令与锁紧时序，通过后才生成注册。`run` 与 `replay` 各自要求尚未执行过的操作 ID 和符合预算的累计步数。

```powershell
$stepRuntime = Join-Path $env:TEMP 'home079-step1-runtime-cp39'
& $python -m pip install --target $stepRuntime --only-binary=:all: --no-deps numpy==1.26.4 scipy==1.11.2
$env:PYTHONPATH = $stepRuntime
& $python -B "$step/reproduce/run_relative60.py" register
& $python -B "$step/reproduce/run_relative60.py" run
& $python -B "$step/reproduce/run_relative60.py" replay
& $python -B "$step/reproduce/audit_relative.py"
```

三个绘图脚本的 `--figure-only` 从已校验数据重绘对应 PNG。复现时若要重绘，使用新工作树内的结果，以保留当前交付的文件哈希。机械公差、计算方法和原始轨迹定义见本轮报告。 [报告](report.md)
