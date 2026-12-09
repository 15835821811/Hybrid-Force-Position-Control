# 仿真与复现协议

## 冻结配对

冻结源提交为 7654797f5dd051eaade6d20aebb86966914d801e。软件使用已查证的 MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2 和单线程数值库。原始 D0、D1 分别与冻结归档作逐拍复验。配对套件的所有方法先走同一个捕获适配和数值日志路径，第二锁后的首个公开包才进入各方法控制。只在研究目录做事件和资格附加核对。冻结物理步长为 2 ms，原 20 s 保持资格窗口为第二锁后 18–20 s。

```powershell
$taskPython = 'C:/Users/admin/.conda/envs/rltoorch/python.exe'
$frozenDeps = 'C:/Users/admin/.codex/worktrees/dual-arm-closed-chain-control/numerical-deps'
uv pip install --python $taskPython --target $frozenDeps 'numpy==1.26.4'
$env:PYTHONPATH = $frozenDeps
& $taskPython -m v6_mujoco.dual_closed_chain_control.run trial F_D5_nominal --method D5
& $taskPython -m v6_mujoco.dual_closed_chain_control.run prefix F_D5_nominal F_D1_nominal
& $taskPython -m v6_mujoco.dual_closed_chain_control.run replay F_D5_nominal
```

完整登记在 [正式套件](../../configs/dual_closed_chain_control/formal_suite.json)。完工证据位于输出目录的各试验注册和物理积分账本。已有编号的结果保留，需要重跑时采用新编号。独立固定输入重放从原始初态积分。公开包重放只重新计算决策。两种复核都使用实际运行配置记录，并权责隔离于控制器。纯瞬时诊断使用轨迹样本上重算与有限差分，不作为完整轨迹复现。

## 工况和时间窗

名义条件覆盖 D0–D5、三组 D5 反向消融和一次 D5 的 4 ms 优化更新。4 ms 配置在交替物理步保持上一命令，每个 2 ms 物理拍仍检查同一硬安全层，在安全门失败时按原回退机制选择候选。固定 D1 和 D5 组成压力工况配对。压力工况继承冻结的 10 ms 延迟、质量和惯量同增 25%、公开 2 ms 测量场景。新增五组偏差预先记录于 [压力配置](../../configs/dual_closed_chain_control/pressure.json)。两方法同时采用同一真值参数、同一公开传感器和同一名义模型，保留冻结准入、参考与软焊参数。

捕获资格记录真实双锁和原资格门。抓后资格在真实双锁样本中按冻结硬限制及 20 s 保持检查，全任务资格为两部分的交集。所有捕获失败纳入完整任务分母。满窗指标以锁后 2 s 和 20 s 为界，第二锁样本为共同初态。载荷另报告第二锁后首个控制样本开始的峰值。完整基座扰动和关节裕量沿用判断引擎。内力指标从实际站点力旋量与真实抓取矩阵计算。求解时间及整拍策略用时分别记录。

## 静态压力诊断

从真实双锁样本提取固定时刻的速度、构型、测量载荷和力矩。通过线性规划测量归一化内力在保持净力旋量增量为零时的实际可用区间，并核对各电机输入裕量。即将触及位置或速度限位的情形在局部安全不等式中另行测试。相关测试与完整任务通过率分别列示。

## 完整复现入口

以下命令在研究分支的干净工作树中使用登记编号。运行前设置同样的解释器及数值库路径。$\mathrm{spin\_axis}$ 组采用分阶段动力学复核，保留先前已经核实的抓前残差。已执行结果的逐拍索引和代码散列可在正式证据中核对。

```powershell
$studyManifest = Get-Content -Raw configs/dual_closed_chain_control/formal_suite.json | ConvertFrom-Json
foreach ($studyCase in $studyManifest.trials) {
    $trialId = $studyCase.id
    & $taskPython -m v6_mujoco.dual_closed_chain_control.run trial $trialId --method $studyCase.method --case $studyCase.case
    if ($LASTEXITCODE -ne 0) { break }
    $replayFlags = @()
    if ($studyCase.case -eq 'spin_axis') { $replayFlags += '--phase-audit' }
    & $taskPython -m v6_mujoco.dual_closed_chain_control.run replay $trialId @replayFlags
    if ($LASTEXITCODE -ne 0) { break }
    if ($studyCase.method -ne 'D1' -and $studyCase.method -ne 'D0') {
        & $taskPython -m v6_mujoco.dual_closed_chain_control.run prefix $trialId "F_D1_$($studyCase.case)"
        if ($LASTEXITCODE -ne 0) { break }
    }
}
& $taskPython -m v6_mujoco.dual_closed_chain_control.run prefix F_D0_nominal F_D1_nominal
& $taskPython -m unittest discover -s tests/dual_closed_chain_control -v
& $taskPython -m unittest discover -s tests/dual_opt_capture -v
& $taskPython -m tools.closed_chain_control_report
& $taskPython -m tools.closed_chain_control_figures
```

登记的完整重跑需要约 0.56 百万物理积分步。当前工作树有已结算记录，按账本的总限额计算剩余额度。独立完整复现可在从研究检查点建立的干净工作树内拥有自己的原始日志和账本。以原始 `F_` 编号启动正式套件即可由汇总脚本直接读取。在同一工作树内使用新前缀的重跑可直接查询各编号的 `result.json`、`paired_prefix.json` 和重放证据，再以清单对应编号聚合。

压力补充的 `post_force_noise` 仅在公开包首次确认双锁后叠加每轴标准差为 0.004 N、0.0002 N·m 的力与力矩噪声，种子为 6713。`post_pose_delay6` 自同一边界起将位姿报告延迟 6 ms，保留采集时间戳和原采样间隔。固定输入重放和公开包重放分别核对真实物理和实际送达的测量包。
