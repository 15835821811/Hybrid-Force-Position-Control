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
