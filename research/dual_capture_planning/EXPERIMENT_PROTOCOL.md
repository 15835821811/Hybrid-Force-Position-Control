# 实验登记

## R01 冻结 P0 名义复现及延迟压力回归

在冻结代码上使用既有 `optimal-sync` 入口，结果另存于 `output/dual_capture_planning/p0_reproduction`。所有仓库已跟踪的冻结配置、物理资料与已有归档按冻结提交读取。复现解释器为历史报告给出的 Python 3.9.18、MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2。原入口设置数值库单线程。参照 `configs/dual_opt_capture/scene_contract.json`，名义公开感知种子为 61813。离散臂形搜索顺序固定。

| 执行项 | 最大数量 | 单项积分步上限 |
| --- | ---: | ---: |
| 终端臂形短评 | 8 | 4,000 |
| 零偏移及入围共同阻尼正式仿真 | 3 | 13,000 |
| 主动消旋回退链 | 3 | 13,000 |
| 原 10 ms 感知延迟对照 | 2 | 13,000 |
| 独立固定输入重放与公开包重放 | 1 | 13,000 |

新增积分预约总上限 149,000 步。冻结入口仍按自身 300,000 步账本上限及 60,000 步验证预约规则执行。短评每次最长 240 s 墙钟，正式评价每次最长 720 s 墙钟，重放最多原轨迹积分步数。物理终止沿用原规则，双锁截止 6 s，完整资格要求第二锁后 20 s。压力量按真实确认门判定；预期原延迟实例在首锁前失败。所有原始失败和预约保留。

复现核对预登记标准为主动名义轨迹的积分步数、实际触锁采样、终端臂形选择和原资格状态完全相同。归档的锁前双口冲量、基座角速 RMS 和姿态峰值、锁后首 2 s 相对动能积分及任务稳定时间须满足相对误差 1e-6 或 SI 绝对误差 1e-10。独立重放采用冻结工具的原判据。历史报告的舍入显示值仅用于人工比对，精确比对读取冻结 JSON。

```powershell
$capturePython = 'E:\桌面\dual-arm-joint-optimal-capture\.venv\Scripts\python.exe'
& $capturePython -m v6_mujoco.dual_opt_capture.run --study output/dual_capture_planning/p0_reproduction optimal-sync
& $capturePython -m unittest discover -s tests/dual_opt_capture -v
```

P1–P4 正式仿真另行预登记。任何探索性集成诊断独立记账。

## R02 独立规划接口等价回归

在名义公开感知种子 61813、冻结 P0 协同消旋策略及同一参考上，运行规划接口的一条完整轨迹。时序与路径变量采用冻结参考，臂形终端偏移为 (0, −0.05) rad。预约 13,000 个积分步和 720 s 墙钟，沿用 6 s 双锁截止、原安全终止和 20 s 保持。参照 R01，要求触锁和确认记录完全一致，要求全程位置、广义速度与电机命令的逐样本最大差小于 1e-10 SI，结果与原始轨迹放在独立目录。

```powershell
& $capturePython -m v6_mujoco.dual_capture_planning.run equivalence
```
