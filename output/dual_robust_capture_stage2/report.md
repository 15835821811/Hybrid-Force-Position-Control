# Stage 2 自由漂浮双臂鲁棒捕获与协同消旋

完整任务通过数为正式矩阵 R3 12/14，冻结随机集 R3 5/32。独立重放通过 10/10 条，第二锁前配对检查通过 28/28 组。

## 系统与方法

保留 500 kg 自由漂浮基座、双 7 自由度机械臂、原始双捕获接口和 20 kg 名义目标。针对感知时延，复用测量时刻更新的 SO(3) EKF。R1/R3 结合到达的载荷推进短时状态，由公开几何和测量力推断接触，并根据力裕量有界调整预压参考。统计力裕量与真值裁判的连续确认均有记录。

R2/R3 在第二锁后用公开编码器提供有限权重的闭链几何修正，依靠双接口载荷和公开估计速度执行冲量回归。对 0.16 s 时间窗按信息矩阵奇异值筛选更新方向，并检查投影后惯性参数的物理一致性。九个私有模型共享同一公开状态，各自更新软焊响应和动量相容共旋参考，联合约束总电机力矩、加速度、载荷和闭链误差。

## 数值回归与感知时延

- delay10-newton 为 LATCH_REFUSED。锁紧时刻 未锁紧，物理积分 1,974 步。
- nominal-newton 为 PASS。锁紧时刻 3.948 s、3.950 s，物理积分 11,975 步。
- nominal-original 为 PASS。锁紧时刻 3.948 s、3.950 s，物理积分 11,975 步。

| 工况 | R0 | R1 | R2 | R3 |
|---|---|---|---|---|
| T00 | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS |
| T01 | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS |
| T02 | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS | 双锁 · PASS |
| T03 | 双锁 · RELATIVE_HOLD_GATE | 双锁 · RELATIVE_HOLD_GATE | 双锁 · PASS | 双锁 · PASS |
| T04 | 双锁 · RELATIVE_HOLD_GATE | 双锁 · RELATIVE_HOLD_GATE | 双锁 · PASS | 双锁 · PASS |
| T05 | 未双锁 · ACTUAL_SAFETY_LIMIT | 双锁 · RELATIVE_HOLD_GATE | 未双锁 · ACTUAL_SAFETY_LIMIT | 双锁 · PASS |
| T06 | 未双锁 · ACTUAL_SAFETY_LIMIT | 双锁 · RELATIVE_HOLD_GATE | 未双锁 · ACTUAL_SAFETY_LIMIT | 双锁 · PASS |

T01/T02/T03 对应 5/10/20 ms 位姿时延，T04 位姿与载荷时延均为 10 ms。T05/T06 对应 F1/F2。5 ms 配置在 2 ms 物理栅格上于 6 ms 到达。R0 经过共同公开传感链，也完成了正式 T02。

## 冻结实验矩阵与随机验证

| 方法 | 正式双锁 | 正式全任务 | 随机全任务 | 随机全任务 95% Wilson 区间 |
|---|---:|---:|---:|---|
| R0 | 10/14 | 8/14 | 0/32 | 0.0%–10.7% |
| R1 | 12/14 | 8/14 | — | — |
| R2 | 10/14 | 10/14 | — | — |
| R3 | 12/14 | 12/14 | 5/32 | 6.9%–31.8% |

随机配对中，R0 失败而 R3 成功 5 组，R0 成功而 R3 失败 0 组。配对精确检验 p = 0.0625。工程目标为 28/32。

## 抓后消旋、参数辨识和物理证据

- T11 R1 抓后首 2 s 相对动能积分 0.00027662 J·s，持续稳定时间 2.208 s，全阶段峰值接口利用率 0.1473。
- T11 R3 抓后首 2 s 相对动能积分 0.00027802 J·s，持续稳定时间 2.232 s，全阶段峰值接口利用率 0.1473。
- T11 R3 有效秩峰值 9/10，接受 60 次在线更新。末态估计质量 20.035 kg，离线真值 20.000 kg。质心偏移估计误差模长 14.86 mm。质心、惯量及不确定性曲线见图 3。
- T00_R3 重放 PASS，最大综合受力残差 3.56e-12，最大软焊方程残差 1.67e-16。
- T00_R0 重放 PASS，最大综合受力残差 5.26e-12，最大软焊方程残差 1.17e-16。
- T02_R0 重放 PASS，最大综合受力残差 2.56e-12，最大软焊方程残差 8.33e-17。
- T02_R3 重放 PASS，最大综合受力残差 2.57e-12，最大软焊方程残差 1.11e-16。
- T05_R0 重放 PASS，最大综合受力残差 1.56e-12，最大软焊方程残差 2.01e-16。
- T11_R1 重放 PASS，最大综合受力残差 3.56e-12，最大软焊方程残差 1.67e-16。
- T11_R3 重放 PASS，最大综合受力残差 3.56e-12，最大软焊方程残差 1.67e-16。
- T03_R3 重放 PASS，最大综合受力残差 1.52e-12，最大软焊方程残差 9.76e-17。
- B24_R3 重放 PASS，最大综合受力残差 2.13e-12，最大软焊方程残差 1.80e-16。
- T03_R0 重放 PASS，最大综合受力残差 2.36e-12，最大软焊方程残差 1.21e-16。

## 实时性和失败模式

T00 R3 仿真控制调用平均 5.10 ms，p95 8.17 ms，p99 8.58 ms，峰值 11.02 ms。超过 2 ms 的采样占 100.0%，当前实现的 500 Hz 硬实时资格未达到。

冻结随机集中 R3 的主要失败状态为 JOINT_ACCELERATION_LIMIT（22 条）、ACTUAL_LATCH_SAFETY_REFUSED（2 条）、CAPTURE_TIMEOUT（1 条）、INTERFACE_LOAD_LIMIT（2 条）。
总计 1,196,687 个实际物理积分步，其中包含开发回归及独立重放。墙钟 37.7 min，正式和随机运行合计调用 2,429,757 次采样模型正向求解。

## 对研究问题的回答

- 感知不确定性下，正式 R1 的真实双锁为 12/14，R0 为 10/14。力测量压力工况的贡献以真实双锁和接触连续性为依据，配合两侧冲量与预测误差评价。
- 同初态下，抓后组合机制的对照以 T11 配对为例。时间对齐后的状态修正、辨识和多模型安全分配共同参与。本轮没有单独辨识模块消融，分项贡献仍待验证。
- 冻结随机验证的结果为 INCONCLUSIVE。统计证据覆盖该次 32 组场景。9 模型响应约束给出采样模型的安全证据。

## 局部输出

[任务视频和全阶段图册](visualizations/index.md) · [正式比较](comparison_r0_r3.json) · [随机证据](blind_test_results.json) · [辨识记录](identification_summary.json) · [独立重放](replay_audit.json) · [运行账本](run_ledger.json) · [代码与接口](handoff.json) · [媒体验证](artifact_validation.json)

- 感知时延下的捕获 [PDF](figures/fig1_delay_robust_capture.pdf) · [PNG](figures/fig1_delay_robust_capture.png)
- 微小力测量与自适应柔顺 [PDF](figures/fig2_uncertainty_aware_compliance.pdf) · [PNG](figures/fig2_uncertainty_aware_compliance.png)
- 惯性辨识与可辨识性 [PDF](figures/fig3_inertial_estimation_and_observability.pdf) · [PNG](figures/fig3_inertial_estimation_and_observability.png)
- 同初态闭链消旋配对 [PDF](figures/fig4_robust_closed_chain_detumbling.pdf) · [PNG](figures/fig4_robust_closed_chain_detumbling.png)
- 正式与冻结随机矩阵 [PDF](figures/fig5_robustness_benchmark.pdf) · [PNG](figures/fig5_robustness_benchmark.png)

图 1 的时域曲线使用 T03，预测 RMS 汇总 T00–T03。连续合格采样采用独立真实裁判的位置、姿态、速度、实际载荷与正法向力条件。

图 2 的竖线标记 R1 首触及锁紧。力区间只显示接口尚未锁紧时的数据，柱图使用左右两口实测冲量和峰值载荷。

图 4 的 0.8 线表示预测利用率门限，1.0 线表示真实利用率上限。回退码 0、1、2、3 分别表示直接分配、有界降阶、总指令重投影和安全停止。
