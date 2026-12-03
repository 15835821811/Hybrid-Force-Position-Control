# G1 实体面锁紧接口配对报告

软件审计 `PARTIAL`，G1 科学资格 `FAIL`，G2 准入 `NOT_ADMITTED`。实际执行 3 条配对，从各自原始 home 和释放初态积分。

## 静态接口与锁紧前

M0 在实体面精确配合时相差 0.070893815 mm、0.001648454°。M1 使用几何推导的新站点，三种整体变换和合法构型的残差上界为 1.81e-16 m、3.04e-16 rad。
三个原控制配置中，未锁紧等价性逐步比较了状态、执行器、旧命名站点、几何和公开传感数据。
短诊断停止前缀与支撑平面反例保留，实际闭环采用原安全门。[模型差异](model_diff.json) · [短诊断](kinematics_validation.json)

## 锁紧前 40 ms 四项峰值

四列量纲顺序为 mm、°、mm/s、°/s。全部取同一 21 样本窗口，端点由实际激活事件核验。

| 场景 | M0 实体面 | M1 旧控制接口 | M1 新锁紧站点 | M1 独立实体面 | M1 实体同步 | 配对回归 |
| --- | --- | --- | --- | --- | --- | --- |
| S02_E0_C2 | 0.126766 / 0.00851397 / 0.268996 / 0.198091 | 0.0815508 / 0.00962083 / 0.266866 / 0.198091 | 0.126766 / 0.00851397 / 0.268996 / 0.198091 | 0.126766 / 0.00851397 / 0.268996 / 0.198091 | FAIL | FAIL |
| N209_R01 | 0.116872 / 0.00642039 / 0.264819 / 0.146778 | 0.0669041 / 0.00597999 / 0.262939 / 0.146778 | 0.116872 / 0.00642039 / 0.264819 / 0.146778 | 0.116872 / 0.00642039 / 0.264819 / 0.146778 | FAIL | FAIL |
| N209_R04 | 0.0935809 / 0.00604337 / 0.272075 / 0.157295 | 0.0590622 / 0.00585626 / 0.272422 / 0.157295 | 0.0935809 / 0.00604337 / 0.272075 / 0.157295 | 0.0935809 / 0.00604337 / 0.272075 / 0.157295 | PASS | FAIL |

## 锁紧过渡、动量与重放

| 场景 | M0 / M1 锁紧 ±10 ms 峰值力 N | M0 / M1 峰值力矩 N·m | M1 力冲量 N·s | M1 全时峰值 rho | M1 最大 ΔP kg·m/s | M1 最大 ΔH_C kg·m²/s | 20 s | 执行器 / 决策 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| S02_E0_C2 | 17.1428 / 16.7282 | 0.227542 / 1.28506 | 窗口未覆盖 | 0.977093 | 7.76749e-08 | 1.31932e-07 | NOT_EVALUATED | PASS / FAIL |
| N209_R01 | 12.6751 / 14.7391 | 0.219442 / 1.55597 | 窗口未覆盖 | 1.07277 | 7.98174e-10 | 5.38025e-11 | NOT_EVALUATED | PASS / PASS |
| N209_R04 | 16.1759 / 8.90117 | 0.547376 / 0.788222 | 窗口未覆盖 | 0.572134 | 1.66458e-08 | 2.28556e-07 | NOT_EVALUATED | PASS / PASS |

冲量与力变化率保留实际覆盖、积分值及原阈值适用性。G3 的低冲击联合资格仍待验证。
上表 M1 峰值按各自实际覆盖前缀计算。三条试验的锁紧后正侧均不足 10 ms。R01 终止样点的原载荷比为 1.0863，以末次已完成时段的输入复核为 1.07277。
抓后记录末端—目标接口保持，及扣除运输项后的目标—基座相对六维保持。20 s 检查使用锁紧后的固定末 2 s。
[捕获真值](capture_truth_metrics.json) · [事件与载荷](latch_transition_audit.json) · [相对运动及动量](momentum_energy_audit.json)

## 三场景资格

- S02_E0_C2 原流程 `MOMENTUM_OR_NUMERICS_FAILED`。`PHYSICAL_40MS_SYNC_FAILED`、`MOMENTUM_OR_NUMERICS_FAILED`、`LATCH_WINDOW_OR_CONTINUITY`、`SAFETY_GATE_FAILURE`、`POST20_SCOPE_OR_GATES`、`INDEPENDENT_REPLAY_FAILURE`。
- N209_R01 原流程 `MOMENTUM_OR_NUMERICS_FAILED`。`PHYSICAL_40MS_SYNC_FAILED`、`MOMENTUM_OR_NUMERICS_FAILED`、`LATCH_WINDOW_OR_CONTINUITY`、`SAFETY_GATE_FAILURE`、`POST20_SCOPE_OR_GATES`。
- N209_R04 原流程 `NO_VERIFIED_CONTROL`。`NO_VERIFIED_CONTROL`、`LATCH_WINDOW_OR_CONTINUITY`、`POST20_SCOPE_OR_GATES`。

H1 在冻结配对门限下的状态为 `FAIL`。原 H1 完成 20 s 抓后任务，候选在锁紧 8 ms 后的制动预测没有可接受候选。原运行同一时刻的预测峰值载荷比为 0.229989，候选为 1.41417 / 1.41255。独立重放该样点的实际载荷比为 0.131613。
三个有效科学配置逐字段核对一致。名义轨迹仅有实体位置分量超门，末次确认窗内的状态和已施加输入与历史逐步一致。候选站点更正从锁紧激活时开始影响植物。
加速度超门按实际样点、关节和锁紧阶段记录。相同未锁紧动力学允许检验偏置作用时段，后续因果结论仍需相应干预测试。
[资格](qualification.json) · [实体位置误差分解](capture_failure_diagnostics.json) · [H1 制动诊断](brake_diagnostics.json) · [关节加速度](acceleration_diagnostics.json) · [40 ms 对比图](figures/capture_40ms.svg)

## 范围与交接

累计 293,417 个新积分步，正式闭环 3 次。各引擎日志、决策和执行器重放各自有独立收据。
60 s 闭环保持仍待评估。总纲保持候选状态。当前最终项目验收为 `NOT_ADMITTED`。
[运行账本](run_ledger.json) · [执行后原表](acceptance/after/master_acceptance_review.md) · [交接](handoff.json)

## S02 决策重放口径

公开包重放的提案和在线状态一致性为 `True`。公共控制决策为 `CONTROL`，原外置真值停止为 `MOMENTUM_OR_NUMERICS_FAILED`。原组合验证器的终止标签对照保留失败状态，独立执行器重放和停止证据另有记录。
[S02 决策重放](engines/S02/runs/S02_E0_C2/decision_replay.json)
