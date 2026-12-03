# 总纲原表逐项验收

执行前快照。原总纲为 `FROZEN_CANDIDATE_V1`。
源文档为 `E:/桌面/Downloads/master_execution_plan_md.md`，SHA-256 为 `faff486e10f5d07f949717cd9c19b02b20ab6e7ba14de8fe883acfdbab631880`。
[机器验收矩阵](master_acceptance_matrix.json)

| 编号 | 原条目 | 状态 | 当前证据 | 缺口 |
| --- | --- | --- | --- | --- |
| 01 | 自由漂浮模型、零外力与 7 关节执行器物理边界核验（G0） | PASS | [frame_contract.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/frame_contract.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [completion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/completion_audit.json) | 本项证据齐备 |
| 02 | 统一坐标系（$W, B, E, G, T$）、工具偏置、运输速度与运动同步契约冻结（G0） | PARTIAL | [frame_contract.md](../../../../../s03r0/output/fpmfc/system_capture/S03R0/frame_contract.md) · [frame_contract.json](../../../g1_interface_sync/frame_contract.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | 项目负责人对总纲及配合契约的正式冻结 |
| 03 | 相对消旋、组合体保持及经底噪标定的 G5 门限契约冻结（G0） | PARTIAL | [mission_contract.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/mission_contract.json) · [numerical_thresholds.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/numerical_thresholds.json) | G5 契约正式冻结及闭环用途确认 |
| 04 | 真实抓捕接口位置同步达标（$\le 0.1\text{ mm}$，连续 $40\text{ ms}$，G1） | PARTIAL | [capture_truth_metrics.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/capture_truth_metrics.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | 原 G1 完整任务资格 |
| 05 | 真实抓捕接口姿态同步达标（$\le 0.05^\circ$，连续 $40\text{ ms}$，G1） | PARTIAL | [capture_truth_metrics.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/capture_truth_metrics.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | 原 G1 完整任务资格 |
| 06 | 真实抓捕接口线速度同步达标（$\le 1.0\text{ mm/s}$，连续 $40\text{ ms}$，G1） | PARTIAL | [capture_truth_metrics.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/capture_truth_metrics.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | 原 G1 完整任务资格 |
| 07 | 真实抓捕接口角速度同步达标（$\le 0.2^\circ/\text{s}$，连续 $40\text{ ms}$，G1） | PARTIAL | [capture_truth_metrics.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/capture_truth_metrics.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | 原 G1 完整任务资格 |
| 08 | H2 等困难翻滚场景下的有限时间动态可行捕获通过（G2 / `S03R1`） | FAIL | [report.md](../../../fpmfc/system_capture/S03/report.md) · [qualification.json](../../../fpmfc/system_capture/S03/qualification.json) | S03R1 的 H2 合格捕获 |
| 09 | 公平配对实验证明臂形（Configuration）维度的真实增量收益（G2 / `S03R1`） | PARTIAL | [report.md](../../../fpmfc/system_capture/S03/report.md) · [qualification.json](../../../fpmfc/system_capture/S03/qualification.json) | 完整任务公平配对的臂形增量收益 |
| 10 | 目标接口坐标系下的正交柔顺接触及力—位解耦控制验证（G3） | NOT_EVALUATED | [handoff.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/handoff.json) · [qualification.json](../../../fpmfc/system_capture/S03/qualification.json) | 目标接口下互补子空间控制专项验收 |
| 11 | 接触峰值载荷、变化率、固定窗口冲量与 $\rho_{\mathrm{load}} \le 1$ 验收通过（G3） | PARTIAL | [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [momentum_energy_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/momentum_energy_audit.json) | G3 有资格的变化率与固定窗口冲量验收 |
| 12 | 无 `qpos`/`qvel` 篡改的模型级连续锁紧及状态连续性验收通过（G3） | PARTIAL | [momentum_energy_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/momentum_energy_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) · [latch_consistency.json](../../../g1_interface_sync/latch_consistency.json) | G3 全部物理门限的正式锁紧资格 |
| 13 | 目标—基座相对角速度收敛至冻结门限（G4/G5） | PARTIAL | [baseline_relative_motion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/baseline_relative_motion_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | G4/G5 科学资格与契约冻结 |
| 14 | 目标—基座相对线速度（扣除基座旋转运输项）收敛至冻结门限（G4/G5） | PARTIAL | [baseline_relative_motion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/baseline_relative_motion_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | G4/G5 科学资格与契约冻结 |
| 15 | 目标—基座相对六维位姿稳定保持无漂移（20 s 稳态窗口，G5） | PARTIAL | [baseline_relative_motion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/baseline_relative_motion_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | G5 控制器与契约资格 |
| 16 | 机械臂关节收敛并稳定保持于锁存构型 $q^*$（抑制离心势能漂移，G5） | PARTIAL | [baseline_relative_motion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/baseline_relative_motion_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | 一次性锁存 q* 的原始事件 |
| 17 | 全过程总线动量与总质心角动量守恒，且共旋一致性残差达标（G4/G5） | PARTIAL | [momentum_energy_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/momentum_energy_audit.json) · [baseline_relative_motion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/baseline_relative_motion_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | 已冻结的共旋残差成功门限与 G4/G5 正式资格 |
| 18 | 独立的锁紧后 $60\text{ s}$ 长期保持实验通过且未退出稳定域（G5） | NOT_EVALUATED | [numerical_thresholds.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/numerical_thresholds.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | 合格的 60 s 控制轨迹与独立重放 |
| 19 | 测量噪声与时延联合作用下的全流程捕获与保持通过（G6 / `S02R`） | FAIL | [report.md](../../../fpmfc/system_capture/S02/report.md) · [qualification.json](../../../fpmfc/system_capture/S02/qualification.json) · [config.json](../../../fpmfc/system_capture/S02/runs/E1/config.json) · [config.json](../../../fpmfc/system_capture/S02/runs/E2/config.json) | S02R 独立联合扰动成功 |
| 20 | 未知惯量、质心偏置与多轴复杂翻滚场景鲁棒性验证通过（G6） | PARTIAL | [config.json](../../../fpmfc/n209_paper_system/runs/R04_V2_H1/config.json) · [metrics.json](../../../fpmfc/n209_paper_system/runs/R02_V2_H2/metrics.json) · [qualification_matrix.json](../../../fpmfc/n209_paper_system/qualification_matrix.json) | 全鲁棒域有资格的覆盖 |
| 21 | 严格隔离的独立盲测集（Blind-Val）一次性鲁棒性验证通过（G6） | NOT_EVALUATED | [qualification_matrix.json](../../../fpmfc/n209_paper_system/qualification_matrix.json) · [handoff.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/handoff.json) | 有隔离证明的冻结盲测集、全任务轨迹与重放 |
| 22 | 五组力—位—形全生命周期公平消融与抓后控制消融完成（G7） | NOT_EVALUATED | [qualification.json](../../../fpmfc/system_capture/S03/qualification.json) · [ablation_summary.json](../../../fpmfc/n209_paper_system/ablation_summary.json) | 同一契约下五组全流程与抓后配对证据 |
| 23 | 全项目核心结论均具备源码指纹、配置哈希与独立重放审计闭环（G7） | PARTIAL | [completion_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/completion_audit.json) · [experiment_manifest.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/experiment_manifest.json) · [experiment_manifest.json](../../../fpmfc/system_capture/S03/experiment_manifest.json) | G1–G7 全部核心结论的闭环证据 |
| P1 | 约化动能分解与非零角动量离心势能漂移机理完成“理论推导 + 数值对照实验”双重闭环 | PARTIAL | [THEORY_REVIEW.md](../../../../../s03r0/output/fpmfc/system_capture/S03R0/THEORY_REVIEW.md) · [momentum_energy_audit.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/momentum_energy_audit.json) · [qualification.json](../../../../../s03r0/output/fpmfc/system_capture/S03R0/qualification.json) | 非零角动量条件下预登记 60 s 数值配对 |
| P2 | 论文全部主图（Fig. 1–6）与主表（Table I–IV）均由仓库脚本一键生成且可溯源至冻结原始数据 | PARTIAL | [REPRODUCE.md](../../../../../s03r0/output/fpmfc/system_capture/S03R0/REPRODUCE.md) · [REPRODUCE.md](../../../fpmfc/system_capture/S03/REPRODUCE.md) | Fig. 1–6 与 Table I–IV 全部可一键生成 |
| P3 | 全部负结果（S03 早期死锁、纯阻尼长时漂移、非理想域边界）均已诚实归档并转化为论文讨论/动机证据 | PARTIAL | [report.md](../../../fpmfc/system_capture/S03/report.md) · [report.md](../../../fpmfc/system_capture/S02/report.md) · [THEORY_REVIEW.md](../../../../../s03r0/output/fpmfc/system_capture/S03R0/THEORY_REVIEW.md) | 长时漂移对照及完整论文论证 |
| P4 | 50 Hz 高层规划/HQP 与 500 Hz 低层伺服的实测计算耗时满足实时性讨论要求，完成全仓库 `REPRODUCE.md` 端到端复现抽检 | PARTIAL | [timing.json](../../../fpmfc/system_capture/S02/runs/E0_C2/timing.json) · [compute_profile.json](../../../fpmfc/system_capture/S03/compute_profile.json) · [REPRODUCE.md](../../../fpmfc/system_capture/S03/REPRODUCE.md) | 全仓库端到端抽检与两个频率的实时期限证据 |

## 九类目标覆盖

- 实体接口四项同步对应 04、05、06、07。
- 低冲击可靠锁紧对应 10、11、12。
- 目标—基座六维相对静止对应 13、14、15、18。
- 机械臂稳定构型对应 16、18。
- 动量与安全对应 01、11、17。
- 组合体共同运动一致性对应 17。
- 非理想域独立验证对应 19、20、21。
- 力位形增量贡献对应 09、10、22。
- 完整证据链对应 23、P2、P3、P4。

共旋残差在第 17 项保留量化值，成功门限仍待正式冻结。动量和安全的分量门限还见总纲第 1.1、3.3 和 G5 小节。
既有 20 s 固定窗测量、历史重放与科学阶段资格都按证据原有时域记录。
