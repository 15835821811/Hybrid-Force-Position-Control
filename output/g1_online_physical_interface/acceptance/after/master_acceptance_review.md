# 冻结原表验收前后矩阵

27 项原文及状态均保留。前后各有 1 项 PASS、20 项 PARTIAL、2 项 FAIL、4 项 NOT_EVALUATED。

| 编号 | 验收前 | 验收后 | 原总纲条目 |
| --- | --- | --- | --- |
| 01 | PASS | PASS | 自由漂浮模型、零外力与 7 关节执行器物理边界核验（G0） |
| 02 | PARTIAL | PARTIAL | 统一坐标系（$W, B, E, G, T$）、工具偏置、运输速度与运动同步契约冻结（G0） |
| 03 | PARTIAL | PARTIAL | 相对消旋、组合体保持及经底噪标定的 G5 门限契约冻结（G0） |
| 04 | PARTIAL | PARTIAL | 真实抓捕接口位置同步达标（$\le 0.1\text{ mm}$，连续 $40\text{ ms}$，G1） |
| 05 | PARTIAL | PARTIAL | 真实抓捕接口姿态同步达标（$\le 0.05^\circ$，连续 $40\text{ ms}$，G1） |
| 06 | PARTIAL | PARTIAL | 真实抓捕接口线速度同步达标（$\le 1.0\text{ mm/s}$，连续 $40\text{ ms}$，G1） |
| 07 | PARTIAL | PARTIAL | 真实抓捕接口角速度同步达标（$\le 0.2^\circ/\text{s}$，连续 $40\text{ ms}$，G1） |
| 08 | FAIL | FAIL | H2 等困难翻滚场景下的有限时间动态可行捕获通过（G2 / `S03R1`） |
| 09 | PARTIAL | PARTIAL | 公平配对实验证明臂形（Configuration）维度的真实增量收益（G2 / `S03R1`） |
| 10 | NOT_EVALUATED | NOT_EVALUATED | 目标接口坐标系下的正交柔顺接触及力—位解耦控制验证（G3） |
| 11 | PARTIAL | PARTIAL | 接触峰值载荷、变化率、固定窗口冲量与 $\rho_{\mathrm{load}} \le 1$ 验收通过（G3） |
| 12 | PARTIAL | PARTIAL | 无 `qpos`/`qvel` 篡改的模型级连续锁紧及状态连续性验收通过（G3） |
| 13 | PARTIAL | PARTIAL | 目标—基座相对角速度收敛至冻结门限（G4/G5） |
| 14 | PARTIAL | PARTIAL | 目标—基座相对线速度（扣除基座旋转运输项）收敛至冻结门限（G4/G5） |
| 15 | PARTIAL | PARTIAL | 目标—基座相对六维位姿稳定保持无漂移（20 s 稳态窗口，G5） |
| 16 | PARTIAL | PARTIAL | 机械臂关节收敛并稳定保持于锁存构型 $q^*$（抑制离心势能漂移，G5） |
| 17 | PARTIAL | PARTIAL | 全过程总线动量与总质心角动量守恒，且共旋一致性残差达标（G4/G5） |
| 18 | NOT_EVALUATED | NOT_EVALUATED | 独立的锁紧后 $60\text{ s}$ 长期保持实验通过且未退出稳定域（G5） |
| 19 | FAIL | FAIL | 测量噪声与时延联合作用下的全流程捕获与保持通过（G6 / `S02R`） |
| 20 | PARTIAL | PARTIAL | 未知惯量、质心偏置与多轴复杂翻滚场景鲁棒性验证通过（G6） |
| 21 | NOT_EVALUATED | NOT_EVALUATED | 严格隔离的独立盲测集（Blind-Val）一次性鲁棒性验证通过（G6） |
| 22 | NOT_EVALUATED | NOT_EVALUATED | 五组力—位—形全生命周期公平消融与抓后控制消融完成（G7） |
| 23 | PARTIAL | PARTIAL | 全项目核心结论均具备源码指纹、配置哈希与独立重放审计闭环（G7） |
| P1 | PARTIAL | PARTIAL | 约化动能分解与非零角动量离心势能漂移机理完成“理论推导 + 数值对照实验”双重闭环 |
| P2 | PARTIAL | PARTIAL | 论文全部主图（Fig. 1–6）与主表（Table I–IV）均由仓库脚本一键生成且可溯源至冻结原始数据 |
| P3 | PARTIAL | PARTIAL | 全部负结果（S03 早期死锁、纯阻尼长时漂移、非理想域边界）均已诚实归档并转化为论文讨论/动机证据 |
| P4 | PARTIAL | PARTIAL | 50 Hz 高层规划/HQP 与 500 Hz 低层伺服的实测计算耗时满足实时性讨论要求，完成全仓库 `REPRODUCE.md` 端到端复现抽检 |
