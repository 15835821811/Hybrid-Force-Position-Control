# G1 实际抓捕接口准入报告

**G1 闭环验证资格为 `NOT_ADMITTED`。** 实体接触面在理想装配中精确贴合时，冻结模型的两个锁紧站点仍相差 **0.070893815 mm** 和 **0.001648454°**，触发 G1.3 的模型变更授权关口。[任务书 G1.3](G1_EXECUTION_BRIEF.md) · [静态反例](latch_consistency.json)

历史轨迹实际使用 `models/flexiv_rizon4s_n206_tool_scene.xml`。`postgrasp_latch` 的站点为 `postgrasp_tool_interface` 和 `target_grasp_site`。将机械臂圆柱接触垫正面中心与目标接触板配合点作精确装配，再求两站点间的相对变换，即可复现上述残差。MuJoCo 的站点式 `weld` 约束对齐两个站点的位姿。目标侧配合坐标系经装配变换后已与 `target_grasp_site` 重合，偏差来自机械臂侧的旧配准站点。[接口登记](interface_registration.json) · [MuJoCo 3.3.2 XML 参考](https://mujoco.readthedocs.io/en/3.3.2/XMLreference.html#equality-weld)

G0 的三条独立历史轨迹中，实体接触面 40 ms 同步通过 1 条，另两条位置峰值分别为 0.12677 mm 和 0.11687 mm，超过 0.1 mm 门限。这两条轨迹还分别记录了 54 与 51 个实际关节加速度超门采样。静态残差能证明锁紧目标的几何差异，其对动态载荷和超门采样的因果作用仍待验证。[捕获真值](capture_truth_metrics.json) · [加速度诊断](acceleration_diagnostics.json)

## 待授权的最小模型变更

在独立 G1 候选场景的工具刚体上新增 `postgrasp_physical_latch_site`，使其位姿与接触垫正面中心一致。将 `postgrasp_latch.site1` 指向该站点，目标侧沿用 `target_grasp_site`。候选沿用接触几何、惯量、求解参数和七关节执行配置。旧配准站点持续用于对照历史轨迹。

获得授权后，先用独立的装配变换与编译后站点核验确认候选约束的目标位姿，再按预登记条件验证锁紧连续性、接口载荷、约束功、全过程动量和重放一致性。[交接](handoff.json)

2026-12-02 的独立目录复现与原静态记录一致。当前 G1 的完整单测、控制链修改、名义与 H1 闭环验证以及在线决策重放均待准入，记录于[阶段资格](qualification.json)和[完成审计](completion_audit.json)。
