# G1 准入追踪

| 准入项 | 状态 | 证据 |
| --- | --- | --- |
| G0 存档身份与实际模型加载链 | PASS | [入口验收](entry_acceptance.json) |
| 仿真实体接触面定义与静态变换 | PASS | [坐标契约](frame_contract.json) · [接口登记](interface_registration.json) |
| 实体贴合时的锁紧站点相容性 | FAIL | [静态反例](latch_consistency.json) |
| G1 全部运动学单测及加速度因果试验 | NOT_EVALUATED | [运动学](kinematics_validation.json) · [加速度](acceleration_diagnostics.json) |
| 名义与 H1 捕获、20 s 保持及双重放 | NOT_EVALUATED | [资格](qualification.json) |
| G1 闭环验证准入 | NOT_ADMITTED | [交接](handoff.json) |

2026-11-30，原始静态检查按任务书 G1.3 检出锁紧参考面冲突。2026-12-02，在临时目录以同一解释器和同一脚本复现了反例，10 项确定性 JSON 输出与原始归档逐项一致。两次检查各使用 0 个积分步，计量见[实验账本](run_ledger.json)。
