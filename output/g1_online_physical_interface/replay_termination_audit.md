# S02 原始终止事件复核

原决策验证保留 FAIL。版本 `S02_TERMINATION_EVENT_CHAIN_V2` 重建了 3958 个已完成积分步，逐步核对公开提案、实际施加和完成记录。

最后施加输入于 7.914 s 伴随锁紧。在 7.916 s，公开提案仍为 `CONTROL`，外置安全检查率先触发 `MOMENTUM_OR_NUMERICS_FAILED`，原因为 `action_reaction_moment_geometry_error_nm`。原力偶残差 0.00015688638 N·m。该样点的提案与后继积分均未执行。

新核验比较时标、优先级、实际施加及终止义务，并保留公共决策与安全事件两个标签。缺少已提交的原始记录时停止验证。独立模型索引适配审计沿用原残差门限。[原始哈希及回归](replay_termination_audit.json)
