# 核验 G1 在线实体接口证据

工作分支 `codex/g1-online-physical-interface` 基于 `75f0e28a8ce7e60e7f5729fad6d1f45734e22bda`。运行目录为 `E:/桌面/力位形混合控制/g1-online-physical-interface`。历史 R0 和 R1 对照读取同级 `s03r0` 和 `g1-weld-candidate` 的已核实实体数据。总纲及任务书从 `E:/桌面/Downloads` 读取。

使用 Python 3.10.19、MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2，OpenBLAS 和 OpenMP 均为单线程。`tools/run_s03r0.ps1` 默认使用本机已封存的运行环境，另支持 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指定匹配环境。

从本地 LFS 对象还原二进制并执行只读核验。验证器检查实际文件哈希、运行身份、总纲及任务书、27 项原表、积分步账本和 S02 原始块完整性。

```powershell
git lfs checkout "output/g1_online_physical_interface/**"
.\tools\run_s03r0.ps1 -m tools.g1_online_closeout verify
git rev-parse HEAD
```

正式轨迹及其双重放的实际调用记录如下。核验现有结果请使用上述只读入口。各正式、预测、重放和诊断均登记，现有输出由追加式记录保护。

| 操作 | 实际执行入口 | 结果 |
| --- | --- | --- |
| 原 S02 终止证据 | `python -m tools.g1_online_termination` | V2 通过，早期解码失败另存 |
| 坐标与连续窗 | `python -m tools.g1_online_mapping` | 退出 0 |
| 历史 H1 和 R01 局部诊断 | `python -m tools.g1_online_diagnostics before` 与 `after` | 通过版与早期失败收据均保留 |
| 旧测试及入口检查 | `python -m tools.g1_online_smoke` | 冻结入口检查退出 0，旧源码身份断言仍失败 |
| 冻结身份 | `python -m tools.g1_online_run freeze` | 退出 0 |
| S02/E0_C2 | `python -m tools.g1_online_run run S02_E0_C2` | 退出 1，2.238 s 原始异常 |
| S02 双重放 | `python -m tools.g1_online_replay S02_E0_C2` | 退出 0，执行器通过，决策与终止部分通过 |
| R01 独立序列化边界 | `python -m tools.g1_online_continue audit_scope` | 退出 0 |
| N209/R01 | `python -m tools.g1_online_continue run_r01` | 退出 0，7.920 s 接近预测拒绝 |
| R01 双重放 | `python -m tools.g1_online_replay N209_R01` | 退出 0，通过 |
| R01 局部预测快照 | `python -m tools.g1_online_local_stop` | 退出 1，原因与步号重现，松弛值差异 |

S02 的公开包、提案、执行输入及完成事件位于 `engines/S02/runs/S02_E0_C2/raw`。R01 的公开包、控制状态与停止事件位于 `engines/N209/runs/N209_R01`。两次独立执行器审计与终止验证位于 `audited_runs`，实际步数和收据位于 `operations`。

需要跨机移交时，应随本地 Git 对象和工作树一起移交经哈希验证的 LFS 实体、运行时和原始附件。剩余额度延续原收据。H1 的准入依据见 `EXPERIMENT_PLAN.md`。
