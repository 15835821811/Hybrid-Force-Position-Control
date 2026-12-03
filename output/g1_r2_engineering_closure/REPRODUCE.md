# G1/R2 工程收口复核

分支 `codex/g1-r2-engineering-closure` 基于 `fbb6d332eedcd8615d2914920ced0130ac73fd4c`。从 `E:/桌面/力位形混合控制/g1-r2-engineering-closure` 运行。依赖同级 `g1-online-physical-interface`、`g1-weld-candidate` 和 `g1-interface-sync` 的只读归档及 `E:/桌面/Downloads` 的冻结附件。使用 Python 3.10.19、MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2，单线程 BLAS/OMP。

验证已提交记录的命令如下。

```powershell
git lfs checkout "output/g1_r2_engineering_closure/**"
.\tools\run_s03r0.ps1 -m tools.g1_e1_closeout verify
git rev-parse HEAD
```

原始入口按执行顺序记录于 `operations`，每项保留积分步、退出码和失败收据。以下实验入口仅供在单独登记的复现环境阅读和复验。新积分需从授权余额扣除。

| 工作包 | 实际入口 |
| --- | --- |
| 核验并登记 | `python -m tools.g1_e1_common` |
| S02 编码载荷重建 | `python -m tools.g1_e1_serialization prefix` |
| 旧编码器与实际日志读回 | `python -m tools.g1_e1_serialization codec` |
| R01 触发时间线及六条局部预测 | `python -m tools.g1_e1_r01` |
| H1 两起点命令对照 | `python -m tools.g1_e1_h1` |
| S02 按原始执行输入复验整个前缀 | `python -m tools.g1_e1_s02_prefix` |
| R01 两预测时刻的独立距离几何 | `python -m tools.g1_e1_r01_distance` |
| H1 固定状态焊锁反力分解 | `python -m tools.g1_e1_h1 --components` |
| R01 余下四候选的同一行静态对照 | `python -m tools.g1_e1_r01_distance --remaining-candidates` |
| 本轮收口和哈希核验 | `python -m tools.g1_e1_closeout close` |

正式 S02 名义任务及其双重放保持未准入。上述 S02 前缀复验严格限于原 1,119 个施加输入；新构造的末次公开提案只保存为诊断记录。序列化异常的原件继续在 R2 原始日志。R01 所有预测矩阵和绑定状态在 `r01_failed_candidate_matrices.npz`，行序、单位、原容差和独立 LP 对照与同名诊断互证。
