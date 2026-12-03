# G1 候选复现

## 固定输入

原始总纲 SHA-256 为 `faff486e10f5d07f949717cd9c19b02b20ab6e7ba14de8fe883acfdbab631880`。源码基线为 `623b1c93664587e2b070d8128735de0af538a515`，另需并列的 `s03r0`、`g1-interface-sync` 两个历史工作树及其中经 Git LFS 还原的证据。运行时采用 Python 3.10.19、MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2。入口设置 BLAS 单线程与中文路径模型加载。

已提交的证据可在当前工作树只读核验。

```powershell
.\tools\run_s03r0.ps1 -m tools.g1_verify
```

## 在独立目录重做配对

从上述基线创建新的同级工作树，带入本次提交的 `tools/g1_candidate_*.py`、`tools/g1_index_compatibility.py`、`tools/g1_physics_audit.py`、`tools/g1_finalize.py`、`tools/g1_figures.py`、`tools/g1_verify.py` 和预注册 `output/g1_weld_candidate/EXPERIMENT_PLAN.md`。先留出新的输出目录，再由静态命令生成候选 XML。实际依赖与证据 SHA-256 由入口核对。

```powershell
python -m tools.g1_candidate_acceptance before
.\tools\run_s03r0.ps1 -m tools.g1_candidate_model prepare
.\tools\run_s03r0.ps1 -m tools.g1_candidate_model equivalence
.\tools\run_s03r0.ps1 -m tools.g1_candidate_validation
.\tools\run_s03r0.ps1 -m tools.g1_candidate_run freeze
.\tools\run_s03r0.ps1 -m tools.g1_candidate_run run S02_E0_C2
.\tools\run_s03r0.ps1 -m tools.g1_candidate_run run N209_R01
.\tools\run_s03r0.ps1 -m tools.g1_index_compatibility verify-index
.\tools\run_s03r0.ps1 -m tools.g1_index_compatibility run-h1
foreach ($pair in @('S02_E0_C2', 'N209_R01', 'N209_R04')) {
    .\tools\run_s03r0.ps1 -m tools.g1_physics_audit $pair
    if ($LASTEXITCODE -ne 0) { throw "Independent actuator replay failed for $pair." }
    .\tools\run_s03r0.ps1 -m tools.g1_candidate_run replay $pair
    if ($LASTEXITCODE -ne 0) { throw "Decision replay procedure failed for $pair." }
}
.\tools\run_s03r0.ps1 -m tools.g1_figures
.\tools\run_s03r0.ps1 -m tools.g1_finalize
```

本轮启动命令为 `tools.g1_candidate_run campaign`。两条名义试验记录停止后，第三条由运行目录保护在登记前暂停。完成站点绑定索引的同状态核验后，正式调用 `tools.g1_index_compatibility run-h1`。旧的预备检查回执、暂停标记和原始运行数据全部保留，逐次结果位于 `operations/` 与 [运行账本](run_ledger.json)。

执行器审计读取 S02 原始日志中的实际执行与完成配对，以及 N209 原始事件、公开包与保存状态。终止样点的提案单独作为门控记录。决策重放使用原传感包，外置真值拒绝事件从实际物理记录核查。完整控制试验从 t=0 启动。

恢复时先核验对应命令的进程和已提交原始记录。用户保留原尝试编号及失败前缀。新运行目录中的同名命令要求原冻结配置和新记录身份。
