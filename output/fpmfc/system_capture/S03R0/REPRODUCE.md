# S03R0 复现说明

本目录是不可覆盖证据集。现有结果上不得重复运行prepare/execute/report；在独立新工作树中复制审计源码及预注册计划后执行，保留原矩阵/预算，不重新调参。

环境：Python3.10.19、MuJoCo3.3.2、NumPy1.26.4、SciPy1.11.2、Matplotlib3.8.0、PyYAML6.0.1及pytest。仓库原requirements中的NumPy1.21.6不是本次实际环境，本阶段不篡改原requirements。历史虚拟环境启动器的原base路径已失效，本次使用相同版本/ABI的现存Python加载原site-packages，完整路径见registration.json。

本机入口（从本工作树根目录）：

```powershell
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit prepare
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit test --label final_preflight
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit source-preflight
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit freeze
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit execute
.\tools\run_s03r0.ps1 -m v6_mujoco.mission_audit report
```

实际先执行了preflight01的24项测试（20积分步），再做源核查并完成其余审计代码，最终执行final_preflight再冻结。每次命令的输出/CPU/积分步见receipts和tests。跨机器可用S03R0_PYTHON、S03R0_SITEPACKAGES指定匹配环境，或在正确venv直接用python -m入口并设置OPENBLAS_NUM_THREADS=OMP_NUM_THREADS=1。不存在依赖网络运行控制器的步骤。

execute仅做三个历史原力矩/事件重放、四个零控制校准与四个校准重放，不调用在线控制器。S02从已提交并校验哈希的raw应用/完成事件读取输入，N209从packets/events交叉核对trace；不能把S02 trace中的上一拍ctrl当成下一步命令。

NPZ定义：time_s对应状态时刻；applied_ctrl_nm[i]用于[i,i+1]，终点沿用末次已施加值，不计算终端未施加提案。qpos/qvel保留完整引擎状态；T_WT使用真实COM与目标body轴；T_WE是模型配准site，T_Wface是实际pad面；动量与惯量均W系；能量含armature。校准initial_integration_state只作独立诊断t0初始化，后续不注入状态。

report/plots只读上述数组，不产生新的mj_step。manifest与input_inventory分别追溯新证据和历史证据，原文件SHA256从不因新合同而更新。G0审计通过不等于G1–G7、C3或硬件资格通过。
