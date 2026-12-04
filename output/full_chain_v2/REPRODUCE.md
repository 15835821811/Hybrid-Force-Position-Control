# 复现单臂开发结果

使用 `codex/single-arm-full-chain-v2` 工作树。冻结目录中的原 27 项验收表、历史配置、旧轨迹和账本可随提交读取。Git LFS 存放物理轨迹与视频。

```powershell
git lfs pull --include='output/full_chain_v2/**'
```

执行脚本以 Python 3.10.19、MuJoCo 3.3.2、NumPy 1.26.4、SciPy 1.11.2 和 PyYAML 6.0.1 锁定的环境运行。可通过 `S03R0_PYTHON` 和 `S03R0_SITEPACKAGES` 指定本机解释器及对应包目录。绘图需要 Matplotlib 和 Pillow，视频需要 `ffmpeg` 和 `ffprobe`。

```powershell
.\tools\run_s03r0.ps1 -m tools.fc_v2_replay R01_V2_02_continuous_sync actuator --receipt-tag local01
.\tools\run_s03r0.ps1 -m tools.fc_v2_replay R01_V2_02_continuous_sync decision --receipt-tag local01
.\tools\run_s03r0.ps1 -m tools.fc_v2_media R01_V2_02_continuous_sync
```

固定输入重放从 home 启动独立植物，比较每一帧状态及锁紧事件。决策重放向新的控制器逐包送入原始公开测量，比较阶段、锁紧请求、力矩和关节参考。重放追加独立回执，重复执行时使用新的 `--receipt-tag`。`media/manifest.json` 将素材与数字数据索引的 SHA-256 关联。视频包含开始和实际终止时刻。

用下列命令开展新的正式名义尝试。正式尝试从 t=0 积分，使用新的 `--name` 计入开发账本。`acceleration_governed_v1` 执行原 4 rad/s² 限位，预接触逆动力学与锁紧后的预测模型使用 3.7 rad/s² 的设计余量。

```powershell
.\tools\run_s03r0.ps1 -m tools.fc_v2_run run --scene R01 --variant acceleration_governed_v1 --name R01_LOCAL_01
```
