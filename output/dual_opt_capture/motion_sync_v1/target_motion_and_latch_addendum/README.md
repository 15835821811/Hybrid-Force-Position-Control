# 目标卫星参数、运动能量与锁紧前后动力学

[下载完整补充包 ZIP](target_motion_and_latch_addendum.zip) · [目标卫星参数与运动能量分析](目标卫星参数与运动能量分析.md) · [锁紧前后动力学专项报告](lock_transition/README.md) · [九页诊断图集](lock_transition/lock_transition_diagnostics.pdf)

本目录汇集名义 D 组 `D_nominal_02` 的两项补充分析。浏览下方链接可直接查看文件。完整 ZIP 还包含复现脚本、依赖的工程模块、模型、配置和 24 个原始数据块。

| 数据与媒体 | 链接 |
| --- | --- |
| 0–24.042 s，12,022 拍 | [四视角视频](full_capture.mp4) · [目标速度 CSV](lock_transition/D_full_target_velocity_2ms.csv) · [运动能量 NPZ](figures/target_satellite_motion_energy.npz) |
| 卫星参数与运动能量 | [质量、惯量与运动数据](figures/target_satellite_motion_energy.json) · [位姿](figures/target_satellite_inertial_pose_offset.pdf) · [速度](figures/target_satellite_velocity_decay.pdf) · [能量](figures/target_satellite_energy_dissipation.pdf) |
| 3.700–6.000 s，1,151 拍 | [0.1 倍速接口特写](lock_transition/lock_interfaces_0p1x.mp4) · [逐拍 CSV](lock_transition/lock_transition_2ms.csv) · [局部 NPZ](lock_transition/lock_transition_2ms.npz) · [切换与守恒校验](lock_transition/lock_diagnostics.json) |
| 锁紧前后图表 | [总览与八组独立 PDF、PNG](lock_transition/README.md) · [角速度](lock_transition/01_target_angular_velocity.pdf) · [角加速度](lock_transition/02_target_angular_acceleration.pdf) · [质心合力矩](lock_transition/06_target_com_moment.pdf) · [角动量](lock_transition/07_angular_momentum.pdf) |

![双锁前后目标角速度与转向](lock_transition/00_overview.png)

## 查看与复现

下载并解压完整 ZIP，在浏览器中打开 `lock_transition/index.html`。左右方向键每次移动一个 2 ms 物理样本。

在解压根目录执行 `python reproduce.py --verify-only` 核对 SHA-256。重建分析请按包内 README 安装数值计算、视频和字体依赖，再运行 `python reproduce.py`。输出写入 `regenerated/`。原始模型、配置、轨迹和分析产物均按原字节保存，仅回执副本的本地目录字段已相对化并重算校验值。

- [目标卫星分析脚本](../../../../tools/motion_sync_target_satellite.py) · [逐拍诊断与重放](../../../../tools/motion_sync_latch_diagnostics.py) · [曲线生成](../../../../tools/motion_sync_latch_figures.py) · [特写视频](../../../../tools/motion_sync_latch_video.py) · [查看页模板](../../../../tools/motion_sync_latch_viewer.html)
- [压缩包校验值](package_manifest.json) · [来源和原文件校验值](provenance.json) · [主实验报告](../../../../reports/motion_sync_v1.md) · [双臂 TCP 六维载荷补充包](../tcp_wrench_addendum/README.md)
