# 待授权的纯双臂后续任务

以本轮正方体侧面中点模型、三轴平移与翻滚初态和公开测量资格为起点。下一轮只检验更长时间的目标惯性保持，沿用 D02 的控制和测量配置，实测剩余关节行程、最小任务奇异值、载荷及角速退出时间。基座继续自由转动，保持角速门为 `0.005°/s`，验收窗口在运行前冻结。

可提请授权一个抓后 180 s 窗口 `[t_c+20 s, t_c+200 s]`，另配同轨迹执行器重放和控制时序重放。是否启动以及新额度由下一轮另行授权。若首个阻塞为行程或奇异限制，再据实际轨迹定义一项臂形控制改动。

开始前读取 [当前报告](report.md)、[任务资格](qualification.json)、[模型清单](cube_side_midpoints/model_manifest.json)、[任务契约](cube_side_midpoints/task_contract.json)、[六维初态](cube_side_midpoints/spatial_initial_state.json) 和 [账本](run_ledger.json)。
