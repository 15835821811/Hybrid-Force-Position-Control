# G1 启动核验与授权关口预登记

## 1. 身份、范围与状态

- 任务书：用户2026-11-30提供的G1执行任务书，原字节另存G1_EXECUTION_BRIEF.md。
- 独立分支：codex/system-g1-physical-interface-sync。
- G0本地基线快照提交：6415dec0a948e9f5c1e6f6b9deccba31cad16add；父提交为1b9b059a6776686901486416dc1447e264b7e8a4。
- 该G0提交是本次在指定G1分支新建立的快照，不冒充此前已存在的G0提交。100项G0交付、12个实现文件、原总纲、manifest/handoff均按字节复制并校验；原s03r0工作树和新增的用户RAR不动。仅为新路径添加字节稳定/LFS声明。
- 当前仅授权：只读入口检查、静态几何最小反例、任务书勘误提案和停止交接。尚未进入控制链修改。
- 若确认weld目标与真实接触面设计配合不兼容，严格触发G1.3/5.2授权暂停：不激活冲突weld，不做新闭环，不改物理模型，不先跑G1.4/G1.5/G1.6来绕过暂停。

## 2. 固定输入与只读方法

1. G0完整manifest、原始输入清单、源身份、277项受保护文件，以及report/qualification/handoff/frame_contract/THEORY_REVIEW；S02、N209三条原始轨迹与完整配置按原SHA256核验。
2. 任务书所指models/flexiv_rizon4s_scene.xml确为早期模型：目标是mocap，没有物理抓捕pad、target自由关节或weld。实际历史模型由adaptive_capture.plant -> geometry_capture.design.compile_model加载models/flexiv_rizon4s_n206_tool_scene.xml；禁止用早期模型偷换基线。
3. 接触面是XML圆柱pad与box plate的固定表面，不是STL末端网格面或求解器瞬时接触点。STL仍是机器人碰撞体；不从历史成功状态拟合偏置。
4. 独立从XML局部变换推导F、E_model、E_face、目标几何体原点O、G_model、G_face及配合变换T_m。T为真实COM且轴沿目标body，H1使用原配置COM偏置。
5. E_face取pad正Z面中心、+Z外法向、X/Y沿工具固定轴。G_face取plate负Z外表面中心、+Z外法向、X沿plate X，因此R_OGface=R_Oplate Rx(pi)。设计T_m为Rx(pi)、平移零，真实表面贴合且外法向相反；不选择偏置来吸收旧site误差。
6. 仅作局部SE(3)代数与冻结模型编译字段交叉核验；没有mj_step、没有新控制器调用、没有把静态假设装配写入真实qpos/qvel、没有激活weld。
7. 使用用户指定C:\Users\admin\.conda\envs\rltoorch\python.exe。实测Python3.9.18、MuJoCo3.3.2、NumPy1.21.6、SciPy1.11.2，与G0的Python3.10.19/NumPy1.26.4不同。这里只证明包导入/静态编译，不宣称新环境已通过动态等价性验收。pytest未安装，不安装/升级任何包。

## 3. 预算与记账

- 全阶段上限：2个科学实现版本，6次新完整闭环尝试，1次确证纯代码错误重试；CPU与墙钟分别21600秒。
- 当前授权前阶段：新闭环0、积分步0、预测0、科学控制实现0；一个只读静态诊断实现。
- 首次数值静态核验前冻结本计划SHA256和脚本SHA256，输出registration.json；后续改动必须有新版本/新回执，不覆盖旧输出。
- 墙钟从用户任务书消息时间2026-11-30T16:21:57+08:00计，包括入口核验、Git与文档处理。
- 早期只读环境/哈希核验及Git工具未返回子进程CPU秒，明确列为unmeasured而非0；后续诊断记录process_time和perf_counter。存在此缺口时不宣称已精确审计全阶段累计CPU预算。
- 记录第一次包元数据检查的AttributeError（部分distribution缺Name）及只读修正；不是动力学失败，也不消耗闭环Bug重试。

## 4. 契约差异，禁止静默改写

- G0名义相对线速门为0.35mm/s，0.1mm/s是额外严格诊断；任务书4.2要求0.1mm/s可作为G1前瞻收紧，但不能叫原样继承。拟在授权后的G1同时输出两套口径，不改G0。
- 关节速度继承3.5e-4rad/s；背景文字的0.001rad/s及0.37%不作为门限。
- 4rad/s²全时域诊断及原FAIL持续保留。G1任务书的接触瞬态移交G3政策与总纲硬约束须分字段表达；因果归类本身不能把全时域违规改为PASS。当前不更改任何资格口径。
- 40ms为21端点/20区间，最后端点t_latch^-；不声称已证明严格连续时间区间界。
- T_m平移必须由几何独立确定。当前贴合方案t_m=0；一般非零t_m必须对D=G_face T_m配合点计算位置/速度/加速度误差，不直接相减不同点速度。
- 软weld不能预设唯一弹性势能；全刚体投影分解仍精确，七关节约化式才需要消去目标独立DOF。保持端口功、约束功、被动功与能量残差分账。
- 原MASTER_EXECUTION_PLAN.md本轮暂不回写：先输出经交叉核查的勘误建议，待授权关口解决后在G1新版本同步；不得破坏G0冻结源身份。

## 5. 停止交付

一旦静态不兼容确证，交付interface_registration/frame_contract/latch_consistency/qualification/handoff/completion_audit/report/ledger和最小修复提案。G1其余未执行项明确NOT_EVALUATED/NOT_ADMITTED，缺少新轨迹/双重放/视频不伪造占位成功。现有G0图表仅作为已验证历史证据链接，不冒充新G1结果。

禁止修改任何旧控制器、抓后阻尼或状态机、物理几何/质量/惯量/刚度；禁止推送、合并main、启动G2/H2、噪声时延实验或60s闭环控制。
