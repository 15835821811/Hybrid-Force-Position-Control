# 动量相容的相对动能与耗散条件

## 刚体共旋投影

设 $v$ 为组合体广义速度，$U(q)$ 将以组合体质心 $C$ 为原点的刚体旋量 $\xi=[V_C;\omega]$ 映射成广义速度。两个浮动关节都按该刚体场运动，内部关节速度为零。质量矩阵 $M(q)$ 正定。定义

$$h=U^T Mv=[P;H_C],\qquad
\mathcal I=U^TMU=\operatorname{diag}(m I_3,I_C).$$

质心定义消除平移与旋转锁定惯量的交叉项。取 $\xi_c=\mathcal I^{-1}h$、$u=v-U\xi_c$，得 $U^TMu=0$。因此
$$
K_{\rm rel}=\tfrac12 u^TMu
  =\tfrac12 v^TMv-\left(\frac{P^TP}{2m}+\tfrac12 H_C^TI_C^{-1}H_C\right).
$$
第一项是完整组合体动能，括号内记为 $K_c$。投影余量非负，且等于零当且仅当 $v=U\xi_c$。它包含关节运动、有限刚度约束允许的相对运动及显式关节转子惯量。

目标质心位置为 $p_T$，世界速度为 $(\dot p_T,\omega_T)$。目标六维误差为 $e_T=J_Tu=[\dot p_T-V_C-\omega_c\times(p_T-C);\omega_T-\omega_c]$。基座有对应的 $e_B$。目标相对基座角速度应另算为 $R_B^T(\omega_T-\omega_B)$。两者的参考场不同，即使末端目标惯性角速度非零，$e_T$ 仍可能为零。

当 $P,H_C$ 守恒时，$\dot V_C=0$、$\dot\omega_c=-I_C^{-1}\dot I_C\omega_c$。设 $r_i=p_i-C$、$w_i=\dot p_i-V_C$、$I_i$ 为各刚体世界系质心惯量，锁定惯量变化为
$$
\dot I_C=\sum_i\left([\omega_i]_\times I_i-I_i[\omega_i]_\times+
m_i[2(r_i^T w_i)I_3-w_i r_i^T-r_iw_i^T]\right).
$$
因此
$$\dot e_T=J_T a+\dot J_Tv-
[\dot\omega_c\times(p_T-C)+\omega_c\times(\dot p_T-V_C);\dot\omega_c].$$
基座使用同一形式。若存在可估计的外力，可以在参考导数加入 $\dot V_C$、$I_C^{-1}\dot H_C$。本研究沿用自由漂浮名义模型，独立裁判单独核对漂移。

## 功率平衡

利用完整机械动能恒等式，记 $P_j=\tau^T\dot q_j$，$P_p=v^Tf_p$，并将焊接与其他接触功率按原生约束行分组。组合体瞬时相对动能满足
$$\dot K_{\rm rel} = P_j+P_p+P_{\rm weld}+P_{\rm contact}
   +\tfrac12\omega_c^T\dot I_C\omega_c
   -V_C^T\dot P-\omega_c^T\dot H_C.$$
模型没有重力和外部致动。理想双边闭链中，$P_{\rm weld}=(Jv)^T\lambda=0$。转动参考动能的导数为 $\omega_c^T\dot H_C-\tfrac12\omega_c^T\dot I_C\omega_c$，对应构型变化项的符号为正。电机负功单独不足以判定相对动能下降。

原生软焊的瞬时功率为 $(J_s v)^T\lambda_s$。该量可以为正，代表变形释放、阻尼和几何耦合的合成作用。如果另有机械弹簧模型满足 $w=-K\phi-D\dot\phi$，$\dot\phi=Jv$，且 $K$ 为常数对称半正定、$D$ 对称半正定，则焊接功率等于 $-\frac{d}{dt}(\phi^T K\phi/2)-\dot\phi^TD\dot\phi$。变化刚度会进一步引入 $\phi^T\dot K\phi/2$。MuJoCo 通过状态相关的参考加速度和正则化求约束力，本算例以可读回的有符号焊接功累计储能释放和耗散的合量。局部约束残差与固定状态的力矩灵敏度分别核验。[MuJoCo 3.3.2 约束动力学](https://mujoco.readthedocs.io/en/3.3.2/computation/index.html)

## 控制可行性与有条件收敛

软焊下，$\lambda_s$ 对输入局部仿射。D5 将名义功率写为 $p_0+c^T(\tau-\tau_0)$，加入
$$p_0+c^T(\tau-\tau_0)\le -\alpha K_{\rm rel}+s,\qquad \alpha=5\;{\rm s}^{-1},\quad s\ge0.$$
$s$ 只放宽能量目标，二次代价对其计罚。执行器、预测载荷、加速度和位姿约束保持为硬约束。定义 $\mathcal C(q,v)$ 为包含变化率的非空硬可行集。允许零松弛的充要条件为
$$\min_{\tau\in\mathcal C(q,v)} [p_0+c^T(\tau-\tau_0)] \le -\alpha K_{\rm rel}.$$
该条件随约束秩、载荷、关节裕量、估计误差和上一拍输入变化。平衡附近 $c$ 可能很小。软焊回弹或几何功率可使单拍预测只有正功率可达。

对理想满秩双边模型，如果 $(q,v)$ 始终在所考虑的正向不变域，动力学无未建模功，守恒动量固定，且闭环输入以 $\alpha>0$ 逐时满足同一不等式及 $s=0$，则 $\frac{d}{dt}(e^{\alpha t}K_{\rm rel})\le 0$。结合均匀质量矩阵下界 $m_*>0$，
$$\|u(t)\|\le \sqrt{2K_{\rm rel}(0)/m_*}\,e^{-\alpha t/2}.$$
结论对应内部速度趋于零及共旋速度集合的稳定性。给定构型是否为约束可行的相对平衡，另取决于当时的惯性与执行器能力。相对能量本身不辨别不同的闭链构型。

对有限刚度、模型偏差、采样和回退，若在整个分析区间可用 $\epsilon(t)\ge0$ 上界实际功率与名义证书的差，并以 $s(t)$ 覆盖名义松弛、回退及采样间变化，有
$$K_{\rm rel}(t)\le e^{-\alpha t}K_{\rm rel}(0)
+\int_0^t e^{-\alpha (t-\sigma)}[s(\sigma)+\epsilon(\sigma)]\,d\sigma.$$
一致有界时给出上界 $(\bar s+\bar\epsilon)/\alpha$。仿真报告有限时窗的实测功、相对动能、名义松弛、逐段平衡残差和接口约束。理论误差上界需要额外的统一扰动和采样间假设。

## 离散核对

逐步以左端命令更新后的功率和下一时刻命令更新前的功率作梯形积分。焊接事件不同侧的功率分别保留，未对同一个时刻两侧直接插值。对每一阶段核对
$$r_{\rm rel}=\Delta K_{\rm rel}+\Delta K_c-
 (W_j+W_p+W_{\rm weld}+W_{\rm contact}).$$
$K_c$ 由独立读回的真实质心动量和锁定惯量计算，包含实际数值动量漂移。D1 的 10 个动力学样本中，$\dot I_C$ 的中心差分最大绝对分量误差为 $2.65\times10^{-9}$ kg·m²/s。加入动量漂移修正后，理论相对功率与差分的最大绝对差为 $1.19\times10^{-12}$ W。
