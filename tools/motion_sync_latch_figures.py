"""Chinese PDF plates for the D latch interval. No interpolation or decimation."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.ticker import MaxNLocator
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

from tools.motion_sync_latch_diagnostics import norm

INK, GREY, X, Y, Z, VIOLET, RED = "#142e46", "#52697b", "#1768ac", "#cb5926", "#038076", "#885289", "#b94256"
XYZ = (X, Y, Z)
BAND = "#e5f0fb"
LOCK, RIGHT, TOUCH = "#73438b", "#088778", "#966135"
GROUP = ("基座", "左臂", "右臂", "目标", "总和")
GCOL = (X, VIOLET, Z, Y, INK)
FULL, DETAIL = (3.7, 6.), (3.95, 4.2)
TICKS = [3.7, 4., 4.25, 4.5, 4.75, 5., 5.25, 5.5, 5.75, 6.]
META = {"CreationDate": None, "Creator": "MuJoCo / D_nominal_02"}
NAMES = ["overview", "target_angular_velocity", "target_angular_acceleration", "base_angular_velocity",
         "target_com_velocity", "tcp_velocity", "target_com_moment", "angular_momentum", "target_attitude"]


def setup():
    for name in ("msyh", "msyhbd"):
        font_manager.fontManager.addfont(str(Path("C:/Windows/Fonts") / (name + ".ttc")))
    plt.rcParams.update({"font.family": "Microsoft YaHei", "font.size": 9.5, "axes.unicode_minus": True,
                         "pdf.fonttype": 42, "path.simplify": False, "text.color": INK, "xtick.color": GREY,
                         "ytick.color": GREY, "axes.labelcolor": GREY, "axes.spines.right": False,
                         "axes.spines.top": False, "axes.spines.left": False, "axes.edgecolor": "#bdcbd3",
                         "lines.solid_capstyle": "round", "legend.frameon": False})


class Page:
    def __init__(self, a, e, number, title, subtitle, note):
        self.a, self.e = a, e
        self.t = a["time_s"]
        self.number = number
        self.fig = f = plt.figure(figsize=(11.7, 8.28))
        f.text(.05, .947, f"{number:02}   /   {title}", fontsize=18, fontweight="bold", va="center")
        f.text(.955, .947, "D_nominal_02     /     3.700–6.000 s     /     1,151 点", ha="right", va="center",
               fontsize=10, color=GREY)
        f.text(.05, .899, subtitle, fontsize=11, va="center")
        self.events = [(self.t[e[k]], col, style) for k, col, style in
                       [("contact", TOUCH, ":"), ("right", RIGHT, "--"), ("lock", LOCK, "-.")]]
        for j, (label, (time, color, style)) in enumerate(zip(["首次接触", "右臂锁紧", "双臂锁紧"], self.events)):
            x = [.05, .238, .427][j]
            f.add_artist(Line2D([x, x + .029], [.852, .852], color=color, lw=1.5, ls=style, transform=f.transFigure))
            f.text(x + .037, .852, f"{label}  {time:.3f} s", fontsize=9.5, color=color, va="center")
        f.add_artist(Rectangle((.635, .843), .026, .018, facecolor=BAND, transform=f.transFigure))
        f.text(.668, .852, f"闭链权重渐变  {self.t[e['active']]:.3f}–{self.t[e['full']]:.3f} s",
               fontsize=9.5, color=GREY, va="center")
        f.add_artist(Line2D([.05, .955], [.823, .823], color="#c2d2dd", lw=.75, transform=f.transFigure))
        f.text(.05, .033, note, color=GREY, fontsize=9.1, va="center")
        f.text(.955, .033, "惯性系 W    /    2 ms 原始采样", ha="right", va="center", color=GREY, fontsize=9.1)

    def grid(self, rows, wide=False):
        g = self.fig.add_gridspec(rows, 2, left=.087, right=.953, bottom=.123, top=.748,
                                  width_ratios=[1.44, 1.] if wide else [1., 1.],
                                  wspace=.205 if wide else .21, hspace=.62 if rows == 3 else .73)
        return np.array([[self.fig.add_subplot(g[i, j]) for j in range(2)] for i in range(rows)])

    def plot(self, ax, title, unit, values, labels, colors, window=FULL, *, paired=False, bottom=False,
             dots=False, logarithmic=False, styles=None, wide=False):
        t = np.repeat(self.t, 2) if paired else self.t
        valid = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
        left, end = self.t[self.e["active"]], self.t[self.e["full"]]
        ax.axvspan(left, end, color=BAND, zorder=-5)
        for time, color, ls in self.events:
            ax.axvline(time, color=color, lw=.96, ls=ls, zorder=-1)
        if not logarithmic:
            if any(np.nanmin(data[valid]) <= 0. <= np.nanmax(data[valid]) for data in values):
                ax.axhline(0., color="#879cac", lw=.65, zorder=-2)
        else:
            ax.set_yscale("log")
        for j, (ys, label, color) in enumerate(zip(values, labels, colors)):
            ax.plot(t[valid], ys[valid], label=label, color=color, lw=1.25 if len(values) < 4 else 1.03,
                    ls=styles[j] if styles else "-", marker="o" if dots else None, ms=2.35, mew=0,
                    markevery=(1, 2) if dots and paired else 1)
        ax.set_xlim(*window)
        if window == FULL:
            ax.set_xticks(TICKS if wide else [3.7, 4., 4.5, 5., 5.5, 6.])
        elif window == DETAIL:
            ax.set_xticks(np.arange(3.95, 4.201, .05))
        ax.set_title(title, loc="left", fontsize=10.2, fontweight="bold", pad=9)
        if len(labels) > 1:
            ax.legend(loc="lower right", bbox_to_anchor=(1.012, 1.03), fontsize=8.2, ncol=len(labels),
                      handlelength=1.3, handletextpad=.36, columnspacing=.8, borderpad=0.)
        ax.set_ylabel(unit, fontsize=9.2, labelpad=5)
        ax.grid(axis="y", lw=.55, color="#dce5eb", zorder=-3)
        ax.set_axisbelow(True)
        if not logarithmic:
            ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
            ax.ticklabel_format(axis="y", useOffset=False, style="plain")
        ax.tick_params(axis="both", length=0, pad=3, labelsize=8.5)
        ax.margins(y=.12)
        if bottom:
            ax.set_xlabel("仿真时刻 (s)", fontsize=9, labelpad=3)
        else:
            ax.tick_params(labelbottom=False)

    def write(self, pdf, directory):
        name = f"{self.number:02}_{NAMES[self.number]}"
        pdf.savefig(self.fig)
        self.fig.savefig(directory / (name + ".pdf"), metadata=META)
        self.fig.savefig(directory / (name + ".png"), dpi=190)
        plt.close(self.fig)
        return [name + ext for ext in (".pdf", ".png")]


def vector(v, scale=1., magnitude=False):
    series = list((scale * v).T)
    if magnitude:
        return series + [norm(v) * scale], ("X", "Y", "Z", "模长"), (*XYZ, INK)
    return series, ("X", "Y", "Z"), XYZ


def pair(x, y):
    return np.stack([x, y], axis=1).reshape(-1, *x.shape[1:])


def mark(ax, t, y, i, text, offset, color=INK):
    ax.scatter(t[i], y[i], s=23, color=color, edgecolor="white", linewidth=.75, zorder=5)
    ax.annotate(text, (t[i], y[i]), xytext=offset, textcoords="offset points", fontsize=9.2, va="center",
                ha="left" if offset[0] > 0 else "right", color=color, zorder=6,
                arrowprops=dict(arrowstyle="-", color=color, lw=.7, shrinkB=4),
                bbox=dict(boxstyle="round,pad=.18", fc="white", ec="none", alpha=.96))


def overview(a, e):
    w, u, t = a["target_spin_rad_s"], a["target_signed_spin_rad_s"], a["time_s"]
    p = Page(a, e, 0, "双锁后目标先加速再减速，原转轴上的分量随后变号",
             "双锁瞬间角速度连续。以该时刻的模长为基准，首次降至一半用时 190 ms，首次降至一成用时 366 ms。",
             "左下圆点为每 2 ms 的原始值。投影取双锁时角速度的单位方向，投影变号时三维模长仍大于零。")
    x = p.fig.add_axes([.087, .491, .866, .25])
    p.plot(x, "目标角速度模长", "rad/s", [w], [""], [X], wide=True, bottom=True)
    x.set_ylim(-.006, .097)
    for k, label, xy in [("peak", "4.094 s   峰值 0.082904", (52, 2)),
                         ("pct_50", "4.232 s   降至 50%", (49, 9)),
                         ("pct_10", "4.408 s   降至 10%", (-59, 12)),
                         ("minimum", "4.506 s   低谷 0.000355", (10, 26)),
                         ("rebound", "4.906 s   回升至 0.007828", (47, 35))]:
        mark(x, t, w, e[k], label, xy, X)
    y = p.fig.add_axes([.087, .123, .387, .243])
    p.plot(y, "锁紧窗口放大", "rad/s", [w], [""], [X], window=(3.95, 4.12), dots=True, bottom=True)
    y.set_xticks([3.95, 4., 4.04, 4.08, 4.12])
    y.set_ylim(.0797, .0833)
    mark(y, t, w, e["lock"], "双锁  0.080556", (-10, 40), LOCK)
    z = p.fig.add_axes([.566, .123, .387, .243])
    p.plot(z, "低速段放大", "rad/s", [w, u], ["模长", "双锁轴投影"], [X, Y], window=(4.40, 6.),
           bottom=True, styles=["-", "--"])
    z.set_xticks([4.4, 4.8, 5.2, 5.6, 6.])
    mark(z, t, u, e["rebound"], "−0.007753", (18, 25), Y)
    return p


def rows_page(a, e, number, title, subtitle, note, rows, detail=DETAIL):
    p = Page(a, e, number, title, subtitle, note)
    axes = p.grid(len(rows), wide=True)
    for j, win in enumerate([FULL, detail]):
        for i, (name, unit, spec, paired) in enumerate(rows):
            head = name if not j else ("锁紧细节" if detail == DETAIL else "局部放大")
            p.plot(axes[i, j], head, unit, *spec, window=win, paired=paired, bottom=i == len(rows) - 1,
                   dots=bool(j and detail[1] - detail[0] < .28), wide=not j)
    return p


def spins(a, e):
    w = a["twist_T_W"][:, 3:]
    speed = norm(w)
    signed = a["target_signed_spin_rad_s"]
    return rows_page(a, e, 1, "目标卫星惯性角速度",
        "双锁后 52 ms 角速度模长达到峰值，78 ms 首次低于双锁值。右列圆点保留每个物理样本。",
        "有符号分量为角速度在双锁时转轴上的投影。每步变化按当前样本减去前一拍，单位为 mrad/s。",
        [("角速度分量", "rad/s", vector(w), False),
         ("角速度模长与方向", "rad/s", ([speed, signed], ["模长", "转轴投影"], [X, Y]), False),
         ("相邻样本模长变化", "mrad/s", ([np.r_[np.nan, 1e3 * np.diff(speed)]], [""], [VIOLET]), False)])


def acceleration(a, e):
    alpha = pair(a["target_acceleration_in_W"][:, 3:], a["target_acceleration_out_W"][:, 3:])
    slope = pair(a["spin_slope_in_rad_s2"], a["spin_slope_out_rad_s2"])
    return rows_page(a, e, 2, "目标卫星惯性角加速度与实际制动",
        "角加速度可改变转速或转轴。沿当前角速度方向的分量给出模长变化率，双锁瞬间该值仍为正。",
        "同一时间先画指令更新前值，再画更新后值。右列圆点为更新后值，竖向连接保留加速度跳变。取自动力学解，无数值微分。",
        [("角加速度分量", "rad/s²", vector(alpha), True),
         ("角加速度模长", "rad/s²", ([norm(alpha)], [""], [X]), True),
         ("角速度模长变化率", "rad/s²", ([slope], [""], [Y]), True)])



def base(a, e):
    w = a["twist_B_W"][:, 3:]
    return rows_page(a, e, 3, "自由漂浮基座的惯性角运动",
        "基座角速度模长在双锁后先降后升，于 4.902 s 达到本窗口峰值 2.165 mrad/s。",
        "末行为基座绕自身质心的自旋角动量。图 07将基座与双臂、目标统一换算到系统质心后再求和。",
        [("基座角速度分量", "mrad/s", vector(w, 1e3), False),
         ("基座角速度模长", "mrad/s", ([1e3*norm(w)], [""], [X]), False),
         ("基座自旋角动量", "mN·m·s", vector(a["H_group_spin_W"][:, 0], 1e3), False)])


def translation(a, e):
    v = a["twist_T_W"][:, :3]
    pos = a["target_com_W"] - a["target_com_W"][e["lock"]]
    return rows_page(a, e, 4, "目标质心的惯性线速度与位移",
        "双锁时质心速率为 4.640 mm/s，64 ms 后升至 4.806 mm/s。窗口内最低值为 0.733 mm/s。",
        "位移以 4.042 s 的目标质心为原点，三轴平行于惯性系 W。所有速度在 W 系中计算。",
        [("目标质心线速度分量", "mm/s", vector(v, 1e3), False),
         ("目标质心速率", "mm/s", ([1e3*norm(v)], [""], [X]), False),
         ("相对双锁位置的位移", "mm", vector(pos, 1e3), False)])


def tcp(a, e):
    p = Page(a, e, 5, "双臂 TCP 的惯性运动与抓取点随动",
        "双锁时左右 TCP 线速分别为 6.877 和 4.868 mm/s。两侧抓取点的平动速度均包含目标翻滚产生的切向速度。",
        "速差为两速度向量之差的模长。末两行按对数刻度显示。角速度采用同一惯性坐标系，单位 mrad/s。")
    axes = p.grid(4)
    for j, side in enumerate(["左", "右"]):
        tip = a["tip_twist_W"][:, j]
        err = a["tcp_error_W"][:, j]
        for i, (k, name, unit) in enumerate([(slice(0, 3), "线速度", "mm/s"), (slice(3, 6), "角速度", "mrad/s")]):
            p.plot(axes[i, j], f"{side} TCP {name}", unit, *vector(tip[:, k], 1e3, True))
            p.plot(axes[i+2, j], f"{side} TCP 与对应捕获点的{name}差", unit,
                   [1e3 * norm(err[:, k])], [""], [VIOLET if not i else Z], bottom=i == 1, logarithmic=True)
    return p


def torques(a, e):
    ports = pair(a["port_moment_at_com_in_W_Nm"], a["port_moment_at_com_out_W_Nm"])
    tau = ports.sum(axis=1)
    parallel = .3 * pair(a["spin_slope_in_rad_s2"], a["spin_slope_out_rad_s2"])
    return rows_page(a, e, 6, "双臂施加在目标上的力矩",
        "所有力矩均换算到目标质心。合力矩模长峰值为 0.129114 N·m，出现在 4.152 s，方向接近当时角速度的反向。",
        "每侧力矩包含捕获点力偶和力臂叉乘力。每拍连接更新前后值，圆点为更新后值。负的沿轴力矩使目标转速下降。",
        [("左臂贡献", "N·m", vector(ports[:, 0]), True), ("右臂贡献", "N·m", vector(ports[:, 1]), True),
         ("两臂合力矩", "N·m", vector(tau), True),
         ("模长与制动", "N·m", ([norm(tau), parallel], ["模长", "沿瞬时转轴"], [X, Y]), True)])


def momentum(a, e):
    p = Page(a, e, 7, "各子系统角动量与总角动量守恒",
        "关于全系统质心计算各组自旋与轨道角动量之和。沿双锁时系统总角动量方向，目标分量到 6.000 s 减少 30.394 mN·m·s。",
        "右下角为总角动量相对 3.700 s 的向量差模长，使用 nN·m·s 刻度。窗口内相对漂移峰值为 1.19e−7。")
    axes = p.grid(3)
    total = a["H_C_W"]
    all_H = np.concatenate((a["H_group_C_W"], total[:, None, :]), axis=1)
    for i, axis in enumerate("XYZ"):
        p.plot(axes[i, 0], f"{axis} 分量", "mN·m·s", (1e3 * all_H[:, :, i]).T, GROUP, GCOL, bottom=i==2,
               styles=["-", "-", "-", "-", "--"])
    projected = all_H @ a["H_axis_W"]
    p.plot(axes[0, 1], "沿总角动量方向", "mN·m·s", (1e3 * projected).T, GROUP, GCOL, styles=["-"]*4+["--"])
    delta = projected[:, :4] - projected[e["lock"], :4]
    p.plot(axes[1, 1], "相对双锁的增量", "mN·m·s", (1e3*delta).T, GROUP[:4], GCOL[:4])
    p.plot(axes[2, 1], "总角动量漂移", "nN·m·s", [1e9 * a["H_drift_Nms"]], [""], [VIOLET], bottom=True)
    return p


def attitude(a, e):
    p = Page(a, e, 8, "目标相对惯性系的姿态变化",
        "双锁后，目标在 4.506 s 相对双锁姿态偏转 0.983°。至 6.000 s 的净转角为 0.503°，累计转动路径长为 1.468°。",
        "左列由旋转矩阵按 ZYX 顺序分解。右列基于当前姿态与双锁姿态的相对旋转矩阵，累计角度为相邻样本的转角之和。")
    axes = p.grid(3)
    for i, name in enumerate(["滚转角", "俯仰角", "偏航角"]):
        p.plot(axes[i, 0], name, "°", [a["target_rpy_W_deg"][:, i]], [""], [XYZ[i]], bottom=i == 2)
    p.plot(axes[0, 1], "相对双锁的旋转向量", "°", *vector(a["target_rotvec_lock_W_deg"]))
    p.plot(axes[1, 1], "相对双锁的净转角", "°", [a["target_angle_lock_deg"]], [""], [X])
    length = a["path_rotation_from_window_start_deg"]
    p.plot(axes[2, 1], "双锁后的累计转角", "°",
           [np.where(a["time_after_lock_ms"] >= 0, length - length[e["lock"]], np.nan)], [""], [Z], bottom=True)
    return p


def figures(a, e, directory):
    setup()
    names = ["lock_transition_diagnostics.pdf"]
    with PdfPages(directory / names[0], metadata=META) as pdf:
        for generator in [overview, spins, acceleration, base, translation, tcp, torques, momentum, attitude]:
            names.extend(generator(a, e).write(pdf, directory))
    return names
