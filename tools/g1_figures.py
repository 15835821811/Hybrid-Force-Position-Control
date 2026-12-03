"""Render the independent, sample-aligned G1 capture metrics."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from tools.g1_candidate_common import CASES, OUT, load


LABELS = ("Position error (mm)", "Orientation error (deg)", "Linear velocity error (mm/s)",
          "Angular velocity error (deg/s)")
COLORS = ("#265FA6", "#BF5A13", "#128270")
STYLE = ("ep_W", "eR_G", "ev_W", "ew_W")
CONVERSION = (1e3, 180 / np.pi, 1e3, 180 / np.pi)
LIMITS = (.1, .05, 1., .2)


def main():
    dest = OUT / "figures"
    dest.mkdir(exist_ok=False)
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "svg.fonttype": "none",
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, grid = plt.subplots(2, 2, figsize=(9, 5.6), sharex=True, layout="constrained")
    for case, color in zip(CASES, COLORS):
        folder = OUT / "audited_runs" / case
        latch = load(folder / "metrics.json")["capture"]["latch_time_s"]
        with np.load(folder / "audit_trace.npz", allow_pickle=False) as data:
            t = data["time_s"]
            selected = (t >= latch - .04 - 1e-10) & (t <= latch + 1e-10)
            assert np.count_nonzero(selected) == 21
            millis = 1000 * (t[selected] - latch)
            for index, ax in enumerate(grid.flat):
                physical = np.linalg.norm(data["face_" + STYLE[index]][selected], axis=1)
                legacy = np.linalg.norm(data["capture_" + STYLE[index]][selected], axis=1)
                new = np.linalg.norm(data["new_" + STYLE[index]][selected], axis=1)
                np.testing.assert_allclose(physical, new, rtol=0, atol=1e-12)
                ax.plot(millis, physical * CONVERSION[index], color=color, linewidth=1.6)
                ax.plot(millis, legacy * CONVERSION[index], color=color, linestyle="--", linewidth=1.1)
    for (index, ax) in enumerate(grid.flat):
        ax.axhline(LIMITS[index], linewidth=1, color="#4A4A4A", linestyle=":")
        ax.set(ylabel=LABELS[index], xlim=(-40, 0), ylim=(0, None))
        ax.grid(axis="y", alpha=.17)
    for ax in grid[-1]:
        ax.set_xlabel("Time relative to latch (ms)")
    handles = [Line2D([0], [0], color=c, linewidth=2, label=n) for n, c in zip(CASES, COLORS)]
    handles += [Line2D([0], [0], color="#282828", label="Physical face"),
                Line2D([0], [0], color="#282828", linestyle="--", label="Old control site"),
                Line2D([0], [0], color="#4A4A4A", linestyle=":", label="Frozen limit")]
    fig.legend(handles=handles, loc="outside lower center", ncol=3, frameon=False)
    fig.savefig(dest / "capture_40ms.svg", metadata={"Date": None})
    fig.savefig(dest / "capture_40ms.png", dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    main()
