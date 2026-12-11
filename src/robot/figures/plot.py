"""Vẽ biểu đồ cho báo cáo từ results/phase.csv (bonus trình bày).

Chạy từ src/robot/:  python figures/plot.py
Cần matplotlib (không nằm trong requirements.txt của lab): python -m pip install matplotlib
"""
import csv
import math
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BLUE = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]   # một sắc độ xanh, nhạt -> đậm
INK, MUTED, GRID = "#1f1f1f", "#6b6b6b", "#e4e4e4"


def load(name):
    with open(ROOT / "results" / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelcolor=INK)


def heatmaps(rows):
    cmap = LinearSegmentedColormap.from_list("seq", BLUE)
    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})
    fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.9), sharey=True, constrained_layout=True)
    for ax, src, title in zip(axes, ("centerline", "astar"), ("Bám tâm hành lang", "Bám đường A* (--astar)")):
        cnt = defaultdict(int)
        for r in rows:
            if r["split"] == "tuning" and r["path_source"] == src:
                cnt[(float(r["width"]), float(r["lookahead"]))] += int(r["success"])
        grid = [[cnt[(w, ld)] for ld in lds] for w in widths]
        im = ax.imshow(grid, cmap=cmap, vmin=0, vmax=5, origin="lower", aspect="auto")
        for i, w in enumerate(widths):
            for j, ld in enumerate(lds):
                v = grid[i][j]
                ax.text(j, i, str(v), ha="center", va="center", fontsize=9, color="white" if v >= 3 else INK)
        ax.set_xticks(range(len(lds)), [f"{x:g}" for x in lds])
        ax.set_yticks(range(len(widths)), [f"{x:g}" for x in widths])
        ax.set_xlabel("khoảng nhìn trước l_d (m)", color=INK)
        ax.set_title(title, color=INK, fontsize=10, loc="left")
        for s in ax.spines.values():
            s.set_visible(False)
        ax.tick_params(length=0, labelcolor=INK)
    axes[0].set_ylabel("bề rộng hành lang W (m)", color=INK)
    cb = fig.colorbar(im, ax=axes, shrink=0.85, ticks=range(6))
    cb.set_label("số lượt tới đích / 5", color=INK)
    cb.outline.set_visible(False)
    fig.suptitle("TN B: số lượt tới đích trên 5 seed tuning theo W × l_d (v_ref 0,6 m/s)", color=INK, fontsize=11,
                 x=0.01, ha="left")
    fig.text(0.01, -0.03, "Mô phỏng numpy 2D của lab, không suy ra cho robot thật. Nguồn: results/phase.csv",
             color=MUTED, fontsize=8)
    fig.savefig(HERE / "phase_heatmap.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


def clearance(rows, W=1.6, theta_deg=108.2):
    """Khoảng hở nhỏ nhất (đo, tệ nhất trên 5 seed) so với mô hình dây cung W/2 - 0,2 - (l_d/2) sin(theta/2)."""
    worst = defaultdict(lambda: math.inf)
    for r in rows:
        if r["split"] == "tuning" and r["path_source"] == "centerline" and float(r["width"]) == W:
            worst[float(r["lookahead"])] = min(worst[float(r["lookahead"])], float(r["min_clearance"]))
    lds = sorted(worst)
    model = [W / 2 - 0.2 - ld / 2 * math.sin(math.radians(theta_deg) / 2) for ld in lds]
    fig, ax = plt.subplots(figsize=(6.0, 3.6), constrained_layout=True)
    style(ax)
    ax.axhline(0, color=MUTED, lw=1)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.plot(lds, [worst[x] for x in lds], color="#2370cd", lw=2, marker="o", ms=6, label="đo (tệ nhất trên 5 seed)")
    ax.plot(lds, model, color="#6b6b6b", lw=2, ls="--", label="mô hình dây cung, θ = 108,2°")
    ax.set_xlabel("khoảng nhìn trước l_d (m)", color=INK)
    ax.set_ylabel("khoảng hở nhỏ nhất (m)", color=INK)
    ax.set_title(f"TN B: khoảng hở nhỏ nhất theo l_d, W = {W:g} m, v_ref 0,6 m/s", color=INK, fontsize=10, loc="left")
    ax.text(lds[0], 0.01, "dưới 0 = va chạm", color=MUTED, fontsize=8, va="bottom")
    ax.legend(frameon=False, labelcolor=INK, fontsize=9)
    fig.savefig(HERE / "clearance_vs_lookahead.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    phase = load("phase")
    heatmaps(phase)
    clearance(phase)
    print("wrote figures/phase_heatmap.png, figures/clearance_vs_lookahead.png")
