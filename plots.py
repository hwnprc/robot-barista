"""
plots.py - matplotlib pictures for the demo and the report.

  plot_workspace   - the counter seen from above: obstacles, spots, arm, cup trail
  plot_comparison  - bar charts comparing planners (from experiments.py results)
"""
import math

import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from kinematics import forward_kinematics
from scene import densify

COLOURS = {"A*": "#257de0", "RRT": "#f47230", "straight line": "#7a7a7a"}
INK = "#333333"


def plot_workspace(world, paths=None, ax=None, title="Workspace (counter seen from above)"):
    obstacles = world.obstacle_specs
    if ax is None:
        _, ax = plt.subplots(figsize=(6, 6))
    ax.add_patch(Circle((0, 0), 0.80, fill=False, ls=":", color="#aaaaaa"))   # max reach
    ax.axvline(-0.9, color="#bbbbbb", lw=6)                                   # wall
    for name, x, y, r, rgba in obstacles:
        ax.add_patch(Circle((x, y), r, color=rgba[:3], ec=INK, lw=1))
        ax.annotate(name, (x, y + r + 0.02), ha="center", fontsize=7, color=INK)
    for name, (x, y) in world.spots.items():
        colour = "#8e44ad" if "table" in name else "#008a17"
        ax.plot(x, y, "*" if "table" in name else "o", color=colour, ms=9)
        ax.annotate(name, (x, y - 0.07), ha="center", fontsize=7, color=colour)
    for name, path in (paths or {}).items():
        if not path:
            continue
        colour = COLOURS.get(name, "#00b894")
        hands = [forward_kinematics(*q)[1] for q in densify(path, 0.02)]
        ax.plot([h[0] for h in hands], [h[1] for h in hands], color=colour, lw=2, label=f"{name} cup path")
    ax.plot(0, 0, "s", color=INK, ms=8)
    ax.set_xlim(-1.0, 1.0)
    ax.set_ylim(-1.0, 1.0)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(title)
    if paths:
        ax.legend(loc="lower left", fontsize=8)
    return ax


def plot_comparison(summary, out_path):
    """summary: dict planner -> dict of metric -> value (means over all runs)."""
    metrics = [
        ("move_success", "Moves completed (%)", 100),
        ("success_rate", "Whole orders completed (%)", 100),
        ("length", "Joint motion per order (rad)", 1),
        ("time_ms", "Search time per order (ms)", 1),
        ("time_incl_map_ms", "…incl. C-space map (ms)", 1),
        ("nodes", "Nodes explored per order", 1),
        ("checks", "Collision checks per order", 1),
    ]
    planners = [p for p in ["straight line", "A*", "RRT"] if p in summary]
    fig, axes = plt.subplots(1, len(metrics), figsize=(2.7 * len(metrics), 3.4))
    for ax, (key, label, scale) in zip(axes, metrics):
        vals = [summary[p].get(key, float("nan")) * scale for p in planners]
        bars = ax.bar(planners, vals, color=[COLOURS[p] for p in planners], width=0.6)
        for b, v in zip(bars, vals):
            if not math.isnan(v):
                ax.annotate(f"{v:.0f}" if v >= 10 else f"{v:.2f}", (b.get_x() + b.get_width() / 2, v),
                            ha="center", va="bottom", fontsize=8, color=INK)
        ax.set_title(label, fontsize=9)
        ax.tick_params(axis="x", labelsize=8)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#e5e5e5")
        ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
