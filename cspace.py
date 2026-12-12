"""
cspace.py - turns the cafe into a grid map of joint angles (the C-space).

Every cell of the grid is one pair (theta1, theta2).
  free cell     = the arm (and cup) touch nothing at those angles
  blocked cell  = the arm would hit an obstacle (a "C-space obstacle")

Grid-based A* searches this map. RRT does NOT need the whole map: it just asks
world.in_collision(q) for the few configurations it tries. Comparing the cost of
building this map against RRT's on-demand checks is a good point for your report.
"""
import math
import time

import numpy as np

T_MIN, T_MAX = -math.pi, math.pi     # both joints range over [-pi, pi]


class CSpaceGrid:
    def __init__(self, world, resolution=90):
        """resolution = cells per joint (90 -> each cell is 4 degrees wide)."""
        self.world = world
        self.n = resolution
        self.cell = (T_MAX - T_MIN) / resolution
        self.blocked = np.zeros((resolution, resolution), dtype=bool)
        checks_before = world.collision_checks
        t0 = time.perf_counter()
        for i in range(resolution):
            for j in range(resolution):
                self.blocked[i, j] = world.in_collision(self.to_angles((i, j)))
        self.build_time = time.perf_counter() - t0
        self.build_checks = world.collision_checks - checks_before

    # --- converting between grid cells (i, j) and angles (theta1, theta2) ---
    def to_angles(self, cell):
        i, j = cell
        return (T_MIN + (i + 0.5) * self.cell, T_MIN + (j + 0.5) * self.cell)

    def to_cell(self, q):
        i = int((q[0] - T_MIN) / self.cell)
        j = int((q[1] - T_MIN) / self.cell)
        return (min(max(i, 0), self.n - 1), min(max(j, 0), self.n - 1))

    def is_free(self, cell):
        i, j = cell
        return 0 <= i < self.n and 0 <= j < self.n and not self.blocked[i, j]

    def neighbors(self, cell):
        """The up-to-8 free cells around `cell`, with the cost (radians) of stepping to each.

        Returns a list of (neighbor_cell, step_cost).
        A straight step costs 1 cell width, a diagonal step costs sqrt(2) cell widths.
        """
        i, j = cell
        out = []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                nb = (i + di, j + dj)
                if self.is_free(nb):
                    out.append((nb, math.hypot(di, dj) * self.cell))
        return out

    def free_fraction(self):
        return 1.0 - self.blocked.mean()


def plot_cspace(grid, paths=None, start=None, goal=None, title="Configuration space", ax=None):
    """Draw the C-space: blocked cells dark, free cells light, paths on top.

    paths: dict like {"A*": [(t1, t2), ...], "RRT": [...]}.
    """
    import matplotlib.pyplot as plt

    colours = {"A*": "#257de0", "RRT": "#f47230", "straight line": "#7a7a7a"}
    if ax is None:
        _, ax = plt.subplots(figsize=(6, 6))
    ext = [math.degrees(T_MIN), math.degrees(T_MAX), math.degrees(T_MIN), math.degrees(T_MAX)]
    ax.imshow(grid.blocked.T, origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1.6,
              interpolation="nearest")
    for name, path in (paths or {}).items():
        if path:
            xs = [math.degrees(q[0]) for q in path]
            ys = [math.degrees(q[1]) for q in path]
            ax.plot(xs, ys, color=colours.get(name, "#00b894"), lw=2, label=name)
    if start is not None:
        ax.plot(math.degrees(start[0]), math.degrees(start[1]), "o", ms=9, color="#008a17", label="start")
    if goal is not None:
        ax.plot(math.degrees(goal[0]), math.degrees(goal[1]), "*", ms=13, color="#8e44ad", label="goal")
    ax.set_xlabel("θ1 shoulder angle (degrees)")
    ax.set_ylabel("θ2 elbow angle (degrees)")
    ax.set_title(title)
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    return ax
