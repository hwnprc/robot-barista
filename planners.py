"""
planners.py - the motion planners.

Every planner gets a start and goal configuration (theta1, theta2) and returns a
PlanResult (path + statistics).

  straight_line  - the "dumb" baseline: rotate both joints straight to the goal
                   and hope nothing is in the way.
  astar          - grid search over the C-space map (AIMA ch. 3 A* + 26.5.2 cell decomposition).
  rrt            - sampling-based planner (AIMA 26.5.2, pp. 953-955).
"""
import heapq
import math
import random
import time
from dataclasses import dataclass, field


@dataclass
class PlanResult:
    planner: str
    path: list = None            # list of (theta1, theta2) from start to goal, or None if it failed
    nodes_explored: int = 0      # A*: nodes popped from the frontier.  RRT: nodes in the tree.
    time_s: float = 0.0          # planning time in seconds
    collision_checks: int = 0    # how many times the planner asked "is this pose safe?"
    extra: dict = field(default_factory=dict)

    @property
    def success(self):
        return self.path is not None

    @property
    def length(self):
        """Path length in joint space (radians), i.e. how far the joints turn in total."""
        if not self.path:
            return float("nan")
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.path, self.path[1:]))


def joint_distance(q1, q2):
    """Straight-line distance between two configurations, in radians."""
    return math.hypot(q1[0] - q2[0], q1[1] - q2[1])


# --------------------------------------------------------------------------- #
# Baseline (done)
# --------------------------------------------------------------------------- #
def straight_line(world, start, goal):
    t0 = time.perf_counter()
    c0 = world.collision_checks
    ok = world.edge_free(start, goal)
    return PlanResult("straight line", [start, goal] if ok else None, nodes_explored=2,
                      time_s=time.perf_counter() - t0, collision_checks=world.collision_checks - c0)


# --------------------------------------------------------------------------- #
# A*  - grid search over the C-space map
# --------------------------------------------------------------------------- #
def astar(grid, start, goal):
    """Find the shortest path on the C-space grid with A* (same A* as the search unit).

    The "map" is just joint angles now: each grid cell is one (theta1, theta2).
      g(cell) = radians turned so far,  h(cell) = straight-line joint distance to the goal,
      f = g + h.  We always expand the cell with the smallest f first.
    h is admissible: no path through C-space can be shorter than the straight line,
    so A* returns the shortest path that the grid allows.
    Note: time_s does NOT include building the grid (that cost is grid.build_time).
    """
    t0 = time.perf_counter()
    s, g = grid.to_cell(start), grid.to_cell(goal)
    if not grid.is_free(s) or not grid.is_free(g):
        return PlanResult("A*", None, time_s=time.perf_counter() - t0)

    goal_angles = grid.to_angles(g)

    def h(cell):
        return joint_distance(grid.to_angles(cell), goal_angles)

    frontier = [(h(s), 0, s)]            # (f, tie-breaker, cell) - heapq pops the smallest f
    came_from = {s: None}
    g_cost = {s: 0.0}
    closed = set()
    counter = 0
    nodes_explored = 0
    while frontier:
        _, _, cell = heapq.heappop(frontier)
        if cell in closed:                 # an old, worse copy of a cell we already expanded
            continue
        closed.add(cell)
        nodes_explored += 1
        if cell == g:                      # reached the goal: walk back along came_from
            cells = []
            while cell is not None:
                cells.append(cell)
                cell = came_from[cell]
            cells.reverse()
            path = [tuple(start)] + [grid.to_angles(c) for c in cells] + [tuple(goal)]
            return PlanResult("A*", path, nodes_explored=nodes_explored,
                              time_s=time.perf_counter() - t0)
        for nb, cost in grid.neighbors(cell):
            new_g = g_cost[cell] + cost
            if nb not in g_cost or new_g < g_cost[nb]:
                g_cost[nb] = new_g
                came_from[nb] = cell
                counter += 1
                heapq.heappush(frontier, (new_g + h(nb), counter, nb))
    # frontier empty: no path exists on this grid
    return PlanResult("A*", None, nodes_explored=nodes_explored, time_s=time.perf_counter() - t0)


# --------------------------------------------------------------------------- #
# RRT  - Rapidly-exploring Random Tree (AIMA 26.5.2, pp. 953-955)
# --------------------------------------------------------------------------- #
def rrt(world, start, goal, max_nodes=3000, step=0.15, goal_bias=0.1, seed=None, shortcut=True):
    """Grow a tree from the start by random sampling until it touches the goal.

    Unlike A*, RRT never builds the whole C-space map. It only asks
    world.in_collision / world.edge_free for the poses it actually tries.
    shortcut=True smooths the zig-zag result afterwards (raw length kept in extra).
    """
    t0 = time.perf_counter()
    c0 = world.collision_checks
    rng = random.Random(seed)
    start, goal = tuple(start), tuple(goal)

    def fail(n):
        return PlanResult("RRT", None, nodes_explored=n, time_s=time.perf_counter() - t0,
                          collision_checks=world.collision_checks - c0)

    if world.in_collision(start) or world.in_collision(goal):
        return fail(0)

    nodes = [start]
    parent = {0: None}
    while len(nodes) < max_nodes:
        # a. sample: sometimes aim straight at the goal ("goal bias"), otherwise anywhere
        if rng.random() < goal_bias:
            q_rand = goal
        else:
            q_rand = (rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi))
        # b. nearest node already in the tree
        near_i = min(range(len(nodes)), key=lambda i: joint_distance(nodes[i], q_rand))
        q_near = nodes[near_i]
        # c. steer: take one step of at most `step` radians toward the sample
        d = joint_distance(q_near, q_rand)
        if d < 1e-9:
            continue
        t = min(1.0, step / d)
        q_new = (q_near[0] + t * (q_rand[0] - q_near[0]), q_near[1] + t * (q_rand[1] - q_near[1]))
        # d. keep the new node only if the move there is collision-free
        if not world.edge_free(q_near, q_new):
            continue
        nodes.append(q_new)
        parent[len(nodes) - 1] = near_i
        # e. close enough to the goal? try to connect and finish
        if joint_distance(q_new, goal) <= step and world.edge_free(q_new, goal):
            nodes.append(goal)
            parent[len(nodes) - 1] = len(nodes) - 2
            path, i = [], len(nodes) - 1
            while i is not None:
                path.append(nodes[i])
                i = parent[i]
            path.reverse()
            raw = PlanResult("RRT", path).length
            if shortcut:
                path = shortcut_path(world, path, rng)
            return PlanResult("RRT", path, nodes_explored=len(nodes), time_s=time.perf_counter() - t0,
                              collision_checks=world.collision_checks - c0,
                              extra={"raw_length": raw})
    return fail(len(nodes))


def shortcut_path(world, path, rng, tries=100):
    """Smooth a path: pick two points, and if the straight move between them is safe,
    cut out everything in between."""
    path = list(path)
    for _ in range(tries):
        if len(path) < 3:
            break
        i, k = sorted(rng.sample(range(len(path)), 2))
        if k - i < 2:
            continue
        if world.edge_free(path[i], path[k]):
            path = path[:i + 1] + path[k:]
    return path


PLANNERS = ["straight line", "A*", "RRT"]


def run_planner(name, world, grid, start, goal, seed=None):
    """Call a planner by name. Returns None if that planner isn't written yet."""
    try:
        if name == "straight line":
            return straight_line(world, start, goal)
        if name == "A*":
            return astar(grid, start, goal)
        if name == "RRT":
            return rrt(world, start, goal, seed=seed)
    except NotImplementedError as e:
        print(f"  [skip] {name}: {e}")
        return None
    raise ValueError(f"unknown planner {name}")
