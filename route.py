"""
route.py - plan a whole order: HOME -> cup stack -> each station -> table -> HOME.

A drink needs several moves ("legs"). For every leg we:
  1. use inverse kinematics to get the (usually two) arm poses that put the cup on
     the next spot, and drop poses that already hit something,
  2. try the pose that needs the least joint motion first,
  3. ask the planner (A*, RRT or straight line) for a path to it.
If no pose can be reached, the whole order fails at that leg.
"""
from kinematics import inverse_kinematics
from planners import PlanResult, joint_distance, run_planner

HOME = (2.35, -2.45)       # arm folded back near the wall, out of the way


def plan_route(world, grid, planner, targets, start=HOME, seed=0):
    """targets: list of spot names (or a joint-angle tuple, e.g. HOME).

    Returns (legs, ok) where legs = [(target, PlanResult), ...].
    """
    legs = []
    q = tuple(start)
    for k, target in enumerate(targets):
        if isinstance(target, str):
            candidates = [g for g in inverse_kinematics(*world.spots[target]) if not world.in_collision(g)]
        else:
            candidates = [tuple(target)]
        candidates.sort(key=lambda g: joint_distance(q, g))
        result = None
        for g in candidates:
            r = run_planner(planner, world, grid, q, g, seed=seed + k)
            if r is None:                       # planner not available
                return legs, False
            if result is None or r.success:
                result = r
            if r.success:
                break
        if result is None:                      # every pose for this spot is blocked
            result = PlanResult(planner, None)
        legs.append((target, result))
        if not result.success:
            return legs, False
        q = tuple(result.path[-1])
    return legs, True


def order_targets(stations, table):
    """The full list of places for one drink."""
    return list(stations) + [table, HOME]


def totals(legs):
    """Add up the statistics of all legs of one order."""
    return {
        "length": sum(r.length for _, r in legs if r.success),
        "time_s": sum(r.time_s for _, r in legs),
        "nodes": sum(r.nodes_explored for _, r in legs),
        "checks": sum(r.collision_checks for _, r in legs),
    }
