"""
export_web.py - save everything the web version needs into web/routes.json.

    python export_web.py

The web page (web/index.html) does no planning itself. Python is the "brain":
for every layout and every order it runs the Prolog rules, IK, the C-space map,
A* and RRT, and writes the results. The page just draws the café in 3D and
plays the planned joint angles.
"""
import json
import math
import os

from cspace import CSpaceGrid
from kinematics import L1, L2
from order_logic import decide, parse_order
from route import HOME, order_targets, plan_route, totals
from scene import ARM_HEIGHT, LAYOUTS, CafeWorld, SPOTS

HERE = os.path.dirname(os.path.abspath(__file__))
DRINKS = ["latte", "americano", "tea", "hot chocolate"]
EXTRAS = ["", "sugar", "syrup"]
TABLES = ["one", "two", "three"]


def simplify(path, tol=1e-4):
    """Drop waypoints that lie on a straight line between their neighbours (A* grids make lots)."""
    if len(path) < 3:
        return path
    out = [path[0]]
    for a, b, c in zip(path, path[1:], path[2:]):
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(cross) > tol:
            out.append(b)
    out.append(path[-1])
    return out


def leg_json(target, r):
    return {
        "to": target if isinstance(target, str) else "home",
        "ok": r.success,
        "path": [[round(q[0], 4), round(q[1], 4)] for q in simplify(r.path)] if r.success else [],
        "length": round(r.length, 3) if r.success else None,
        "ms": round(r.time_s * 1000, 2),
        "nodes": r.nodes_explored,
        "checks": r.collision_checks,
    }


def main():
    data = {"arm": {"L1": L1, "L2": L2, "height": ARM_HEIGHT, "home": HOME},
            "spots": SPOTS, "layouts": {}}
    for lname, obstacles in LAYOUTS.items():
        world = CafeWorld(obstacles, gui=False)
        grid = CSpaceGrid(world)
        print(f"{lname}: map {grid.build_time * 1000:.0f} ms")
        orders = {}
        for drink in DRINKS:
            for extra in EXTRAS:
                for t in TABLES:
                    text = f"{drink}{' with ' + extra if extra else ''} for table {t}"
                    facts = parse_order(text)
                    d = decide(facts, world.present)
                    entry = {"text": text, "facts": [f"{k}({v})" for k, v in facts],
                             "task": d["task"], "notes": d["notes"], "problems": d["problems"],
                             "engine": d["engine"], "plans": {}}
                    if d["task"]:
                        for planner in ("A*", "RRT"):
                            legs, ok = plan_route(world, grid, planner, order_targets(*d["task"]), seed=0)
                            tot = totals(legs)
                            entry["plans"][planner] = {
                                "ok": ok, "legs": [leg_json(tg, r) for tg, r in legs],
                                "length": round(tot["length"], 3), "ms": round(tot["time_s"] * 1000, 1),
                                "nodes": tot["nodes"],
                                "checks": tot["checks"] + (grid.build_checks if planner == "A*" else 0)}
                    orders[f"{drink}|{extra}|{t}"] = entry
        data["layouts"][lname] = {
            "obstacles": [{"kind": n, "x": x, "y": y, "r": r} for n, x, y, r, _ in obstacles],
            "stations": {k: [round(v[0], 4), round(v[1], 4)] for k, v in world.spots.items()},
            "present": world.present,
            "grid": {"n": grid.n, "blocked": "".join("1" if b else "0" for b in grid.blocked.flatten()),
                     "map_ms": round(grid.build_time * 1000, 1), "free": round(grid.free_fraction(), 3)},
            "orders": orders,
        }
        world.close()
    os.makedirs(os.path.join(HERE, "web"), exist_ok=True)
    out = os.path.join(HERE, "web", "routes.json")
    with open(out, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    print(f"Saved {out} ({os.path.getsize(out) // 1024} KB)")


if __name__ == "__main__":
    main()
