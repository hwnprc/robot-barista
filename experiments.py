"""
experiments.py - compare straight line vs A* vs RRT on whole drink orders.

    python experiments.py                  # 4 fixed layouts + 6 random ones, 3 RRT seeds
    python experiments.py --random 15 --seeds 5 --res 60

Every layout gets every order: 4 drinks x 3 tables (+ a version with syrup).
Each order is a chain of moves (HOME -> cup -> stations -> table -> HOME).
The logic rules decide the stations; orders they reject (e.g. no milk on the counter)
are counted as "can't make" and not given to the planners.

Saved in results/:
  moves.csv         one row per planner per move
  orders.csv        one row per planner per order (totals; success = every move worked)
  summary.csv       averages per planner
  comparison.png    bar charts for the report
  layout_<name>.png workspace + C-space pictures of one order per fixed layout
"""
import argparse
import csv
import os
import statistics

import matplotlib
matplotlib.use("Agg")                       # save pictures without opening windows
import matplotlib.pyplot as plt

from cspace import CSpaceGrid, plot_cspace
from order_logic import decide, parse_order
from plots import plot_comparison, plot_workspace
from route import order_targets, plan_route, totals
from scene import LAYOUTS, CafeWorld, random_layout

HERE = os.path.dirname(os.path.abspath(__file__))
ORDERS = [f"{d} {extra}for table {t}" for d in ["latte", "americano", "tea", "hot chocolate"]
          for extra in ["", "with syrup "] for t in ["one", "two", "three"]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--random", type=int, default=6, help="how many random layouts to add")
    ap.add_argument("--seeds", type=int, default=3, help="RRT runs per order (different random seeds)")
    ap.add_argument("--res", type=int, default=90, help="C-space grid cells per joint for A*")
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    layouts = dict(LAYOUTS)
    for k in range(args.random):
        layouts[f"random_{k}"] = random_layout(seed=100 + k)
    runs = [("straight line", 0), ("A*", 0)] + [("RRT", s) for s in range(args.seeds)]

    move_rows, order_rows = [], []
    cant_make = 0
    for lname, obstacles in layouts.items():
        world = CafeWorld(obstacles, gui=False)
        grid = CSpaceGrid(world, args.res)
        print(f"\n== {lname}: {grid.free_fraction():.0%} of C-space free, map: {grid.build_time * 1000:.0f} ms "
              f"/ {grid.build_checks} checks")
        example = None
        for text in ORDERS:
            decision = decide(parse_order(text), world.present)
            if decision["task"] is None:
                cant_make += 1
                print(f"   {text:<36} can't make: {decision['problems']}")
                continue
            stations, table = decision["task"]
            line = []
            for planner, seed in runs:
                legs, ok = plan_route(world, grid, planner, order_targets(stations, table), seed=seed * 1000)
                for k, (target, r) in enumerate(legs):
                    move_rows.append({
                        "layout": lname, "order": text, "planner": planner, "seed": seed, "move": k,
                        "to": target if isinstance(target, str) else "home", "success": int(r.success),
                        "length_rad": round(r.length, 4) if r.success else "",
                        "time_ms": round(r.time_s * 1000, 3), "nodes": r.nodes_explored,
                        "collision_checks": grid.build_checks if planner == "A*" else r.collision_checks,
                    })
                t = totals(legs)
                map_ms = grid.build_time * 1000 if planner == "A*" else 0.0
                order_rows.append({
                    "layout": lname, "order": text, "planner": planner, "seed": seed, "success": int(ok),
                    "moves": len(order_targets(stations, table)), "moves_done": sum(r.success for _, r in legs),
                    "length_rad": round(t["length"], 4) if ok else "",
                    "time_ms": round(t["time_s"] * 1000, 3), "time_incl_map_ms": round(t["time_s"] * 1000 + map_ms, 3),
                    "nodes": t["nodes"], "collision_checks": t["checks"] + (grid.build_checks if planner == "A*" else 0),
                })
                line.append("ok" if ok else "FAIL")
                if example is None and ok and planner == "RRT":
                    example = (text, {"A*": astar_paths, "RRT": [q for _, r in legs for q in r.path]})
                if planner == "A*":
                    astar_paths = [q for _, r in legs for q in r.path] if ok else None
            print(f"   {text:<36} " + " ".join(f"{p}:{s}" for (p, _), s in zip(runs, line)))
        if lname in LAYOUTS and example:
            text, paths = example
            fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 6))
            plot_workspace(world, paths, ax=a1, title=f"{lname}: “{text}”")
            plot_cspace(grid, paths, paths["RRT"][0], None, title="The same order in configuration space", ax=a2)
            fig.tight_layout()
            fig.savefig(os.path.join(args.out, f"layout_{lname}.png"), dpi=130)
            plt.close(fig)
        world.close()

    # ---------- save everything ----------
    for name, rows in (("moves.csv", move_rows), ("orders.csv", order_rows)):
        with open(os.path.join(args.out, name), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)

    summary = {}
    for planner in ["straight line", "A*", "RRT"]:
        mv = [r for r in move_rows if r["planner"] == planner]
        od = [r for r in order_rows if r["planner"] == planner]
        good = [r for r in od if r["success"]]
        mean = lambda key, src: statistics.mean(float(r[key]) for r in src) if src else float("nan")
        summary[planner] = {
            "orders": len(od),
            "move_success": statistics.mean(r["success"] for r in mv),
            "success_rate": len(good) / len(od),
            "length": mean("length_rad", good),
            "time_ms": mean("time_ms", od),
            "time_incl_map_ms": mean("time_incl_map_ms", od),
            "nodes": mean("nodes", od),
            "checks": mean("collision_checks", od),
        }
    with open(os.path.join(args.out, "summary.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["planner"] + list(next(iter(summary.values())).keys()))
        for planner, m in summary.items():
            w.writerow([planner] + [round(v, 4) if isinstance(v, float) else v for v in m.values()])
    plot_comparison(summary, os.path.join(args.out, "comparison.png"))

    print(f"\n{cant_make} orders were refused by the logic rules (missing ingredient).")
    print("=== Summary per order (length only over successful orders) ===")
    print(f"{'planner':<14}{'orders':>7}{'moves ok':>9}{'orders ok':>10}{'length':>8}{'ms':>8}{'+map ms':>9}"
          f"{'nodes':>8}{'checks':>8}")
    for planner, m in summary.items():
        print(f"{planner:<14}{m['orders']:>7}{m['move_success']:>9.0%}{m['success_rate']:>10.0%}{m['length']:>8.2f}"
              f"{m['time_ms']:>8.0f}{m['time_incl_map_ms']:>9.0f}{m['nodes']:>8.0f}{m['checks']:>8.0f}")
    print(f"\nSaved results to {args.out}/")


if __name__ == "__main__":
    main()
