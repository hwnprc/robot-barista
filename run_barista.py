"""
run_barista.py - the full demo: take an order, reason about it, make the drink, serve it.

    python run_barista.py                         # type orders
    python run_barista.py --voice                 # speak orders (needs Vosk, see README)
    python run_barista.py --layout cramped --animate rrt
    python run_barista.py --order "a latte with vanilla syrup for table two"   # one order, then exit

Pipeline (one AI idea per step):
  1. voice.py        speech -> text                  (speech recognition)
  2. order_logic.py  text -> facts -> Prolog rules   (#ailogic: recipe knowledge base + inference)
  3. kinematics.py   station position -> joint angles (#robotics: inverse kinematics)
  4. cspace.py       obstacles -> C-space map        (#robotics: configuration space)
  5. planners.py     A* / RRT for every move         (#search), route.py chains the moves
  6. motion.py       play it in PyBullet: cup, ingredients, serve
"""
import argparse
import os

from cspace import CSpaceGrid, plot_cspace
from order_logic import decide, parse_order
from planners import run_planner
from scene import LAYOUTS, CafeWorld, random_layout
from motion import Player, make_and_serve
from route import order_targets, plan_route, totals
from voice import get_order_text

HERE = os.path.dirname(os.path.abspath(__file__))
SAY = {
    "not_on_menu": "Sorry, that drink isn't on our menu (latte, americano, tea, hot chocolate).",
    "no_such_table": "Sorry, we only have tables 1, 2 and 3.",
    "no_drink_heard": "I didn't catch which drink you want.",
    "no_table_heard": "I didn't catch the table number.",
}


def handle_order(text, world, grid, obstacles, planners, args):
    facts = parse_order(text)
    print(f"\n[1] Order text : {text!r}")
    print(f"[2] Facts      : {facts}   on the counter: {world.present}")
    decision = decide(facts, world.present, use_prolog=not args.no_prolog)
    print(f"    Rules used : {decision['engine']}")
    if decision["task"] is None:
        for prob in decision["problems"]:
            print(f"    Robot says : {say(prob)}")
        return
    stations, table = decision["task"]
    drink = dict(facts)["ordered"]
    print(f"    Plan       : {' -> '.join(stations)} -> {table}")
    for note in decision["notes"]:
        print(f"    Note       : {note}")

    print(f"[3] C-space    : {grid.n}x{grid.n} grid, {grid.free_fraction():.0%} free, "
          f"built in {grid.build_time * 1000:.0f} ms")
    print("[4] Planning every move (IK picks the arm pose, then the planner finds a path):")
    routes = {}
    for name in planners:
        legs, ok = plan_route(world, grid, name, order_targets(stations, table), seed=args.seed)
        t = totals(legs)
        status = "ok" if ok else f"FAILED at {legs[-1][0] if legs else '?'}"
        print(f"    {name:<5} {status:<22} {len(legs)} moves, total {t['length']:.2f} rad, "
              f"{t['time_s'] * 1000:.0f} ms, {t['nodes']} nodes, {t['checks']} collision checks")
        if ok:
            routes[name] = legs
    if not routes:
        print("    Robot says : Sorry, something on the counter blocks the way. Could you move it?")
        return

    # [5] play it in PyBullet
    colours = {"A*": (0.15, 0.49, 0.88), "RRT": (0.96, 0.45, 0.19)}
    player = Player(world)
    show = [n for n in routes if args.animate == "both" or n == {"astar": "A*", "rrt": "RRT"}.get(args.animate)]
    for name in show:
        print(f"[5] Making it with the {name} plan ...")
        make_and_serve(player, routes[name], drink, colours[name], label=name)
    print(f"    Robot says : Here is your {drink.replace('_', ' ')}, enjoy!")

    if not args.no_plot:
        import matplotlib
        if not world.gui and not args.show_plot:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from plots import plot_workspace
        paths = {n: [q for _, r in legs for q in r.path] for n, legs in routes.items()}
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 6))
        plot_workspace(world, paths, ax=a1, title=f"{drink.replace('_', ' ')} for {table.replace('_', ' ')}")
        plot_cspace(grid, paths, paths[next(iter(paths))][0], None, title="Configuration space (θ1, θ2)", ax=a2)
        fig.tight_layout()
        out = os.path.join(HERE, "results", f"order_{drink}_{table}.png")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        fig.savefig(out, dpi=120)
        print(f"    Saved picture: {out}")
        if world.gui or args.show_plot:
            print("    (close the plot window to take the next order)")
            plt.show()
        plt.close(fig)


def say(problem):
    if problem.startswith("missing("):
        return f"Sorry, I can't make that: the {problem[8:-1].replace('_', ' ')} isn't on the counter."
    return SAY.get(problem, problem)


def main():
    ap = argparse.ArgumentParser(description="Robot barista demo")
    ap.add_argument("--layout", default="classic",
                    help=f"one of {list(LAYOUTS)} or random:<seed>, e.g. random:7")
    ap.add_argument("--planner", default="both", choices=["astar", "rrt", "both"],
                    help="which planners to run (their numbers are printed)")
    ap.add_argument("--animate", default="astar", choices=["astar", "rrt", "both"],
                    help="which plan to play in the window")
    ap.add_argument("--voice", action="store_true", help="speak the order (Vosk, offline)")
    ap.add_argument("--order", help="give one order on the command line and exit")
    ap.add_argument("--seed", type=int, default=0, help="random seed for RRT")
    ap.add_argument("--res", type=int, default=90, help="C-space grid cells per joint")
    ap.add_argument("--no-gui", action="store_true", help="no PyBullet window (faster, for testing)")
    ap.add_argument("--no-plot", action="store_true", help="don't make the matplotlib picture")
    ap.add_argument("--show-plot", action="store_true", help="show the picture even with --no-gui")
    ap.add_argument("--no-prolog", action="store_true", help="use the Python copy of the rules")
    args = ap.parse_args()

    if args.layout.startswith("random:"):
        obstacles = random_layout(int(args.layout.split(":")[1]))
    else:
        obstacles = LAYOUTS[args.layout]
    planners = {"astar": ["A*"], "rrt": ["RRT"], "both": ["A*", "RRT"]}[args.planner]

    world = CafeWorld(obstacles, gui=not args.no_gui)
    print("Building the C-space map (checking every grid cell for collisions)...")
    grid = CSpaceGrid(world, args.res)
    try:
        if args.order:
            handle_order(args.order, world, grid, obstacles, planners, args)
        else:
            print("\nRobot barista ready! Type 'quit' to stop.")
            while True:
                text = get_order_text("voice" if args.voice else "text")
                if text.strip().lower() in {"quit", "exit", "q"}:
                    break
                handle_order(text, world, grid, obstacles, planners, args)
    finally:
        world.close()


if __name__ == "__main__":
    main()
