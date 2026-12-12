"""
motion.py - makes the robot move like a real one when we play a plan.

A planner gives a list of waypoints. Jumping between them at constant speed looks
robotic in the bad way, so here we:
  * speed up gently at the start and slow down at the end (a smooth "ease" curve),
  * run at a realistic joint speed (about 1 radian per second),
  * do the whole job: go from HOME to the cup stack, lower the gripper and grab a cup,
    visit each station while the ingredients pour in, set the drink down on the
    table's coaster, and go back HOME.

This file is only about how things look. The planning itself is in planners.py.
"""
import math
import time

import pybullet as p

from kinematics import forward_kinematics
from scene import ARM_HEIGHT, densify

FPS = 60
JOINT_SPEED = 1.1          # radians per second (cruising)
QUILL_DROP = -0.12         # how far the gripper slides down to reach the counter (m)
from route import HOME


def ease(t):
    """0 -> 1 with a gentle start and stop (cosine ease-in-out)."""
    return 0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, t)))


class Player:
    """Plays motions frame by frame.

    In the PyBullet window it waits 1/60 s per frame (real time) and draws the cup's
    trail. For recording a video, pass on_frame=... to grab an image every frame.
    """

    def __init__(self, world, on_frame=None, realtime=True):
        self.world = world
        self.on_frame = on_frame
        self.realtime = realtime and world.gui
        self.caption = ""
        self.trail_colour = None
        self._last_hand = None
        self.trail_ids = []

    def frame(self):
        if self.trail_colour is not None:
            _, hand = forward_kinematics(*self.q)
            hand3 = [hand[0], hand[1], ARM_HEIGHT + 0.07]
            if self._last_hand is not None and self.world.gui:
                self.trail_ids.append(p.addUserDebugLine(self._last_hand, hand3, self.trail_colour, lineWidth=4,
                                                         physicsClientId=self.world.cid))
            self._last_hand = hand3
        if self.on_frame:
            self.on_frame(self)
        if self.realtime:
            time.sleep(1.0 / FPS)

    def clear_trail(self):
        for i in self.trail_ids:
            p.removeUserDebugItem(i, physicsClientId=self.world.cid)
        self.trail_ids = []
        self._last_hand = None

    def wait(self, seconds):
        for _ in range(int(seconds * FPS)):
            self.frame()

    def tween(self, setter, seconds):
        n = max(1, int(seconds * FPS))
        for k in range(1, n + 1):
            setter(ease(k / n))
            self.frame()

    def follow(self, path):
        """Move along the waypoints with smooth speed-up / slow-down."""
        pts = densify(path, 0.005)
        cum = [0.0]
        for a, b in zip(pts, pts[1:]):
            cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        total = cum[-1]
        seconds = max(0.6, total / JOINT_SPEED * 1.35)     # x1.35 because easing is slower on average
        n = max(1, int(seconds * FPS))
        i = 0
        for k in range(1, n + 1):
            s = total * ease(k / n)
            while i < len(cum) - 2 and cum[i + 1] < s:
                i += 1
            seg = cum[i + 1] - cum[i]
            t = 0.0 if seg < 1e-12 else (s - cum[i]) / seg
            a, b = pts[i], pts[i + 1]
            self.q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            self.world.set_config(self.q)
            self.frame()

    def set_q(self, q):
        self.q = tuple(q)
        self.world.set_config(self.q)

    # ------------------------------------------------------------------ #
    def pick(self):
        w = self.world
        self.tween(lambda e: w.set_quill(QUILL_DROP * e), 0.7)
        self.tween(lambda e: w.set_grip(e), 0.35)
        w.holding = True
        self.tween(lambda e: w.set_quill(QUILL_DROP * (1 - e)), 0.7)

    def place(self):
        w = self.world
        self.tween(lambda e: w.set_quill(QUILL_DROP * e), 0.7)
        w.holding = False
        self.tween(lambda e: w.set_grip(1 - e), 0.35)
        self.tween(lambda e: w.set_quill(QUILL_DROP * (1 - e)), 0.7)


# --------------------------------------------------------------------------- #
# Making the drink
# --------------------------------------------------------------------------- #
STATION_INGREDIENT = {"espresso_machine": "espresso", "kettle": "hot_water", "milk_jug": "milk",
                      "sugar_jar": "sugar", "syrup": "syrup"}      # pantry: tea bag or cocoa
POUR_COLOUR = {"espresso": (0.22, 0.12, 0.05, 1), "hot_water": (0.75, 0.85, 0.95, 1),
               "milk": (0.97, 0.96, 0.92, 1), "sugar": (0.98, 0.98, 0.98, 1),
               "syrup": (0.70, 0.40, 0.12, 1), "tea_bag": (0.85, 0.80, 0.65, 1),
               "cocoa": (0.40, 0.24, 0.12, 1)}


def drink_look(contents):
    """What the drink in the cup looks like so far: (colour, fill level 0..1)."""
    c = set(contents)
    level = {"espresso": 0.3, "tea_bag": 0.05, "cocoa": 0.1}
    if "espresso" in c and "milk" in c:
        colour, lvl = (0.78, 0.60, 0.40, 1), 0.85          # latte
    elif "espresso" in c and "hot_water" in c:
        colour, lvl = (0.28, 0.15, 0.06, 1), 0.85          # americano
    elif "tea_bag" in c and "hot_water" in c:
        colour, lvl = (0.62, 0.33, 0.10, 1), 0.85          # tea
    elif "cocoa" in c and "milk" in c:
        colour, lvl = (0.48, 0.30, 0.18, 1), 0.85          # hot chocolate
    else:
        last = contents[-1]
        colour, lvl = POUR_COLOUR[last], level.get(last, 0.3)
    if "syrup" in c:
        colour = tuple(min(1, v * 1.05 + 0.03) for v in colour[:3]) + (1,)
    lvl += 0.04 * len(c & {"sugar", "syrup"})
    return colour, min(lvl, 0.95)


def pour(player, ingredient, contents):
    """Hold the cup at a station while the ingredient goes in; the drink level rises."""
    from decor import add_liquid, add_stream
    w = player.world
    contents.append(ingredient)
    colour, new_level = drink_look(contents)
    old_level = w.liquid[1] if w.liquid else 0.0
    if w.liquid:
        p.removeBody(w.liquid[0], physicsClientId=w.cid)
    w.liquid = [add_liquid(w.cid, colour), old_level]
    player.tween(lambda e: w.set_quill(-0.03 * e), 0.4)          # dip the cup a little
    pos, _ = w.mug_pose()
    thin = ingredient in ("sugar", "tea_bag", "cocoa")
    stream = add_stream(w.cid, pos[0], pos[1], pos[2] + 0.03, pos[2] + 0.22, POUR_COLOUR[ingredient],
                        radius=0.004 if thin else 0.007)

    def fill(e):
        w.liquid[1] = old_level + (new_level - old_level) * e
        w.move_liquid()
    player.tween(fill, 1.2)
    p.removeBody(stream, physicsClientId=w.cid)
    player.tween(lambda e: w.set_quill(-0.03 * (1 - e)), 0.4)


def make_and_serve(player, legs, drink, trail_colour, label=""):
    """Play a whole order planned by route.plan_route:
    HOME -> cup stack (grab) -> each station (pour) -> table (serve) -> HOME."""
    w = player.world
    if w.liquid:
        p.removeBody(w.liquid[0], physicsClientId=w.cid)
        w.liquid = None
    w.put_mug_at("cup_stack")
    w.set_grip(0)
    w.set_quill(0)
    player.clear_trail()
    player.set_q(HOME)
    nice = drink.replace("_", " ")
    player.caption = f"{label}: making a {nice}"
    player.wait(0.8)
    contents = []
    for target, result in legs:
        if target == "cup_stack":
            player.caption = f"{label}: getting a clean cup"
        elif isinstance(target, str) and target.startswith("table"):
            player.caption = f"{label}: serving the {nice} to table {target[-1]}"
        elif isinstance(target, str):
            ing = STATION_INGREDIENT.get(target) or ("cocoa" if drink == "hot_chocolate" else "tea_bag")
            where = {"syrup": "syrup bottle"}.get(target, target.replace("_", " "))
            player.caption = f"{label}: adding {ing.replace('_', ' ')} from the {where}"
        else:
            player.caption = f"{label}: back to home"
        player.trail_colour = trail_colour if w.holding else None
        player.follow(result.path)
        player.trail_colour = None
        if target == "cup_stack":
            player.pick()
        elif isinstance(target, str) and target.startswith("table"):
            player.place()
        elif isinstance(target, str):
            pour(player, ing, contents)
    player.caption = f"{label}: enjoy your {nice}!"
    player.wait(1.2)
