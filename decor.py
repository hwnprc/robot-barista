"""
decor.py - the good-looking parts of the café.

Nothing in here changes the planning problem. The decoration (machines, tables,
floor, wall...) has NO collision shapes, and the obstacles keep a simple cylinder
as their collision shape. Only their looks are fancier.

Every object is a tiny URDF made of simple shapes (boxes, cylinders, spheres), each
with its own colour. `make_body` writes that URDF and loads it into PyBullet.
"""
import math
import os
import tempfile

import pybullet as p

_counter = [0]

# colours (r, g, b, a)
WOOD = (0.55, 0.36, 0.22, 1)
WOOD_DARK = (0.36, 0.23, 0.14, 1)
STEEL = (0.72, 0.74, 0.77, 1)
STEEL_DARK = (0.38, 0.40, 0.43, 1)
BLACK = (0.10, 0.10, 0.11, 1)
WHITE = (0.96, 0.96, 0.94, 1)
CREAM = (0.93, 0.90, 0.84, 1)
COFFEE = (0.30, 0.17, 0.08, 1)
GLASS = (0.80, 0.88, 0.90, 1)
TILE = (0.90, 0.88, 0.84, 1)
FLOOR = (0.42, 0.40, 0.38, 1)
GREEN = (0.20, 0.45, 0.33, 1)
ORANGE = (0.95, 0.47, 0.13, 1)


def _geom(shape, size):
    if shape == "box":
        return f'<box size="{size[0]} {size[1]} {size[2]}"/>'
    if shape == "cyl":
        return f'<cylinder radius="{size[0]}" length="{size[1]}"/>'
    if shape == "sphere":
        return f'<sphere radius="{size[0]}"/>'
    raise ValueError(shape)


def visual_xml(shape, size, xyz=(0, 0, 0), rgba=WHITE, rpy=(0, 0, 0)):
    k = _counter[0] = _counter[0] + 1
    return (f'<visual><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="{rpy[0]} {rpy[1]} {rpy[2]}"/>'
            f'<geometry>{_geom(shape, size)}</geometry>'
            f'<material name="m{k}"><color rgba="{rgba[0]} {rgba[1]} {rgba[2]} {rgba[3]}"/></material></visual>')


def make_body(cid, parts, position, yaw=0.0, collision=None):
    """parts: list of (shape, size, xyz, rgba[, rpy]).  collision: optional (shape, size, xyz)."""
    vis = "".join(visual_xml(*part) for part in parts)
    col = ""
    if collision:
        shape, size, xyz = collision
        col = (f'<collision><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/>'
               f'<geometry>{_geom(shape, size)}</geometry></collision>')
    urdf = (f'<?xml version="1.0"?><robot name="prop"><link name="base">{vis}{col}'
            f'<inertial><mass value="0"/><inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>'
            f'</inertial></link></robot>')
    _counter[0] += 1
    path = os.path.join(tempfile.gettempdir(), f"barista_prop_{os.getpid()}_{_counter[0]}.urdf")
    with open(path, "w") as f:
        f.write(urdf)
    body = p.loadURDF(path, basePosition=position, baseOrientation=p.getQuaternionFromEuler([0, 0, yaw]),
                      useFixedBase=True, physicsClientId=cid)
    os.remove(path)
    return body


# --------------------------------------------------------------------------- #
# Obstacles (look fancy, collide like a plain cylinder of radius r and height h)
# --------------------------------------------------------------------------- #
OBSTACLE_HEIGHT = {"kettle": 0.26, "sugar_jar": 0.25, "milk_jug": 0.27, "syrup": 0.31}


def obstacle_parts(kind, r):
    h = OBSTACLE_HEIGHT.get(kind, 0.26)
    if kind == "kettle":            # gooseneck pour-over kettle with a top handle
        return [
            ("cyl", (r, 0.17), (0, 0, 0.085), STEEL),
            ("cyl", (r * 0.75, 0.02), (0, 0, 0.18), STEEL_DARK),
            ("sphere", (0.018,), (0, 0, 0.20), BLACK),
            ("box", (0.02, 0.02, 0.07), (-r * 0.55, 0, 0.215), BLACK),
            ("box", (0.02, 0.02, 0.07), (r * 0.55, 0, 0.215), BLACK),
            ("box", (r * 1.3, 0.025, 0.02), (0, 0, h - 0.01), BLACK),
            ("cyl", (0.008, 0.09), (r * 0.85, 0, 0.10), STEEL, (0, 0.6, 0)),
        ]
    if kind == "sugar_jar":         # glass canister, two-thirds full of sugar, steel lid
        return [
            ("cyl", (r, h * 0.62), (0, 0, h * 0.31), WHITE),
            ("cyl", (r, h * 0.32), (0, 0, h * 0.62 + h * 0.16 - 0.015), GLASS),
            ("cyl", (r * 1.03, 0.03), (0, 0, h - 0.015), STEEL),
            ("sphere", (0.015,), (0, 0, h + 0.005), STEEL_DARK),
        ]
    if kind == "milk_jug":          # glass milk bottle
        return [
            ("cyl", (r, h * 0.7), (0, 0, h * 0.35), WHITE),
            ("cyl", (r * 0.65, h * 0.2), (0, 0, h * 0.8), WHITE),
            ("cyl", (r * 0.7, 0.03), (0, 0, h - 0.015), (0.25, 0.45, 0.85, 1)),
            ("cyl", (r * 1.01, 0.05), (0, 0, h * 0.4), (0.25, 0.45, 0.85, 1)),
        ]
    if kind == "syrup":             # syrup bottle with a pump
        return [
            ("cyl", (r, h * 0.72), (0, 0, h * 0.36), (0.45, 0.22, 0.08, 1)),
            ("cyl", (r * 1.01, 0.07), (0, 0, h * 0.4), CREAM),
            ("cyl", (r * 0.45, h * 0.12), (0, 0, h * 0.78), BLACK),
            ("cyl", (0.008, h * 0.1), (0, 0, h * 0.89), BLACK),
            ("box", (0.05, 0.016, 0.016), (0.02, 0, h - 0.01), BLACK),
        ]
    return [("cyl", (r, h), (0, 0, h / 2), STEEL)]


def add_obstacle(cid, kind, x, y, r):
    h = OBSTACLE_HEIGHT.get(kind, 0.26)
    return make_body(cid, obstacle_parts(kind, r), [x, y, 0], collision=("cyl", (r, h), (0, 0, h / 2)))


# --------------------------------------------------------------------------- #
# The room
# --------------------------------------------------------------------------- #
def build_room(cid, spots):
    # floor, a counter (top + cabinet), and the tiled wall behind the robot
    make_body(cid, [("box", (6, 6, 0.02), (0, 0, -0.01), FLOOR)], [0.6, 0, -0.95])
    make_body(cid, [
        ("box", (1.96, 1.96, 0.04), (0, 0, -0.02), WOOD),
        ("box", (1.86, 1.86, 0.88), (0, 0, -0.48), WOOD_DARK),
        ("box", (1.90, 1.90, 0.05), (0, 0, -0.905), BLACK),
    ], [0, 0, 0])
    make_body(cid, [
        ("box", (0.04, 1.96, 0.75), (0, 0, 0.375), TILE),
        ("box", (0.05, 1.96, 0.02), (0.01, 0, 0.12), (0.80, 0.78, 0.74, 1)),
        ("box", (0.05, 1.96, 0.02), (0.01, 0, 0.30), (0.80, 0.78, 0.74, 1)),
        ("box", (0.05, 1.96, 0.02), (0.01, 0, 0.48), (0.80, 0.78, 0.74, 1)),
        ("box", (0.03, 0.70, 0.30), (0.03, 0, 0.58), (0.13, 0.15, 0.14, 1)),   # chalk menu board
        ("box", (0.035, 0.74, 0.02), (0.03, 0, 0.74), WOOD),
        ("box", (0.035, 0.74, 0.02), (0.03, 0, 0.42), WOOD),
        ("box", (0.035, 0.50, 0.012), (0.05, 0, 0.66), (0.9, 0.9, 0.85, 1)),  # "menu" lines
        ("box", (0.035, 0.40, 0.012), (0.05, 0, 0.60), (0.9, 0.9, 0.85, 1)),
        ("box", (0.035, 0.46, 0.012), (0.05, 0, 0.54), (0.9, 0.9, 0.85, 1)),
        ("box", (0.035, 0.30, 0.012), (0.05, 0, 0.48), (0.9, 0.9, 0.85, 1)),
    ], [-1.0, 0, 0])

    # drink stations just outside the arm's reach, behind each pickup spot
    def behind(spot, dist):
        x, y = spots[spot]
        d = math.hypot(x, y)
        return [x / d * dist, y / d * dist, 0], math.atan2(y, x)

    pos, yaw = behind("espresso_machine", 0.93)
    make_body(cid, [                                    # espresso machine
        ("box", (0.12, 0.30, 0.26), (0, 0, 0.13), (0.70, 0.12, 0.10, 1)),
        ("box", (0.13, 0.31, 0.03), (0, 0, 0.275), STEEL),
        ("cyl", (0.025, 0.05), (-0.08, -0.06, 0.16), STEEL, (0, math.pi / 2, 0)),
        ("cyl", (0.025, 0.05), (-0.08, 0.06, 0.16), STEEL, (0, math.pi / 2, 0)),
        ("box", (0.08, 0.26, 0.015), (-0.09, 0, 0.012), STEEL_DARK),
        ("sphere", (0.02,), (-0.065, 0, 0.23), STEEL),
    ], pos, yaw)
    pos, yaw = behind("cup_stack", 0.93)
    make_body(cid, [                                    # a tray with stacks of clean cups
        ("box", (0.16, 0.26, 0.012), (0, 0, 0.006), STEEL_DARK)] +
        [("cyl", (0.034, 0.03), (dx, dy, 0.012 + 0.015 + 0.028 * k), WHITE)
         for dx in (-0.04, 0.04) for dy in (-0.08, 0.0, 0.08) for k in range(3)] +
        [("cyl", (0.05, 0.006), (0.0, 0.0, 0.003), WHITE)], pos, yaw)
    pos, yaw = behind("pantry", 0.92)
    make_body(cid, [                                    # pantry: tea tin, cocoa tin, spoon pot
        ("box", (0.10, 0.30, 0.02), (0, 0, 0.01), WOOD_DARK),
        ("cyl", (0.035, 0.11), (0, 0.10, 0.075), GREEN),
        ("cyl", (0.037, 0.012), (0, 0.10, 0.135), STEEL),
        ("cyl", (0.035, 0.11), (0, -0.10, 0.075), (0.45, 0.25, 0.12, 1)),
        ("cyl", (0.037, 0.012), (0, -0.10, 0.135), STEEL),
        ("cyl", (0.03, 0.08), (0, 0, 0.06), CREAM),
        ("cyl", (0.004, 0.10), (0, 0.01, 0.12), STEEL),
    ], pos, yaw)

    # pickup mats and the numbered serving coasters on the counter
    for name, (x, y) in spots.items():
        if "table" not in name:
            make_body(cid, [("box", (0.13, 0.13, 0.006), (0, 0, 0.003), BLACK),
                            ("box", (0.11, 0.11, 0.007), (0, 0, 0.003), (0.22, 0.22, 0.24, 1))],
                      [x, y, 0], math.atan2(y, x))
        else:
            n = int(name[-1])
            make_body(cid, [("cyl", (0.065, 0.006), (0, 0, 0.003), CREAM),
                            ("cyl", (0.055, 0.007), (0, 0, 0.003), (0.85, 0.80, 0.70, 1))] +
                      [("sphere", (0.009,), (0.08, (k - (n - 1) / 2) * 0.024, 0.009), ORANGE)
                       for k in range(n)],                          # 1, 2 or 3 dots = table number
                      [x, y, 0], math.atan2(y, x))

    # café tables with chairs out in the room, one behind each serving coaster
    for name, (x, y) in spots.items():
        if "table" not in name:
            continue
        d = math.hypot(x, y)
        tx, ty = x / d * 1.75, y / d * 1.75
        make_body(cid, [
            ("cyl", (0.30, 0.03), (0, 0, -0.205), WOOD),
            ("cyl", (0.03, 0.70), (0, 0, -0.57), BLACK),
            ("cyl", (0.20, 0.02), (0, 0, -0.93), BLACK),
            ("cyl", (0.035, 0.08), (0.08, 0.05, -0.15), WHITE),       # a customer's cup
            ("cyl", (0.06, 0.008), (0.08, 0.05, -0.186), WHITE),
        ], [tx, ty, 0])
        for k, ang in enumerate((0.0, math.pi)):
            cx = tx + 0.48 * math.cos(math.atan2(ty, tx) + ang + math.pi / 2)
            cy = ty + 0.48 * math.sin(math.atan2(ty, tx) + ang + math.pi / 2)
            make_body(cid, [
                ("cyl", (0.17, 0.03), (0, 0, -0.50), (0.15, 0.32, 0.25, 1)),
                ("cyl", (0.02, 0.43), (0, 0, -0.735), BLACK),
                ("cyl", (0.14, 0.02), (0, 0, -0.94), BLACK),
            ], [cx, cy, 0])


# --------------------------------------------------------------------------- #
# The mug the robot carries
# --------------------------------------------------------------------------- #
def add_mug(cid, x, y):
    return make_body(cid, [
        ("cyl", (0.035, 0.09), (0, 0, 0.045), WHITE),
        ("cyl", (0.031, 0.004), (0, 0, 0.0885), (0.88, 0.88, 0.86, 1)),   # inside of the empty cup
        ("box", (0.012, 0.02, 0.05), (0, -0.040, 0.05), WHITE),       # handle
        ("cyl", (0.05, 0.006), (0, 0, 0.003), WHITE),                  # saucer
    ], [x, y, 0])


# --------------------------------------------------------------------------- #
# The drink inside the mug, and a little pouring stream
# --------------------------------------------------------------------------- #
def add_liquid(cid, rgba):
    """The top surface of the drink: a thin disc that scene.CafeWorld.move_liquid keeps inside the mug
    at the right level. (The mug is opaque, so the surface is all you can see.)"""
    vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.031, length=0.004, rgbaColor=rgba, physicsClientId=cid)
    return p.createMultiBody(baseVisualShapeIndex=vis, basePosition=[0, 0, -5], physicsClientId=cid)


def add_stream(cid, x, y, z_bottom, z_top, rgba, radius=0.006):
    length = max(0.01, z_top - z_bottom)
    vis = p.createVisualShape(p.GEOM_CYLINDER, radius=radius, length=length, rgbaColor=rgba, physicsClientId=cid)
    return p.createMultiBody(baseVisualShapeIndex=vis, basePosition=[x, y, z_bottom + length / 2],
                             physicsClientId=cid)
