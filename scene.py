"""
scene.py - builds the cafe in PyBullet and answers "does the arm hit anything?"

Picture the counter from above:
  * the robot's shoulder is bolted to the middle of the counter at (0, 0)
  * drinks are picked up at the "bar" spots (right / bottom side)
  * each table (1-3) has a serving coaster on the counter (left / top side)
  * obstacles (sugar jar, kettle, milk jug, syrup) stand on the counter. They are
    drawn nicely (decor.py) but for collisions they are simple cylinders that are
    taller than the arm

Because every obstacle is taller than the arm, the problem is really 2-D:
only the two joint angles matter. That is exactly the configuration space (C-space)
idea from AIMA 26.5.1.
"""
import math
import os
import random
import tempfile

import pybullet as p

from kinematics import L1, L2, forward_kinematics

ARM_HEIGHT = 0.16          # height of the shoulder joint above the counter (m)
THETA2_LIMIT = 2.7         # |theta2| beyond this = the arm folds onto itself (self-collision)
SAFETY_MARGIN = 0.02       # keep at least 2 cm away from obstacles

# ---------------------------------------------------------------------------
# Fixed cafe spots (x, y) in metres. All are inside the arm's reach (0.10 .. 0.80 m).
# ---------------------------------------------------------------------------
SPOTS = {
    # built-in stations on the bar (right-hand side, y < 0)
    "cup_stack":        (0.48, -0.55),    # clean cups
    "espresso_machine": (0.12, -0.70),    # espresso shots
    "pantry":           (0.70, -0.22),    # tea bags and cocoa powder
    # serving coasters, one per table (left-hand side, y > 0)
    "table_1":          (0.70, 0.24),
    "table_2":          (0.45, 0.58),
    "table_3":          (0.05, 0.72),
}
# The other ingredients come from the objects on the counter (kettle = hot water,
# milk_jug = milk, sugar_jar = sugar, syrup = syrup). Those objects are ALSO the
# obstacles, and the arm fills the cup at a spot just in front of each one
# (see station_spot below), so where they stand changes both the stations and the C-space.
# The wall is behind the robot (x < 0). The shoulder can turn from -180 to +180 degrees
# but cannot spin through the wall; that is the joint limit at theta1 = +-180 degrees.

# ---------------------------------------------------------------------------
# Obstacle layouts.  Each obstacle: (name, x, y, radius, rgba colour)
# ---------------------------------------------------------------------------
SUGAR = (0.95, 0.95, 0.9, 1)
KETTLE = (0.6, 0.6, 0.65, 1)
MILK = (0.9, 0.9, 1.0, 1)
SYRUP = (0.55, 0.3, 0.15, 1)

# Obstacles keep their near edge at least ~0.53 m from the shoulder. Anything closer
# than the upper arm (L1 = 0.45 m) plus the elbow and a safety margin blocks a whole
# range of shoulder angles: a solid wall in C-space that the arm can never get past
# (it can't swing round the back because of the wall). Try it and look at the C-space plot!
LAYOUTS = {
    # everything pushed back towards the edge of the counter
    "tidy": [
        ("kettle",     0.76,  0.00, 0.09, KETTLE),
        ("milk_jug",   0.64, -0.41, 0.06, MILK),
        ("sugar_jar",  0.62,  0.44, 0.06, SUGAR),
        ("syrup",      0.26,  0.71, 0.05, SYRUP),
    ],
    # a normal busy morning
    "classic": [
        ("kettle",     0.62,  0.00, 0.09, KETTLE),
        ("sugar_jar",  0.57,  0.40, 0.06, SUGAR),
        ("milk_jug",   0.56, -0.36, 0.06, MILK),
        ("syrup",      0.24,  0.66, 0.05, SYRUP),
    ],
    # things left in the way
    "cramped": [
        ("kettle",     0.63,  0.00, 0.09, KETTLE),
        ("milk_jug",   0.25, -0.55, 0.06, MILK),
        ("sugar_jar",  0.49,  0.34, 0.06, SUGAR),
        ("syrup",     -0.15,  0.58, 0.05, SYRUP),
    ],
    # someone put the milk away: the logic rules should refuse milky drinks
    "no_milk": [
        ("kettle",     0.62,  0.00, 0.09, KETTLE),
        ("sugar_jar",  0.57,  0.40, 0.06, SUGAR),
        ("syrup",      0.24,  0.66, 0.05, SYRUP),
    ],
}


def random_layout(seed, n_obstacles=4):
    """Make a random counter layout (same seed -> same layout, so results are repeatable).

    With n_obstacles=4 every ingredient (kettle, sugar, milk, syrup) is on the counter."""
    rng = random.Random(seed)
    names = [("kettle", 0.09, KETTLE), ("sugar_jar", 0.06, SUGAR),
             ("milk_jug", 0.06, MILK), ("syrup", 0.05, SYRUP)]
    obstacles = []
    while len(obstacles) < n_obstacles:
        name, r, colour = names[len(obstacles) % len(names)]
        dist = rng.uniform(0.53 + r, 0.80)
        ang = rng.uniform(-2.0, 2.0)        # in front of the robot, not in the wall
        x, y = dist * math.cos(ang), dist * math.sin(ang)
        # don't put an obstacle right on top of a pickup spot or table
        if any(math.hypot(x - sx, y - sy) < r + 0.10 for sx, sy in SPOTS.values()):
            continue
        st = station_spot(x, y, r)
        if any(math.hypot(st[0] - sx, st[1] - sy) < 0.12 for sx, sy in SPOTS.values()):
            continue
        if any(math.hypot(st[0] - ox, st[1] - oy) < orad + 0.08 for _, ox, oy, orad, _ in obstacles):
            continue
        if any(math.hypot(x - sx, y - sy) < r + 0.08 for sx, sy in
               (station_spot(ox, oy, orad) for _, ox, oy, orad, _ in obstacles)):
            continue
        if any(math.hypot(x - ox, y - oy) < r + orad + 0.05 for _, ox, oy, orad, _ in obstacles):
            continue
        obstacles.append((name, x, y, r, colour))
    return obstacles


def station_spot(x, y, r):
    """Where the cup goes to get an ingredient from the object at (x, y): just in front of it,
    on the side facing the robot."""
    d = math.hypot(x, y)
    k = (d - (r + 0.075)) / d
    return (x * k, y * k)


def _arm_urdf():
    """URDF for a SCARA-style arm (the kind real coffee robots use).

    Two revolute joints (shoulder, elbow) turn in the horizontal plane; that is the
    2-link arm from class. At the hand a vertical "quill" slides up and down to pick
    up and set down the cup, and two fingers grip it. Planning only uses the two
    angles, with the quill raised.

    Collision shapes (used by the planner) stay simple boxes and a cylinder for the cup.
    The <visual> parts are only for looks.
    """
    from decor import BLACK, ORANGE, STEEL, STEEL_DARK, WHITE, visual_xml as v
    grey = (0.82, 0.83, 0.85, 1)
    inertial = '<inertial><mass value="0.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>'
    base = (v("cyl", (0.11, 0.02), (0, 0, 0.01), STEEL_DARK) +
            v("cyl", (0.065, ARM_HEIGHT - 0.04), (0, 0, (ARM_HEIGHT - 0.04) / 2 + 0.02), WHITE) +
            v("cyl", (0.068, 0.012), (0, 0, ARM_HEIGHT - 0.06), ORANGE) +
            v("cyl", (0.06, 0.03), (0, 0, ARM_HEIGHT - 0.035), grey))
    link1 = (v("box", (L1, 0.06, 0.04), (L1 / 2, 0, 0), WHITE) +
             v("cyl", (0.045, 0.045), (0, 0, 0), WHITE) +
             v("cyl", (0.035, 0.041), (L1, 0, 0), WHITE) +
             v("box", (L1 * 0.7, 0.062, 0.006), (L1 / 2, 0, 0.0), grey))
    link2 = (v("box", (L2, 0.05, 0.04), (L2 / 2, 0, 0), WHITE) +
             v("cyl", (0.042, 0.046), (0, 0, 0), grey) +
             v("cyl", (0.044, 0.012), (0, 0, 0.026), ORANGE) +
             v("cyl", (0.032, 0.06), (L2, 0, 0.01), WHITE) +
             v("box", (L2 * 0.6, 0.052, 0.006), (L2 / 2, 0, 0), grey))
    quill = (v("cyl", (0.011, 0.16), (0, 0, 0.04), STEEL) +
             v("box", (0.03, 0.10, 0.012), (0, 0, -0.02), STEEL_DARK))
    finger = v("box", (0.03, 0.008, 0.06), (0, 0, -0.045), BLACK)
    return f"""<?xml version="1.0"?>
<robot name="barista_arm">
  <link name="base">{base}
    <inertial><mass value="0"/><inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/></inertial>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="link1"/>
    <origin xyz="0 0 {ARM_HEIGHT}"/><axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416" effort="10" velocity="2"/>
  </joint>
  <link name="link1">{link1}
    <collision><origin xyz="{L1/2} 0 0"/><geometry><box size="{L1} 0.05 0.04"/></geometry></collision>
    {inertial}
  </link>
  <joint name="elbow" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="{L1} 0 0.045"/><axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416" effort="10" velocity="2"/>
  </joint>
  <link name="link2">{link2}
    <collision><origin xyz="{L2/2} 0 0"/><geometry><box size="{L2} 0.04 0.04"/></geometry></collision>
    {inertial}
  </link>
  <joint name="quill" type="prismatic">
    <parent link="link2"/><child link="quill"/>
    <origin xyz="{L2} 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-0.2" upper="0.0" effort="10" velocity="1"/>
  </joint>
  <link name="quill">{quill}{inertial}</link>
  <joint name="finger_l" type="prismatic">
    <parent link="quill"/><child link="finger_l"/>
    <origin xyz="0 0.06 0"/><axis xyz="0 -1 0"/>
    <limit lower="0" upper="0.03" effort="10" velocity="1"/>
  </joint>
  <link name="finger_l">{finger}{inertial}</link>
  <joint name="finger_r" type="prismatic">
    <parent link="quill"/><child link="finger_r"/>
    <origin xyz="0 -0.06 0"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="0.03" effort="10" velocity="1"/>
  </joint>
  <link name="finger_r">{finger}{inertial}</link>
  <joint name="hand" type="fixed">
    <parent link="quill"/><child link="cup"/><origin xyz="0 0 -0.04"/>
  </joint>
  <link name="cup">
    <collision><geometry><cylinder radius="0.035" length="0.09"/></geometry></collision>
    {inertial}
  </link>
</robot>"""


class CafeWorld:
    """The PyBullet world: counter + arm + obstacles.

    gui=True opens the 3-D window; gui=False (DIRECT) is faster for experiments.
    """

    def __init__(self, obstacles, gui=False, safety_margin=SAFETY_MARGIN, labels=True):
        from decor import add_mug, add_obstacle, build_room
        self.gui = gui
        self.obstacle_specs = obstacles
        self.safety_margin = safety_margin
        self.collision_checks = 0          # counts how many times we asked "is this pose safe?"
        self.cid = p.connect(p.GUI if gui else p.DIRECT)
        c = self.cid
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=c)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=c)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1, physicsClientId=c)
            try:   # newer PyBullet versions only
                p.configureDebugVisualizer(rgbBackground=[0.93, 0.90, 0.86], lightPosition=[1.5, -1.0, 3.0],
                                           shadowMapResolution=4096, shadowMapWorldSize=4, physicsClientId=c)
            except TypeError:
                pass
            p.resetDebugVisualizerCamera(cameraDistance=2.0, cameraYaw=90, cameraPitch=-40,
                                         cameraTargetPosition=[0.15, 0.0, -0.05], physicsClientId=c)

        # every place the cup can go: built-in stations, tables, and one spot per ingredient object
        self.spots = dict(SPOTS)
        for name, x, y, r, _rgba in obstacles:
            self.spots[name] = station_spot(x, y, r)
        self.present = [name for name, *_ in obstacles]      # facts for the logic rules

        build_room(c, SPOTS)               # floor, counter, wall, coffee machines, tables (looks only)

        # the arm
        path = os.path.join(tempfile.gettempdir(), f"barista_arm_{os.getpid()}.urdf")
        with open(path, "w") as f:
            f.write(_arm_urdf())
        self.arm = p.loadURDF(path, useFixedBase=True, physicsClientId=c)
        os.remove(path)
        self.joint = {p.getJointInfo(self.arm, j, physicsClientId=c)[1].decode(): j
                      for j in range(p.getNumJoints(self.arm, physicsClientId=c))}
        self.cup_link = self.joint["hand"]

        # obstacles: they look like a kettle, jar, ... but collide like simple cylinders
        self.obstacles = []
        for name, x, y, r, _rgba in obstacles:
            self.obstacles.append(add_obstacle(c, name, x, y, r))

        # the customer's mug (looks only; while carried, the arm's "cup" collision shape stands in for it)
        self.mug = add_mug(c, *SPOTS["cup_stack"])
        self.liquid = None                 # the drink inside the mug (drawn by motion.py)
        self.holding = False

        if gui and labels:
            for name, (x, y) in self.spots.items():
                text = name.replace("_", " ").capitalize()
                p.addUserDebugText(text, [x, y, 0.015], textColorRGB=[0.25, 0.2, 0.15], textSize=1.0,
                                   physicsClientId=c)
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=c)

    # ------------------------------------------------------------------ #
    def set_config(self, q):
        """Put the arm at joint angles q = (theta1, theta2) instantly (no physics)."""
        p.resetJointState(self.arm, 0, q[0], physicsClientId=self.cid)
        p.resetJointState(self.arm, 1, q[1], physicsClientId=self.cid)
        if self.holding:
            self._follow_mug()

    # --- pick-and-place helpers (used by motion.py for the animation) ---
    def set_quill(self, z):
        """Slide the quill (gripper) down by z metres (0 = fully up, -0.12 = cup on the counter)."""
        p.resetJointState(self.arm, self.joint["quill"], z, physicsClientId=self.cid)
        if self.holding:
            self._follow_mug()

    def set_grip(self, closed):
        """0 = fingers open, 1 = fingers closed on the mug."""
        for name in ("finger_l", "finger_r"):
            p.resetJointState(self.arm, self.joint[name], 0.021 * closed, physicsClientId=self.cid)

    def put_mug_at(self, spot):
        x, y = self.spots[spot]
        self.holding = False
        p.resetBasePositionAndOrientation(self.mug, [x, y, 0], [0, 0, 0, 1], physicsClientId=self.cid)
        self.move_liquid()

    def _follow_mug(self):
        pos, orn = p.getLinkState(self.arm, self.cup_link, physicsClientId=self.cid)[4:6]
        yaw = p.getEulerFromQuaternion(orn)[2] + math.pi / 2         # handle pointing outwards
        p.resetBasePositionAndOrientation(self.mug, [pos[0], pos[1], pos[2] - 0.045],
                                          p.getQuaternionFromEuler([0, 0, yaw]), physicsClientId=self.cid)
        self.move_liquid()

    def mug_pose(self):
        return p.getBasePositionAndOrientation(self.mug, physicsClientId=self.cid)

    def move_liquid(self):
        if self.liquid is not None:
            body, level = self.liquid           # level: 0 = empty, 1 = full to the brim
            pos, _ = self.mug_pose()
            p.resetBasePositionAndOrientation(body, [pos[0], pos[1], pos[2] + 0.01 + 0.075 * level],
                                              [0, 0, 0, 1], physicsClientId=self.cid)

    def in_collision(self, q):
        """True if configuration q hits an obstacle or folds the arm onto itself."""
        self.collision_checks += 1
        if abs(q[1]) > THETA2_LIMIT or abs(q[0]) > math.pi:
            return True
        self.set_config(q)
        p.resetJointState(self.arm, self.joint["quill"], 0.0, physicsClientId=self.cid)   # plan with the cup raised
        for body in self.obstacles:
            if p.getClosestPoints(self.arm, body, distance=self.safety_margin, physicsClientId=self.cid):
                return True
        return False

    def edge_free(self, q1, q2, step=0.03):
        """True if the straight line q1 -> q2 in C-space is collision-free.

        We check little steps of at most `step` radians along the line.
        """
        dist = math.hypot(q2[0] - q1[0], q2[1] - q1[1])
        n = max(1, int(math.ceil(dist / step)))
        for i in range(1, n + 1):
            t = i / n
            q = (q1[0] + t * (q2[0] - q1[0]), q1[1] + t * (q2[1] - q1[1]))
            if self.in_collision(q):
                return False
        return True

    # ------------------------------------------------------------------ #
    def close(self):
        p.disconnect(self.cid)


def densify(path, step):
    """Insert extra points so consecutive configurations are at most `step` apart."""
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / step)))
        for i in range(1, n + 1):
            t = i / n
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def config_pairs(world, from_spot, to_spot):
    """All (start, goal) joint-angle pairs for moving the cup from one spot to another.

    Each spot usually has 2 IK answers (elbow-left / elbow-right), so there are up to
    4 pairs. Poses that are already in collision are dropped. Pairs are sorted so the
    one needing the least joint motion comes first.
    """
    from kinematics import inverse_kinematics
    starts = [q for q in inverse_kinematics(*world.spots[from_spot]) if not world.in_collision(q)]
    goals = [q for q in inverse_kinematics(*world.spots[to_spot]) if not world.in_collision(q)]
    pairs = [(s, g) for s in starts for g in goals]
    pairs.sort(key=lambda sg: math.hypot(sg[0][0] - sg[1][0], sg[0][1] - sg[1][1]))
    return pairs
