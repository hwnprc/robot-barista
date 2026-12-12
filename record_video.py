"""
record_video.py - record a video of the robot serving an order (for your report/slides).

    python record_video.py
    python record_video.py --order "tea with sugar for table three" --layout cramped --out tea.mp4
    python record_video.py --planner both        # A* run, then the RRT run

It runs without a window, takes a picture with PyBullet's built-in camera every frame,
and joins them into an MP4 (needs ffmpeg: `brew install ffmpeg`) or a GIF (no extras).
"""
import argparse
import os
import shutil
import subprocess
import tempfile

import numpy as np
import pybullet as p
from PIL import Image, ImageDraw, ImageFont

from cspace import CSpaceGrid
from kinematics import forward_kinematics
from motion import Player, make_and_serve
from order_logic import decide, parse_order
from route import order_targets, plan_route
from scene import ARM_HEIGHT, LAYOUTS, CafeWorld, random_layout

W, H = 1280, 720
BG = (236, 229, 219)
COLOURS = {"A*": ((37, 125, 224), [0.15, 0.49, 0.88, 1]), "RRT": ((244, 114, 48), [0.96, 0.45, 0.19, 1])}


def font(size):
    for path in ["/System/Library/Fonts/Supplemental/Arial Bold.ttf", "/Library/Fonts/Arial.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "C:/Windows/Fonts/arialbd.ttf"]:
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


class Recorder:
    def __init__(self, world, order_text, folder, every=2, camera=(90, -40, 2.0, (0.15, 0.0, -0.05))):
        yaw, pitch, dist, target = camera
        self.view = p.computeViewMatrixFromYawPitchRoll(target, dist, yaw, pitch, 0, 2)
        self.proj = p.computeProjectionMatrixFOV(45, W / H, 0.05, 20)
        self.world, self.order, self.folder, self.every = world, order_text, folder, every
        self.k = 0
        self.n = 0
        self.dots = []
        self.last_dot = None
        self.font_big, self.font_small = font(30), font(22)
        self.planner = ""

    def clear_dots(self):
        for d in self.dots:
            p.removeBody(d, physicsClientId=self.world.cid)
        self.dots, self.last_dot = [], None

    def __call__(self, player):
        self.k += 1
        # PyBullet's offscreen camera can't see debug lines, so the trail is made of little balls
        if player.trail_colour is not None:
            _, hand = forward_kinematics(*player.q)
            if self.last_dot is None or np.hypot(hand[0] - self.last_dot[0], hand[1] - self.last_dot[1]) > 0.02:
                vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.01, rgbaColor=COLOURS[self.planner][1],
                                          physicsClientId=self.world.cid)
                self.dots.append(p.createMultiBody(baseVisualShapeIndex=vis,
                                                   basePosition=[hand[0], hand[1], ARM_HEIGHT + 0.07],
                                                   physicsClientId=self.world.cid))
                self.last_dot = hand
        if self.k % self.every:
            return
        _, _, rgb, _, seg = p.getCameraImage(W, H, self.view, self.proj, renderer=p.ER_TINY_RENDERER,
                                             shadow=1, lightDirection=[1.5, -1.0, 3.0],
                                             physicsClientId=self.world.cid)
        img = np.array(rgb, dtype=np.uint8).reshape(H, W, 4)[:, :, :3].copy()
        img[np.array(seg).reshape(H, W) < 0] = BG
        im = Image.fromarray(img)
        d = ImageDraw.Draw(im, "RGBA")
        d.rectangle([0, 0, W, 60], fill=(28, 24, 22, 225))
        d.text((24, 14), f"\u201c{self.order}\u201d", fill=(255, 255, 255), font=self.font_big)
        colour = COLOURS.get(self.planner, ((255, 255, 255),))[0]
        d.rounded_rectangle([20, H - 62, 20 + 16 * len(player.caption) + 40, H - 18], 10, fill=(28, 24, 22, 200))
        d.text((38, H - 54), player.caption, fill=colour, font=self.font_small)
        im.save(os.path.join(self.folder, f"f{self.n:05d}.png"))
        self.n += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--order", default="a latte with vanilla syrup for table two")
    ap.add_argument("--layout", default="classic")
    ap.add_argument("--planner", default="astar", choices=["astar", "rrt", "both"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "results",
                                                  "barista_demo.mp4"))
    args = ap.parse_args()

    obstacles = random_layout(int(args.layout[7:])) if args.layout.startswith("random:") else LAYOUTS[args.layout]
    world = CafeWorld(obstacles, gui=False)
    facts = parse_order(args.order)
    decision = decide(facts, world.present)
    if decision["task"] is None:
        raise SystemExit(f"Can't make this order: {decision['problems']}")
    stations, table = decision["task"]
    drink = dict(facts)["ordered"]
    grid = CSpaceGrid(world)
    names = {"astar": ["A*"], "rrt": ["RRT"], "both": ["A*", "RRT"]}[args.planner]

    folder = tempfile.mkdtemp(prefix="barista_frames_")
    rec = Recorder(world, args.order, folder)
    player = Player(world, on_frame=rec, realtime=False)
    for name in names:
        legs, ok = plan_route(world, grid, name, order_targets(stations, table), seed=args.seed)
        if not ok:
            print(f"{name} couldn't plan this order in this layout, skipping.")
            continue
        rec.planner = name
        rec.clear_dots()
        print(f"Recording the {name} run ({len(legs)} moves) ...")
        make_and_serve(player, legs, drink, COLOURS[name][1][:3], label=name)
    world.close()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    if shutil.which("ffmpeg") and args.out.endswith(".mp4"):
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "30", "-i",
                        os.path.join(folder, "f%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                        "-crf", "20", "-movflags", "+faststart", args.out], check=True)
    else:
        args.out = os.path.splitext(args.out)[0] + ".gif"
        frames = [Image.open(os.path.join(folder, f"f{i:05d}.png")).resize((W // 2, H // 2))
                  for i in range(0, rec.n, 2)]
        frames[0].save(args.out, save_all=True, append_images=frames[1:], duration=66, loop=0)
    shutil.rmtree(folder)
    print(f"Saved {args.out} ({rec.n} frames)")


if __name__ == "__main__":
    main()
