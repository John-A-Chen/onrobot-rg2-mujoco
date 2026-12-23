#!/usr/bin/env python3
"""UR3e + RG2 picks up the red cube and puts it down somewhere else.

python3 code/pick_and_place.py                          # watch it in the viewer
python3 code/pick_and_place.py --angle 45               # pick at 45 degrees
python3 code/pick_and_place.py --cube -0.05 -0.32 30    # x y (m) and turn (deg)
python3 code/pick_and_place.py --record DIR             # GIF and stills, both angles
"""
import argparse
import os
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--angle", type=float, default=0, help="tool angle from vertical, degrees")
parser.add_argument("--cube", type=float, nargs=3, default=(0.0, -0.35, 0.0), metavar=("X", "Y", "DEG"))
parser.add_argument("--record", type=Path, help="render to this folder instead of opening the viewer")
args = parser.parse_args()
if args.record:
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from picker import Picker

picker = Picker()
model, data = picker.model, picker.data
pose = (args.cube[0], args.cube[1], np.radians(args.cube[2]))


def report(angle, result):
    state = "placed" if result.success else "failed"
    print(f"{angle:g} deg: {state}, {1000 * result.place_error:.1f} mm from the target")


def record(folder):
    from PIL import Image, ImageDraw, ImageFont

    renderer = mujoco.Renderer(model, 480, 640)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.05, -0.28, 0.12)
    camera.distance, camera.azimuth, camera.elevation = 0.95, 65, -20
    model.vis.headlight.ambient[:] = 0.45
    model.vis.headlight.diffuse[:] = 0.55
    font = ImageFont.load_default()
    takes, results = [], []
    for angle in (0, 45):
        frames = []

        def capture():
            if data.time * 12 >= len(frames):
                renderer.update_scene(data, camera)
                image = Image.fromarray(renderer.render()).resize((480, 360), Image.LANCZOS)
                label = "vertical" if angle == 0 else f"{angle} degrees"
                ImageDraw.Draw(image).text((12, 10), label, fill="white", font=font)
                frames.append(image)

        picker.on_step = capture
        picker.reset(*pose)
        results.append(picker.pick_and_place(pose, angle_deg=angle))
        report(angle, results[-1])
        takes.append(frames)

    folder.mkdir(parents=True, exist_ok=True)
    length = max(map(len, takes))
    joined = []
    for i in range(length):
        pair = Image.new("RGB", (960, 360))
        for side, frames in enumerate(takes):
            pair.paste(frames[min(i, len(frames) - 1)], (480 * side, 0))
        joined.append(pair)
    joined[0].save(folder / "pick-and-place.gif", save_all=True, append_images=joined[1:],
                   duration=83, loop=0, optimize=True)
    # stills: fingers closing, and carrying
    joined[int(0.36 * length)].save(folder / "grasp.png")
    joined[int(0.60 * length)].save(folder / "carry.png")
    return all(r.success for r in results)


if args.record:
    sys.exit(0 if record(args.record) else 1)

import mujoco.viewer

picker.reset(*pose)
with mujoco.viewer.launch_passive(model, data) as viewer:
    def show():
        viewer.sync()
        time.sleep(model.opt.timestep)

    picker.on_step = show
    report(args.angle, picker.pick_and_place(pose, angle_deg=args.angle))
    while viewer.is_running():
        time.sleep(0.1)
