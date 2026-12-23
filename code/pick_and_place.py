#!/usr/bin/env python3
"""UR3e + RG2 picks up the red cube and puts it down somewhere else.

python3 code/pick_and_place.py                          # watch it in the viewer
python3 code/pick_and_place.py --angle 45               # pick at 45 degrees
python3 code/pick_and_place.py --cube -0.05 -0.32 30    # x y (m) and turn (deg)
python3 code/pick_and_place.py --record DIR             # GIF and stills: three random cubes, both angles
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

from picker import DEFAULT_PLACE, Picker

picker = Picker()
model, data = picker.model, picker.data
pose = (args.cube[0], args.cube[1], np.radians(args.cube[2]))


def report(angle, result):
    state = "placed" if result.success else "failed"
    print(f"{angle:g} deg: {state}, {1000 * result.place_error:.1f} mm from the target")


def random_cubes(count, seed=1):
    """The same cubes for both grasp angles, from the middle of the table where both can reach."""
    rng = np.random.default_rng(seed)
    return [(rng.uniform(-0.15, 0.10), rng.uniform(-0.38, -0.24), rng.uniform(-np.pi / 4, np.pi / 4))
            for _ in range(count)]


def record(folder, count=3, width=480, height=400, fps=10, speed=3.5):
    """Both grasps side by side, one cube after another. Every run starts from a fresh reset."""
    from matplotlib.font_manager import findfont
    from PIL import Image, ImageDraw, ImageFont

    model.vis.global_.offwidth, model.vis.global_.offheight = 2 * width, 2 * height
    renderer = mujoco.Renderer(model, 2 * height, 2 * width)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.0, -0.18, 0.245)
    camera.distance, camera.azimuth, camera.elevation = 0.94, 62, -22
    model.vis.headlight.ambient[:] = 0.45
    model.vis.headlight.diffuse[:] = 0.55
    font = ImageFont.truetype(findfont("DejaVu Sans"), 22)
    cubes = random_cubes(count)

    def render(angle, note):
        renderer.update_scene(data, camera)
        scene = renderer.scene  # a flat marker on the floor where the cube should end up
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_BOX, np.array([0.03, 0.03, 0.0005]),
                            np.array([*DEFAULT_PLACE, 0.0005]), np.eye(3).ravel(), np.array([0.95, 0.77, 0.2, 1]))
        scene.ngeom += 1
        image = Image.fromarray(renderer.render()).resize((width, height), Image.LANCZOS)
        draw = ImageDraw.Draw(image)
        draw.text((16, 12), "Straight down" if angle == 0 else f"{angle} degrees", fill="white", font=font)
        draw.text((16, height - 40), note, fill="white", font=font)
        return image

    rounds, results = [], []
    for number, cube in enumerate(cubes, 1):
        takes = []
        for angle in (0, 45):
            frames = []

            def capture():
                if data.time * fps / speed >= len(frames):
                    frames.append(render(angle, f"Cube {number} of {count}"))

            picker.on_step = capture
            result = picker.pick_and_place(cube, angle_deg=angle)
            results.append(result)
            report(angle, result)
            note = f"{1000 * result.place_error:.1f} mm off" if result.success else "Missed"
            frames += [render(angle, f"Cube {number} of {count}: {note}")] * fps  # hold for a second
            takes.append(frames)
        rounds.append(takes)

    folder.mkdir(parents=True, exist_ok=True)

    def join(takes, i):
        pair = Image.new("RGB", (2 * width, height))
        for side, frames in enumerate(takes):
            pair.paste(frames[min(i, len(frames) - 1)], (width * side, 0))
        return pair

    joined = [join(takes, i) for takes in rounds for i in range(max(map(len, takes)))]
    # one shared set of colours keeps the still parts of the picture identical, so the file stays small
    sample = joined[len(joined) // 4].copy()
    for i, colour in enumerate(((242, 196, 51), (190, 160, 70), (230, 30, 20), (140, 30, 28))):
        sample.paste(colour, (40 * i, 0, 40 * i + 40, 40))  # small but important: target and cube
    palette = sample.quantize(160)
    small = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in joined]
    small[0].save(folder / "pick-and-place.gif", save_all=True, append_images=small[1:],
                  duration=round(1000 / fps), loop=0, optimize=True)
    # stills from the first cube: fingers closing, and carrying
    moving = len(rounds[0][0]) - fps
    join(rounds[0], int(0.36 * moving)).save(folder / "grasp.png")
    join(rounds[0], int(0.60 * moving)).save(folder / "carry.png")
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
