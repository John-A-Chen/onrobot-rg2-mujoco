#!/usr/bin/env python3
"""UR3e + RG2 picks up the red cube and puts it down somewhere else.

python3 code/pick_and_place.py               # watch it in the viewer
python3 code/pick_and_place.py --record DIR  # render a GIF and stills instead
"""
import os, sys, time
from pathlib import Path
import numpy as np

RECORD = Path(sys.argv[sys.argv.index("--record") + 1]) if "--record" in sys.argv else None
if RECORD:
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco

ROOT = Path(__file__).resolve().parents[1]
ARM = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
OPEN, CLOSED = 0.0, 0.8
PLACE = np.array([0.18, -0.30, 0.02])

model = mujoco.MjModel.from_xml_path(str(ROOT / "scene.xml"))
model.vis.global_.offwidth, model.vis.global_.offheight = 1280, 720
model.vis.headlight.ambient[:] = 0.45
model.vis.headlight.diffuse[:] = 0.55
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)
mujoco.mj_forward(model, data)
tcp = model.body("gripper_tcp").id
arm_q = [model.joint(n + "_joint").qposadr[0] for n in ARM]
arm_v = [model.joint(n + "_joint").dofadr[0] for n in ARM]


def inverse_kinematics(target, start):
    """Joint angles that put the fingertips at target with the gripper pointing down."""
    d = mujoco.MjData(model)
    d.qpos[:] = data.qpos
    d.qpos[arm_q] = start
    jac_p, jac_r = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    down = np.array([0.0, 0.0, -1.0])
    for _ in range(300):
        mujoco.mj_kinematics(model, d)
        mujoco.mj_comPos(model, d)
        frame = d.xmat[tcp].reshape(3, 3)
        # position error, plus errors keeping the tool down and the fingers across the cube
        err = np.r_[target - d.xpos[tcp], np.cross(frame[:, 2], down) + 0.5 * np.cross(frame[:, 1], [0, 1, 0])]
        if np.linalg.norm(err) < 1e-4:
            break
        mujoco.mj_jacBody(model, d, jac_p, jac_r, tcp)
        J = np.vstack([jac_p[:, arm_v], jac_r[:, arm_v]])
        d.qpos[arm_q] += J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
    return d.qpos[arm_q].copy()


renderer = mujoco.Renderer(model, 720, 1280) if RECORD else None
camera = mujoco.MjvCamera()
camera.lookat[:] = (0.05, -0.24, 0.2)
camera.distance, camera.azimuth, camera.elevation = 1.05, 55, -18
frames, viewer = [], None


def step_for(seconds, goal_q=None, grip=None):
    """Move smoothly to goal_q (and grip) over the given time."""
    start_q, start_g = data.ctrl[:6].copy(), data.ctrl[6]
    steps = int(seconds / model.opt.timestep)
    for k in range(steps):
        u = (k + 1) / steps
        u = u * u * (3 - 2 * u)
        if goal_q is not None:
            data.ctrl[:6] = start_q + u * (goal_q - start_q)
        if grip is not None:
            data.ctrl[6] = start_g + u * (grip - start_g)
        mujoco.mj_step(model, data)
        if renderer and int(data.time * 15) > len(frames) - 1:
            renderer.update_scene(data, camera)
            frames.append(renderer.render().copy())
        if viewer:
            viewer.sync()
            time.sleep(model.opt.timestep)


def go(point, seconds=1.5, grip=None):
    step_for(seconds, inverse_kinematics(np.array(point), data.ctrl[:6]), grip)


def run():
    cube = data.body("red_cube").xpos.copy()
    step_for(0.5)
    go(cube + [0, 0, 0.12], 2.0, OPEN)
    go(cube + [0, 0, 0.012])
    step_for(1.0, grip=CLOSED)
    go(cube + [0, 0, 0.18])
    go(PLACE + [0, 0, 0.18], 2.0)
    go(PLACE + [0, 0, 0.014])
    step_for(0.8, grip=OPEN)
    go(PLACE + [0, 0, 0.15])
    step_for(1.0)
    error = np.linalg.norm(data.body("red_cube").xpos[:2] - PLACE[:2])
    print(f"cube finished {1000 * error:.0f} mm from the target")
    return error


if RECORD:
    from PIL import Image
    RECORD.mkdir(parents=True, exist_ok=True)
    error = run()
    images = [Image.fromarray(f).resize((640, 360), Image.LANCZOS) for f in frames]
    images[0].save(RECORD / "pick-and-place.gif", save_all=True, append_images=images[1:], duration=66, loop=0, optimize=True)
    for name, frac in (("grasp", 0.33), ("carry", 0.55)):
        Image.fromarray(frames[int(frac * (len(frames) - 1))]).save(RECORD / f"{name}.png")
    sys.exit(0 if error < 0.03 else 1)
else:
    import mujoco.viewer
    with mujoco.viewer.launch_passive(model, data) as viewer:
        run()
        while viewer.is_running():
            time.sleep(0.1)
