"""Pick up a cube at a known pose and put it down somewhere else.

    from picker import Picker
    result = Picker().pick_and_place((x, y, yaw), place=(x, y), angle_deg=45)

The motion is scripted: inverse kinematics to a few waypoints. Positions are in
metres in the robot's base frame, yaw in radians.
"""
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

SCENE = Path(__file__).resolve().parents[1] / "scene.xml"
ARM = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
OPEN, CLOSED = 0.0, 0.8
CUBE_HALF = 0.02
DEFAULT_PLACE = (0.18, -0.30)
GRASP_DEPTH = -0.004    # fingertip point along the tool from the cube centre; negative is just past it
PLACE_TOLERANCE = 0.03
CARRY_SPEED = 0.7       # rad/s, fastest any joint turns while holding the cube; faster and it slips in the fingers


@dataclass
class Result:
    success: bool          # lifted, then left within 30 mm of the target
    place_error: float     # metres, horizontal
    lifted: bool
    grasp_tilt_deg: float  # tool angle from vertical when the fingers closed


class Picker:
    def __init__(self, scene=SCENE):
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.tcp = self.model.body("gripper_tcp").id
        self.q = [self.model.joint(n + "_joint").qposadr[0] for n in ARM]
        self.v = [self.model.joint(n + "_joint").dofadr[0] for n in ARM]
        self.cube = self.model.joint("red_cube_freejoint").qposadr[0]
        self.on_step = None  # called after every physics step, for viewers and recording

    def reset(self, x, y, yaw):
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.data.qpos[self.cube:self.cube + 7] = [x, y, CUBE_HALF, np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        mujoco.mj_forward(self.model, self.data)

    @staticmethod
    def tool_frames(x, y, yaw, angle_deg):
        """Gripper orientations to try, best first: tool axis in column 2, closing axis in column 1.

        The fingers always close across two flat faces. A tilted tool leans along a
        face direction, sideways to the base where possible: leaning towards or away
        from the base folds the wrist into the arm, or puts the pose out of reach.
        """
        faces = [np.array([np.cos(yaw + k * np.pi / 2), np.sin(yaw + k * np.pi / 2), 0.0]) for k in range(4)]
        a = np.radians(angle_deg)
        down = np.array([0.0, 0.0, -1.0])
        if angle_deg == 0:
            options = [(down, f) for f in sorted(faces, key=lambda f: -f[1])]
        else:
            sideways = np.array([y, -x, 0.0]) / np.hypot(x, y)
            options = [(np.sin(a) * f + np.cos(a) * down, np.cross([0.0, 0.0, 1.0], f))
                       for f in sorted(faces, key=lambda f: -(f @ sideways))]
        return [np.column_stack([np.cross(c, t), c, t]) for t, c in options]

    def _reaches(self, q, point, frame):
        """True if joint angles q give this pose with nothing but the cube being touched."""
        d = mujoco.MjData(self.model)
        d.qpos[:] = self.data.qpos
        d.qpos[self.q] = q
        mujoco.mj_forward(self.model, d)
        if np.linalg.norm(d.xpos[self.tcp] - point) > 0.003:
            return False
        if np.linalg.norm(d.xmat[self.tcp].reshape(3, 3) - frame) > 0.05:
            return False
        cube = self.model.body("red_cube").id
        return not any(c.dist < -1e-3 and cube not in self.model.geom_bodyid[[c.geom1, c.geom2]]
                       for c in d.contact)

    def plan(self, centre, yaw, angle_deg):
        """A gripper orientation and posture that reach a cube at centre, or None."""
        home = self.model.key_qpos[0][self.q]
        turns = ([0, 0, 0, 0, 0, 0], [-1.2, -0.6, 0.3, 0.5, 0, -1.2], [-0.8, -0.3, 0, -0.5, 0.6, -0.8],
                 [0.8, -0.3, 0, -0.5, -0.6, 0.8], [1.2, -0.6, 0.3, 0.5, 0, 1.2])
        up = np.array([0.0, 0.0, 1.0])
        for frame in self.tool_frames(centre[0], centre[1], yaw, angle_deg):
            grasp = centre - GRASP_DEPTH * frame[:, 2]
            for turn in turns:
                q, first = home + turn, None
                for point in (grasp - 0.12 * frame[:, 2], grasp, grasp + 0.17 * up):
                    q = self.inverse_kinematics(point, frame, q)
                    if not self._reaches(q, point, frame):
                        break
                    first = q if first is None else first
                else:
                    return frame, first
        return None

    def inverse_kinematics(self, target, frame, start):
        """Joint angles that put the fingertips at target with the given orientation."""
        d = mujoco.MjData(self.model)
        d.qpos[:] = self.data.qpos
        d.qpos[self.q] = start
        jac_p, jac_r = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        for _ in range(300):
            mujoco.mj_kinematics(self.model, d)
            mujoco.mj_comPos(self.model, d)
            now = d.xmat[self.tcp].reshape(3, 3)
            turn = 0.5 * sum(np.cross(now[:, i], frame[:, i]) for i in range(3))
            err = np.r_[target - d.xpos[self.tcp], turn]
            if np.linalg.norm(err) < 1e-4:
                break
            mujoco.mj_jacBody(self.model, d, jac_p, jac_r, self.tcp)
            J = np.vstack([jac_p[:, self.v], jac_r[:, self.v]])
            d.qpos[self.q] += np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err), -0.2, 0.2)
        return d.qpos[self.q].copy()

    def _move(self, seconds, goal_q=None, grip=None):
        """Move smoothly to goal_q (and grip) over the given time."""
        data = self.data
        if goal_q is not None and data.ctrl[6] > OPEN:  # holding the cube
            furthest = np.abs(goal_q - data.ctrl[:6]).max()
            seconds = max(seconds, 1.5 * furthest / CARRY_SPEED)  # this easing peaks at 1.5 times the average speed
        start_q, start_g = data.ctrl[:6].copy(), data.ctrl[6]
        steps = int(seconds / self.model.opt.timestep)
        for k in range(steps):
            u = (k + 1) / steps
            u = u * u * (3 - 2 * u)
            if goal_q is not None:
                data.ctrl[:6] = start_q + u * (goal_q - start_q)
            if grip is not None:
                data.ctrl[6] = start_g + u * (grip - start_g)
            data.qfrc_applied[self.v] = data.qfrc_bias[self.v]  # gravity compensation, as a real UR does
            mujoco.mj_step(self.model, data)
            if self.on_step:
                self.on_step()

    def _go(self, point, frame, seconds=1.5, grip=None):
        self._move(seconds, self.inverse_kinematics(point, frame, self.data.ctrl[:6]), grip)

    def pick_and_place(self, cube_pose, place=DEFAULT_PLACE, angle_deg=0, position_error=(0.0, 0.0)):
        """Run one pick and place.

        position_error is added to where the arm *believes* the cube is, as a camera
        calibration error would be. The cube itself stays at cube_pose.
        """
        x, y, yaw = cube_pose
        self.reset(x, y, yaw)
        seen = np.array([x + position_error[0], y + position_error[1], CUBE_HALF])
        goal = np.array([place[0], place[1], CUBE_HALF])
        picking, placing = self.plan(seen, yaw, angle_deg), self.plan(goal, 0.0, angle_deg)
        if picking is None or placing is None:
            error = float(np.linalg.norm(self.data.body("red_cube").xpos[:2] - goal[:2]))
            return Result(False, error, False, float("nan"))
        (frame, ready), (set_down, above) = picking, placing
        up = np.array([0.0, 0.0, 1.0])
        grasp = seen - GRASP_DEPTH * frame[:, 2]
        release = goal - GRASP_DEPTH * set_down[:, 2]

        self._move(0.5)
        self._move(2.0, ready, OPEN)
        self._go(grasp, frame)
        tilt = np.degrees(np.arccos(np.clip(-self.data.xmat[self.tcp].reshape(3, 3)[2, 2], -1, 1)))
        self._move(1.0, grip=CLOSED)
        self._go(grasp + 0.17 * up, frame)
        lifted = bool(self.data.body("red_cube").xpos[2] > 0.08)
        self._move(2.0, self.inverse_kinematics(release + 0.17 * up, set_down, above))
        self._go(release, set_down)
        self._move(2.0, grip=OPEN)  # let go gently, or the fingers nudge the cube
        self._go(release - 0.1 * set_down[:, 2], set_down)
        self._go(release - 0.1 * set_down[:, 2] + 0.05 * up, set_down, 0.5)
        self._move(0.5)

        error = float(np.linalg.norm(self.data.body("red_cube").xpos[:2] - goal[:2]))
        return Result(lifted and error < PLACE_TOLERANCE, error, lifted, float(tilt))
