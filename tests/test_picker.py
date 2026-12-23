import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "code"))
from picker import Picker


@pytest.fixture(scope="module")
def picker():
    return Picker()


@pytest.mark.parametrize("angle", [0, 45])
def test_places_the_cube_close_to_the_target(picker, angle):
    result = picker.pick_and_place((0.0, -0.35, 0.0), place=(0.18, -0.30), angle_deg=angle)
    assert result.success
    assert result.place_error < 0.003


@pytest.mark.parametrize("angle", [0, 45])
def test_picks_a_rotated_cube(picker, angle):
    result = picker.pick_and_place((-0.08, -0.32, 0.6), angle_deg=angle)
    assert result.success


def test_gripper_is_tilted_by_the_requested_angle_at_the_grasp(picker):
    for angle in (0, 45):
        result = picker.pick_and_place((0.0, -0.35, 0.0), angle_deg=angle)
        assert abs(result.grasp_tilt_deg - angle) < 2


def test_a_badly_wrong_position_estimate_fails(picker):
    result = picker.pick_and_place((0.0, -0.35, 0.0), position_error=(0.08, 0.0))
    assert not result.success


def test_a_cube_out_of_reach_fails_without_crashing(picker):
    result = picker.pick_and_place((0.0, -0.9, 0.0))
    assert not result.success


def test_the_same_call_gives_the_same_result(picker):
    a = picker.pick_and_place((0.05, -0.33, 0.3))
    b = picker.pick_and_place((0.05, -0.33, 0.3))
    assert a.place_error == b.place_error


@pytest.mark.parametrize("angle", [0, 45])
def test_succeeds_across_the_table(picker, angle):
    rng = np.random.default_rng(3)
    for _ in range(12):
        pose = (rng.uniform(-0.10, 0.10), rng.uniform(-0.40, -0.28), rng.uniform(-0.8, 0.8))
        assert picker.pick_and_place(pose, angle_deg=angle).success, pose


def test_long_swings_do_not_shake_the_cube_loose(picker):
    """The far side of the table needs the biggest joint movements, where the cube used to slip."""
    for x, y, yaw in ((-0.14, -0.27, 0.7), (-0.18, -0.33, -0.4), (-0.10, -0.38, 0.2)):
        result = picker.pick_and_place((x, y, yaw), angle_deg=45)
        assert result.success
        assert result.place_error < 0.004
