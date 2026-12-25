import math

import pytest

from rover_sim.config import LidarMount
from rover_sim.geometry import Pose2D, compose, relative_pose, sensor_pose, track_speeds, wrap_pi


@pytest.mark.parametrize(
    ("angle", "expected"),
    [(0.0, 0.0), (math.pi, -math.pi), (1.5 * math.pi, -0.5 * math.pi), (-7.0, 2 * math.pi - 7.0)],
)
def test_wrap_pi(angle, expected):
    assert wrap_pi(angle) == pytest.approx(expected)


def test_first_pose_is_local_origin():
    origin = Pose2D(2.0, -1.0, 0.7)
    assert relative_pose(origin, origin) == pytest.approx((0.0, 0.0, 0.0))


def test_relative_pose_rotates_translation():
    # Facing north and driving north is "forward" (+x) in the start frame.
    start = Pose2D(1.0, 1.0, math.pi / 2)
    assert relative_pose(start, Pose2D(1.0, 3.0, math.pi / 2)) == pytest.approx((2.0, 0.0, 0.0))


def test_sensor_pose_applies_mount_in_body_frame():
    pose = sensor_pose(Pose2D(1.0, 2.0, math.pi / 2), LidarMount(0.33, 0.0, 0.0))
    assert pose == pytest.approx((1.0, 2.33, math.pi / 2))


def test_track_speeds():
    assert track_speeds(0.5, 0.0, 0.664) == (0.5, 0.5)
    left, right = track_speeds(0.0, 1.0, 0.664)
    assert (left, right) == pytest.approx((-0.332, 0.332))


def test_compose_undoes_relative_pose():
    origin, pose = Pose2D(1.0, -2.0, 2.5), Pose2D(-3.0, 0.5, -2.0)
    assert compose(origin, relative_pose(origin, pose)) == pytest.approx(pose)
