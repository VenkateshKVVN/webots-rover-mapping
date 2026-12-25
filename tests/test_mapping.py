import math
import re

import numpy as np
import pytest

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, LidarMount
from rover_sim.geometry import Pose2D, compose
from rover_sim.lab import (
    BEAMS,
    BOXES,
    START_POSE,
    cast_scan,
    distance_to_surface,
    score_map,
    visible_surface,
)
from rover_sim.mapper import PoseAssistedMapper
from rover_sim.messages import PoseMsg
from rover_sim.replay import beam_error, build_map, load


@pytest.fixture(scope="module")
def frames(recording):
    return list(load(recording))


def test_lab_boxes_match_the_world_file(world_file):
    solids = re.findall(
        r"^Solid \{\n  translation (\S+) (\S+) \S+\n(?:  rotation (\S+) (\S+) (\S+) (\S+)\n)?"
        r".*?size (\S+) (\S+) \S+",
        world_file,
        re.M | re.S,
    )
    assert len(solids) == len(BOXES)
    boxes = []
    for x, y, _, _, axis_z, angle, sx, sy in solids:
        quarter_turn = axis_z and float(axis_z) > 0.5 and abs(abs(float(angle)) - np.pi / 2) < 0.01
        w, h = (float(sy), float(sx)) if quarter_turn else (float(sx), float(sy))
        x, y = float(x), float(y)
        boxes.append((x - w / 2, x + w / 2, y - h / 2, y + h / 2))
    np.testing.assert_allclose(sorted(boxes), sorted(BOXES.tolist()), atol=1e-9)


def test_lidar_mounts_match_the_world_file(world_file):
    mounts = re.findall(r"^    Lidar \{\n      translation (\S+) (\S+) \S+", world_file, re.M)
    expected = [(FRONT_LIDAR.x, FRONT_LIDAR.y), (BACK_LIDAR.x, BACK_LIDAR.y)]
    assert [(float(x), float(y)) for x, y in mounts] == expected


def test_start_pose_matches_the_world_file(world_file):
    robot = world_file[world_file.index("Robot {") :]
    x, y = map(float, re.search(r"translation (\S+) (\S+)", robot).groups())
    ax, ay, az, angle = map(float, re.search(r"rotation (\S+) (\S+) (\S+) (\S+)", robot).groups())
    c, s = math.cos(angle), math.sin(angle)
    yaw = math.atan2(az * s + ax * ay * (1 - c), c + ax * ax * (1 - c))
    assert pytest.approx((x, y, yaw), abs=1e-6) == START_POSE


def test_walls_have_collision_shapes(world_file):
    for solid in re.findall(r"^Solid \{\n.*?^\}", world_file, re.M | re.S):
        shape, collision = re.findall(r"size (.+)", solid)
        assert shape == collision


def test_visible_surface_lies_on_the_walls():
    points = visible_surface()
    assert distance_to_surface(points).max() < 0.011
    assert not ((points[:, 0] < 3.0) & (abs(points[:, 1] + 0.11) < 0.14)).any()  # inside a row


def test_first_pose_is_map_centre():
    mapper = PoseAssistedMapper()
    assert mapper.update(PoseMsg(0.0, Pose2D(1.0, 2.0, 0.3)))[:2] == pytest.approx((10.0, 10.0))


def test_score_of_an_empty_map_is_bad():
    assert not score_map(PoseAssistedMapper().grid).is_good()


@pytest.mark.parametrize(("name", "mount"), [("front", FRONT_LIDAR), ("back", BACK_LIDAR)])
def test_webots_scans_hit_the_walls(frames, name, mount):
    scans = [(frame.pose, getattr(frame, name)) for frame in frames]
    assert np.median(beam_error(scans, mount)) < 0.005
    # The original code placed both sensors 0.07 m to the side.
    shifted = LidarMount(mount.x, 0.07, mount.yaw)
    assert np.median(beam_error(scans, shifted)) > 0.03


def test_webots_recording_gives_a_complete_map(frames):
    score = score_map(build_map(frames).grid)
    assert score.is_good(), str(score)


def test_ray_caster_agrees_with_webots(frames):
    frame = frames[len(frames) // 2]
    base = compose(START_POSE, frame.pose.pose)
    ideal = cast_scan(base, FRONT_LIDAR, 0.0).ranges[:: BEAMS // frame.front.ranges.size]
    assert np.median(np.abs(ideal - frame.front.ranges)) < 0.02
