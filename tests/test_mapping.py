import re

import numpy as np
import pytest

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, TIMESTEP_S, LidarMount
from rover_sim.lab import BOXES, cast_scan, demo_pose, distance_to_surface
from rover_sim.mapper import PoseAssistedMapper
from rover_sim.messages import PoseMsg
from rover_sim.replay import load, wall_error


def occupied_points(mapper, first_pose):
    iy, ix = np.nonzero(mapper.grid.occupied())
    centre = 0.5 * mapper.grid.config.width * mapper.grid.config.resolution
    cells = (np.column_stack([ix, iy]) + 0.5) * mapper.grid.config.resolution
    return cells - centre + [first_pose.x, first_pose.y]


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


def test_dual_lidar_map_matches_the_lab():
    mapper = PoseAssistedMapper()
    for step in range(0, 1200, 10):
        t = step * TIMESTEP_S
        pose = demo_pose(t)
        scans = cast_scan(pose, FRONT_LIDAR, t), cast_scan(pose, BACK_LIDAR, t)
        mapper.update(PoseMsg(t, pose), *scans)
    points = occupied_points(mapper, demo_pose(0.0))
    assert len(points) > 500
    # One cell of discretisation plus one cell of hit inflation, on the diagonal.
    assert distance_to_surface(points).max() < 0.3


def test_first_pose_is_map_centre():
    mapper = PoseAssistedMapper()
    assert mapper.update(PoseMsg(0.0, demo_pose(0.0)))[:2] == pytest.approx((10.0, 10.0))


def test_recorded_run_agrees_with_the_walls(recording):
    frames = list(load(recording))
    assert len(frames) == 302
    assert np.median(wall_error(frames)) < 0.01


def test_recorded_run_confirms_the_lidar_mount(recording):
    """The original code offset the sensor 0.07 m sideways; the data disagrees."""
    frames = list(load(recording))
    offset = LidarMount(FRONT_LIDAR.x, 0.07, 0.0)
    assert np.median(wall_error(frames)) < np.median(wall_error(frames, offset)) / 3
