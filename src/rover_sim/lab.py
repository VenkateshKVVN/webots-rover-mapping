"""Geometry of webots/worlds/lab.wbt, for ray casting and map evaluation.

A test checks that these boxes stay identical to the ones in the world file.
"""

from __future__ import annotations

import math

import numpy as np

from rover_sim.config import LidarMount
from rover_sim.geometry import Pose2D, sensor_pose
from rover_sim.messages import ScanMsg

# x_min, x_max, y_min, y_max in metres, in the Webots world frame.
BOXES = np.array(
    [
        (4.95, 5.05, -5.0, 5.0),
        (-5.05, -4.95, -5.0, 5.0),
        (-5.0, 5.0, -5.05, -4.95),
        (-5.0, 5.0, 4.95, 5.05),
        (-5.0, 3.0, 2.23, 2.53),
        (-5.0, 3.0, -2.65, -2.35),
        (-5.0, 3.0, -0.26, 0.04),
    ]
)

# The recorded run in data/ comes from an earlier version of the world that had
# only the outer walls.
OUTER_WALLS = BOXES[:4]

FIELD_OF_VIEW = 4.712
BEAMS = 712
MAX_RANGE = 15.0


def cast_scan(base: Pose2D, mount: LidarMount, t: float, beams: int = BEAMS) -> ScanMsg:
    """Ideal, noise-free scan of the lab (slab method against every box)."""
    origin = sensor_pose(base, mount)
    increment = FIELD_OF_VIEW / (beams - 1)
    heading = origin.yaw - 0.5 * FIELD_OF_VIEW + increment * np.arange(beams)
    with np.errstate(divide="ignore"):
        inv_x, inv_y = 1.0 / np.cos(heading)[:, None], 1.0 / np.sin(heading)[:, None]
    tx = np.sort(np.stack([(BOXES[:, 0] - origin.x) * inv_x, (BOXES[:, 1] - origin.x) * inv_x]), 0)
    ty = np.sort(np.stack([(BOXES[:, 2] - origin.y) * inv_y, (BOXES[:, 3] - origin.y) * inv_y]), 0)
    near, far = np.maximum(tx[0], ty[0]), np.minimum(tx[1], ty[1])
    distance = np.where((near <= far) & (near > 0), near, MAX_RANGE).min(axis=1)
    return ScanMsg(t, -0.5 * FIELD_OF_VIEW, increment, np.minimum(distance, MAX_RANGE))


def distance_to_surface(points: np.ndarray, boxes: np.ndarray = BOXES) -> np.ndarray:
    """Distance from each (x, y) world point to the nearest box surface."""
    x, y = points[:, 0, None], points[:, 1, None]
    dx = np.maximum(boxes[:, 0] - x, x - boxes[:, 1])
    dy = np.maximum(boxes[:, 2] - y, y - boxes[:, 3])
    outside = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
    inside = np.minimum(np.maximum(dx, dy), 0)
    return np.abs(outside + inside).min(axis=1)


def demo_pose(t: float, speed: float = 0.5) -> Pose2D:
    """Loop through the open corridor and two aisles, with instant turns."""
    route = [(4.0, -3.8), (4.0, 3.8), (-3.0, 3.8), (4.0, 3.8), (4.0, 1.2), (-3.0, 1.2), (4.0, 1.2)]
    legs = list(zip(route, route[1:] + route[:1], strict=True))
    lengths = [math.dist(a, b) for a, b in legs]
    s = (speed * t) % sum(lengths)
    for (a, b), length in zip(legs, lengths, strict=True):
        if s <= length:
            f = s / length
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            return Pose2D(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw)
        s -= length
    raise AssertionError("unreachable")
