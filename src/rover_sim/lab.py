"""Geometry of webots/worlds/lab.wbt, for ray casting and map evaluation.

A test checks that these values stay identical to the ones in the world file.
"""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

from rover_sim.config import LidarMount
from rover_sim.geometry import Pose2D, sensor_pose
from rover_sim.grid import OccupancyGrid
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

# Where the rover stands when the simulation starts.
START_POSE = Pose2D(0.0257159, 0.692108, -0.0093536)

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


def _signed_distance(points: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    """Distance of every point to every box, negative inside."""
    x, y = points[:, 0, None], points[:, 1, None]
    dx = np.maximum(boxes[:, 0] - x, x - boxes[:, 1])
    dy = np.maximum(boxes[:, 2] - y, y - boxes[:, 3])
    return np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)


def distance_to_surface(points: np.ndarray, boxes: np.ndarray = BOXES) -> np.ndarray:
    """Distance from each (x, y) world point to the nearest box surface."""
    return np.abs(_signed_distance(points, boxes)).min(axis=1)


def visible_surface(spacing: float = 0.1) -> np.ndarray:
    """Points along every wall face that can be seen from inside the lab."""
    gap = 0.01  # step off the face so that joints between boxes are recognized
    points = []
    for x0, x1, y0, y1 in BOXES:
        xs, ys = np.arange(x0, x1, spacing), np.arange(y0, y1, spacing)
        for y in (y0 - gap, y1 + gap):
            points.append(np.column_stack([xs, np.full(xs.size, y)]))
        for x in (x0 - gap, x1 + gap):
            points.append(np.column_stack([np.full(ys.size, x), ys]))
    faces = np.vstack(points)
    indoors = np.abs(faces).max(axis=1) < 4.95
    return faces[indoors & (_signed_distance(faces, BOXES) > 0).all(axis=1)]


class MapScore(NamedTuple):
    """``error_*`` in metres; ``coverage`` is the fraction of visible wall in the map."""

    error_median: float
    error_p95: float
    error_max: float
    coverage: float

    def __str__(self) -> str:
        median, p95, worst, coverage = (100 * value for value in self)
        return (
            f"map error median {median:.1f} cm, p95 {p95:.1f} cm, max {worst:.1f} cm; "
            f"{coverage:.1f} % of the walls mapped"
        )

    def is_good(self) -> bool:
        """Accurate to one 10 cm cell for most of the map, with hardly any wall missing."""
        return self.error_median < 0.10 and self.error_p95 < 0.20 and self.coverage > 0.95


def score_map(grid: OccupancyGrid, start: Pose2D = START_POSE) -> MapScore:
    """Compare a finished map with the real walls."""
    cfg = grid.config
    iy, ix = np.nonzero(grid.occupied())
    if ix.size == 0:
        return MapScore(np.inf, np.inf, np.inf, 0.0)
    # The map is centred on the start position but keeps the start heading as its x axis.
    local_x = (ix + 0.5 - 0.5 * cfg.width) * cfg.resolution
    local_y = (iy + 0.5 - 0.5 * cfg.height) * cfg.resolution
    c, s = np.cos(start.yaw), np.sin(start.yaw)
    cells = np.column_stack(
        [start.x + c * local_x - s * local_y, start.y + s * local_x + c * local_y]
    )
    error = distance_to_surface(cells)
    walls = visible_surface()
    gaps = np.hypot(*(walls[:, None] - cells[None]).transpose(2, 0, 1)).min(axis=1)
    return MapScore(
        float(np.median(error)),
        float(np.percentile(error, 95)),
        float(error.max()),
        float(np.mean(gaps < 0.15)),
    )
