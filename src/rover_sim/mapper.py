"""Pose-assisted occupancy mapping, independent of any transport."""

from __future__ import annotations

import math
from typing import Any

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, LidarMount, MapConfig
from rover_sim.geometry import Pose2D, sensor_pose
from rover_sim.grid import OccupancyGrid
from rover_sim.messages import PoseMsg, ScanMsg


class PoseAssistedMapper:
    """Projects scans from a known pose into a global log-odds grid.

    The pose is an input. Nothing here estimates it, so map quality depends on
    the pose source (ground truth in simulation).
    """

    def __init__(self, config: MapConfig | None = None):
        self.grid = OccupancyGrid(config)
        self._offset: tuple[float, float] | None = None
        self.frames = 0

    def to_map(self, pose: Pose2D) -> Pose2D:
        """Shift a pose so that the first one lands at the centre of the map."""
        if self._offset is None:
            cfg = self.grid.config
            self._offset = (
                0.5 * cfg.width * cfg.resolution - pose.x,
                0.5 * cfg.height * cfg.resolution - pose.y,
            )
        return Pose2D(pose.x + self._offset[0], pose.y + self._offset[1], pose.yaw)

    def update(
        self, pose: PoseMsg, front: ScanMsg | None = None, back: ScanMsg | None = None
    ) -> Pose2D:
        """Integrate the available scans and return the pose in the map frame."""
        map_pose = self.to_map(pose.pose)
        if front is not None:
            self._integrate(map_pose, front, FRONT_LIDAR)
        if back is not None:
            self._integrate(map_pose, back, BACK_LIDAR)
        self.frames += 1
        return map_pose

    def _integrate(self, base: Pose2D, scan: ScanMsg, mount: LidarMount) -> None:
        cfg = self.grid.config
        origin = sensor_pose(base, mount)
        origin_cell = self.grid.world_to_cell(origin.x, origin.y)
        angles, ranges = scan.beams(cfg.range_min_m, cfg.range_max_m, cfg.beam_step)
        for angle, distance in zip(angles.tolist(), ranges.tolist(), strict=True):
            heading = origin.yaw + angle
            hit = self.grid.world_to_cell(
                origin.x + distance * math.cos(heading),
                origin.y + distance * math.sin(heading),
            )
            self.grid.integrate_ray(origin_cell, hit)

    def outputs(self, t: float, map_pose: Pose2D) -> tuple[dict[str, float], dict[str, Any]]:
        """Payloads for ``nav/slam/pose`` and ``nav/slam/map/local``."""
        pose = {"t_mono": t, "x_m": map_pose.x, "y_m": map_pose.y, "yaw_rad": map_pose.yaw}
        return pose, self.grid.local_window(map_pose.x, map_pose.y, t)
