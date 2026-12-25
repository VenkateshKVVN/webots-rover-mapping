"""Single source of truth for topics, robot geometry and mapping parameters."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Topics:
    pose: str = "nav/sim/pose"
    lidar_front: str = "nav/sim/lidar/front"
    lidar_back: str = "nav/sim/lidar/back"
    cmd_vel: str = "nav/cmd/vel"
    slam_pose: str = "nav/slam/pose"
    local_map: str = "nav/slam/map/local"


@dataclass(frozen=True)
class BrokerConfig:
    """Broker address. Override with ROVER_MQTT_HOST and ROVER_MQTT_PORT."""

    host: str = field(default_factory=lambda: os.environ.get("ROVER_MQTT_HOST", "127.0.0.1"))
    port: int = field(default_factory=lambda: int(os.environ.get("ROVER_MQTT_PORT", "1883")))
    keepalive_s: int = 30


@dataclass(frozen=True)
class LidarMount:
    """Planar mounting pose of a LiDAR in the robot base frame."""

    x: float
    y: float
    yaw: float


# These match webots/worlds/lab.wbt. The sensors are 0.07 m *above* the base,
# which has no effect on a planar map.
FRONT_LIDAR = LidarMount(x=0.33, y=0.0, yaw=0.0)
BACK_LIDAR = LidarMount(x=-0.33, y=0.0, yaw=math.pi)

TRACK_SEPARATION_M = 0.664

# Tracks slip sideways when the rover turns, so it turns more slowly than its
# geometry predicts. In Webots it reached 73.6 % of the commanded yaw rate at
# 0.2, 0.3 and 1.0 rad/s. Steering as if the tracks were further apart corrects this.
EFFECTIVE_TRACK_WIDTH_M = TRACK_SEPARATION_M / 0.736

TIMESTEP_S = 0.064


@dataclass(frozen=True)
class MapConfig:
    width: int = 200
    height: int = 200
    resolution: float = 0.10
    log_free: float = -0.20
    log_occ: float = 0.55
    log_min: float = -3.0
    log_max: float = 3.0
    occ_threshold: float = 0.65
    inflate_m: float = 0.10
    inflate_gain: float = 0.35
    local_size_m: float = 2.0
    range_min_m: float = 0.15
    range_max_m: float = 12.0
    beam_step: int = 4

    @property
    def inflate_cells(self) -> int:
        return max(0, round(self.inflate_m / self.resolution))

    @property
    def local_cells(self) -> int:
        return round(self.local_size_m / self.resolution)


@dataclass(frozen=True)
class SyncConfig:
    pair_tolerance_s: float = 0.03
    pose_tolerance_s: float = 0.10
    buffer_len: int = 120
    queue_len: int = 300
