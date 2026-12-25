"""Planar geometry helpers."""

from __future__ import annotations

import math
from typing import NamedTuple

from rover_sim.config import LidarMount


class Pose2D(NamedTuple):
    x: float
    y: float
    yaw: float


def wrap_pi(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def relative_pose(origin: Pose2D, pose: Pose2D) -> Pose2D:
    """Express ``pose`` in the frame of ``origin``.

    The translation is rotated as well as shifted, so the result is a proper
    rigid transform for any starting heading.
    """
    dx, dy = pose.x - origin.x, pose.y - origin.y
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    return Pose2D(c * dx + s * dy, -s * dx + c * dy, wrap_pi(pose.yaw - origin.yaw))


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    """Pose ``b``, given in the frame of ``a``, expressed in the parent frame of ``a``."""
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Pose2D(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap_pi(a.yaw + b.yaw))


def sensor_pose(base: Pose2D, mount: LidarMount) -> Pose2D:
    """Pose of a mounted sensor in the frame of ``base``."""
    return compose(base, Pose2D(mount.x, mount.y, mount.yaw))


def yaw_from_rotation_matrix(matrix: list[float]) -> float:
    """Yaw from a flattened row-major 3x3 rotation matrix (Webots getOrientation)."""
    return math.atan2(matrix[3], matrix[0])


def track_speeds(v: float, omega: float, width: float) -> tuple[float, float]:
    """Left and right belt speeds in m/s for a body velocity command."""
    half = 0.5 * width
    return v - omega * half, v + omega * half
