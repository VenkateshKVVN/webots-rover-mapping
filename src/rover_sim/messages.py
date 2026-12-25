"""JSON message schemas exchanged over MQTT. See docs/mqtt-interface.md."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from rover_sim.geometry import Pose2D, wrap_pi


class MessageError(ValueError):
    """Raised when a payload does not match its schema."""


@dataclass(frozen=True)
class PoseMsg:
    t: float
    pose: Pose2D

    def to_dict(self) -> dict[str, float]:
        return {"t_mono": self.t, "x": self.pose.x, "y": self.pose.y, "yaw": self.pose.yaw}

    @classmethod
    def from_dict(cls, raw: Any) -> PoseMsg:
        try:
            t, x, y, yaw = (float(raw[k]) for k in ("t_mono", "x", "y", "yaw"))
        except (KeyError, TypeError, ValueError) as exc:
            raise MessageError(f"invalid pose message: {exc!r}") from exc
        if not all(map(math.isfinite, (t, x, y, yaw))):
            raise MessageError("pose message contains a non-finite number")
        return cls(t, Pose2D(x, y, wrap_pi(yaw)))


@dataclass(frozen=True)
class ScanMsg:
    """A planar scan with beams ordered counter-clockwise from ``angle_min``."""

    t: float
    angle_min: float
    angle_increment: float
    ranges: np.ndarray

    def to_dict(self) -> dict[str, Any]:
        n = len(self.ranges)
        return {
            "t_mono": self.t,
            "angle_min_rad": self.angle_min,
            "angle_max_rad": self.angle_min + self.angle_increment * max(0, n - 1),
            "angle_increment_rad": self.angle_increment,
            "ranges_m": np.asarray(self.ranges).tolist(),
        }

    @classmethod
    def from_dict(cls, raw: Any) -> ScanMsg:
        try:
            t = float(raw["t_mono"])
            angle_min = float(raw["angle_min_rad"])
            increment = float(raw["angle_increment_rad"])
            ranges = np.asarray(raw["ranges_m"], dtype=np.float64)
        except (KeyError, TypeError, ValueError) as exc:
            raise MessageError(f"invalid scan message: {exc!r}") from exc
        if ranges.ndim != 1 or ranges.size == 0:
            raise MessageError("ranges_m must be a non-empty flat list")
        if not all(map(math.isfinite, (t, angle_min, increment))):
            raise MessageError("scan header contains a non-finite number")
        return cls(t, angle_min, increment, ranges)

    def beams(self, range_min: float, range_max: float, step: int = 1) -> tuple[np.ndarray, ...]:
        """Angles and ranges of the usable beams, keeping every ``step``-th one."""
        angles = self.angle_min + self.angle_increment * np.arange(self.ranges.size)
        valid = np.isfinite(self.ranges) & (self.ranges >= range_min) & (self.ranges <= range_max)
        return angles[valid][::step], self.ranges[valid][::step]


def parse_cmd_vel(raw: Any) -> tuple[float, float]:
    """Read ``{"v_m_s", "omega_rad_s"}`` or a Twist-style ``linear``/``angular`` command."""
    try:
        if "v_m_s" in raw:
            v, omega = float(raw["v_m_s"]), float(raw["omega_rad_s"])
        else:
            v, omega = float(raw["linear"]["x"]), float(raw["angular"]["z"])
    except (KeyError, TypeError, ValueError) as exc:
        raise MessageError(f"invalid velocity command: {exc!r}") from exc
    if not (math.isfinite(v) and math.isfinite(omega)):
        raise MessageError("velocity command contains a non-finite number")
    return v, omega


def encode(obj: dict[str, Any]) -> bytes:
    return json.dumps(obj, separators=(",", ":"), allow_nan=False).encode()


def decode(payload: bytes) -> Any:
    try:
        return json.loads(payload)
    except ValueError as exc:  # covers JSONDecodeError and UnicodeDecodeError
        raise MessageError(f"payload is not JSON: {exc}") from exc
