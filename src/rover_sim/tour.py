"""Drives the rover through the lab over MQTT so that it can be mapped hands-free.

The route is a fixed list of waypoints that is known to be clear. This is a test
driver, not a planner: it ignores the map and does not avoid obstacles.
"""

from __future__ import annotations

import argparse
import logging
import math
import threading

from rover_sim.config import BrokerConfig, Topics
from rover_sim.geometry import Pose2D, clamp, compose, wrap_pi
from rover_sim.lab import START_POSE
from rover_sim.messages import PoseMsg
from rover_sim.mqtt_link import MqttLink

log = logging.getLogger(__name__)

# World coordinates in metres: every aisle, joined by the open side of the lab.
ROUTE = [
    (-3.5, 1.1),
    (4.0, 1.1),
    (4.0, 3.75),
    (-3.5, 3.75),
    (4.0, 3.75),
    (4.0, -1.3),
    (-3.5, -1.3),
    (4.0, -1.3),
    (4.0, -3.8),
    (-3.5, -3.8),
]

MAX_SPEED, MAX_YAW_RATE = 0.6, 0.8
ARRIVAL_RADIUS_M = 0.15
TURN_IN_PLACE_RAD = 0.3


def steer(pose: Pose2D, target: tuple[float, float]) -> tuple[float, float]:
    """Velocity command towards a point. Large heading errors are fixed on the spot."""
    dx, dy = target[0] - pose.x, target[1] - pose.y
    error = wrap_pi(math.atan2(dy, dx) - pose.yaw)
    omega = clamp(2.0 * error, -MAX_YAW_RATE, MAX_YAW_RATE)
    if abs(error) > TURN_IN_PLACE_RAD:
        return 0.0, omega
    return min(MAX_SPEED, max(0.1, math.hypot(dx, dy))), omega


class Tour:
    """Answers every pose message with a velocity command until the route is done."""

    def __init__(self, broker: BrokerConfig, route: list[tuple[float, float]] | None = None):
        self.remaining = list(ROUTE if route is None else route)
        self.started = threading.Event()
        self.done = threading.Event()
        self.topics = Topics()
        self.link = MqttLink("rover-tour", broker, {self.topics.pose: self._on_pose})

    def _on_pose(self, raw) -> None:
        self.started.set()
        pose = compose(START_POSE, PoseMsg.from_dict(raw).pose)
        while self.remaining and math.dist(pose[:2], self.remaining[0]) < ARRIVAL_RADIUS_M:
            log.info("reached (%.1f, %.1f)", *self.remaining.pop(0))
        v, omega = steer(pose, self.remaining[0]) if self.remaining else (0.0, 0.0)
        self.link.publish(self.topics.cmd_vel, {"v_m_s": v, "omega_rad_s": omega})
        if not self.remaining:
            self.done.set()

    def run(self, timeout: float, start_timeout: float = 60.0) -> bool:
        """Drive the route. Returns False if it was not finished in time."""
        self.link.start()
        try:
            if not self.started.wait(start_timeout):
                log.error("no pose received, is the simulator running?")
                return False
            return self.done.wait(timeout)
        finally:
            self.link.stop()


def main() -> None:
    broker = BrokerConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=broker.host)
    parser.add_argument("--port", type=int, default=broker.port)
    parser.add_argument("--timeout", type=float, default=600.0, help="seconds")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if not Tour(BrokerConfig(args.host, args.port)).run(args.timeout):
        raise SystemExit("tour did not finish in time")


if __name__ == "__main__":
    main()
