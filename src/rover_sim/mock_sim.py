"""Stand-in for Webots, so the rest of the stack can run without it.

It obeys velocity commands with ideal kinematics and publishes noise-free,
ray-cast scans of the lab. There is no physics: no slip, inertia or collisions.
"""

from __future__ import annotations

import argparse
import logging
import math
import time

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, TIMESTEP_S, BrokerConfig, Topics
from rover_sim.geometry import Pose2D, compose
from rover_sim.lab import START_POSE, cast_scan
from rover_sim.messages import PoseMsg, parse_cmd_vel
from rover_sim.mqtt_link import MqttLink


class MockSim:
    def __init__(self, broker: BrokerConfig):
        self.topics = Topics()
        self.pose = Pose2D(0.0, 0.0, 0.0)  # in the start frame
        self.time = 0.0
        self.command = (0.0, 0.0)
        self.link = MqttLink("rover-mock-sim", broker, {self.topics.cmd_vel: self._on_command})

    def _on_command(self, raw) -> None:
        self.command = parse_cmd_vel(raw)

    def step(self) -> None:
        """Move for one timestep, then publish the pose and both scans."""
        v, omega = self.command
        heading = 0.5 * omega * TIMESTEP_S
        distance = v * TIMESTEP_S
        self.pose = compose(
            self.pose,
            Pose2D(distance * math.cos(heading), distance * math.sin(heading), omega * TIMESTEP_S),
        )
        self.time += TIMESTEP_S

        world = compose(START_POSE, self.pose)
        self.link.publish(self.topics.pose, PoseMsg(self.time, self.pose).to_dict())
        for topic, mount in (
            (self.topics.lidar_front, FRONT_LIDAR),
            (self.topics.lidar_back, BACK_LIDAR),
        ):
            self.link.publish(topic, cast_scan(world, mount, self.time).to_dict())


def main() -> None:
    broker = BrokerConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=broker.host)
    parser.add_argument("--port", type=int, default=broker.port)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    sim = MockSim(BrokerConfig(args.host, args.port))
    sim.link.start()
    try:
        deadline = time.monotonic()
        while True:
            sim.step()
            deadline += TIMESTEP_S
            time.sleep(max(0.0, deadline - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        sim.link.stop()


if __name__ == "__main__":
    main()
