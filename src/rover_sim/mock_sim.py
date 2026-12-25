"""Stand-in for Webots: publishes ray-cast sensor data so the stack runs without it.

It follows a fixed route and ignores velocity commands. There is no physics.
"""

from __future__ import annotations

import argparse
import logging
import time

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, TIMESTEP_S, BrokerConfig, Topics
from rover_sim.lab import cast_scan, demo_pose
from rover_sim.messages import PoseMsg
from rover_sim.mqtt_link import MqttLink


def publish_frame(link: MqttLink, topics: Topics, t: float) -> None:
    pose = demo_pose(t)
    link.publish(topics.pose, PoseMsg(t, pose).to_dict())
    link.publish(topics.lidar_front, cast_scan(pose, FRONT_LIDAR, t).to_dict())
    link.publish(topics.lidar_back, cast_scan(pose, BACK_LIDAR, t).to_dict())


def main() -> None:
    broker = BrokerConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=broker.host)
    parser.add_argument("--port", type=int, default=broker.port)
    parser.add_argument("--duration", type=float, default=90.0, help="seconds")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    link = MqttLink("rover-mock-sim", BrokerConfig(args.host, args.port))
    link.start()
    try:
        start = time.monotonic()
        for step in range(int(args.duration / TIMESTEP_S)):
            publish_frame(link, Topics(), step * TIMESTEP_S)
            time.sleep(max(0.0, start + (step + 1) * TIMESTEP_S - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()


if __name__ == "__main__":
    main()
