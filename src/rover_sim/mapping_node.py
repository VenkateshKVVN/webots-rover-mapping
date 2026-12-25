"""MQTT mapping node: subscribes to pose and scans, publishes pose and local map."""

from __future__ import annotations

import argparse
import logging
import signal
import threading
import time
from pathlib import Path

from rover_sim.config import BrokerConfig, MapConfig, SyncConfig, Topics
from rover_sim.mapper import PoseAssistedMapper
from rover_sim.messages import PoseMsg, ScanMsg
from rover_sim.mqtt_link import MqttLink
from rover_sim.sync import FrameSynchronizer
from rover_sim.viz import save_map

log = logging.getLogger(__name__)


class MappingNode:
    def __init__(
        self,
        broker: BrokerConfig | None = None,
        topics: Topics | None = None,
        map_config: MapConfig | None = None,
        sync_config: SyncConfig | None = None,
    ):
        self.topics = topics or Topics()
        self.sync = FrameSynchronizer(sync_config)
        self.mapper = PoseAssistedMapper(map_config)
        self.link = MqttLink(
            "rover-mapper",
            broker or BrokerConfig(),
            {
                self.topics.pose: lambda raw: self.sync.add_pose(PoseMsg.from_dict(raw)),
                self.topics.lidar_front: lambda raw: self.sync.add_front(ScanMsg.from_dict(raw)),
                self.topics.lidar_back: lambda raw: self.sync.add_back(ScanMsg.from_dict(raw)),
            },
        )

    def step(self, timeout: float = 0.5) -> bool:
        """Process one frame. Returns False when none was ready."""
        frame = self.sync.get(timeout)
        if frame is None:
            return False
        map_pose = self.mapper.update(frame.pose, frame.front, frame.back)
        t = 0.5 * (frame.front.t + frame.back.t)
        pose, local_map = self.mapper.outputs(t, map_pose)
        self.link.publish(self.topics.slam_pose, pose)
        self.link.publish(self.topics.local_map, local_map)
        return True

    def run(self, stop: threading.Event) -> None:
        self.link.start()
        last_report = time.monotonic()
        try:
            while not stop.is_set():
                self.step()
                if time.monotonic() - last_report >= 2.0:
                    last_report = time.monotonic()
                    log.info(
                        "connected=%s frames=%d paired=%d backlog=%d dropped=%d no_pose=%d bad=%d",
                        self.link.connected,
                        self.mapper.frames,
                        self.sync.paired,
                        self.sync.backlog,
                        self.sync.dropped,
                        self.sync.unmatched_pose,
                        self.link.bad_messages,
                    )
        finally:
            self.link.stop()


def main() -> None:
    broker = BrokerConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=broker.host)
    parser.add_argument("--port", type=int, default=broker.port)
    parser.add_argument("--output", type=Path, default=Path("map.png"), help="map saved on exit")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    node = MappingNode(BrokerConfig(args.host, args.port))
    node.run(stop)
    save_map(node.mapper.grid, args.output)
    log.info("saved %s after %d frames", args.output, node.mapper.frames)


if __name__ == "__main__":
    main()
