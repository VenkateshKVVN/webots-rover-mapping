"""Records synchronized frames from MQTT to a gzipped JSON Lines file for rover-replay."""

from __future__ import annotations

import argparse
import gzip
import json
import logging
from pathlib import Path

from rover_sim.config import BrokerConfig, SyncConfig
from rover_sim.mapping_node import handle_stop_signals, sensor_link
from rover_sim.messages import ScanMsg
from rover_sim.sync import Frame, FrameSynchronizer

log = logging.getLogger(__name__)


def frame_to_dict(frame: Frame, beam_step: int = 1) -> dict:
    """Compact form of a frame: ranges in mm resolution, every ``beam_step``-th beam."""

    def compact(scan: ScanMsg) -> dict:
        ranges = scan.ranges[::beam_step].round(3)
        return ScanMsg(scan.t, scan.angle_min, scan.angle_increment * beam_step, ranges).to_dict()

    return {
        "pose": {key: round(value, 6) for key, value in frame.pose.to_dict().items()},
        "front": compact(frame.front),
        "back": compact(frame.back),
    }


def main() -> None:
    broker = BrokerConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--host", default=broker.host)
    parser.add_argument("--port", type=int, default=broker.port)
    parser.add_argument("--every", type=int, default=1, help="keep every n-th frame")
    parser.add_argument("--beam-step", type=int, default=1, help="keep every n-th beam")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    stop = handle_stop_signals()
    sync = FrameSynchronizer(SyncConfig())
    link = sensor_link("rover-record", BrokerConfig(args.host, args.port), sync)
    link.start()
    received = saved = 0
    try:
        with gzip.open(args.output, "wt", encoding="utf-8") as file:
            while not stop.is_set():
                frame = sync.get(timeout=0.5)
                if frame is None:
                    continue
                if received % args.every == 0:
                    record = frame_to_dict(frame, args.beam_step)
                    file.write(json.dumps(record, separators=(",", ":")) + "\n")
                    saved += 1
                received += 1
    finally:
        link.stop()
    log.info("saved %d of %d frames to %s", saved, received, args.output)


if __name__ == "__main__":
    main()
