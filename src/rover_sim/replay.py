"""Rebuilds the map from a recording and measures it against the real lab walls."""

from __future__ import annotations

import argparse
import gzip
import json
import math
import time
from collections.abc import Iterator
from pathlib import Path

import numpy as np

from rover_sim.config import BACK_LIDAR, FRONT_LIDAR, LidarMount, MapConfig
from rover_sim.geometry import compose, sensor_pose
from rover_sim.lab import START_POSE, distance_to_surface, score_map
from rover_sim.mapper import PoseAssistedMapper
from rover_sim.messages import PoseMsg, ScanMsg
from rover_sim.sync import Frame
from rover_sim.viz import save_map


def load(path: Path) -> Iterator[Frame]:
    with gzip.open(path, "rt", encoding="utf-8") as lines:
        for line in lines:
            raw = json.loads(line)
            yield Frame(
                PoseMsg.from_dict(raw["pose"]),
                ScanMsg.from_dict(raw["front"]),
                ScanMsg.from_dict(raw["back"]),
            )


def beam_error(scans: list[tuple[PoseMsg, ScanMsg]], mount: LidarMount) -> np.ndarray:
    """Distance from every beam end point to the nearest real wall, in metres."""
    cfg = MapConfig()
    points = []
    for pose, scan in scans:
        origin = sensor_pose(compose(START_POSE, pose.pose), mount)
        angles, ranges = scan.beams(cfg.range_min_m, cfg.range_max_m)
        heading = origin.yaw + angles
        points.append(
            np.column_stack(
                [origin.x + ranges * np.cos(heading), origin.y + ranges * np.sin(heading)]
            )
        )
    return distance_to_surface(np.vstack(points))


def build_map(frames: list[Frame], beam_step: int = 1) -> PoseAssistedMapper:
    mapper = PoseAssistedMapper(MapConfig(beam_step=beam_step))
    for frame in frames:
        mapper.update(*frame)
    return mapper


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--output", type=Path, default=Path("map.png"))
    parser.add_argument("--walls", action="store_true", help="outline the real walls in red")
    parser.add_argument("--beam-step", type=int, default=1, help="use every n-th recorded beam")
    args = parser.parse_args()

    frames = list(load(args.recording))
    start = time.perf_counter()
    mapper = build_map(frames, args.beam_step)
    per_frame = 1e3 * (time.perf_counter() - start) / len(frames)
    save_map(mapper.grid, args.output, walls=args.walls)

    track = [frame.pose.pose for frame in frames]
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(track, track[1:], strict=False))
    print(f"{len(frames)} frames, {length:.0f} m driven, {per_frame:.1f} ms per frame")
    for name, mount in (("front", FRONT_LIDAR), ("back", BACK_LIDAR)):
        error = 100 * beam_error([(f.pose, getattr(f, name)) for f in frames], mount)
        median, p95 = np.percentile(error, [50, 95])
        print(f"{name} LiDAR error median {median:.2f} cm, p95 {p95:.2f} cm")
    print(score_map(mapper.grid))
    print(f"saved {args.output}")


if __name__ == "__main__":
    main()
