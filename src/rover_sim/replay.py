"""Rebuild the map from a recorded Webots run and measure it against the true walls."""

from __future__ import annotations

import argparse
import gzip
import json
import math
import time
from collections.abc import Iterator
from pathlib import Path

import numpy as np

from rover_sim.config import FRONT_LIDAR, LidarMount, MapConfig
from rover_sim.geometry import sensor_pose
from rover_sim.lab import OUTER_WALLS, distance_to_surface
from rover_sim.mapper import PoseAssistedMapper
from rover_sim.messages import PoseMsg, ScanMsg
from rover_sim.viz import save_map


def load(path: Path) -> Iterator[tuple[PoseMsg, ScanMsg]]:
    """Yield (pose, front scan) from a gzipped JSON Lines recording."""
    with gzip.open(path, "rt", encoding="utf-8") as lines:
        for line in lines:
            raw = json.loads(line)
            yield PoseMsg.from_dict(raw["pose"]), ScanMsg.from_dict(raw["front"])


def wall_error(
    frames: list[tuple[PoseMsg, ScanMsg]], mount: LidarMount = FRONT_LIDAR
) -> np.ndarray:
    """Distance from every projected beam end point to the nearest outer wall (m)."""
    cfg = MapConfig()
    points = []
    for pose, scan in frames:
        origin = sensor_pose(pose.pose, mount)
        angles, ranges = scan.beams(cfg.range_min_m, cfg.range_max_m)
        heading = origin.yaw + angles
        points.append(
            np.column_stack(
                [origin.x + ranges * np.cos(heading), origin.y + ranges * np.sin(heading)]
            )
        )
    return distance_to_surface(np.vstack(points), OUTER_WALLS)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--output", type=Path, default=Path("map.png"))
    args = parser.parse_args()

    frames = list(load(args.recording))
    mapper = PoseAssistedMapper()
    durations = []
    for pose, scan in frames:
        start = time.perf_counter()
        map_pose = mapper.update(pose, front=scan)
        mapper.outputs(scan.t, map_pose)
        durations.append(1e3 * (time.perf_counter() - start))
    save_map(mapper.grid, args.output)

    error = 100 * wall_error(frames)
    path = [pose.pose for pose, _ in frames]
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:], strict=False))
    print(f"frames           {len(frames)}, {length:.1f} m driven")
    print(f"wall error       median {np.median(error):.1f} cm")
    print(f"beams on a wall  {100 * np.mean(error < 10):.1f} % within 10 cm")
    print(f"time per frame   median {np.median(durations):.1f} ms, max {max(durations):.1f} ms")
    print(f"map              {args.output}")


if __name__ == "__main__":
    main()
