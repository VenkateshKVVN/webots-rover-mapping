import gzip
import json

import numpy as np
import pytest

from rover_sim.config import FRONT_LIDAR
from rover_sim.geometry import Pose2D
from rover_sim.lab import BEAMS, START_POSE, cast_scan
from rover_sim.messages import PoseMsg
from rover_sim.record import frame_to_dict
from rover_sim.replay import load
from rover_sim.sync import Frame


def test_recorded_frame_survives_the_round_trip(tmp_path):
    scan = cast_scan(START_POSE, FRONT_LIDAR, 1.5)
    frame = Frame(PoseMsg(1.5, Pose2D(0.1234567, -2.0, 0.3)), scan, scan)
    path = tmp_path / "run.jsonl.gz"
    with gzip.open(path, "wt", encoding="utf-8") as file:
        file.write(json.dumps(frame_to_dict(frame, beam_step=4)) + "\n")

    (loaded,) = load(path)

    assert loaded.pose.pose == pytest.approx(frame.pose.pose, abs=1e-6)
    assert loaded.front.ranges.size == BEAMS / 4
    angles, ranges = scan.beams(0.0, 20.0)
    loaded_angles, loaded_ranges = loaded.front.beams(0.0, 20.0)
    assert loaded_angles == pytest.approx(angles[::4])
    assert np.abs(loaded_ranges - ranges[::4]).max() <= 0.0005 + 1e-9
