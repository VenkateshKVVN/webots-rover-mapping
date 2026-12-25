import json
import math

import numpy as np
import pytest

from rover_sim.geometry import Pose2D
from rover_sim.messages import MessageError, PoseMsg, ScanMsg, decode, encode, parse_cmd_vel


def test_pose_round_trip():
    msg = PoseMsg(1.5, Pose2D(1.0, -2.0, 0.3))
    restored = PoseMsg.from_dict(decode(encode(msg.to_dict())))
    assert restored.t == 1.5
    assert restored.pose == pytest.approx(msg.pose)


def test_scan_round_trip():
    msg = ScanMsg(2.0, -1.0, 0.5, np.array([1.0, 2.0, 3.0]))
    raw = decode(encode(msg.to_dict()))
    assert raw["angle_max_rad"] == 0.0
    np.testing.assert_array_equal(ScanMsg.from_dict(raw).ranges, msg.ranges)


def test_beams_filters_range_before_decimating():
    scan = ScanMsg(0.0, 0.0, 0.1, np.array([0.01, 1.0, math.nan, 2.0, 99.0, 3.0]))
    angles, ranges = scan.beams(0.15, 12.0, step=2)
    np.testing.assert_allclose(angles, [0.1, 0.5])
    np.testing.assert_allclose(ranges, [1.0, 3.0])


@pytest.mark.parametrize("payload", [b"", b"not json", b"\xff\xfe"])
def test_decode_rejects_garbage(payload):
    with pytest.raises(MessageError):
        decode(payload)


@pytest.mark.parametrize(
    "raw",
    [
        {},
        None,
        [],
        {"t_mono": 1, "x": "a", "y": 0, "yaw": 0},
        json.loads('{"t_mono": 1, "x": NaN, "y": 0, "yaw": 0}'),
    ],
)
def test_invalid_pose(raw):
    with pytest.raises(MessageError):
        PoseMsg.from_dict(raw)


@pytest.mark.parametrize("ranges", [[], [[1.0]], ["x"], 3.0])
def test_invalid_scan(ranges):
    raw = {"t_mono": 0, "angle_min_rad": 0, "angle_increment_rad": 0.1, "ranges_m": ranges}
    with pytest.raises(MessageError):
        ScanMsg.from_dict(raw)


def test_cmd_vel_formats():
    assert parse_cmd_vel({"v_m_s": 0.2, "omega_rad_s": -0.1}) == (0.2, -0.1)
    assert parse_cmd_vel({"linear": {"x": 0.2}, "angular": {"z": -0.1}}) == (0.2, -0.1)
    for bad in ({}, {"v_m_s": 1}, {"linear": 3}, None, {"v_m_s": math.inf, "omega_rad_s": 0}):
        with pytest.raises(MessageError):
            parse_cmd_vel(bad)
