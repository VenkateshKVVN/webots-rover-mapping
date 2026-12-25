import math

import numpy as np

from rover_sim.config import BrokerConfig
from rover_sim.geometry import Pose2D
from rover_sim.lab import BOXES, START_POSE, distance_to_surface
from rover_sim.tour import ROUTE, Tour, steer


def test_drives_straight_at_a_target_ahead():
    assert steer(Pose2D(0.0, 0.0, 0.0), (3.0, 0.0)) == (0.6, 0.0)


def test_turns_on_the_spot_towards_a_target_to_the_side():
    v, omega = steer(Pose2D(0.0, 0.0, 0.0), (0.0, 3.0))
    assert v == 0.0
    assert omega > 0.0


def test_turns_the_short_way_round():
    _, omega = steer(Pose2D(0.0, 0.0, math.radians(170)), (-3.0, -1.0))
    assert omega > 0.0


def test_route_keeps_clear_of_the_walls():
    corners = [START_POSE[:2], *ROUTE]
    points = np.vstack([np.linspace(a, b, 50) for a, b in zip(corners, corners[1:], strict=False)])
    half_diagonal = math.hypot(0.35, 0.4)
    assert distance_to_surface(points, BOXES).min() > half_diagonal


def test_steering_stays_within_limits():
    for yaw in np.linspace(-math.pi, math.pi, 25):
        v, omega = steer(Pose2D(0.0, 0.0, yaw), (0.5, 0.5))
        assert 0.0 <= v <= 0.6
        assert abs(omega) <= 0.8


def test_gives_up_early_when_the_simulator_is_silent():
    # Nothing listens on port 9, so no pose can arrive.
    assert not Tour(BrokerConfig("127.0.0.1", 9)).run(timeout=60.0, start_timeout=0.1)
