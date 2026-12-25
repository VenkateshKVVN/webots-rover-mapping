"""Runs the Webots controller against a minimal stand-in for the Webots API."""

import importlib.util
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

CONTROLLER = Path(__file__).parents[1] / "webots/controllers/rover_controller/rover_controller.py"


class FakeMotor:
    velocity = None

    def setPosition(self, position):
        assert position == math.inf

    def setVelocity(self, velocity):
        self.velocity = velocity


class FakeLidar:
    def enable(self, step):
        pass

    def getFov(self):
        return 4.0

    def getRangeImage(self):
        return [1.0, 2.0, math.inf, 0.0, 5.0]


class FakeKeyboard:
    UP, DOWN, LEFT, RIGHT = 315, 317, 314, 316

    def __init__(self):
        self.keys = []

    def enable(self, step):
        pass

    def getKey(self):
        return self.keys.pop(0) if self.keys else -1


class FakeSupervisor:
    def __init__(self):
        self.devices = {
            "left motor": FakeMotor(),
            "right motor": FakeMotor(),
            "lidar front": FakeLidar(),
            "lidar back": FakeLidar(),
        }
        self.keyboard = FakeKeyboard()
        self.position = [1.0, 2.0, 0.0]
        self.steps = 1

    def getBasicTimeStep(self):
        return 64.0

    def getSelf(self):
        return self

    def getDevice(self, name):
        return self.devices[name]

    def getKeyboard(self):
        return self.keyboard

    def getPosition(self):
        return self.position

    def getOrientation(self):
        return [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]  # facing +y

    def getTime(self):
        return 0.064

    def step(self, _ms):
        self.steps -= 1
        return 0 if self.steps >= 0 else -1


class FakeLink:
    def __init__(self, _name, _broker, handlers):
        self.handlers = handlers
        self.sent = []

    def start(self):
        pass

    def stop(self):
        pass

    def publish(self, topic, message):
        self.sent.append((topic, message))


@pytest.fixture
def rover(monkeypatch):
    webots = types.SimpleNamespace(Supervisor=FakeSupervisor, Keyboard=FakeKeyboard)
    monkeypatch.setitem(sys.modules, "controller", webots)
    spec = importlib.util.spec_from_file_location("rover_controller", CONTROLLER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "MqttLink", FakeLink)
    return module.RoverController()


def track_velocities(rover):
    return [motor.velocity for motor in rover.motors]


def test_publishes_pose_and_scans_each_step(rover):
    rover.run()
    (_, pose), (_, front), (_, back) = rover.link.sent
    assert [topic for topic, _ in rover.link.sent] == [
        "nav/sim/pose",
        "nav/sim/lidar/front",
        "nav/sim/lidar/back",
    ]
    assert (pose["x"], pose["y"], pose["yaw"]) == pytest.approx((0.0, 0.0, 0.0))
    cleaned = [1.0, 2.0, 15.0, 0.05, 5.0]
    np.testing.assert_allclose(front["ranges_m"], cleaned[::-1])
    np.testing.assert_allclose(back["ranges_m"], cleaned)


def test_remote_command_is_sent_as_belt_speed(rover):
    rover.link.handlers["nav/cmd/vel"]({"v_m_s": 0.2, "omega_rad_s": 0.0})
    rover.run()
    assert track_velocities(rover) == pytest.approx([0.2, 0.2])


def test_expired_remote_command_stops_the_rover(rover):
    rover.link.handlers["nav/cmd/vel"]({"v_m_s": 0.2, "omega_rad_s": 0.0})
    rover.remote_time -= 1.0
    rover.run()
    assert track_velocities(rover) == [0.0, 0.0]


def test_turning_compensates_for_track_slip(rover):
    rover.link.handlers["nav/cmd/vel"]({"v_m_s": 0.0, "omega_rad_s": 0.5})
    rover.run()
    left, right = track_velocities(rover)
    assert left == -right
    assert right * 0.736 / (0.664 / 2) == pytest.approx(0.5)


def test_keyboard_drives_and_is_limited(rover):
    rover.robot.keyboard.keys = [FakeKeyboard.UP] * 5
    rover.run()
    assert track_velocities(rover) == pytest.approx([0.87, 0.87])
