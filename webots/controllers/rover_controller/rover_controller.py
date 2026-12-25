"""Webots controller: streams pose and LiDAR data over MQTT and drives the tracks.

Needs the rover_sim package in the Python interpreter that Webots uses.
Drive with W/A/S/D or the arrow keys (Space stops), or publish to nav/cmd/vel.
"""

import logging
import math
import sys

import numpy as np
from controller import Keyboard, Supervisor

from rover_sim.config import EFFECTIVE_TRACK_WIDTH_M, BrokerConfig, Topics
from rover_sim.geometry import (
    Pose2D,
    clamp,
    relative_pose,
    track_speeds,
    yaw_from_rotation_matrix,
)
from rover_sim.messages import PoseMsg, ScanMsg, parse_cmd_vel
from rover_sim.mqtt_link import MqttLink

RANGE_MIN_M, RANGE_MAX_M = 0.05, 15.0

V_MAX, OMEGA_MAX = 0.87, math.radians(48.0)
V_STEP, OMEGA_STEP = 0.43, math.radians(48.0)
KEY_DECAY = 0.45
COMMAND_TIMEOUT_S = 0.2  # simulation time

FORWARD = (ord("W"), Keyboard.UP)
BACKWARD = (ord("S"), Keyboard.DOWN)
LEFT = (ord("A"), Keyboard.LEFT)
RIGHT = (ord("D"), Keyboard.RIGHT)


class RoverController:
    def __init__(self):
        self.robot = Supervisor()
        self.step_ms = int(self.robot.getBasicTimeStep())
        self.node = self.robot.getSelf()
        self.topics = Topics()

        # Track motors are LinearMotors: velocities are belt speeds in m/s.
        self.motors = [self.robot.getDevice(name) for name in ("left motor", "right motor")]
        for motor in self.motors:
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)

        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.step_ms)
        self.lidars = [self.robot.getDevice(name) for name in ("lidar front", "lidar back")]
        for lidar in self.lidars:
            lidar.enable(self.step_ms)

        self.origin = None
        self.key_command = (0.0, 0.0)
        self.remote_command = (0.0, 0.0)
        self.remote_time = -math.inf
        self.link = MqttLink("rover-webots", BrokerConfig(), {self.topics.cmd_vel: self.on_command})

    def on_command(self, raw):
        self.remote_command = parse_cmd_vel(raw)
        self.remote_time = self.robot.getTime()

    def local_pose(self):
        position = self.node.getPosition()
        yaw = yaw_from_rotation_matrix(self.node.getOrientation())
        world = Pose2D(position[0], position[1], yaw)
        if self.origin is None:
            self.origin = world
        return relative_pose(self.origin, world)

    def scan(self, lidar, t, reverse):
        ranges = np.nan_to_num(np.array(lidar.getRangeImage()), nan=RANGE_MAX_M, posinf=RANGE_MAX_M)
        ranges = np.clip(ranges, RANGE_MIN_M, RANGE_MAX_M)
        fov = lidar.getFov()
        return ScanMsg(t, -0.5 * fov, fov / (ranges.size - 1), ranges[::-1] if reverse else ranges)

    def publish(self, t):
        self.link.publish(self.topics.pose, PoseMsg(t, self.local_pose()).to_dict())
        # Webots orders beams clockwise. The rear sensor is mounted upside down
        # (rotated about its y axis), so its order is already counter-clockwise.
        front, back = self.lidars
        self.link.publish(self.topics.lidar_front, self.scan(front, t, reverse=True).to_dict())
        self.link.publish(self.topics.lidar_back, self.scan(back, t, reverse=False).to_dict())

    def read_keyboard(self):
        v, omega = self.key_command
        pressed = False
        while (key := self.keyboard.getKey()) != -1:
            pressed = True
            if key == ord(" "):
                v = omega = 0.0
            elif key in FORWARD:
                v += V_STEP
            elif key in BACKWARD:
                v -= V_STEP
            elif key in LEFT:
                omega += OMEGA_STEP
            elif key in RIGHT:
                omega -= OMEGA_STEP
        if not pressed:
            v, omega = v * KEY_DECAY, omega * KEY_DECAY
        self.key_command = clamp(v, -V_MAX, V_MAX), clamp(omega, -OMEGA_MAX, OMEGA_MAX)
        return self.key_command

    def command(self):
        """Remote commands win while fresh; otherwise the keyboard drives."""
        if self.robot.getTime() - self.remote_time > COMMAND_TIMEOUT_S:
            return self.read_keyboard()
        v, omega = self.remote_command
        return clamp(v, -V_MAX, V_MAX), clamp(omega, -OMEGA_MAX, OMEGA_MAX)

    def run(self):
        self.link.start()
        try:
            while self.robot.step(self.step_ms) != -1:
                self.publish(self.robot.getTime())
                speeds = track_speeds(*self.command(), EFFECTIVE_TRACK_WIDTH_M)
                for motor, speed in zip(self.motors, speeds):
                    motor.setVelocity(speed)
        finally:
            self.link.stop()


if __name__ == "__main__":
    # Webots shows stderr in red, so log to stdout.
    logging.basicConfig(level=logging.INFO, stream=sys.stdout, format="%(levelname)s %(message)s")
    RoverController().run()
