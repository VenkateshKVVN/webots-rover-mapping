"""Closes the loop over a real MQTT broker: mock simulator, tour, mapper."""

import asyncio
import math
import socket
import threading
import time

import amqtt.broker
import pytest

from rover_sim.config import BrokerConfig
from rover_sim.geometry import compose
from rover_sim.lab import START_POSE
from rover_sim.mapping_node import MappingNode
from rover_sim.mock_sim import MockSim
from rover_sim.mqtt_link import MqttLink
from rover_sim.tour import ARRIVAL_RADIUS_M, Tour


@pytest.fixture
def broker():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    config = {
        "listeners": {"default": {"type": "tcp", "bind": f"127.0.0.1:{port}"}},
        "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}},
    }
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, daemon=True)
    thread.start()

    async def start():
        instance = amqtt.broker.Broker(config)
        await instance.start()
        return instance

    instance = asyncio.run_coroutine_threadsafe(start(), loop).result(10)
    yield BrokerConfig("127.0.0.1", port)
    asyncio.run_coroutine_threadsafe(instance.shutdown(), loop).result(10)
    loop.call_soon_threadsafe(loop.stop)
    thread.join(5)


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


def test_rover_drives_to_its_waypoint_while_mapping(broker):
    waypoint = (0.8, 1.1)
    sim, tour, node = MockSim(broker), Tour(broker, [waypoint]), MappingNode(broker)
    maps, poses = [], []
    observer = MqttLink(
        "observer",
        broker,
        {node.topics.local_map: maps.append, node.topics.slam_pose: poses.append},
    )
    links = [node.link, observer, tour.link, sim.link]
    for link in links:
        link.start()
    try:
        wait_for(lambda: all(link.connected for link in links))
        time.sleep(0.3)  # let the subscriptions settle
        for _ in range(200):
            sim.step()
            assert node.step(timeout=2.0)
            time.sleep(0.005)  # let the velocity command come back
            if tour.done.is_set():
                break
        wait_for(lambda: len(maps) == len(poses) == node.mapper.frames)
    finally:
        for link in links:
            link.stop()

    assert tour.done.is_set()
    assert math.dist(compose(START_POSE, sim.pose)[:2], waypoint) < ARRIVAL_RADIUS_M + 0.05
    assert node.sync.dropped == 0
    assert (poses[0]["x_m"], poses[0]["y_m"]) == pytest.approx((10.0, 10.0))
    assert poses[-1]["x_m"] == pytest.approx(10.0 + sim.pose.x)
    assert len(maps[-1]["data"]) == 400
    assert any(maps[-1]["data"])


def test_malformed_messages_are_ignored(broker):
    node, sender = MappingNode(broker), MqttLink("sender", broker)
    node.link.start()
    sender.start()
    try:
        wait_for(lambda: node.link.connected and sender.connected)
        time.sleep(0.3)
        sender.publish(node.topics.pose, {"x": 1.0})
        wait_for(lambda: node.link.bad_messages == 1)
        sender.publish(node.topics.pose, {"t_mono": 0.0, "x": 0.0, "y": 0.0, "yaw": 0.0})
        time.sleep(0.1)
        assert node.link.connected
        assert node.link.bad_messages == 1
    finally:
        node.link.stop()
        sender.stop()
