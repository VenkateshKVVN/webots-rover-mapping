"""Runs the mapping node against a real in-process MQTT broker."""

import asyncio
import socket
import threading
import time

import pytest

from rover_sim.config import TIMESTEP_S, BrokerConfig, Topics
from rover_sim.mapping_node import MappingNode
from rover_sim.mock_sim import publish_frame
from rover_sim.mqtt_link import MqttLink

amqtt_broker = pytest.importorskip("amqtt.broker")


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
        instance = amqtt_broker.Broker(config)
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
        time.sleep(0.01)


def test_sensor_frames_become_local_maps(broker):
    topics = Topics()
    maps, poses = [], []
    node = MappingNode(broker)
    client = MqttLink(
        "test", broker, {topics.local_map: maps.append, topics.slam_pose: poses.append}
    )
    node.link.start()
    client.start()
    try:
        wait_for(lambda: node.link.connected and client.connected)
        time.sleep(0.3)  # let the subscriptions settle

        client._client.publish(topics.pose, b"not json")
        frames = 20
        for i in range(frames):
            publish_frame(client, topics, i * TIMESTEP_S)
        wait_for(lambda: node.sync.paired == frames)
        while node.step(timeout=0.1):
            pass
        wait_for(lambda: len(maps) == frames and len(poses) == frames)
    finally:
        client.stop()
        node.link.stop()

    assert node.mapper.frames == frames
    assert node.link.bad_messages == 1
    assert node.sync.dropped == 0
    assert poses[0] == pytest.approx(
        {"t_mono": 0.0, "x_m": 10.0, "y_m": 10.0, "yaw_rad": poses[0]["yaw_rad"]}
    )
    assert len(maps[-1]["data"]) == 400
