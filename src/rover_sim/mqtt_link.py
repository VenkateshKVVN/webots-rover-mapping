"""Thin wrapper around paho-mqtt with JSON payloads and automatic reconnects."""

from __future__ import annotations

import logging
import uuid
from collections.abc import Callable
from typing import Any

import paho.mqtt.client as mqtt

from rover_sim.config import BrokerConfig
from rover_sim.messages import MessageError, decode, encode

log = logging.getLogger(__name__)

Handler = Callable[[Any], None]


class MqttLink:
    """Publishes and subscribes without ever blocking the caller.

    QoS 0 is used throughout: a late scan is worthless, so it is better lost
    than queued.
    """

    def __init__(self, name: str, broker: BrokerConfig, handlers: dict[str, Handler] | None = None):
        self._broker = broker
        self._handlers = handlers or {}
        self.bad_messages = 0
        self._client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2, client_id=f"{name}-{uuid.uuid4().hex[:8]}"
        )
        self._client.reconnect_delay_set(min_delay=1, max_delay=10)
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message = self._on_message

    @property
    def connected(self) -> bool:
        return self._client.is_connected()

    def start(self) -> None:
        """Connect in the background; paho retries until the broker is reachable."""
        self._client.connect_async(self._broker.host, self._broker.port, self._broker.keepalive_s)
        self._client.loop_start()

    def stop(self) -> None:
        self._client.disconnect()
        self._client.loop_stop()

    def publish(self, topic: str, message: dict[str, Any]) -> bool:
        """Send a message. Returns False, without queueing, while disconnected."""
        if not self.connected:
            return False
        return self._client.publish(topic, encode(message), qos=0).rc == mqtt.MQTT_ERR_SUCCESS

    def _on_connect(self, client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            log.error("broker refused the connection: %s", reason_code)
            return
        log.info("connected to %s:%d", self._broker.host, self._broker.port)
        for topic in self._handlers:
            client.subscribe(topic, qos=0)

    def _on_disconnect(self, _client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            log.warning("connection lost (%s), reconnecting", reason_code)

    def _on_message(self, _client, _userdata, message) -> None:
        try:
            self._handlers[message.topic](decode(message.payload))
        except MessageError as exc:
            self.bad_messages += 1
            log.warning("ignored message on %s: %s", message.topic, exc)
