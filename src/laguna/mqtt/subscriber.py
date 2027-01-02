"""MQTT client that buffers incoming messages by topic."""

from __future__ import annotations

import json
import logging
import queue
import time
import uuid
from collections import deque
from typing import TYPE_CHECKING, Any, Dict, List, Optional

if TYPE_CHECKING:
    from ..config import Config
    from ..timing.clock import ExperimentClock
    from ..timing.event_log import EventLog

logger = logging.getLogger(__name__)


class MqttSubscriber:
    """Background MQTT client with one message buffer for each topic.

    Messages arrive on a network thread and wait in an unbounded queue until
    `drain()` or `get_latest()` takes them. Payloads are decoded from JSON, or
    kept as text if they are not valid JSON.

    After an unexpected disconnect the client reconnects and subscribes again.
    Each instance adds a random suffix to its client ID, because a broker drops
    the older of two clients that share one.

    The safety verbs do nothing and keep the buffered messages.

    Attributes:
        subsystem_name: `"mqtt"`, the attribute name on `FlumeLab`.
    """

    subsystem_name = "mqtt"

    def __init__(
        self,
        config: Dict[str, Any],
        event_log: Optional["EventLog"] = None,
        clock: Optional["ExperimentClock"] = None,
    ):
        """Configure the client without connecting.

        Args:
            config: The `mqtt` config section. Reads `broker_host`, `broker_port`,
                `client_id`, `keepalive` (s), `topics` (to subscribe at connect) and
                `qos`.
            event_log: Log meant to receive a row for each message.
            clock: Unused.
        """
        self._host = config.get("broker_host", "red.lab")
        self._port = int(config.get("broker_port", 1883))
        # Suffixed with a per-instance UUID so two subsystems built from the
        # same config dict (e.g. od2000 + wtt12l in example_07, both reading
        # "mqtt" config) never collide on client ID — a broker disconnects
        # the older client whenever a new connection reuses its ID, which
        # sends both instances into an endless reconnect fight. Observed on
        # hardware as rc=7 (MQTT_ERR_CONN_LOST) alternating between the two
        # topics; see
        # archive/docs-pre-rework:docs/MQTT_AL1342_SETUP.md.
        base_client_id = config.get("client_id", "laguna")
        self._client_id = f"{base_client_id}-{uuid.uuid4().hex[:8]}"
        self._keepalive = int(config.get("keepalive", 60))
        self._initial_topics: List[str] = list(config.get("topics", []))
        self._qos = int(config.get("qos", 0))
        self._event_log = event_log

        self._client = None
        self._is_connected = False
        # Per-topic inbound queue (filled in paho thread, drained by caller)
        self._queues: Dict[str, queue.Queue] = {}
        self._topics: List[str] = []
        # Most recent message seen per topic via get_latest() — see that
        # method's docstring for why this exists separately from the queue.
        self._last_seen: Dict[str, Dict[str, Any]] = {}

        for topic in self._initial_topics:
            self._queues[topic] = queue.Queue()
            self._topics.append(topic)

    @classmethod
    def from_config(cls, config: "Config") -> "MqttSubscriber":
        """Build a client from the lab config.

        Args:
            config: Lab config with an `mqtt` section.

        Returns:
            An unconnected client.
        """
        return cls(config.get("mqtt"))

    # ------------------------------------------------------------------
    # Subsystem lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Start connecting to the broker in the background.

        Returns before the handshake finishes. Call `wait_until_connected()` before
        publishing.

        Returns:
            True if the attempt started. False if paho-mqtt is missing or the broker
            cannot be reached; the reason is logged.
        """
        try:
            import paho.mqtt.client as mqtt  # type: ignore[import]
        except ImportError:
            logger.error("paho-mqtt is not installed; run: pip install paho-mqtt>=1.6")
            return False

        client = mqtt.Client(client_id=self._client_id)
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        client.reconnect_delay_set(min_delay=1, max_delay=30)

        try:
            client.connect(self._host, self._port, keepalive=self._keepalive)
        except Exception as e:
            logger.error("Failed to connect to MQTT broker at %s:%d: %s", self._host, self._port, e)
            return False

        self._client = client
        client.loop_start()
        logger.info("MQTT subscriber connecting to %s:%d", self._host, self._port)
        return True

    def wait_until_connected(self, timeout: float = 5.0, poll_interval: float = 0.05) -> bool:
        """Block until the broker accepts the connection.

        Args:
            timeout: Longest wait in seconds.
            poll_interval: Seconds between checks.

        Returns:
            True if connected.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._is_connected:
                return True
            time.sleep(poll_interval)
        return self._is_connected

    def disconnect(self) -> None:
        """Stop the network thread and disconnect. Buffered messages are kept.

        Safe to call when already disconnected.
        """
        client = self._client
        self._client = None
        self._is_connected = False
        if client is not None:
            try:
                client.loop_stop()
                client.disconnect()
            except Exception:
                pass
        logger.info("MQTT subscriber disconnected")

    def get_status(self) -> Dict[str, Any]:
        """Report connection and buffer state.

        Returns:
            Dict with `is_connected`, `broker` (`host:port`), `subscribed_topics` and
            `queue_depths` (messages waiting, by topic).
        """
        return {
            "is_connected": self._is_connected,
            "broker": f"{self._host}:{self._port}",
            "subscribed_topics": list(self._topics),
            "queue_depths": {t: self._queues[t].qsize() for t in self._topics},
        }

    # ------------------------------------------------------------------
    # Safety verbs (see laguna.safety)
    # ------------------------------------------------------------------
    # The subscriber only listens: it drives nothing and starts nothing, and
    # buffered messages are data worth keeping through a halt, so there is
    # nothing to quiesce or discard. The verbs exist so that adding one bare
    # with lab.add() doesn't log a false "NOT quiesced" on every halt.

    def pause(self) -> Optional[str]:
        """Do nothing; the client only listens.

        Returns:
            None.
        """
        return None

    def resume(self) -> Optional[str]:
        """Do nothing; the client only listens.

        Returns:
            None.
        """
        return None

    def stop(self) -> Optional[str]:
        """Do nothing; the client only listens.

        Returns:
            None.
        """
        return None

    def estop(self) -> Optional[str]:
        """Do nothing; the client only listens.

        Returns:
            None.
        """
        return None

    # ------------------------------------------------------------------
    # Topic management and message access
    # ------------------------------------------------------------------

    def subscribe(self, topic: str) -> None:
        """Subscribe to a topic and start buffering it.

        Can be called before connecting; the subscription is then sent once the
        broker accepts the connection.

        Args:
            topic: Exact topic name. Wildcards do not work, because messages are
                buffered under the topic they arrive on.
        """
        if topic not in self._queues:
            self._queues[topic] = queue.Queue()
            self._topics.append(topic)
        if self._is_connected and self._client is not None:
            self._client.subscribe(topic, qos=self._qos)
            logger.info("MQTT subscribed to %s", topic)

    def publish(self, topic: str, payload: Any, qos: Optional[int] = None) -> None:
        """Publish a message without waiting for delivery.

        Args:
            topic: Topic to publish on.
            payload: Text or bytes to send as they are. Anything else is encoded as
                JSON.
            qos: MQTT quality of service, 0 to 2. Defaults to the configured value.

        Raises:
            RuntimeError: If not connected.
        """
        if self._client is None or not self._is_connected:
            raise RuntimeError("MqttSubscriber is not connected")
        body = payload if isinstance(payload, (str, bytes)) else json.dumps(payload)
        self._client.publish(topic, body, qos=self._qos if qos is None else qos)

    def get_latest(self, topic: str) -> Optional[Dict[str, Any]]:
        """Return the newest message on a topic.

        Older buffered messages are discarded. The newest is remembered, so calling
        again returns it until another arrives or `drain()` is called.

        Args:
            topic: Topic to read.

        Returns:
            The message, or None if there is none.
        """
        if topic not in self._queues:
            return None
        q = self._queues[topic]
        while True:
            try:
                self._last_seen[topic] = q.get_nowait()
            except queue.Empty:
                break
        return self._last_seen.get(topic)

    def drain(self, topic: str) -> List[Dict[str, Any]]:
        """Take every buffered message on a topic.

        Also forgets the message that `get_latest()` remembers. Call it to make sure
        that later reads only see new messages.

        Args:
            topic: Topic to read.

        Returns:
            Messages, oldest first.
        """
        self._last_seen.pop(topic, None)
        if topic not in self._queues:
            return []
        q = self._queues[topic]
        items = []
        while True:
            try:
                items.append(q.get_nowait())
            except queue.Empty:
                break
        return items

    # ------------------------------------------------------------------
    # paho callbacks (run in paho's network thread)
    # ------------------------------------------------------------------

    def _on_connect(self, client, userdata, flags, rc):
        """Handle the broker's answer to a connection attempt.

        Subscribes to every known topic if the connection was accepted.

        Args:
            client: The paho client.
            userdata: Unused.
            flags: Unused.
            rc: Result code. 0 means accepted.
        """
        if rc == 0:
            self._is_connected = True
            logger.info("MQTT connected to %s:%d", self._host, self._port)
            # Re-subscribe to topics registered before this connection (or
            # left over from before a drop, on a reconnect) — a fresh
            # first-time connect has none yet, since subscribe() calls
            # from FlumeLab/subsystem connect() happen just after this
            # callback returns, not before.
            for topic in self._topics:
                client.subscribe(topic, qos=self._qos)
                logger.info("MQTT subscribed to %s", topic)
        else:
            logger.error("MQTT connection refused (rc=%d)", rc)

    def _on_disconnect(self, client, userdata, rc):
        """Mark the client disconnected. paho reconnects on its own.

        Args:
            client: The paho client. Unused.
            userdata: Unused.
            rc: Reason code. 0 means it was requested.
        """
        self._is_connected = False
        if rc != 0:
            logger.warning("MQTT disconnected unexpectedly (rc=%d); will retry", rc)

    def _on_message(self, client, userdata, msg):
        """Decode a message and add it to its topic's buffer.

        Args:
            client: The paho client. Unused.
            userdata: Unused.
            msg: Message from paho, with `topic` and `payload`.
        """
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            payload = msg.payload.decode("utf-8", errors="replace")

        topic = msg.topic
        if topic in self._queues:
            self._queues[topic].put(payload)

        if self._event_log is not None:
            try:
                self._event_log.log(subsystem="mqtt", event_type="message",
                                    result=topic, notes=str(payload)[:200])
            except Exception:
                pass
