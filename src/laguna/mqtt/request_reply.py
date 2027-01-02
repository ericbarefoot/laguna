"""Blocking request and reply over MQTT.

Publishing a message only shows that the broker took it. A request waits for
a reply, which shows that the other side answered.
"""

from __future__ import annotations

import time
import uuid
from typing import TYPE_CHECKING, Any, Dict, Optional

if TYPE_CHECKING:
    from .subscriber import MqttSubscriber


class RequestTimeout(Exception):
    """No matching reply arrived in time.

    The command may still have been received and carried out.
    """


def request(
    mqtt: "MqttSubscriber",
    commands_topic: str,
    replies_topic: str,
    command: str,
    args: Optional[Dict[str, Any]] = None,
    timeout: float = 5.0,
    poll_interval: float = 0.05,
) -> Dict[str, Any]:
    """Publish a command and wait for its reply.

    The command is sent as `{"request_id", "command", "args"}`. The reply must
    carry the same `request_id`.

    Waiting drains the replies topic and discards replies to other requests. Do
    not run two requests at once on the same subscriber and replies topic,
    because each can discard the other's reply.

    Args:
        mqtt: Connected subscriber.
        commands_topic: Topic to publish the command on.
        replies_topic: Topic where replies arrive. Subscribed to if needed.
        command: Command name.
        args: Command arguments.
        timeout: Longest wait in seconds.
        poll_interval: Seconds between checks for a reply.

    Returns:
        The whole reply message. Check its contents for success.

    Raises:
        RequestTimeout: If no matching reply arrives in time.
        RuntimeError: If the subscriber is not connected.
    """
    request_id = uuid.uuid4().hex
    mqtt.subscribe(replies_topic)
    mqtt.drain(replies_topic)
    mqtt.publish(commands_topic, {"request_id": request_id, "command": command, "args": args or {}})

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for reply in mqtt.drain(replies_topic):
            if isinstance(reply, dict) and reply.get("request_id") == request_id:
                return reply
        time.sleep(poll_interval)

    raise RequestTimeout(
        f"no reply to command {command!r} (request_id={request_id}) within {timeout}s "
        f"on {replies_topic!r}"
    )
