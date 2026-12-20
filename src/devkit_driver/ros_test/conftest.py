"""Fixtures for tests that run the driver handlers on real rclpy nodes.

These tests need a sourced ROS 2 environment and rosys, so they live outside test/,
whose support.py replaces rclpy with stand-ins in the same process.
Each test gets its own rclpy context on a random ROS domain and a unique namespace,
so parallel runs do not hear each other even if they pick the same domain.
"""
import asyncio
import os
import random
import threading
import time
import uuid
from collections.abc import Callable, Coroutine, Iterator
from typing import Any
from unittest.mock import create_autospec

import pytest
import rclpy
import rosys
from nicegui import core
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosys.hardware import RobotBrain

TIMEOUT = 5.0
MAX_DOMAIN_ID = 101  # highest ID that stays clear of the ephemeral ports on every platform


class RosHarness:
    """A driver node and an observer node on one executor, next to a running RoSys event loop."""

    def __init__(self, context: Context, loop: asyncio.AbstractEventLoop) -> None:
        namespace = f'test_{uuid.uuid4().hex}'
        self.driver = rclpy.create_node('driver', namespace=namespace, context=context)
        self._observer = rclpy.create_node('observer', namespace=namespace, context=context)
        self._loop = loop
        self._executor = SingleThreadedExecutor(context=context)
        self._executor.add_node(self.driver)
        self._executor.add_node(self._observer)
        self.startup_handlers: list[Callable[[], None]] = []

    def on_loop(self, function: Callable[..., Any], *args: Any) -> None:
        """Call function on the RoSys loop thread, where hardware events are emitted on the robot."""
        async def call() -> None:
            function(*args)
        self.run(call())

    def run(self, coroutine: Coroutine[Any, Any, Any]) -> None:
        """Run a coroutine on the RoSys loop and wait for it."""
        asyncio.run_coroutine_threadsafe(coroutine, self._loop).result(TIMEOUT)

    def start_rosys(self) -> None:
        """Run the handlers that were registered with rosys.on_startup."""
        for handler in self.startup_handlers:
            self.on_loop(handler)

    def listen(self, message_type: type, topic: str, qos: Any) -> list[Any]:
        """Subscribe to topic and return the list that collects its messages."""
        messages: list[Any] = []
        subscription = self._observer.create_subscription(message_type, topic, messages.append, qos)
        self.spin_until(lambda: subscription.get_publisher_count() == 1, f'a publisher on {topic}')
        publisher = next(publisher for publisher in self.driver.publishers
                         if publisher.topic_name == subscription.topic_name)
        self.spin_until(lambda: publisher.get_subscription_count() == 1, f'a match on {topic}')
        return messages

    def create_publisher(self, message_type: type, topic: str, qos: Any) -> Any:
        """Return a publisher on topic without waiting for the driver to subscribe."""
        return self._observer.create_publisher(message_type, topic, qos)

    def talk(self, message_type: type, topic: str, qos: Any) -> Any:
        """Return a publisher on topic that is already matched with the driver's subscription."""
        publisher = self.create_publisher(message_type, topic, qos)
        self.spin_until(lambda: publisher.get_subscription_count() == 1, f'a subscriber on {topic}')
        return publisher

    def spin_until(self, condition: Callable[[], bool], description: str) -> None:
        """Process ROS callbacks until condition holds; fail the test after TIMEOUT seconds."""
        deadline = time.monotonic() + TIMEOUT
        while not condition():
            if time.monotonic() > deadline:
                pytest.fail(f'timed out after {TIMEOUT} s waiting for {description}')
            self._executor.spin_once(timeout_sec=0.05)

    def close(self) -> None:
        """Release the executor and both nodes."""
        self._executor.shutdown()
        self.driver.destroy_node()
        self._observer.destroy_node()


@pytest.fixture(name='rosys_loop')
def fixture_rosys_loop(monkeypatch: pytest.MonkeyPatch) -> Iterator[asyncio.AbstractEventLoop]:
    """Run an event loop on its own thread and register it as the RoSys loop, as on the robot."""
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever)
    thread.start()
    monkeypatch.setattr(core, 'loop', loop)
    yield loop
    loop.call_soon_threadsafe(loop.stop)
    thread.join(TIMEOUT)
    assert not thread.is_alive(), 'the RoSys loop did not stop'
    loop.close()


@pytest.fixture(name='ros')
def fixture_ros(rosys_loop: asyncio.AbstractEventLoop, monkeypatch: pytest.MonkeyPatch) -> Iterator[RosHarness]:
    """Provide a harness on a private ROS domain that is not visible to other machines.

    NiceGUI catches exceptions raised by event subscribers, so they are collected here and fail the test.
    """
    errors: list[Exception] = []
    monkeypatch.setattr(core.app, 'handle_exception', errors.append)
    monkeypatch.setitem(os.environ, 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    context = Context()
    rclpy.init(context=context, domain_id=random.randint(1, MAX_DOMAIN_ID))
    harness = RosHarness(context, rosys_loop)
    monkeypatch.setattr(rosys, 'on_startup', harness.startup_handlers.append)
    yield harness
    harness.close()
    rclpy.shutdown(context=context)
    assert not errors, f'event handlers raised: {errors}'


@pytest.fixture(name='robot_brain')
def fixture_robot_brain() -> Any:
    """Stand in for the microcontroller, the only part of the hardware chain that is faked."""
    return create_autospec(RobotBrain, instance=True, spec_set=True)


@pytest.fixture(name='driver_node')
def fixture_driver_node(ros: RosHarness) -> Node:
    """Provide the node the handler under test is attached to."""
    return ros.driver
