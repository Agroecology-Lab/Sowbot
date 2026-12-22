"""EStopHandler on a real node: hardware e-stop topics and the soft e-stop request and acknowledgement."""
import asyncio
import threading
from unittest.mock import Mock

import pytest
from rosys.hardware import EStopHardware
from std_msgs.msg import Bool

from devkit_driver.modules.estop_handler import EStopHandler
from devkit_driver.qos import SAFETY_QOS


@pytest.fixture(name='estop')
def fixture_estop(robot_brain):
    return EStopHardware(robot_brain, pins={'front': 1, 'back': 2})


@pytest.fixture(name='handler')
def fixture_handler(driver_node, estop):
    return EStopHandler(driver_node, estop)


def _data(messages):
    return [message.data for message in messages]


@pytest.mark.usefixtures('handler')
def test_each_button_is_published_on_its_own_topic(ros, estop):
    front = ros.listen(Bool, 'estop/front', SAFETY_QOS)
    back = ros.listen(Bool, 'estop/back', SAFETY_QOS)

    ros.on_loop(estop.handle_core_output, 0.0, ['true', 'false'])
    ros.spin_until(lambda: _data(front) == [True], 'estop/front to report the press')
    ros.on_loop(estop.handle_core_output, 0.0, ['false', 'true'])
    ros.spin_until(lambda: _data(front) == [True, False], 'estop/front to report the release')
    ros.spin_until(lambda: bool(back), 'estop/back to report its press')
    assert _data(back) == [True]  # the first message on this topic, so the front button never reached it

    ros.on_loop(estop.handle_core_output, 0.0, ['false', 'false'])
    ros.spin_until(lambda: _data(back) == [True, False], 'estop/back to report the release')
    assert _data(front) == [True, False]


@pytest.mark.usefixtures('handler')
def test_startup_state_reaches_a_late_subscriber(ros, estop):
    estop.active_estops.add('front')  # pressed before the handler could subscribe, so no event was seen
    ros.start_rosys()

    front = ros.listen(Bool, 'estop/front', SAFETY_QOS)
    back = ros.listen(Bool, 'estop/back', SAFETY_QOS)
    soft = ros.listen(Bool, 'estop/soft/state', SAFETY_QOS)

    ros.spin_until(lambda: front and back and soft, 'the latched e-stop states')
    assert (_data(front), _data(back), _data(soft)) == ([True], [False], [False])


def test_soft_estop_request_is_applied_then_acknowledged(ros, estop, handler, robot_brain, monkeypatch):
    state = ros.listen(Bool, 'estop/soft/state', SAFETY_QOS)
    request = ros.talk(Bool, 'estop/soft', SAFETY_QOS)

    # The topic keeps only its latest message, so record every acknowledgement as it is published.
    publisher = handler.estop_soft_state_publisher
    publish = Mock(wraps=publisher.publish)
    monkeypatch.setattr(publisher, 'publish', publish)
    gate = threading.Event()

    async def send_when_released(_command):
        while not gate.is_set():
            await asyncio.sleep(0.001)

    robot_brain.send.side_effect = send_when_released
    request.publish(Bool(data=True))
    ros.spin_until(lambda: robot_brain.send.call_count == 1, 'the command to reach the robot brain')
    ros.on_loop(lambda: None)  # let the loop run everything that was already scheduled
    publish.assert_not_called()

    gate.set()
    ros.spin_until(lambda: _data(state) == [True], 'the acknowledgement of the soft e-stop')
    assert estop.is_soft_estop_active
    robot_brain.send.assert_awaited_once_with('en3.level(false)')

    request.publish(Bool(data=False))
    ros.spin_until(lambda: _data(state) == [True, False], 'the acknowledgement of the release')
    assert not estop.is_soft_estop_active
    robot_brain.send.assert_awaited_with('en3.level(true)')


def test_request_sent_before_the_driver_started_is_still_applied(ros, driver_node, estop):
    request = ros.create_publisher(Bool, 'estop/soft', SAFETY_QOS)
    request.publish(Bool(data=True))

    EStopHandler(driver_node, estop)

    state = ros.listen(Bool, 'estop/soft/state', SAFETY_QOS)
    ros.spin_until(lambda: _data(state) == [True], 'the latched request to be applied and acknowledged')
    assert estop.is_soft_estop_active


@pytest.mark.usefixtures('handler')
def test_failed_request_is_logged_and_not_acknowledged(ros, robot_brain, caplog):
    state = ros.listen(Bool, 'estop/soft/state', SAFETY_QOS)
    request = ros.talk(Bool, 'estop/soft', SAFETY_QOS)

    robot_brain.send.side_effect = ConnectionError('robot brain is offline')
    request.publish(Bool(data=True))
    ros.spin_until(lambda: 'robot brain is offline' in caplog.text, 'the failure to be logged')

    robot_brain.send.side_effect = None
    request.publish(Bool(data=False))
    ros.spin_until(lambda: bool(state), 'the acknowledgement of the second request')
    assert _data(state) == [False]
