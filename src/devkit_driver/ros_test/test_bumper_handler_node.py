"""BumperHandler on a real node: each bumper is reported on its own latched topic."""
import pytest
from rosys.hardware import BumperHardware, EStopHardware
from std_msgs.msg import Bool

from devkit_driver.modules.bumper_handler import BumperHandler
from devkit_driver.qos import SAFETY_QOS

BUMPERS = ('front_top', 'front_bottom', 'back')


@pytest.fixture(name='bumper')
def fixture_bumper(robot_brain, driver_node):
    estop = EStopHardware(robot_brain, pins={'front': 1, 'back': 2})
    bumper = BumperHardware(robot_brain, estop=estop, pins={name: pin for pin, name in enumerate(BUMPERS, start=3)})
    BumperHandler(driver_node, bumper, estop)
    return bumper


def _core_output(*pressed):
    """Return the words the robot brain reports while the given bumpers are pressed."""
    return ['true' if name in pressed else 'false' for name in BUMPERS]


def _data(messages):
    return [message.data for message in messages]


def test_each_bumper_is_published_on_its_own_topic(ros, bumper):
    topics = {name: ros.listen(Bool, f'bumper/{name}', SAFETY_QOS) for name in BUMPERS}

    for name in BUMPERS:
        ros.on_loop(bumper.handle_core_output, 0.0, _core_output(name))
        ros.spin_until(lambda name=name: bool(topics[name]), f'bumper/{name} to report the contact')
        assert _data(topics[name]) == [True]  # the first message, so no earlier bumper reached this topic
        ros.on_loop(bumper.handle_core_output, 0.0, _core_output())
        ros.spin_until(lambda name=name: len(topics[name]) == 2, f'bumper/{name} to report the release')

    assert all(_data(messages) == [True, False] for messages in topics.values())


def test_contact_at_startup_reaches_a_late_subscriber(ros, bumper):
    bumper.active_bumpers.add('back')
    ros.start_rosys()

    back = ros.listen(Bool, 'bumper/back', SAFETY_QOS)

    ros.spin_until(lambda: _data(back) == [True], 'the latched bumper state')
