"""BMSHandler on a real node: battery updates become sensor_msgs/BatteryState messages."""
import pytest
from rosys.hardware import BmsSimulation
from rosys.hardware.bms_state import BmsState
from sensor_msgs.msg import BatteryState

from devkit_driver.modules.bms_handler import BMSHandler

QOS_DEPTH = 10


@pytest.fixture(name='bms')
def fixture_bms(driver_node):
    bms = BmsSimulation()
    BMSHandler(driver_node, bms)
    return bms


def _state(**overrides):
    return BmsState(**({'voltage': 48.5, 'current': -2.0, 'percentage': 80.0, 'temperature': 25.0} | overrides))


def test_update_is_published_in_ros_units(ros, bms):
    messages = ros.listen(BatteryState, 'battery_state', QOS_DEPTH)
    before = ros.driver.get_clock().now().nanoseconds

    ros.on_loop(bms.STATE_UPDATED.emit, _state())
    ros.spin_until(lambda: bool(messages), 'the battery state')

    message = messages[0]
    assert message.voltage == pytest.approx(48.5)
    assert message.current == pytest.approx(-2.0)
    assert message.percentage == pytest.approx(0.8)  # BatteryState uses 0 to 1, RoSys 0 to 100
    assert message.temperature == pytest.approx(25.0)
    stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
    assert before <= stamp <= ros.driver.get_clock().now().nanoseconds


@pytest.mark.parametrize('field', ['voltage', 'current', 'percentage', 'temperature'])
def test_incomplete_update_is_skipped(ros, bms, field):
    messages = ros.listen(BatteryState, 'battery_state', QOS_DEPTH)

    ros.on_loop(bms.STATE_UPDATED.emit, _state(**{field: None}))
    ros.on_loop(bms.STATE_UPDATED.emit, _state(voltage=47.0))
    ros.spin_until(lambda: bool(messages), 'the complete battery state')

    assert [message.voltage for message in messages] == [pytest.approx(47.0)]
