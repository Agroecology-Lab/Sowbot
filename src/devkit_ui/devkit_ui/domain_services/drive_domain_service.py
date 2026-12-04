from __future__ import annotations

import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

# pylint: disable-next=import-error
from std_srvs.srv import Trigger

from devkit_ui.qos import SAFETY_QOS
from devkit_ui.ros_gateway import RosGateway

# The bridge refuses fc/arm until its heartbeat reports GUIDED, which lags the set_guided request.
ARM_RETRY_PERIOD_S = 0.5
ARM_RETRY_LIMIT = 8
SERVICE_WAIT_S = 2.0
SERVICE_REPLY_S = 5.0
NOT_GUIDED_YET = 'not in GUIDED'


@dataclass(frozen=True)
class FcResult:
    """Outcome of a flight controller command sent through the MAVLink bridge services."""
    success: bool
    message: str


class DriveDomainService:
    """Publish cmd_vel and the soft estop request, and report the driver's acknowledgement.

    estop/soft is the request; estop/soft/state is the state the driver confirms after applying it.
    Arm and disarm go to the MAVLink bridge services /fc/set_guided, /fc/arm and /fc/disarm.
    """

    def __init__(self, ros: RosGateway) -> None:
        """Create the velocity and soft estop publishers through the ROS gateway."""
        self._ros = ros

        self._cmd_vel_pub = ros.create_publisher(Twist, 'cmd_vel', 1)
        self._estop_pub = ros.create_publisher(Bool, 'estop/soft', SAFETY_QOS)
        self._soft_estop_callbacks: list[Callable[[bool], None]] = []
        self._guided_cli = ros.create_client(Trigger, '/fc/set_guided')
        self._arm_cli = ros.create_client(Trigger, '/fc/arm')
        self._disarm_cli = ros.create_client(Trigger, '/fc/disarm')
        ros.create_subscription(Bool, 'estop/soft/state', self._on_soft_estop_state, SAFETY_QOS)

    def send_speed(self, x: float, y: float) -> None:
        """Publish a velocity command, propagating publisher errors.

        Parameters:
            x (float): Forward linear velocity in meters per second.
            y (float): Turn command in radians per second; published as angular.z = -y.
        """
        msg = Twist()
        msg.linear.x = x
        msg.angular.z = -y
        self._cmd_vel_pub.publish(msg)

    def register_soft_estop_state_callback(self, callback: Callable[[bool], None]) -> None:
        """Call callback with True or False each time the driver confirms the soft estop state.

        Callbacks run on the ROS executor thread.
        """
        self._soft_estop_callbacks.append(callback)

    def _on_soft_estop_state(self, msg: Bool) -> None:
        """Forward the driver's confirmed soft estop state to every registered callback."""
        for callback in self._soft_estop_callbacks:
            callback(bool(msg.data))

    def toggle_estop(self, current: bool) -> bool:
        """Publish the request for the opposite of current and return the requested state.

        The request is not confirmation: the confirmed state arrives through the callbacks.
        """
        new_state = not current
        msg = Bool()
        msg.data = new_state
        self._estop_pub.publish(msg)
        return new_state

    @staticmethod
    def _call(client, name: str) -> FcResult:
        """Call a Trigger service and wait for the reply. Runs on a worker thread, never the executor.

        Report an absent service, a timeout or a service error as a failed FcResult.
        """
        if not client.wait_for_service(timeout_sec=SERVICE_WAIT_S):
            return FcResult(False, f'{name}: /fc service not available (is the MAVLink bridge running?)')
        replied = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: replied.set())
        if not replied.wait(SERVICE_REPLY_S):
            return FcResult(False, f'{name}: no reply from the bridge')
        try:
            res = future.result()
        except Exception as exc:  # pylint: disable=broad-exception-caught
            return FcResult(False, f'{name}: {exc}')
        return FcResult(bool(res.success), f'{name}: {res.message}')

    def arm(self, on_done: Callable[[FcResult], None]) -> None:
        """Select GUIDED, then arm, on a worker thread; report the outcome through on_done.

        The bridge only confirms that each command was sent. Arming is retried briefly while the bridge
        still reports the controller is not in GUIDED, and stops at the first other refusal.
        """
        def _work() -> None:
            """Run set_guided, then arm with retries, and report the last result."""
            result = self._call(self._guided_cli, 'set GUIDED')
            if not result.success:
                on_done(result)
                return
            for _ in range(ARM_RETRY_LIMIT):
                time.sleep(ARM_RETRY_PERIOD_S)
                result = self._call(self._arm_cli, 'arm')
                if result.success or NOT_GUIDED_YET not in result.message:
                    break
            on_done(result)

        threading.Thread(target=_work, daemon=True).start()

    def disarm(self, on_done: Callable[[FcResult], None]) -> None:
        """Request a disarm on a worker thread; report the outcome through on_done."""
        threading.Thread(
            target=lambda: on_done(self._call(self._disarm_cli, 'disarm')), daemon=True).start()
