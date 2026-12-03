from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from devkit_ui.domain_services.drive_domain_service import DriveDomainService, FcResult


class DriveApplicationService:
    """Exposes drive-related user-intent commands.

    Serves as the primary entry point into the drive domain service layer,
    handling lightweight translation or formatting while keeping business logic
    encapsulated within DriveDomainService.
    """

    def __init__(self, drive_service: DriveDomainService) -> None:
        """Store the domain service used to publish drive commands and track the confirmed estop."""
        self._drive = drive_service
        self._soft_estop_active = False
        self._fc_status = ''
        drive_service.register_soft_estop_state_callback(self._on_soft_estop_state)

    @property
    def soft_estop_active(self) -> bool:
        """Return the soft estop state the driver last confirmed, False before any confirmation."""
        return self._soft_estop_active

    @property
    def fc_status(self) -> str:
        """Return the outcome of the last arm or disarm request, empty before any."""
        return self._fc_status

    def arm(self) -> None:
        """Request GUIDED then arm; the outcome appears in fc_status."""
        self._fc_status = 'arming...'
        self._drive.arm(self._on_fc_result)

    def disarm(self) -> None:
        """Request a disarm; the outcome appears in fc_status."""
        self._fc_status = 'disarming...'
        self._drive.disarm(self._on_fc_result)

    def _on_fc_result(self, result: FcResult) -> None:
        """Store the outcome of an arm or disarm request."""
        self._fc_status = result.message if result.success else f'FAILED - {result.message}'

    def move_joystick(self, x: float, y: float) -> None:
        """Publish forward speed x (m/s) and negated turn y (rad/s).

        Publisher errors propagate to the caller.
        """
        self._drive.send_speed(x, y)

    def toggle_estop(self, current: bool) -> bool:
        """Publish the request for the inverse of current and return the requested state.

        The driver's acknowledgement, not this return value, confirms the stop.
        """
        return self._drive.toggle_estop(current)

    def register_soft_estop_state_callback(self, callback: Callable[[bool], None]) -> None:
        """Call callback with the soft estop state each time the driver confirms it."""
        self._drive.register_soft_estop_state_callback(callback)

    def _on_soft_estop_state(self, active: bool) -> None:
        """Store the soft estop state the driver confirmed."""
        self._soft_estop_active = active
