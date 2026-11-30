import math

from nicegui import ui

from devkit_ui.constants import FIELD27_BOUNDS, FIELD27_CENTER
from devkit_ui.view_models.telemetry_view_model import TelemetryViewModel

# NavSatStatus values. The MAVLink bridge and the rtk shim send RTK float as 1 and RTK fixed as 2.
_FIX_LABELS = {-1: 'NO FIX', 0: 'FIX', 1: 'RTK FLOAT', 2: 'RTK FIXED'}


class GpsCard(ui.card):
    """Map marker and fix details for the latest GNSS message."""

    def __init__(self, telemetry_vm: TelemetryViewModel) -> None:
        """Build the map, centred on the field, and refresh it every 2 s.

        Parameters:
            telemetry_vm (TelemetryViewModel): Source of the latest GNSS message.
        """
        super().__init__()
        self._telemetry_vm = telemetry_vm
        with self:
            ui.label('GPS').classes('font-semibold mb-2')
            self._leaflet = ui.leaflet(center=FIELD27_CENTER, zoom=18).classes('w-full h-80')
            self._leaflet.run_map_method(
                'fitBounds', [list(FIELD27_BOUNDS[0]), list(FIELD27_BOUNDS[1])])
            self._marker = None
            self._status = ui.label('—').classes('text-xs font-mono mt-1').style('color:#57606a')
            ui.timer(2.0, self.refresh)

    def refresh(self) -> None:
        """Show the latest fresh GNSS reading and hide the marker when it expires."""
        gps = self._telemetry_vm.fresh_gps
        if gps is None or not (math.isfinite(gps.latitude) and math.isfinite(gps.longitude)):
            if self._marker is not None:
                self._leaflet.remove_layer(self._marker)
                self._marker = None
            self._status.set_text('NO FIX')
            self._status.style('color:#cf222e')
            return
        lat, lon = gps.latitude, gps.longitude
        self._leaflet.set_center((lat, lon))
        if self._marker is None:
            self._marker = self._leaflet.marker(latlng=(lat, lon))
        else:
            self._marker.move(lat, lon)
        code = gps.status.status
        cov = gps.position_covariance[0]
        self._status.set_text(
            f'{_FIX_LABELS.get(code, str(code))}  '
            f'{lat:.6f}, {lon:.6f}  '
            f'alt={gps.altitude:.1f}m  '
            f'σ={cov**0.5:.2f}m')
        colour = '#1a7f37' if code == 2 else '#9a6700' if code >= 0 else '#cf222e'
        self._status.style(f'color:{colour}')
