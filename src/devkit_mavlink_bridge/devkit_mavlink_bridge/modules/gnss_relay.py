"""Choose which flight-controller fix feeds /gnss/fix."""

import math

STATUS_NO_FIX = -1


def usable(msg) -> bool:
    """Return whether a NavSatFix has a real position: a fix status, finite and not (0, 0)."""
    if msg is None or msg.status.status <= STATUS_NO_FIX:
        return False
    if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
        return False
    return not (msg.latitude == 0.0 and msg.longitude == 0.0)


def select_fix(candidates, now: float, max_age_s: float):
    """Return the first usable, fresh message in priority order, or None.

    candidates is a list of (message, arrival_time_s) in priority order, with None for a
    source that has not published. Arrival times and now share one clock.
    """
    for msg, arrived in candidates:
        if msg is not None and now - arrived <= max_age_s and usable(msg):
            return msg
    return None
