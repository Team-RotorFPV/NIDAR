"""Placeholder kit release driver until the stepper + spool mechanism and switch are installed."""

from __future__ import annotations

import logging

log = logging.getLogger("drone.kit_release")


class KitRelease:
    """Tracks local kit count. Real GPIO actuation and release-switch confirmation replace drop_kit()."""

    def __init__(self, kits: int = 0) -> None:
        self.kits = max(0, int(kits))

    def drop_kit(self) -> bool:
        """Release one kit and decrement the local count. Placeholder: no hardware check yet."""
        if self.kits <= 0:
            return False
        self.kits -= 1
        log.warning("kit_release placeholder: simulated drop, %d kits left", self.kits)
        return True
