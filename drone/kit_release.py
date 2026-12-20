"""The X8's kit spool: a stepper motor turns it and one kit drops. Nothing reports back whether a kit fell.

The motor driver is installed separately as nidar_release.release_one(). It turns the spool by one kit and
raises OSError if the motor does not answer. It has to return within about a second, because the control loop waits.
"""

from collections.abc import Callable


class KitRelease:
    def __init__(self, kits: int = 0, release: Callable[[], None] | None = None):
        self.kits = max(0, int(kits))
        self.release = release

    @classmethod
    def from_driver(cls, kits: int) -> "KitRelease":
        try:
            from nidar_release import release_one
        except ModuleNotFoundError as exc:
            if exc.name != "nidar_release":
                raise
            return cls(kits)
        return cls(kits, release_one)

    def drop_kit(self) -> None:
        """Turn the spool by one kit."""
        if self.release is None:
            raise OSError("No kit release driver")
        self.release()
