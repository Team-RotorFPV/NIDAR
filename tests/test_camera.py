"""Tests for Camera reopen and shutdown behaviour."""

from __future__ import annotations

import threading
import time

import cv2
import numpy as np

from drone import camera as camera_mod
from drone.camera import Camera


EXPECTED_PROPS = [
    (cv2.CAP_PROP_FRAME_WIDTH, 640),
    (cv2.CAP_PROP_FRAME_HEIGHT, 480),
    (cv2.CAP_PROP_BUFFERSIZE, 1),
]


def _wait_until(predicate, timeout: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def test_reopens_after_failed_reads_and_recovers(monkeypatch) -> None:
    monkeypatch.setattr(camera_mod, "REOPEN_AFTER_S", 0.15)
    monkeypatch.setattr(camera_mod, "REOPEN_PAUSE_S", 0.05)

    frame_1 = np.zeros((480, 640, 3), dtype=np.uint8)
    frame_2 = np.full((480, 640, 3), 255, dtype=np.uint8)
    seen_first = threading.Event()
    events: list[tuple[str, float]] = []
    caps: list[FakeCapNoIsOpened] = []

    class FakeCapNoIsOpened:
        """Mimics existing test fakes that do not define isOpened()."""

        def __init__(self, frames: list[np.ndarray], fail_after: bool) -> None:
            self._frames = list(frames)
            self._fail_after = fail_after
            self.props: list[tuple[int, int]] = []
            self.releases = 0

        def set(self, prop: int, value: int) -> bool:
            self.props.append((prop, value))
            return True

        def read(self):
            if self._frames:
                return True, self._frames.pop(0)
            if self._fail_after:
                if not seen_first.is_set():
                    seen_first.wait(timeout=1.0)
                    events.append(("first_fail", time.monotonic()))
                return False, None
            return True, frame_2

        def release(self) -> None:
            self.releases += 1
            events.append(("release", time.monotonic()))

    def factory(_source):
        idx = len(caps)
        events.append((f"open_{idx}", time.monotonic()))
        cap = FakeCapNoIsOpened([frame_1, frame_1], True) if idx == 0 else FakeCapNoIsOpened([], False)
        caps.append(cap)
        return cap

    cam = Camera(source=0, width=640, height=480, capture_factory=factory)
    cam.start()
    try:
        assert _wait_until(lambda: cam.ok and cam.newest_image() is not None)
        assert cam.newest_image()[1] is frame_1
        seen_first.set()

        assert _wait_until(lambda: not cam.ok)
        assert _wait_until(
            lambda: len(caps) == 2 and cam.ok and cam.newest_image() is not None and cam.newest_image()[1] is frame_2
        )
    finally:
        cam.close()

    assert len(caps) == 2
    assert caps[0].props == EXPECTED_PROPS
    assert caps[1].props == EXPECTED_PROPS
    assert caps[0].releases == 1
    assert caps[1].releases == 1
    assert not cam.ok
    by_name = {name: ts for name, ts in events if name in ("first_fail", "open_1")}
    first_release = next(ts for name, ts in events if name == "release")
    assert first_release - by_name["first_fail"] >= 0.13
    assert by_name["open_1"] - first_release >= 0.03


def test_reopens_after_constructor_error_unopened_and_set_error(monkeypatch) -> None:
    monkeypatch.setattr(camera_mod, "REOPEN_AFTER_S", 0.15)
    monkeypatch.setattr(camera_mod, "REOPEN_PAUSE_S", 0.05)

    good_frame = np.ones((480, 640, 3), dtype=np.uint8)
    attempts = 0
    created = []

    class UnopenedCap:
        def __init__(self) -> None:
            self.props: list[tuple[int, int]] = []
            self.releases = 0

        def isOpened(self) -> bool:
            return False

        def set(self, prop: int, value: int) -> bool:
            self.props.append((prop, value))
            return True

        def release(self) -> None:
            self.releases += 1

    class BadSetCap:
        def __init__(self) -> None:
            self.releases = 0

        def isOpened(self) -> bool:
            return True

        def set(self, _prop: int, _value: int) -> bool:
            raise cv2.error("set failed")

        def release(self) -> None:
            self.releases += 1

    class GoodCap:
        def __init__(self) -> None:
            self.props: list[tuple[int, int]] = []
            self.releases = 0

        def isOpened(self) -> bool:
            return True

        def set(self, prop: int, value: int) -> bool:
            self.props.append((prop, value))
            return True

        def read(self):
            return True, good_frame

        def release(self) -> None:
            self.releases += 1

    def factory(_source):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            raise cv2.error("open failed")
        if attempts == 2:
            cap = UnopenedCap()
        elif attempts == 3:
            cap = BadSetCap()
        else:
            cap = GoodCap()
        created.append(cap)
        return cap

    cam = Camera(source=0, width=640, height=480, capture_factory=factory)
    cam.start()
    try:
        assert _wait_until(lambda: attempts == 4 and cam.ok and cam.newest_image() is not None)
        assert cam.newest_image()[1] is good_frame
    finally:
        cam.close()

    unopened, bad_set, good = created
    assert unopened.props == []
    assert unopened.releases == 1
    assert bad_set.releases == 1
    assert good.props == EXPECTED_PROPS
    assert good.releases == 1
    assert not cam.ok


def test_reopens_when_read_raises_cv2_error(monkeypatch) -> None:
    monkeypatch.setattr(camera_mod, "REOPEN_AFTER_S", 0.15)
    monkeypatch.setattr(camera_mod, "REOPEN_PAUSE_S", 0.05)

    good_frame = np.full((480, 640, 3), 42, dtype=np.uint8)
    caps = []

    class Cap:
        def __init__(self, raises: bool) -> None:
            self._raises = raises
            self.props: list[tuple[int, int]] = []
            self.releases = 0

        def isOpened(self) -> bool:
            return True

        def set(self, prop: int, value: int) -> bool:
            self.props.append((prop, value))
            return True

        def read(self):
            if self._raises:
                raise cv2.error("usb disconnect")
            return True, good_frame

        def release(self) -> None:
            self.releases += 1

    def factory(_source):
        cap = Cap(raises=len(caps) == 0)
        caps.append(cap)
        return cap

    cam = Camera(source=0, width=640, height=480, capture_factory=factory)
    cam.start()
    try:
        assert _wait_until(lambda: len(caps) == 2 and cam.ok and cam.newest_image() is not None)
        assert cam.newest_image()[1] is good_frame
    finally:
        cam.close()

    assert caps[0].props == EXPECTED_PROPS
    assert caps[1].props == EXPECTED_PROPS
    assert caps[0].releases == 1
    assert caps[1].releases == 1


def test_close_interrupts_reopen_pause_and_releases_once(monkeypatch) -> None:
    monkeypatch.setattr(camera_mod, "REOPEN_AFTER_S", 0.1)
    monkeypatch.setattr(camera_mod, "REOPEN_PAUSE_S", 5.0)

    released = threading.Event()
    caps = []

    class FailingCap:
        def __init__(self) -> None:
            self.releases = 0

        def set(self, _prop: int, _value: int) -> bool:
            return True

        def read(self):
            return False, None

        def release(self) -> None:
            self.releases += 1
            released.set()

    def factory(_source):
        cap = FailingCap()
        caps.append(cap)
        return cap

    cam = Camera(source=0, width=640, height=480, capture_factory=factory)
    cam.start()
    assert released.wait(timeout=1.0)
    thread = cam._thread
    t0 = time.monotonic()
    cam.close()
    elapsed = time.monotonic() - t0

    assert elapsed < 0.5
    assert thread is not None and not thread.is_alive()
    assert len(caps) == 1
    assert caps[0].releases == 1
    assert not cam.ok


def test_brief_read_failure_does_not_reopen(monkeypatch) -> None:
    monkeypatch.setattr(camera_mod, "REOPEN_AFTER_S", 0.5)
    monkeypatch.setattr(camera_mod, "REOPEN_PAUSE_S", 0.05)

    good_frame = np.zeros((480, 640, 3), dtype=np.uint8)
    saw_fail = threading.Event()
    allow_recover = threading.Event()
    caps = []

    class FlakyCap:
        def __init__(self) -> None:
            self._calls = 0
            self.releases = 0

        def set(self, _prop: int, _value: int) -> bool:
            return True

        def read(self):
            self._calls += 1
            if self._calls == 1:
                return True, good_frame
            if not allow_recover.is_set():
                saw_fail.set()
                return False, None
            return True, good_frame

        def release(self) -> None:
            self.releases += 1

    def factory(_source):
        cap = FlakyCap()
        caps.append(cap)
        return cap

    cam = Camera(source=0, width=640, height=480, capture_factory=factory)
    cam.start()
    try:
        assert saw_fail.wait(timeout=1.0)
        assert _wait_until(lambda: not cam.ok)
        allow_recover.set()
        assert _wait_until(lambda: cam.ok)
    finally:
        cam.close()

    assert len(caps) == 1
    assert caps[0].releases == 1
