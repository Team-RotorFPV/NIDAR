"""Non-blocking camera reader that keeps only the newest frame and its capture timestamp."""

from __future__ import annotations

import threading
import time
from typing import Any

import cv2


REOPEN_AFTER_S = 2.0
REOPEN_PAUSE_S = 1.0


class Camera:
    """Background reader thread so slow inference never piles up stale frames; reopens on failure."""

    def __init__(
        self,
        source: int | str = 0,
        width: int = 1280,
        height: int = 720,
        capture_factory: Any = cv2.VideoCapture,
    ) -> None:
        self._source = source
        self._width = int(width)
        self._height = int(height)
        self._capture_factory = capture_factory
        self._lock = threading.Lock()
        self._latest: tuple[float, Any] | None = None
        self._stop = threading.Event()
        self._cap: Any = None
        self._ok = False
        self._thread: threading.Thread | None = None

    @property
    def ok(self) -> bool:
        return self._ok

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
        self._thread.start()

    def _open_capture(self) -> Any:
        try:
            cap = self._capture_factory(self._source)
            self._cap = cap
            is_opened = getattr(cap, "isOpened", None)
            if callable(is_opened) and not is_opened():
                self._release_capture()
                return None
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            return cap
        except cv2.error:
            self._release_capture()
            return None

    def _release_capture(self) -> None:
        cap, self._cap = self._cap, None
        if cap is not None:
            cap.release()

    def _run(self) -> None:
        cap: Any = None
        fail_since: float | None = None
        try:
            while not self._stop.is_set():
                if cap is None:
                    cap = self._open_capture()
                    if cap is None:
                        self._ok = False
                        self._stop.wait(REOPEN_PAUSE_S)
                        continue
                    fail_since = None
                    if self._stop.is_set():
                        break
                try:
                    ok, frame = cap.read()
                except cv2.error:
                    ok, frame = False, None
                if not ok or frame is None:
                    self._ok = False
                    now_mono = time.monotonic()
                    if fail_since is None:
                        fail_since = now_mono
                    elif now_mono - fail_since >= REOPEN_AFTER_S:
                        self._release_capture()
                        cap = None
                        fail_since = None
                        self._stop.wait(REOPEN_PAUSE_S)
                        continue
                    self._stop.wait(0.05)
                    continue
                fail_since = None
                now = time.time()
                with self._lock:
                    self._latest = (now, frame)
                self._ok = True
        finally:
            self._ok = False
            self._release_capture()

    def newest_image(self, max_age_s: float = 1.0) -> tuple[float, Any] | None:
        """Return (timestamp, frame) if fresh enough, else None."""
        with self._lock:
            item = self._latest
        if item is None or time.time() - item[0] > max_age_s:
            return None
        return item

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
