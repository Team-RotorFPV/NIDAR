"""Non-blocking camera reader that keeps only the newest frame and its capture timestamp."""

from __future__ import annotations

import threading
import time
from typing import Any

import cv2


class Camera:
    """Background reader thread so slow inference never piles up stale frames."""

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

    def _run(self) -> None:
        try:
            cap = self._capture_factory(self._source)
            self._cap = cap
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    self._ok = False
                    time.sleep(0.05)
                    continue
                now = time.time()
                with self._lock:
                    self._latest = (now, frame)
                self._ok = True
        finally:
            self._ok = False
            if self._cap is not None:
                self._cap.release()
                self._cap = None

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
