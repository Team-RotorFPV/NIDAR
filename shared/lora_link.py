"""The LoRa board on USB.

USB has no packet borders, so each packet is COBS encoded and followed by a zero byte, in both directions.
The board sends the decoded bytes as one radio packet, and the other way round.
"""

from __future__ import annotations

import queue
import threading
import time
from typing import Any, Callable

import serial

from shared.messages import MAX_BYTES

BAUD = 115200
RETRY_S = 1.0


def encode(data: bytes) -> bytes:
    """COBS: no zero bytes inside, so a zero always ends a packet."""
    out = bytearray()
    for block in (data + b"\0").split(b"\0")[:-1]:
        while len(block) >= 254:
            out += b"\xff" + block[:254]
            block = block[254:]
        out += bytes([len(block) + 1]) + block
    return bytes(out) + b"\0"


def decode(frame: bytes) -> bytes:
    """One frame without its closing zero. ValueError if bytes are missing."""
    out, i = bytearray(), 0
    while i < len(frame):
        size = frame[i]
        if size == 0 or i + size > len(frame):
            raise ValueError("Broken frame")
        out += frame[i + 1:i + size]
        i += size
        if size < 255 and i < len(frame):
            out.append(0)
    return bytes(out)


class LoraLink:
    """Opens the board again by itself when it was unplugged. Damaged frames are skipped."""

    def __init__(self, port: str, open_port: Callable[..., Any] = serial.serial_for_url):
        self.port, self._open_port = port, open_port
        self._serial: Any = None
        self._received: queue.SimpleQueue[bytes] = queue.SimpleQueue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, name="lora", daemon=True)
        self._thread.start()

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def send(self, data: bytes) -> bool:
        """False if the board is not there."""
        board = self._serial
        if board is None:
            return False
        try:
            board.write(encode(data))
            return True
        except (serial.SerialException, OSError):
            self._drop(board)
            return False

    def receive(self) -> bytes | None:
        """The next packet, or None."""
        try:
            return self._received.get_nowait()
        except queue.Empty:
            return None

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        self._drop(self._serial)

    def _drop(self, board: Any) -> None:
        self._serial = None
        if board is not None:
            try:
                board.close()
            except (serial.SerialException, OSError):
                pass

    def _read(self) -> None:
        rest = b""
        while not self._stop.is_set():
            board = self._serial
            try:
                if board is None:
                    rest = b""
                    self._serial = self._open_port(self.port, BAUD, timeout=0.05, write_timeout=0.5)
                    continue
                rest += board.read(board.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError):  # TypeError: closed while reading
                self._drop(board)
                time.sleep(RETRY_S)
                continue
            *frames, rest = rest.split(b"\0")
            rest = rest[-2 * MAX_BYTES:]
            for frame in filter(None, frames):
                try:
                    self._received.put(decode(frame))
                except ValueError:
                    pass  # the checksum of a half frame would not fit either
