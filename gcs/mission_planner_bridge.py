"""One-way MAVLink 2 telemetry bridge to Mission Planner during Wi-Fi loss.

Only forwards LoRa status when a drone's Wi-Fi link is down; when Wi-Fi is up,
mavlink-router already streams full MAVLink one-way to Mission Planner on UDP 14550.
Never reads or relays commands back from Mission Planner.
"""

from __future__ import annotations

import os
import socket
from typing import Any, Sequence

os.environ.setdefault("MAVLINK20", "1")

from pymavlink.dialects.v20 import ardupilotmega as mav

from shared.geo import to_gps

_ARDUPILOT_MODE_IDS = {
    "STABILIZE": 0,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}


class _ByteSink:
    """Adapter for pymavlink MAVLink.write() that captures serialized MAVLink 2 frames."""

    def __init__(self, send_fn) -> None:
        self._send_fn = send_fn

    def write(self, data: bytes) -> int:
        self._send_fn(data)
        return len(data)


class MissionPlannerBridge:
    """Send-only MAVLink 2 monitor bridge to Mission Planner (default 127.0.0.1:14550)."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 14550,
        origin: Sequence[float] | None = None,
        transport: Any = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.origin = [float(origin[0]), float(origin[1])] if origin is not None else None
        self._last_text: dict[int, str] = {}

        if transport is not None:
            self._sock = None
            self._send_fn = transport
        else:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            self._sock = sock
            self._send_fn = lambda data: sock.sendto(data, (self.host, self.port))

        self._encoders: dict[int, mav.MAVLink] = {}

    def _encoder_for(self, sysid: int) -> mav.MAVLink:
        enc = self._encoders.get(sysid)
        if enc is None:
            enc = mav.MAVLink(
                _ByteSink(self._send_fn),
                srcSystem=sysid,
                srcComponent=mav.MAV_COMP_ID_AUTOPILOT1,
            )
            self._encoders[sysid] = enc
        return enc

    def forward(self, status: dict[str, Any], *, wifi_alive: bool) -> bool:
        """Send one drone's LoRa status on while its Wi-Fi is down. `status` is the drone's entry in MissionState
        plus "drone". False if Wi-Fi works, or if the drone has not said its mode and whether it is armed."""
        custom_mode = _ARDUPILOT_MODE_IDS.get(status["mode"])
        if wifi_alive or custom_mode is None or status["armed"] is None:
            return False

        sysid = int(status["drone"])
        enc = self._encoder_for(sysid)
        base_mode = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if status["armed"]:
            base_mode |= mav.MAV_MODE_FLAG_SAFETY_ARMED
        enc.heartbeat_send(
            mav.MAV_TYPE_QUADROTOR,
            mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            custom_mode,
            mav.MAV_STATE_ACTIVE if status["armed"] else mav.MAV_STATE_STANDBY,
        )

        if self.origin and None not in (status["x"], status["y"], status["height"]):
            lat, lon = to_gps(status["x"], status["y"], self.origin)
            height_mm = round(status["height"] * 1000)  # LoRa carries no height above sea level, speed or heading
            enc.global_position_int_send(0, round(lat * 1e7), round(lon * 1e7), height_mm, height_mm, 0, 0, 0, 65535)

        if status["battery"] is not None:
            enc.sys_status_send(0, 0, 0, 0, 65535, -1, round(status["battery"]), 0, 0, 0, 0, 0, 0)

        note = status["error"] or status["state"]
        if note:
            text = f"[LORA] {note}"[:50]
            if self._last_text.get(sysid) != text:
                self._last_text[sysid] = text
                severity = mav.MAV_SEVERITY_WARNING if status["error"] else mav.MAV_SEVERITY_INFO
                enc.statustext_send(severity, text.encode("ascii", errors="replace"))
        return True

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None
