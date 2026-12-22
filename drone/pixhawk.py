"""MAVLink 2 interface to the Pixhawk through mavlink-router."""

from __future__ import annotations

import collections
import math
import os
import threading
import time
from typing import Any

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

from shared.geo import to_gps, to_metres
from shared.messages import MODES

SYSTEM_MODES = frozenset({"AUTO", "GUIDED", "RTL", "LAND", "SMART_RTL"})
POSE_WINDOW_S = 5.0
POSE_INTERVAL_US = 50000  # 20 Hz for GLOBAL_POSITION_INT and ATTITUDE
HEARTBEAT_OLD_S = 3.0
MIN_UNIX_USEC = 1.6e15  # ignore zero or pre-2020-09 SYSTEM_TIME dates
MAX_UNIX_USEC = 4.1e15  # ignore absurd post-2099 SYSTEM_TIME dates


class Pixhawk:
    """Thread-safe reader + command sender for one ArduCopter Pixhawk."""

    def __init__(
        self,
        connection: str | Any,
        *,
        drone_sysid: int,
        pi_sysid: int,
        origin: list[float] | None = None,
    ) -> None:
        self.drone_sysid = int(drone_sysid)
        self.pi_sysid = int(pi_sysid)
        self.origin = list(origin) if origin else None
        self._conn = (
            mavutil.mavlink_connection(connection, source_system=self.pi_sysid, source_component=1)
            if isinstance(connection, str)
            else connection
        )
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._ping_at = 0.0
        self._poses: collections.deque[dict[str, Any]] = collections.deque(maxlen=250)
        self._pilot_latched = False
        self.status: dict[str, Any] = {
            "heartbeat_at": 0.0,
            "armed": None,
            "mode": None,
            "gps_fix": 0,
            "lat": None,
            "lon": None,
            "height": None,
            "heading": 0.0,
            "roll": 0.0,
            "pitch": 0.0,
            "battery": None,
            "mission_seq": None,
            "prearm_ok": None,
            "echo_at": 0.0,
            "height_at": 0.0,
            "speed": None,
            "clock_offset": None,
        }

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._read_loop, name="pixhawk", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        try:
            self._conn.close()
        except Exception:
            pass

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._conn.recv_match(blocking=True, timeout=0.2)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            if msg.get_srcSystem() == self.drone_sysid and msg.get_srcComponent() == 1:
                self._ingest(msg, time.time())

    def _ingest(self, msg: Any, now: float) -> None:
        kind = msg.get_type()
        with self._lock:
            st = self.status
            if kind == "HEARTBEAT":
                armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                mode = MODES.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
                st["heartbeat_at"] = now
                st["armed"] = armed
                st["mode"] = mode
                if not armed:
                    self._pilot_latched = False
                elif mode not in SYSTEM_MODES:
                    self._pilot_latched = True
            elif kind == "GLOBAL_POSITION_INT":
                st["lat"] = msg.lat / 1e7
                st["lon"] = msg.lon / 1e7
                st["height"] = msg.relative_alt / 1000.0
                st["height_at"] = now
                st["speed"] = math.hypot(msg.vx, msg.vy) / 100.0
                if msg.hdg != 65535:
                    st["heading"] = msg.hdg / 100.0
                self._record_pose(now)
            elif kind == "ATTITUDE":
                st["roll"] = math.degrees(msg.roll)
                st["pitch"] = math.degrees(msg.pitch)
                self._record_pose(now)
            elif kind == "GPS_RAW_INT":
                st["gps_fix"] = int(msg.fix_type)
            elif kind == "SYS_STATUS":
                if msg.battery_remaining >= 0:
                    st["battery"] = int(msg.battery_remaining)
                prearm_bit = mav.MAV_SYS_STATUS_PREARM_CHECK
                st["prearm_ok"] = bool(msg.onboard_control_sensors_health & prearm_bit)
            elif kind == "BATTERY_STATUS" and msg.battery_remaining >= 0:
                st["battery"] = int(msg.battery_remaining)
            elif (kind == "COMMAND_ACK" and msg.command == mav.MAV_CMD_REQUEST_MESSAGE
                  and msg.result == mav.MAV_RESULT_ACCEPTED and msg.target_system == self.pi_sysid
                  and msg.target_component == 1):
                st["echo_at"] = now
            elif kind == "MISSION_CURRENT":
                st["mission_seq"] = int(msg.seq)
            elif kind == "SYSTEM_TIME":
                if MIN_UNIX_USEC < msg.time_unix_usec < MAX_UNIX_USEC:
                    st["clock_offset"] = msg.time_unix_usec / 1e6 - now

    def _record_pose(self, now: float) -> None:
        st = self.status
        if st["lat"] is None or st["lon"] is None or st["height"] is None:
            return
        self._poses.append({
            "time": now, "lat": st["lat"], "lon": st["lon"], "height": st["height"],
            "heading": st["heading"], "roll": st["roll"], "pitch": st["pitch"],
        })
        while self._poses and now - self._poses[0]["time"] > POSE_WINDOW_S:
            self._poses.popleft()

    def hears_pixhawk(self, now: float | None = None) -> bool:
        now = time.time() if now is None else now
        with self._lock:
            return self.status["heartbeat_at"] > 0 and now - self.status["heartbeat_at"] < HEARTBEAT_OLD_S

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            st = dict(self.status)
        if self.origin and st["lat"] is not None and st["lon"] is not None:
            st["x"], st["y"] = to_metres(st["lat"], st["lon"], self.origin)
        else:
            st["x"], st["y"] = None, None
        return st

    def position_at(self, ts: float) -> dict[str, Any] | None:
        """Return the closest pose recorded near `ts` (within 1 s), with local [x, y] if origin is set."""
        with self._lock:
            if not self._poses:
                return None
            pose = min(self._poses, key=lambda p: abs(p["time"] - ts))
        if abs(pose["time"] - ts) > 1.0:
            return None
        out = dict(pose)
        if self.origin:
            out["x"], out["y"] = to_metres(out["lat"], out["lon"], self.origin)
        else:
            out["x"], out["y"] = None, None
        return out

    def pilot_has_control(self) -> bool:
        with self._lock:
            return self._pilot_latched

    def gps_time(self) -> float | None:
        with self._lock:
            offset = self.status["clock_offset"]
        return None if offset is None else time.time() + offset

    def send_heartbeat(self) -> None:
        now = time.time()
        if now - self._ping_at >= 1.0:
            self._ping_at = now
            self._conn.mav.command_long_send(
                self.drone_sysid, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0, mav.MAVLINK_MSG_ID_HEARTBEAT,
                0, 0, 0, 0, 0, 0,
            )
            self._conn.mav.command_long_send(
                self.drone_sysid, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0, mav.MAVLINK_MSG_ID_SYSTEM_TIME,
                0, 0, 0, 0, 0, 0,
            )
            # Re-sent each second so a later GCS telemetry request cannot slow these down again.
            for msg_id in (mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, mav.MAVLINK_MSG_ID_ATTITUDE):
                self._conn.mav.command_long_send(
                    self.drone_sysid, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id,
                    POSE_INTERVAL_US, 0, 0, 0, 0, 0,
                )
        self._conn.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _set_mode(self, mode_name: str) -> None:
        mode_id = next(k for k, v in MODES.items() if v == mode_name)
        self._conn.mav.set_mode_send(self.drone_sysid, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)

    def _arm(self, flag: int) -> None:
        self._conn.mav.command_long_send(
            self.drone_sysid, 1, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, flag, 0, 0, 0, 0, 0, 0
        )

    def start_saved_mission(self) -> None:
        self._set_mode("AUTO")
        self._arm(1)

    def arm(self) -> None:
        self._set_mode("GUIDED")
        self._arm(1)

    def take_off(self, height_m: float) -> None:
        self._conn.mav.command_long_send(
            self.drone_sysid, 1, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, float(height_m)
        )

    def return_home(self) -> None:
        self._set_mode("RTL")

    def land(self) -> None:
        self._set_mode("LAND")

    def go_to(self, x: float, y: float, height_m: float) -> None:
        """Fly to local [x, y] metres from `self.origin` at `height_m` AGL in GUIDED mode."""
        if not self.origin:
            raise ValueError("Cannot go_to without pad origin")
        lat, lon = to_gps(x, y, self.origin)
        self._set_mode("GUIDED")
        self._conn.mav.set_position_target_global_int_send(
            0, self.drone_sysid, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000, round(lat * 1e7), round(lon * 1e7), float(height_m),
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    def move_by(self, right_m: float, ahead_m: float) -> None:
        """Body-frame horizontal offset (right, ahead) in GUIDED mode."""
        self._conn.mav.set_position_target_local_ned_send(
            0, self.drone_sysid, 1, mav.MAV_FRAME_BODY_OFFSET_NED,
            0b0000111111111000, float(ahead_m), float(right_m), 0.0,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    def resume_strip(self, wp_index: int) -> None:
        self.jump_to_strip(wp_index)
        self._set_mode("AUTO")

    def jump_to_strip(self, wp_index: int) -> None:
        self._conn.mav.mission_set_current_send(self.drone_sysid, 1, int(wp_index))

    def send_landing_target(self, angle_x: float, angle_y: float, distance_m: float) -> None:
        self._conn.mav.landing_target_send(
            int(time.time() * 1e6), 0, mav.MAV_FRAME_BODY_FRD,
            float(angle_x), float(angle_y), float(distance_m), 0.0, 0.0,
        )
