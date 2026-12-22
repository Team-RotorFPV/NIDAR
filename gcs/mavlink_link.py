"""Real MAVLink 2 interface for GCS -> Pixhawk communication.

Enforces:
- MAVLink 2 wire protocol with strict sysid, autopilot compid, target addressing, and mission_type checks
- Fresh heartbeat check and disarmed-only clear/upload (blocks if armed mid-transfer; never arms)
- Explicit transfer tracking so stale/premature ACKs cannot stand in for item transfer
- ArduPilot 4.6.3 read-back frame/loiter/home-slot equivalences
- Full DRONES.md parameter verification including aliases, units, fence bits, FS_GCS_TIMEOUT, and explicit Pi SYSID
- Non-blocking read_status() with HOME_POSITION and onboard prearm check health
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass, field
from typing import Any, Sequence

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

from shared.geo import to_gps

_SPATIAL_COMMANDS = {
    mav.MAV_CMD_NAV_WAYPOINT,
    mav.MAV_CMD_NAV_TAKEOFF,
    mav.MAV_CMD_NAV_LOITER_UNLIM,
    mav.MAV_CMD_NAV_LOITER_TIME,
    mav.MAV_CMD_NAV_LAND,
}
_REL_ALT_FRAMES = {mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT}
_STREAM_MESSAGE_IDS = (
    mav.MAVLINK_MSG_ID_SYS_STATUS,
    mav.MAVLINK_MSG_ID_GPS_RAW_INT,
    mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
    mav.MAVLINK_MSG_ID_BATTERY_STATUS,
    mav.MAVLINK_MSG_ID_HOME_POSITION,
)


def _ensure_mavlink2(conn: Any, source_system: int, source_component: int) -> None:
    """Guarantee the connection encodes MAVLink 2.0 without clobbering custom test transports."""
    cur_mav = getattr(conn, "mav", None)
    is_v2 = cur_mav is not None and getattr(mavutil.mavlink, "WIRE_PROTOCOL_VERSION", None) == "2.0"
    if not is_v2 or not isinstance(cur_mav, mav.MAVLink):
        conn.mav = mav.MAVLink(conn, srcSystem=source_system, srcComponent=source_component)
    conn.mav.srcSystem = source_system
    conn.mav.srcComponent = source_component
    conn.mav.robust_parsing = True


@dataclass
class DroneLink:
    """Handle to one drone's MAVLink 2 connection and cached telemetry."""

    conn: Any
    target_system: int
    target_component: int = mav.MAV_COMP_ID_AUTOPILOT1
    source_system: int = 255
    source_component: int = mav.MAV_COMP_ID_MISSIONPLANNER
    origin: list[float] | None = None
    status: dict[str, Any] = field(
        default_factory=lambda: {
            "sysid": None,
            "lat": None,
            "lon": None,
            "alt_msl_m": None,
            "alt_rel_m": None,
            "vx": None,
            "vy": None,
            "vz": None,
            "heading_deg": None,
            "home_lat": None,
            "home_lon": None,
            "home_alt_m": None,
            "home_set": False,
            "battery_v": None,
            "battery_a": None,
            "battery_pct": None,
            "battery_mah_used": None,
            "mode": None,
            "custom_mode": None,
            "armed": None,
            "prearm_ok": None,
            "gps_fix": None,
            "satellites": None,
            "errors": [],
            "statustexts": [],
            "last_heartbeat": None,
        }
    )

    def close(self) -> None:
        if hasattr(self.conn, "close"):
            self.conn.close()


@dataclass(frozen=True)
class VerifyResult:
    """Result of reading fence and mission back."""

    ok: bool
    fence_ok: bool
    mission_ok: bool
    errors: list[str]

    def __bool__(self) -> bool:
        return self.ok


@dataclass(frozen=True)
class SettingsCheckResult:
    """Result of Pixhawk parameter verification against DRONES.md."""

    ok: bool
    mismatches: dict[str, dict[str, Any]]
    missing: list[str]
    params: dict[str, float]

    def __bool__(self) -> bool:
        return self.ok


def request_telemetry(drone: DroneLink, rate_hz: float = 2.0) -> None:
    """Request telemetry streams and message intervals (non-blocking; needed for stock SITL)."""
    hz = max(1, int(round(rate_hz)))
    interval_us = int(round(1_000_000.0 / max(0.5, rate_hz)))
    if hasattr(drone.conn.mav, "request_data_stream_send"):
        drone.conn.mav.request_data_stream_send(
            drone.target_system,
            drone.target_component,
            mav.MAV_DATA_STREAM_ALL,
            hz,
            1,
        )
    if hasattr(drone.conn.mav, "command_long_send"):
        for msg_id in _STREAM_MESSAGE_IDS:
            drone.conn.mav.command_long_send(
                drone.target_system,
                drone.target_component,
                mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(msg_id),
                float(interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )


def connect(
    drone: str | dict[str, Any] | Any,
    *,
    target_system: int | None = None,
    target_component: int = mav.MAV_COMP_ID_AUTOPILOT1,
    source_system: int = 255,
    source_component: int = mav.MAV_COMP_ID_MISSIONPLANNER,
    origin: Sequence[float] | None = None,
    wait_hb: bool = False,
    request_streams: bool = True,
    timeout: float = 5.0,
) -> DroneLink:
    """Open a MAVLink 2 connection to one drone (or wrap an existing transport/peer)."""
    cfg_sysid = None
    address = drone
    if isinstance(drone, dict):
        cfg_sysid = drone.get("mavlink_id")
        address = drone.get("connection") or drone.get("address")
        if address is None:
            raise ValueError("Drone dict must include 'connection' or 'address'")

    sysid = int(target_system if target_system is not None else (cfg_sysid if cfg_sysid is not None else 1))
    conn = (
        mavutil.mavlink_connection(
            address,
            dialect="ardupilotmega",
            source_system=source_system,
            source_component=source_component,
        )
        if isinstance(address, str)
        else address
    )

    _ensure_mavlink2(conn, source_system, source_component)
    if hasattr(conn, "target_system"):
        conn.target_system = sysid
    if hasattr(conn, "target_component"):
        conn.target_component = target_component

    link = DroneLink(
        conn=conn,
        target_system=sysid,
        target_component=target_component,
        source_system=source_system,
        source_component=source_component,
        origin=[float(origin[0]), float(origin[1])] if origin is not None else None,
    )
    link.status["sysid"] = sysid

    if wait_hb:
        wait_heartbeat(link, timeout=timeout)
    if request_streams:
        request_telemetry(link)
    return link


def _process_message(drone: DroneLink, msg: Any) -> None:
    if msg is None or msg.get_type() == "BAD_DATA":
        return
    if msg.get_srcSystem() != drone.target_system:
        return

    src_comp = msg.get_srcComponent()
    mtype = msg.get_type()
    if mtype == "STATUSTEXT":
        if src_comp not in (drone.target_component, 0):
            return
    elif src_comp != drone.target_component:
        return

    st = drone.status
    if mtype == "HEARTBEAT":
        if msg.autopilot == mav.MAV_AUTOPILOT_INVALID:
            return
        st["armed"] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        st["custom_mode"] = int(msg.custom_mode)
        st["mode"] = mavutil.mode_string_v10(msg)
        st["last_heartbeat"] = time.monotonic()
    elif mtype == "GLOBAL_POSITION_INT":
        st["lat"] = msg.lat / 1e7
        st["lon"] = msg.lon / 1e7
        st["alt_msl_m"] = msg.alt / 1000.0
        st["alt_rel_m"] = msg.relative_alt / 1000.0
        st["vx"] = msg.vx / 100.0
        st["vy"] = msg.vy / 100.0
        st["vz"] = msg.vz / 100.0
        st["heading_deg"] = (msg.hdg / 100.0) if msg.hdg != 65535 else None
    elif mtype == "HOME_POSITION":
        st["home_lat"] = msg.latitude / 1e7
        st["home_lon"] = msg.longitude / 1e7
        st["home_alt_m"] = msg.altitude / 1000.0
        st["home_set"] = bool(msg.latitude != 0 or msg.longitude != 0)
    elif mtype == "SYS_STATUS":
        st["battery_v"] = (msg.voltage_battery / 1000.0) if msg.voltage_battery != 65535 else None
        st["battery_a"] = (msg.current_battery / 100.0) if msg.current_battery != -1 else None
        if msg.battery_remaining != -1:
            st["battery_pct"] = int(msg.battery_remaining)
        prearm = mav.MAV_SYS_STATUS_PREARM_CHECK
        if (msg.onboard_control_sensors_present & prearm) and (msg.onboard_control_sensors_enabled & prearm):
            st["prearm_ok"] = bool(msg.onboard_control_sensors_health & prearm)
    elif mtype == "BATTERY_STATUS":
        if getattr(msg, "current_consumed", -1) != -1:
            st["battery_mah_used"] = int(msg.current_consumed)
        if getattr(msg, "battery_remaining", -1) != -1:
            st["battery_pct"] = int(msg.battery_remaining)
    elif mtype == "GPS_RAW_INT":
        st["gps_fix"] = int(msg.fix_type)
        st["satellites"] = int(msg.satellites_visible)
    elif mtype == "STATUSTEXT":
        text = msg.text.decode("utf-8", errors="replace") if isinstance(msg.text, bytes) else msg.text
        text = text.rstrip("\x00").strip()
        st["statustexts"] = (st["statustexts"] + [{"severity": int(msg.severity), "text": text, "ts": time.monotonic()}])[-50:]
        if int(msg.severity) <= mav.MAV_SEVERITY_WARNING or "prearm" in text.lower():
            st["errors"] = (st["errors"] + [text])[-20:]


def read_status(drone: DroneLink, max_messages: int = 200) -> dict[str, Any]:
    """Non-blocking drain of pending MAVLink messages; returns a status snapshot."""
    for _ in range(max_messages):
        msg = drone.conn.recv_match(blocking=False)
        if msg is None:
            break
        _process_message(drone, msg)

    snap = dict(drone.status)
    snap["errors"] = list(drone.status["errors"])
    snap["statustexts"] = list(drone.status["statustexts"])
    return snap


def wait_heartbeat(drone: DroneLink, timeout: float = 5.0, *, min_ts: float | None = None) -> dict[str, Any]:
    """Wait (blocking, for setup workers) until a fresh autopilot HEARTBEAT arrives."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rem = max(0.01, deadline - time.monotonic())
        msg = drone.conn.recv_match(blocking=True, timeout=min(0.2, rem))
        if msg is not None:
            _process_message(drone, msg)
            hb_ts = drone.status["last_heartbeat"]
            if hb_ts is not None and (min_ts is None or hb_ts >= min_ts):
                return read_status(drone)
    raise TimeoutError(f"No fresh HEARTBEAT from sysid={drone.target_system} compid={drone.target_component}")


def _ensure_disarmed(drone: DroneLink, timeout: float = 3.0, max_hb_age_s: float = 2.0) -> None:
    """Require a fresh heartbeat confirming the drone is disarmed before clear/upload."""
    read_status(drone)
    now = time.monotonic()
    hb_ts = drone.status["last_heartbeat"]
    if hb_ts is None or (now - hb_ts) > max_hb_age_s:
        wait_heartbeat(drone, timeout=timeout, min_ts=now - 0.05)
    if drone.status["armed"] is not False:
        raise RuntimeError(f"Refusing plan modification: drone sysid={drone.target_system} is armed")


def _is_addressed_to_us(drone: DroneLink, msg: Any) -> bool:
    t_sys = getattr(msg, "target_system", None)
    t_comp = getattr(msg, "target_component", None)
    if t_sys is not None and t_sys not in (drone.source_system, 0):
        return False
    if t_comp is not None and t_comp not in (drone.source_component, 0):
        return False
    return True


def _recv_matching(
    drone: DroneLink,
    types: set[str],
    *,
    mission_type: int | None = None,
    timeout: float = 5.0,
) -> Any:
    """Receive next message matching expected sysid, autopilot compid, addressing, and mission_type."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rem = max(0.01, deadline - time.monotonic())
        msg = drone.conn.recv_match(blocking=True, timeout=min(0.2, rem))
        if msg is None:
            continue
        _process_message(drone, msg)
        if msg.get_srcSystem() != drone.target_system or msg.get_srcComponent() != drone.target_component:
            continue
        if msg.get_type() not in types:
            continue
        if mission_type is not None:
            if getattr(msg, "mission_type", None) != mission_type:
                continue
            if not _is_addressed_to_us(drone, msg):
                continue
        return msg
    raise TimeoutError(
        f"Timed out waiting for {sorted(types)} (mission_type={mission_type}) from sysid={drone.target_system}"
    )


def _clear_mission_type(drone: DroneLink, mission_type: int, timeout: float = 5.0) -> None:
    read_status(drone)
    drone.conn.mav.mission_clear_all_send(
        drone.target_system,
        drone.target_component,
        mission_type=mission_type,
    )
    ack = _recv_matching(drone, {"MISSION_ACK"}, mission_type=mission_type, timeout=timeout)
    if ack.type != mav.MAV_MISSION_ACCEPTED:
        raise RuntimeError(f"Mission clear rejected (mission_type={mission_type}, ack_type={ack.type})")


def clear_old_plans(drone: DroneLink, timeout: float = 5.0) -> None:
    """Clear both existing Auto mission and geofence from the Pixhawk (fresh disarmed HB required)."""
    _ensure_disarmed(drone, timeout=timeout)
    _clear_mission_type(drone, mav.MAV_MISSION_TYPE_MISSION, timeout=timeout)
    _clear_mission_type(drone, mav.MAV_MISSION_TYPE_FENCE, timeout=timeout)


def _build_fence_items(fence: Sequence[Sequence[float]], origin: Sequence[float] | None) -> list[dict[str, Any]]:
    pts = [[float(p[0]), float(p[1])] for p in fence]
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        raise ValueError("Fence must have at least 3 distinct vertices")
    gps_pts = [to_gps(p[0], p[1], origin) for p in pts] if origin is not None else pts
    n = len(gps_pts)
    return [
        {
            "seq": idx,
            "frame": mav.MAV_FRAME_GLOBAL,
            "command": mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            "current": 0,
            "autocontinue": 1,
            "param1": float(n),
            "param2": 0.0,
            "param3": 0.0,
            "param4": 0.0,
            "x": int(round(lat * 1e7)),
            "y": int(round(lon * 1e7)),
            "z": 0.0,
        }
        for idx, (lat, lon) in enumerate(gps_pts)
    ]


def _normalize_mission_items(mission: Sequence[dict[str, Any]], origin: Sequence[float] | None) -> list[dict[str, Any]]:
    if not mission:
        return []
    raw = [dict(item) for item in mission]
    if raw[0].get("role") != "home" and int(raw[0].get("seq", -1)) != 0:
        if origin is None:
            raise ValueError("origin is required to construct ArduPilot home slot 0")
        raw.insert(
            0,
            {
                "seq": 0,
                "command": mav.MAV_CMD_NAV_WAYPOINT,
                "frame": mav.MAV_FRAME_GLOBAL,
                "lat": float(origin[0]),
                "lon": float(origin[1]),
                "alt": 0.0,
                "role": "home",
            },
        )

    out: list[dict[str, Any]] = []
    for seq, item in enumerate(raw):
        cmd = int(item["command"])
        spatial = cmd in _SPATIAL_COMMANDS
        default_frame = mav.MAV_FRAME_GLOBAL if (seq == 0 or not spatial) else mav.MAV_FRAME_GLOBAL_RELATIVE_ALT
        frame = int(item.get("frame", default_frame))
        if spatial:
            if "lat" in item and "lon" in item and (item["lat"] != 0.0 or item["lon"] != 0.0 or origin is None):
                lat, lon = float(item["lat"]), float(item["lon"])
            elif "x" in item and "y" in item and origin is not None:
                lat, lon = to_gps(float(item["x"]), float(item["y"]), origin)
            elif "lat" in item and "lon" in item:
                lat, lon = float(item["lat"]), float(item["lon"])
            else:
                raise ValueError(f"Mission item seq={seq} missing coordinates and origin")
            x_i, y_i = int(round(lat * 1e7)), int(round(lon * 1e7))
        else:
            x_i, y_i = 0, 0
        out.append(
            {
                "seq": seq,
                "frame": frame,
                "command": cmd,
                "current": 1 if seq == 1 else 0,
                "autocontinue": int(item.get("autocontinue", 1)),
                "param1": float(item.get("param1", 0.0)),
                "param2": float(item.get("param2", 0.0)),
                "param3": float(item.get("param3", 0.0)),
                "param4": float(item.get("param4", 0.0)),
                "x": x_i,
                "y": y_i,
                "z": float(item.get("alt", item.get("z", 0.0))),
            }
        )
    return out


def _upload_items(drone: DroneLink, items: Sequence[dict[str, Any]], mission_type: int, timeout: float) -> None:
    read_status(drone)
    drone.conn.mav.mission_count_send(
        drone.target_system,
        drone.target_component,
        len(items),
        mission_type=mission_type,
    )
    sent_seqs: set[int] = set()
    deadline = time.monotonic() + timeout
    while True:
        if drone.status["armed"] is not False:
            raise RuntimeError(f"Aborting upload: drone sysid={drone.target_system} armed mid-transfer")
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError(f"Upload timed out (mission_type={mission_type}) for sysid={drone.target_system}")
        msg = _recv_matching(
            drone,
            {"MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"},
            mission_type=mission_type,
            timeout=rem,
        )
        if drone.status["armed"] is not False:
            raise RuntimeError(f"Aborting upload: drone sysid={drone.target_system} armed mid-transfer")

        if msg.get_type() == "MISSION_ACK":
            if msg.type != mav.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"Upload rejected (mission_type={mission_type}, ack_type={msg.type})")
            if len(sent_seqs) != len(items):
                raise RuntimeError(
                    f"Premature MISSION_ACK (mission_type={mission_type}) after {len(sent_seqs)}/{len(items)} items"
                )
            return

        seq = int(msg.seq)
        if seq < 0 or seq >= len(items):
            raise RuntimeError(f"Peer requested out-of-range seq={seq} (count={len(items)})")
        it = items[seq]
        drone.conn.mav.mission_item_int_send(
            drone.target_system,
            drone.target_component,
            it["seq"],
            it["frame"],
            it["command"],
            it["current"],
            it["autocontinue"],
            it["param1"],
            it["param2"],
            it["param3"],
            it["param4"],
            it["x"],
            it["y"],
            it["z"],
            mission_type=mission_type,
        )
        sent_seqs.add(seq)


def upload_fence(
    drone: DroneLink,
    fence: Sequence[Sequence[float]],
    origin: Sequence[float] | None = None,
    timeout: float = 5.0,
) -> None:
    """Upload an inclusion polygon fence over MAVLink 2 (disarmed only)."""
    _ensure_disarmed(drone, timeout=timeout)
    orig = origin if origin is not None else drone.origin
    _upload_items(drone, _build_fence_items(fence, orig), mav.MAV_MISSION_TYPE_FENCE, timeout=timeout)


def upload_mission(
    drone: DroneLink,
    mission: Sequence[dict[str, Any]],
    origin: Sequence[float] | None = None,
    timeout: float = 10.0,
) -> None:
    """Upload an Auto mission (with ArduPilot home slot 0) over MAVLink 2 (disarmed only)."""
    _ensure_disarmed(drone, timeout=timeout)
    if not mission:
        _clear_mission_type(drone, mav.MAV_MISSION_TYPE_MISSION, timeout=timeout)
        return
    orig = origin if origin is not None else drone.origin
    _upload_items(drone, _normalize_mission_items(mission, orig), mav.MAV_MISSION_TYPE_MISSION, timeout=timeout)


def _download_items(drone: DroneLink, mission_type: int, timeout: float) -> list[Any]:
    read_status(drone)
    drone.conn.mav.mission_request_list_send(
        drone.target_system,
        drone.target_component,
        mission_type=mission_type,
    )
    count_msg = _recv_matching(drone, {"MISSION_COUNT"}, mission_type=mission_type, timeout=timeout)
    count = int(count_msg.count)
    received: list[Any] = []
    for seq in range(count):
        drone.conn.mav.mission_request_int_send(
            drone.target_system,
            drone.target_component,
            seq,
            mission_type=mission_type,
        )
        item = _recv_matching(drone, {"MISSION_ITEM_INT"}, mission_type=mission_type, timeout=timeout)
        if int(item.seq) != seq:
            raise RuntimeError(f"Read-back seq mismatch: expected {seq}, got {item.seq}")
        received.append(item)
    drone.conn.mav.mission_ack_send(
        drone.target_system,
        drone.target_component,
        mav.MAV_MISSION_ACCEPTED,
        mission_type=mission_type,
    )
    return received


def _frames_equivalent(expected_frame: int, actual_frame: int, command: int) -> bool:
    if command in _SPATIAL_COMMANDS:
        if expected_frame in _REL_ALT_FRAMES:
            return actual_frame in _REL_ALT_FRAMES
        return actual_frame == expected_frame
    return actual_frame in (mav.MAV_FRAME_GLOBAL, expected_frame)


def verify(
    drone: DroneLink,
    fence: Sequence[Sequence[float]],
    mission: Sequence[dict[str, Any]],
    origin: Sequence[float] | None = None,
    timeout: float = 10.0,
) -> VerifyResult:
    """Read back fence and mission from Pixhawk and compare every item."""
    orig = origin if origin is not None else drone.origin
    errors: list[str] = []

    expected_fence = _build_fence_items(fence, orig)
    actual_fence = _download_items(drone, mav.MAV_MISSION_TYPE_FENCE, timeout=timeout)
    fence_ok = len(actual_fence) == len(expected_fence)
    if not fence_ok:
        errors.append(f"Fence count mismatch: expected {len(expected_fence)}, got {len(actual_fence)}")
    else:
        for exp, act in zip(expected_fence, actual_fence):
            if int(act.command) != exp["command"] or abs(float(act.param1) - exp["param1"]) > 0.1:
                fence_ok = False
                errors.append(f"Fence seq {exp['seq']} command/count mismatch")
            if abs(int(act.x) - exp["x"]) > 10 or abs(int(act.y) - exp["y"]) > 10:
                fence_ok = False
                errors.append(f"Fence seq {exp['seq']} coordinate mismatch")

    expected_mission = _normalize_mission_items(mission, orig)
    actual_mission = _download_items(drone, mav.MAV_MISSION_TYPE_MISSION, timeout=timeout)
    mission_ok = len(actual_mission) == len(expected_mission)
    if not mission_ok:
        errors.append(f"Mission count mismatch: expected {len(expected_mission)}, got {len(actual_mission)}")
    else:
        for exp, act in zip(expected_mission, actual_mission):
            seq = exp["seq"]
            if int(act.command) != exp["command"]:
                mission_ok = False
                errors.append(f"Mission seq {seq} command mismatch: {act.command} != {exp['command']}")
                continue
            if seq == 0:
                continue  # Home slot carries individual EKF GPS (or 0 until set)

            if not _frames_equivalent(exp["frame"], int(act.frame), exp["command"]):
                mission_ok = False
                errors.append(f"Mission seq {seq} frame mismatch: {act.frame} != {exp['frame']}")
            for pname in ("param1", "param2", "param3", "param4"):
                act_p, exp_p = float(getattr(act, pname)), exp[pname]
                if (
                    pname == "param3"
                    and exp["command"] in (mav.MAV_CMD_NAV_LOITER_UNLIM, mav.MAV_CMD_NAV_LOITER_TIME)
                    and exp_p == 0.0
                    and act_p in (0.0, 1.0)
                ):
                    continue
                if abs(act_p - exp_p) > 1e-2:
                    mission_ok = False
                    errors.append(f"Mission seq {seq} {pname} mismatch: {act_p} != {exp_p}")
            if exp["command"] in _SPATIAL_COMMANDS:
                if abs(int(act.x) - exp["x"]) > 10 or abs(int(act.y) - exp["y"]) > 10:
                    mission_ok = False
                    errors.append(f"Mission seq {seq} coordinate mismatch")
                if abs(float(act.z) - exp["z"]) > 0.05:
                    mission_ok = False
                    errors.append(f"Mission seq {seq} altitude mismatch: {act.z} != {exp['z']}")

    return VerifyResult(
        ok=fence_ok and mission_ok,
        fence_ok=fence_ok,
        mission_ok=mission_ok,
        errors=errors,
    )


def _request_param(drone: DroneLink, name: str, timeout: float = 1.5) -> float | None:
    drone.conn.mav.param_request_read_send(
        drone.target_system,
        drone.target_component,
        name.encode("ascii"),
        -1,
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rem = max(0.01, deadline - time.monotonic())
        msg = drone.conn.recv_match(blocking=True, timeout=min(0.2, rem))
        if msg is None:
            continue
        _process_message(drone, msg)
        if msg.get_srcSystem() != drone.target_system or msg.get_srcComponent() != drone.target_component:
            continue
        if msg.get_type() != "PARAM_VALUE":
            continue
        pid = msg.param_id.decode("ascii", errors="replace") if isinstance(msg.param_id, bytes) else msg.param_id
        if pid.rstrip("\x00") == name:
            return float(msg.param_value)
    return None


CARRIER_SPEED = [("WPNAV_SPEED", 100.0), ("WP_SPD", 1.0)]  # cm/s, and m/s in newer ArduPilot versions


def write_carrier_speed(drone: DroneLink, speed_mps: float) -> None:
    """Give the X8's Pixhawk the speed of the plan. Only while disarmed. check_settings() reports it if this did not work.

    The scouts get their speed with their mission. This is the only setting that the GCS writes.
    """
    for name, scale in CARRIER_SPEED:
        value = _request_param(drone, name)
        if value is None:
            continue
        for _ in range(3):
            if value is not None and abs(value / scale - speed_mps) < 0.01:
                return
            if drone.status["armed"] is not False:
                raise RuntimeError("it is armed")
            drone.conn.mav.param_set_send(drone.target_system, drone.target_component, name.encode("ascii"),
                                          speed_mps * scale, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            value = _request_param(drone, name)
        return


def expected_pixhawk_params(
    drone_cfg: dict[str, Any],
    mission_cfg: dict[str, Any],
    pi_sysid: int,
    *,
    gcs_sysid: int = 255,
) -> list[dict[str, Any]]:
    """Build parameter rules from DRONES.md, including aliases, units, fence bits, and explicit Pi SYSID."""
    sysid = int(drone_cfg["mavlink_id"])
    if int(pi_sysid) <= 0 or int(pi_sysid) in (sysid, gcs_sysid):
        raise ValueError("pi_sysid must be an explicit positive ID distinct from drone and laptop GCS sysids")

    m = mission_cfg
    height_m = float(drone_cfg["height_m"])
    batt_mah = float(drone_cfg["battery"]["mah"])
    low_pct = float(m["battery_low_pct"])
    crt_pct = float(m["battery_critical_pct"])

    rules: list[dict[str, Any]] = [
        {"names": [("MAV_SYSID", 1.0), ("SYSID_THISMAV", 1.0)], "expected": float(sysid), "tol": 0.01},
        {"names": [("MAV_GCS_SYSID", 1.0), ("SYSID_MYGCS", 1.0)], "expected": float(pi_sysid), "tol": 0.01},
        {"names": [("FS_GCS_ENABLE", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("FS_GCS_TIMEOUT", 1.0)], "expected": 5.0, "tol": 0.1},
        {"names": [("FS_OPTIONS", 1.0)], "expected": 13.0, "tol": 0.01},
        {"names": [("RTL_ALT", 100.0), ("RTL_ALT_M", 1.0)], "expected": height_m, "tol": 0.5},
        {"names": [("RTL_ALT_FINAL", 100.0), ("RTL_ALT_FINAL_M", 1.0)], "expected": 0.0, "tol": 0.05},
        {"names": [("BATT_LOW_MAH", 1.0)], "expected": round(batt_mah * low_pct / 100.0, 1), "tol": 50.0},
        {"names": [("BATT_CRT_MAH", 1.0)], "expected": round(batt_mah * crt_pct / 100.0, 1), "tol": 50.0},
        {"names": [("BATT_LOW_VOLT", 1.0)], "expected": m["battery_low_v"], "tol": 0.2},
        {"names": [("BATT_CRT_VOLT", 1.0)], "expected": m["battery_critical_v"], "tol": 0.2},
        {"names": [("BATT_FS_LOW_ACT", 1.0)], "expected": 2.0, "tol": 0.01},
        {"names": [("BATT_FS_CRT_ACT", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("FENCE_ENABLE", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("FENCE_TYPE", 1.0)], "validator": lambda v: (int(round(v)) & 4) != 0, "expected": "polygon bit (4)"},
        {"names": [("FENCE_ACTION", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("PLND_ENABLED", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("PLND_TYPE", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("PLND_STRICT", 1.0)], "expected": 1.0, "tol": 0.01},
        {"names": [("PLND_RET_MAX", 1.0)], "expected": 2.0, "tol": 0.01},
    ]
    if drone_cfg.get("role") == "scout":
        rules.append({"names": [("AUTO_OPTIONS", 1.0)], "expected": 3.0, "tol": 0.01})
    elif drone_cfg.get("role") == "carrier":
        rules.append({"names": CARRIER_SPEED, "expected": float(drone_cfg["speed_mps"]), "tol": 0.1})
    return rules


def check_settings(
    drone: DroneLink,
    drone_cfg: dict[str, Any],
    mission_cfg: dict[str, Any],
    *,
    pi_sysid: int,
    timeout: float = 1.5,
) -> SettingsCheckResult:
    """Read and verify Pixhawk parameters against DRONES.md (aliases, units, fence bits, explicit Pi SYSID)."""
    rules = expected_pixhawk_params(
        drone_cfg, mission_cfg=mission_cfg, pi_sysid=pi_sysid, gcs_sysid=drone.source_system
    )
    params: dict[str, float] = {}
    mismatches: dict[str, dict[str, Any]] = {}
    missing: list[str] = []

    for rule in rules:
        found_name: str | None = None
        raw_val: float | None = None
        scale = 1.0
        for pname, pscale in rule["names"]:
            val = _request_param(drone, pname, timeout=timeout)
            if val is not None:
                found_name, raw_val, scale = pname, val, pscale
                params[pname] = val
                break

        if found_name is None or raw_val is None:
            missing.append(rule["names"][0][0])
            continue

        scaled_val = raw_val / scale
        validator = rule.get("validator")
        if validator is not None:
            if not validator(scaled_val):
                mismatches[found_name] = {"actual": raw_val, "expected": rule["expected"]}
        elif abs(scaled_val - rule["expected"]) > rule["tol"]:
            mismatches[found_name] = {
                "actual": raw_val,
                "expected": rule["expected"] * scale,
                "scaled_actual": scaled_val,
                "scaled_expected": rule["expected"],
            }

    return SettingsCheckResult(ok=not mismatches and not missing, mismatches=mismatches, missing=missing, params=params)
