"""Tests for gcs.mavlink_link and gcs.mission_planner_bridge using SITL-faithful fake peers."""

from __future__ import annotations

import os
from collections import deque
from pathlib import Path
from typing import Any

import pytest

os.environ.setdefault("MAVLINK20", "1")

from pymavlink.dialects.v20 import ardupilotmega as mav

from gcs.mavlink_link import (
    check_settings,
    clear_old_plans,
    connect,
    read_status,
    upload_fence,
    upload_mission,
    verify,
    write_carrier_speed,
)
from gcs.mission_planner_bridge import MissionPlannerBridge
from gcs.mission_state import new_drone
from gcs.planner import make_plan
from shared.settings import load_mission_bundle

ORIGIN = [12.9716, 79.1586]
REF_BOUNDARY_XY = [
    [-200.0, -6.0],
    [200.0, -6.0],
    [200.0, 244.0],
    [-200.0, 244.0],
    [-200.0, -6.0],
]


class _QueueSink:
    def __init__(self, q: deque[bytes]) -> None:
        self.q = q

    def write(self, data: bytes) -> int:
        self.q.append(bytes(data))
        return len(data)


class FakeArduPilotPeer:
    """In-memory MAVLink 2 ArduPilot 4.6.3 SITL-faithful peer."""

    def __init__(
        self,
        sysid: int = 1,
        *,
        armed: bool = False,
        params: dict[str, float] | None = None,
        sitl_normalize: bool = True,
        home_gps: tuple[float, float] | None = None,
        corrupt_readback: bool = False,
        premature_ack: bool = False,
        arm_after_items: int | None = None,
    ) -> None:
        self.sysid = sysid
        self.compid = mav.MAV_COMP_ID_AUTOPILOT1
        self.armed = armed
        self.params = dict(params or {})
        self.sitl_normalize = sitl_normalize
        self.home_gps = home_gps
        self.corrupt_readback = corrupt_readback
        self.premature_ack = premature_ack
        self.arm_after_items = arm_after_items

        self.gcs_to_peer: deque[bytes] = deque()
        self.peer_to_gcs: deque[bytes] = deque()

        self.peer_mav = mav.MAVLink(_QueueSink(self.peer_to_gcs), srcSystem=sysid, srcComponent=self.compid)
        self.peer_parser = mav.MAVLink(None)
        self.peer_parser.robust_parsing = True
        self.gcs_parser = mav.MAVLink(None)
        self.gcs_parser.robust_parsing = True

        self.missions: dict[int, list[dict[str, Any]]] = {
            mav.MAV_MISSION_TYPE_MISSION: [],
            mav.MAV_MISSION_TYPE_FENCE: [],
        }
        self._upload_buf: dict[int, list[dict[str, Any]]] = {}
        self._upload_expected_count: dict[int, int] = {}
        self.received_gcs_msgs: list[Any] = []
        self.refuse_params: set[str] = set()

    def send_heartbeat(self, sysid: int | None = None, compid: int | None = None, armed: bool | None = None) -> None:
        sid = self.sysid if sysid is None else sysid
        cid = self.compid if compid is None else compid
        is_armed = self.armed if armed is None else armed
        enc = mav.MAVLink(_QueueSink(self.peer_to_gcs), srcSystem=sid, srcComponent=cid)
        base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if is_armed else 0)
        enc.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base, 3, mav.MAV_STATE_STANDBY)

    def _handle_gcs_packet(self, msg: Any) -> None:
        self.received_gcs_msgs.append(msg)
        mtype = msg.get_type()
        if mtype == "MISSION_CLEAR_ALL":
            mt = int(getattr(msg, "mission_type", mav.MAV_MISSION_TYPE_MISSION))
            self.missions[mt] = []
            self.peer_mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), mav.MAV_MISSION_ACCEPTED, mission_type=mt)
        elif mtype == "MISSION_COUNT":
            mt = int(getattr(msg, "mission_type", mav.MAV_MISSION_TYPE_MISSION))
            cnt = int(msg.count)
            self._upload_expected_count[mt] = cnt
            self._upload_buf[mt] = []
            if mt == mav.MAV_MISSION_TYPE_MISSION:
                # Decoy packets: wrong sysid, wrong compid, wrong target_system, wrong mission_type
                mav.MAVLink(_QueueSink(self.peer_to_gcs), srcSystem=self.sysid + 50, srcComponent=1).mission_ack_send(
                    255, 190, mav.MAV_MISSION_DENIED, mission_type=mt
                )
                mav.MAVLink(_QueueSink(self.peer_to_gcs), srcSystem=self.sysid, srcComponent=191).mission_ack_send(
                    255, 190, mav.MAV_MISSION_DENIED, mission_type=mt
                )
                self.peer_mav.mission_ack_send(200, 190, mav.MAV_MISSION_ACCEPTED, mission_type=mt)
                self.peer_mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), 0, mission_type=mav.MAV_MISSION_TYPE_FENCE)
            if self.premature_ack and cnt > 0:
                self.peer_mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), mav.MAV_MISSION_ACCEPTED, mission_type=mt)
                return
            if cnt == 0:
                self.missions[mt] = []
                self.peer_mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), mav.MAV_MISSION_ACCEPTED, mission_type=mt)
            else:
                self.peer_mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), 0, mission_type=mt)
        elif mtype == "MISSION_ITEM_INT":
            mt = int(getattr(msg, "mission_type", mav.MAV_MISSION_TYPE_MISSION))
            buf = self._upload_buf[mt]
            it = {
                "seq": int(msg.seq),
                "frame": int(msg.frame),
                "command": int(msg.command),
                "current": int(msg.current),
                "autocontinue": int(msg.autocontinue),
                "param1": float(msg.param1),
                "param2": float(msg.param2),
                "param3": float(msg.param3),
                "param4": float(msg.param4),
                "x": int(msg.x),
                "y": int(msg.y),
                "z": float(msg.z),
            }
            if self.sitl_normalize and mt == mav.MAV_MISSION_TYPE_MISSION:
                if it["seq"] == 0:
                    it["frame"] = mav.MAV_FRAME_GLOBAL
                    if self.home_gps is None:
                        it["x"], it["y"], it["z"] = 0, 0, 0.0
                    else:
                        it["x"] = int(round(self.home_gps[0] * 1e7))
                        it["y"] = int(round(self.home_gps[1] * 1e7))
                        it["z"] = 600.0
                elif it["command"] == mav.MAV_CMD_DO_CHANGE_SPEED:
                    it["frame"] = mav.MAV_FRAME_GLOBAL
                elif it["command"] in (mav.MAV_CMD_NAV_LOITER_UNLIM, mav.MAV_CMD_NAV_LOITER_TIME) and it["param3"] == 0.0:
                    it["param3"] = 1.0
                elif it["frame"] == mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
                    it["frame"] = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT

            buf.append(it)
            if self.arm_after_items is not None and len(buf) >= self.arm_after_items:
                self.armed = True
                self.send_heartbeat(armed=True)

            if len(buf) < self._upload_expected_count[mt]:
                self.peer_mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), len(buf), mission_type=mt)
            else:
                self.missions[mt] = list(buf)
                self.peer_mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), mav.MAV_MISSION_ACCEPTED, mission_type=mt)
        elif mtype == "MISSION_REQUEST_LIST":
            mt = int(getattr(msg, "mission_type", mav.MAV_MISSION_TYPE_MISSION))
            self.peer_mav.mission_count_send(msg.get_srcSystem(), msg.get_srcComponent(), len(self.missions[mt]), mission_type=mt)
        elif mtype == "MISSION_REQUEST_INT":
            mt = int(getattr(msg, "mission_type", mav.MAV_MISSION_TYPE_MISSION))
            seq = int(msg.seq)
            it = dict(self.missions[mt][seq])
            if self.corrupt_readback and seq == len(self.missions[mt]) - 1:
                it["x"] += 50000
            self.peer_mav.mission_item_int_send(
                msg.get_srcSystem(), msg.get_srcComponent(),
                it["seq"], it["frame"], it["command"], it["current"], it["autocontinue"],
                it["param1"], it["param2"], it["param3"], it["param4"], it["x"], it["y"], it["z"],
                mission_type=mt,
            )
        elif mtype == "PARAM_SET":
            if msg.param_id in self.params and msg.param_id not in self.refuse_params:
                self.params[msg.param_id] = float(msg.param_value)
        elif mtype == "PARAM_REQUEST_READ":
            pid = msg.param_id.decode("ascii", errors="replace") if isinstance(msg.param_id, bytes) else msg.param_id
            pid = pid.rstrip("\x00")
            if pid in self.params:
                self.peer_mav.param_value_send(pid.encode("ascii"), float(self.params[pid]), mav.MAV_PARAM_TYPE_REAL32, len(self.params), 0)

    def _pump(self) -> None:
        while self.gcs_to_peer:
            raw = self.gcs_to_peer.popleft()
            assert raw[0] == 0xFD, f"Expected MAVLink 2 start byte 0xFD, got {raw[0]:#x}"
            for byte in raw:
                msg = self.peer_parser.parse_char(bytes([byte]))
                if msg is not None and msg.get_type() != "BAD_DATA":
                    self._handle_gcs_packet(msg)


class FakeConn:
    """pymavlink-compatible transport connected to a FakeArduPilotPeer."""

    def __init__(self, peer: FakeArduPilotPeer) -> None:
        self.peer = peer
        self.mav = mav.MAVLink(_QueueSink(peer.gcs_to_peer), srcSystem=255, srcComponent=190)
        self.mav.robust_parsing = True
        self._msg_queue: deque[Any] = deque()

    def recv_match(self, blocking: bool = False, timeout: float = 0.0) -> Any:
        self.peer._pump()
        while self.peer.peer_to_gcs:
            raw = self.peer.peer_to_gcs.popleft()
            assert raw[0] == 0xFD
            for byte in raw:
                msg = self.peer.gcs_parser.parse_char(bytes([byte]))
                if msg is not None and msg.get_type() != "BAD_DATA":
                    self._msg_queue.append(msg)
        return self._msg_queue.popleft() if self._msg_queue else None


def _params_for_drone(drone_cfg: dict[str, Any], mission_cfg: dict[str, Any], *, legacy_aliases: bool = False):
    sysid = int(drone_cfg["mavlink_id"])
    batt_mah = float(drone_cfg["battery"]["mah"])
    p = {
        "FS_GCS_ENABLE": 1.0,
        "FS_GCS_TIMEOUT": 5.0,
        "FS_OPTIONS": 13.0,
        "RTL_ALT_FINAL": 0.0,
        "BATT_LOW_MAH": batt_mah * mission_cfg["battery_low_pct"] / 100.0,
        "BATT_CRT_MAH": batt_mah * mission_cfg["battery_critical_pct"] / 100.0,
        "BATT_LOW_VOLT": 19.5,
        "BATT_CRT_VOLT": 18.0,
        "BATT_FS_LOW_ACT": 2.0,
        "BATT_FS_CRT_ACT": 1.0,
        "FENCE_ENABLE": 1.0,
        "FENCE_TYPE": 7.0,  # alt + circle + polygon (bit 2 = 4)
        "FENCE_ACTION": 1.0,
        "PLND_ENABLED": 1.0,
        "PLND_TYPE": 1.0,
        "PLND_STRICT": 1.0,
        "PLND_RET_MAX": 2.0,
    }
    if legacy_aliases:
        p["SYSID_THISMAV"] = float(sysid)
        p["SYSID_MYGCS"] = 250.0
        p["RTL_ALT_M"] = float(drone_cfg["height_m"])
        if drone_cfg["role"] == "carrier":
            p["WP_SPD"] = float(drone_cfg["speed_mps"])
    else:
        p["MAV_SYSID"] = float(sysid)
        p["MAV_GCS_SYSID"] = 250.0
        p["RTL_ALT"] = float(drone_cfg["height_m"]) * 100.0
        if drone_cfg["role"] == "carrier":
            p["WPNAV_SPEED"] = float(drone_cfg["speed_mps"]) * 100.0
    if drone_cfg["role"] == "scout":
        p["AUTO_OPTIONS"] = 3.0
    return p


def test_read_status_home_prearm_and_stream_request():
    peer = FakeArduPilotPeer(sysid=1, armed=False)
    link = connect(FakeConn(peer), target_system=1, origin=ORIGIN)

    # connect() should have requested data streams / message intervals
    peer._pump()
    sent_types = {m.get_type() for m in peer.received_gcs_msgs}
    assert "REQUEST_DATA_STREAM" in sent_types or "COMMAND_LONG" in sent_types

    # Wrong sysid or non-autopilot compid must be ignored
    peer.send_heartbeat(sysid=2, armed=True)
    peer.send_heartbeat(sysid=1, compid=191, armed=True)
    assert read_status(link)["armed"] is None

    peer.send_heartbeat(sysid=1, compid=1, armed=False)
    prearm = mav.MAV_SYS_STATUS_PREARM_CHECK
    peer.peer_mav.sys_status_send(prearm, prearm, prearm, 0, 22400, 1500, 88, 0, 0, 0, 0, 0, 0)
    peer.peer_mav.home_position_send(int(12.97161 * 1e7), int(79.15861 * 1e7), 600000, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0)
    st = read_status(link)
    assert st["armed"] is False
    assert st["prearm_ok"] is True
    assert st["home_set"] is True
    assert st["home_lat"] == pytest.approx(12.97161, abs=1e-6)


def test_clear_upload_and_verify():
    settings, drones = load_mission_bundle()
    plan = make_plan(REF_BOUNDARY_XY, ORIGIN, settings, drones)

    # 1. ArduPilot's own changes to the items pass
    peer1 = FakeArduPilotPeer(sysid=1, armed=False, sitl_normalize=True, home_gps=None)
    peer1.send_heartbeat()
    link1 = connect(FakeConn(peer1), target_system=1, origin=ORIGIN)
    clear_old_plans(link1)
    upload_fence(link1, plan["fence"])
    upload_mission(link1, plan["missions"]["1"])
    res1 = verify(link1, plan["fence"], plan["missions"]["1"])
    assert res1, res1.errors

    # 2. Premature ACK cannot stand in for transfer!
    peer_premature = FakeArduPilotPeer(sysid=1, armed=False, premature_ack=True)
    peer_premature.send_heartbeat()
    link_pre = connect(FakeConn(peer_premature), target_system=1, origin=ORIGIN)
    with pytest.raises(RuntimeError, match="Premature MISSION_ACK"):
        upload_mission(link_pre, plan["missions"]["1"])

    # 3. Arming mid-transfer aborts upload!
    peer_arm_mid = FakeArduPilotPeer(sysid=1, armed=False, arm_after_items=3)
    peer_arm_mid.send_heartbeat()
    link_mid = connect(FakeConn(peer_arm_mid), target_system=1, origin=ORIGIN)
    with pytest.raises(RuntimeError, match="armed"):
        upload_mission(link_mid, plan["missions"]["1"])

    # 4. Tampered read-back fails verify
    peer_bad = FakeArduPilotPeer(sysid=1, armed=False, corrupt_readback=True)
    peer_bad.send_heartbeat()
    link_bad = connect(FakeConn(peer_bad), target_system=1, origin=ORIGIN)
    upload_fence(link_bad, plan["fence"])
    upload_mission(link_bad, plan["missions"]["1"])
    assert not verify(link_bad, plan["fence"], plan["missions"]["1"])


def test_disarmed_only_and_no_arming():
    settings, drones = load_mission_bundle()
    plan = make_plan(REF_BOUNDARY_XY, ORIGIN, settings, drones)
    peer = FakeArduPilotPeer(sysid=1, armed=True)
    peer.send_heartbeat()
    link = connect(FakeConn(peer), target_system=1, origin=ORIGIN)

    with pytest.raises(RuntimeError, match="armed"):
        clear_old_plans(link)
    with pytest.raises(RuntimeError, match="armed"):
        upload_fence(link, plan["fence"])
    with pytest.raises(RuntimeError, match="armed"):
        upload_mission(link, plan["missions"]["1"])

    src = (Path(__file__).resolve().parent.parent / "gcs" / "mavlink_link.py").read_text(encoding="utf-8")
    assert "MAV_CMD_COMPONENT_ARM_DISARM" not in src


def test_check_settings_fence_bits_timeout_aliases_and_explicit_pi_sysid():
    settings, drones = load_mission_bundle()
    p1 = _params_for_drone(drones["1"], settings, legacy_aliases=False)
    link1 = connect(FakeConn(FakeArduPilotPeer(sysid=1, params=p1)), target_system=1)
    res1 = check_settings(link1, drones["1"], settings, pi_sysid=250)
    assert res1, f"mismatches={res1.mismatches}, missing={res1.missing}"

    p3 = _params_for_drone(drones["3"], settings, legacy_aliases=True)
    link3 = connect(FakeConn(FakeArduPilotPeer(sysid=3, params=p3)), target_system=3)
    res3 = check_settings(link3, drones["3"], settings, pi_sysid=250)
    assert res3, f"mismatches={res3.mismatches}, missing={res3.missing}"

    # Must reject laptop default 255 or drone sysid as pi_sysid
    with pytest.raises(ValueError):
        check_settings(link1, drones["1"], settings, pi_sysid=255)
    with pytest.raises(ValueError):
        check_settings(link1, drones["1"], settings, pi_sysid=1)

    # Wrong FENCE_TYPE (no polygon bit 4), wrong FS_GCS_TIMEOUT, wrong RTL_ALT unit
    p_bad = dict(p1, FENCE_TYPE=3.0, FS_GCS_TIMEOUT=3.0, RTL_ALT=30.0)
    link_bad = connect(FakeConn(FakeArduPilotPeer(sysid=1, params=p_bad)), target_system=1)
    res_bad = check_settings(link_bad, drones["1"], settings, pi_sysid=250)
    assert not res_bad
    assert {"FENCE_TYPE", "FS_GCS_TIMEOUT", "RTL_ALT"} <= set(res_bad.mismatches.keys())


def test_check_settings_landing_and_carrier_speed():
    settings, drones = load_mission_bundle()
    landing = {"PLND_ENABLED": 0.0, "PLND_TYPE": 2.0, "PLND_STRICT": 0.0, "PLND_RET_MAX": 4.0}
    for key, sysid in (("1", 1), ("3", 3)):
        base = _params_for_drone(drones[key], settings)
        for name, wrong in landing.items():
            p_miss = {k: v for k, v in base.items() if k != name}
            res_miss = check_settings(connect(FakeConn(FakeArduPilotPeer(sysid=sysid, params=p_miss)), target_system=sysid),
                                      drones[key], settings, pi_sysid=250, timeout=0.05)
            assert not res_miss and name in res_miss.missing
            p_bad = dict(base, **{name: wrong})
            res_bad = check_settings(connect(FakeConn(FakeArduPilotPeer(sysid=sysid, params=p_bad)), target_system=sysid),
                                     drones[key], settings, pi_sysid=250, timeout=0.05)
            assert not res_bad and name in res_bad.mismatches

    # Scout does not check WPNAV_SPEED / WP_SPD
    p1_with_speed = dict(_params_for_drone(drones["1"], settings), WPNAV_SPEED=500.0)
    res1 = check_settings(connect(FakeConn(FakeArduPilotPeer(sysid=1, params=p1_with_speed)), target_system=1),
                          drones["1"], settings, pi_sysid=250, timeout=0.05)
    assert res1, f"mismatches={res1.mismatches}, missing={res1.missing}"

    # Carrier requires WPNAV_SPEED (cm/s) or ArduCopter 4.7 WP_SPD (m/s) matching speed_mps
    p3 = _params_for_drone(drones["3"], settings)
    p3_no_speed = {k: v for k, v in p3.items() if k != "WPNAV_SPEED"}
    res_miss = check_settings(connect(FakeConn(FakeArduPilotPeer(sysid=3, params=p3_no_speed)), target_system=3),
                              drones["3"], settings, pi_sysid=250, timeout=0.05)
    assert not res_miss and "WPNAV_SPEED" in res_miss.missing

    for bad_val in (8.0, 900.0):
        res_bad = check_settings(
            connect(FakeConn(FakeArduPilotPeer(sysid=3, params=dict(p3, WPNAV_SPEED=bad_val))), target_system=3),
            drones["3"], settings, pi_sysid=250, timeout=0.05,
        )
        assert not res_bad and "WPNAV_SPEED" in res_bad.mismatches

    p3_alias = _params_for_drone(drones["3"], settings, legacy_aliases=True)
    res_alias = check_settings(connect(FakeConn(FakeArduPilotPeer(sysid=3, params=p3_alias)), target_system=3),
                               drones["3"], settings, pi_sysid=250, timeout=0.05)
    assert res_alias, f"mismatches={res_alias.mismatches}, missing={res_alias.missing}"
    for bad_val in (9.0, 800.0):
        res_bad = check_settings(
            connect(FakeConn(FakeArduPilotPeer(sysid=3, params=dict(p3_alias, WP_SPD=bad_val))), target_system=3),
            drones["3"], settings, pi_sysid=250, timeout=0.05,
        )
        assert not res_bad and "WP_SPD" in res_bad.mismatches


def test_carrier_speed_is_written_from_the_plan():
    settings, drones = load_mission_bundle()
    cfg = dict(drones["3"], speed_mps=10)

    def run(peer):
        link = connect(FakeConn(peer), target_system=3)
        peer.send_heartbeat()
        read_status(link)
        write_carrier_speed(link, cfg["speed_mps"])
        return check_settings(link, cfg, settings, pi_sysid=250, timeout=0.05)

    for old_names, name, value in ((False, "WPNAV_SPEED", 1000.0), (True, "WP_SPD", 10.0)):
        before = _params_for_drone(drones["3"], settings, legacy_aliases=old_names)
        peer = FakeArduPilotPeer(sysid=3, params=before)
        assert run(peer)
        assert peer.params == {**before, name: value}  # nothing else is touched

    # A Pixhawk that does not take the value still fails the check
    peer = FakeArduPilotPeer(sysid=3, params=_params_for_drone(drones["3"], settings))
    peer.refuse_params.add("WPNAV_SPEED")
    result = run(peer)
    assert not result and "WPNAV_SPEED" in result.mismatches

    # Never while armed
    peer = FakeArduPilotPeer(sysid=3, params=_params_for_drone(drones["3"], settings), armed=True)
    with pytest.raises(RuntimeError, match="armed"):
        run(peer)
    assert peer.params["WPNAV_SPEED"] == 800.0


def _bridge_messages(bridge: MissionPlannerBridge, frames: list[bytes], **status: Any) -> dict[str, Any]:
    frames.clear()
    sent = bridge.forward({**new_drone(), "drone": "2", **status}, wifi_alive=False)
    parser = mav.MAVLink(None)
    messages = [m for m in parser.parse_buffer(b"".join(frames)) or []] if frames else []
    assert sent is bool(messages)
    assert all(frame[0] == 0xFD for frame in frames) and all(m.get_srcSystem() == 2 for m in messages)
    return {m.get_type(): m for m in messages}


def test_mission_planner_bridge_sends_lora_status_only_while_wifi_is_down():
    frames: list[bytes] = []
    bridge = MissionPlannerBridge(origin=ORIGIN, transport=frames.append)
    status = {"x": 50.0, "y": 100.0, "height": 25.0, "battery": 64.0, "mode": "RTL", "armed": True, "error": "Low battery"}
    assert bridge.forward({**new_drone(), "drone": "2", **status}, wifi_alive=True) is False
    assert frames == []

    sent = _bridge_messages(bridge, frames, **status)
    assert sent["HEARTBEAT"].custom_mode == 6 and sent["HEARTBEAT"].base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    assert sent["GLOBAL_POSITION_INT"].relative_alt == 25000
    assert sent["SYS_STATUS"].battery_remaining == 64
    assert "Low battery" in sent["STATUSTEXT"].text


def test_mission_planner_bridge_never_guesses():
    frames: list[bytes] = []
    bridge = MissionPlannerBridge(origin=ORIGIN, transport=frames.append)
    assert _bridge_messages(bridge, frames, mode=None, armed=False) == {}
    assert _bridge_messages(bridge, frames, mode="AUTO", armed=None) == {}
    assert _bridge_messages(bridge, frames, mode="UNKNOWN_MODE", armed=False) == {}
    assert set(_bridge_messages(bridge, frames, mode="AUTO", armed=False)) == {"HEARTBEAT"}
