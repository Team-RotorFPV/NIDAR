"""Unit & integration tests for drone/ against shared/ and real GCS setup_data/wire protocol."""

from __future__ import annotations

import ast
import json
import time
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from drone.carrier import CarrierLogic
from drone.detector import SeenTwice
from drone.failsafe import early_return, watch_gcs
from drone.kit_release import KitRelease
from drone.landing import TakeoffGallery, compare, guide_landing, my_minute
from drone.main import DroneApp
from drone.pixhawk import Pixhawk
from drone.radio import DroneRadio, verify_setup_checksum
from drone.scout import ScoutLogic, is_turning
from drone.wifi_sender import MediaQueue
from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.planner import make_plan, setup_data
from shared.links import Links
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]
REF_KML = Path(__file__).resolve().parent / "data" / "reference.kml"


def _real_setup() -> dict[str, Any]:
    settings, drones = load_mission_bundle()
    gps = load_kml(REF_KML)
    return setup_data(make_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, settings, drones))


class FakeMav:
    def __init__(self) -> None:
        self.calls: list[tuple[str, tuple[Any, ...]]] = []

    def heartbeat_send(self, *args: Any) -> None:
        pass

    def set_mode_send(self, *args: Any) -> None:
        self.calls.append(("set_mode", args))

    def command_long_send(self, *args: Any) -> None:
        self.calls.append(("command_long", args))

    def set_position_target_global_int_send(self, *args: Any) -> None:
        self.calls.append(("go_to", args))

    def set_position_target_local_ned_send(self, *args: Any) -> None:
        self.calls.append(("move_by", args))

    def mission_set_current_send(self, *args: Any) -> None:
        self.calls.append(("jump", args))

    def landing_target_send(self, *args: Any) -> None:
        self.calls.append(("landing_target", args))


class FakeConn:
    def __init__(self) -> None:
        self.mav = FakeMav()

    def close(self) -> None:
        pass


class FakeLora:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.inbox: list[bytes] = []

    def send(self, data: bytes) -> bool:
        self.sent.append(data)
        return True

    def receive(self) -> bytes | None:
        return self.inbox.pop(0) if self.inbox else None


def _make_pixhawk(drone_id: str, origin: list[float] | None = None) -> tuple[Pixhawk, FakeConn]:
    conn = FakeConn()
    px = Pixhawk(conn, drone_sysid=int(drone_id), pi_sysid=200 + int(drone_id), origin=origin)
    px.status.update(
        heartbeat_at=time.time(),
        armed=False,
        mode="AUTO",
        gps_fix=3,
        lat=ORIGIN[0],
        lon=ORIGIN[1],
        height=0.0,
        heading=0.0,
        roll=0.0,
        pitch=0.0,
        battery=98,
        mission_seq=0,
    )
    return px, conn


def test_drone_package_never_imports_gcs() -> None:
    drone_dir = Path(__file__).resolve().parent.parent / "drone"
    for path in drone_dir.glob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                assert all(not a.name.startswith("gcs") for a in node.names), path
            elif isinstance(node, ast.ImportFrom):
                assert not (node.module or "").startswith("gcs"), path


def test_setup_checksum_verification() -> None:
    bundle = _real_setup()
    assert verify_setup_checksum(bundle)
    tampered = {**bundle, "version": 999}
    assert not verify_setup_checksum(tampered)
    assert not verify_setup_checksum({"checksum": 123})


def test_radio_lora_roundtrip_with_gcs_links() -> None:
    gcs_links = Links("1", session=1, on_gcs=True)
    lora = FakeLora()
    received_on_drone: list[dict[str, Any]] = []

    radio = DroneRadio(
        "1",
        session=1,
        on_message=received_on_drone.append,
        on_setup=lambda d: None,
        build_status=lambda: {
            "x": 10.0, "y": 20.0, "height": 30.0, "battery": 90, "mode": "AUTO", "state": "Searching",
            "armed": True, "pilot": False, "error": None, "strip": 2, "plan_number": 7,
            "health": {"camera": True, "gps": True, "wifi": False, "lora": True, "vision": True, "pixhawk_hears_pi": True},
        },
        stored_checksum=lambda: "abc123",
        lora=lora,
    )

    # Queue a strip_result on drone, then send a real GCS call over LoRa
    radio.queue({"type": "strip_result", "strip": 1, "covered": True, "percent": 100})
    call_pkt = gcs_links.beat({"type": "call"}, "lora", 1.0)
    assert radio.handle_packet(call_pkt, "lora", 1.0) is True
    assert len(lora.sent) == 2

    got = []
    for pkt in lora.sent:
        got.extend(gcs_links.receive(pkt, "lora", 1.1))
    types = [m["type"] for _, m in got]
    assert "strip_result" in types and "status" in types
    status_msg = next(m for _, m in got if m["type"] == "status")
    assert status_msg["strip"] == 2 and status_msg["plan_number"] == 7 and status_msg["armed"] is True

    # GCS sends an order; drone handles & confirms it
    gcs_links.queue_until_confirmed({"type": "order", "order": "go_wait"})
    for pkt in gcs_links.due("lora", 2.0, limit=1):
        radio.handle_packet(pkt, "lora", 2.0)
    assert [m["order"] for m in received_on_drone] == ["go_wait"]


def test_scout_logic_persistence_and_reporting() -> None:
    saves = 0

    def save() -> None:
        nonlocal saves
        saves += 1

    scout = ScoutLogic("1", save_cb=save)
    assert scout.set_strip_list([3, 5], plan_number=10)
    assert not scout.set_strip_list([1], plan_number=10)
    assert not scout.set_strip_list([1], plan_number=9)
    assert scout.next_strip() == 3

    for p in (0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
        scout.record_frame_on_strip(3, p)
    res = scout.finish_strip(3)
    assert res == {"type": "strip_result", "strip": 3, "covered": True, "percent": 80}
    assert scout.next_strip() == 5

    assert is_turning({"roll": 16.0, "pitch": 0.0})
    det = {"px": 640.0, "py": 360.0, "confidence": 0.85}
    pose = {"x": 10.0, "y": 20.0, "height": 25.0, "heading": 0.0, "roll": 0.0, "pitch": 0.0}
    assert scout.report_person(1, det, {"roll": 20.0}, 100.0) is None
    msg = scout.report_person(1, det, pose, 100.0)
    assert msg is not None and msg["id"] == "1-01"
    assert scout.report_person(1, det, pose, 101.0) is None
    better = scout.report_person(1, det, pose, 102.0, is_better=True)
    assert better is not None and better["id"] == "1-01"

    reloaded = ScoutLogic("1", saved=scout.dump())
    assert reloaded.counter == 1 and reloaded.strips_done == {3} and reloaded.plan_number == 10
    assert saves >= 3


def test_carrier_logic_drop_persistence_and_served_guard() -> None:
    snapshots: list[dict[str, Any]] = []
    release = KitRelease(kits=2)
    carrier = CarrierLogic(release)
    carrier._save_cb = lambda: snapshots.append(carrier.dump())

    assert carrier.set_targets([{"id": "1-01", "x": 10.0, "y": 20.0}], list_number=5)
    assert not carrier.set_targets([], list_number=5)
    res = carrier.execute_drop("1-01", 10.0, 20.0)
    assert res == {"type": "delivery", "survivor": "1-01", "result": "delivered", "x": 10.0, "y": 20.0, "kits_left": 1}
    # drop_in_progress must have been persisted BEFORE release completed
    assert any(s["drop_in_progress"] == "1-01" for s in snapshots)
    assert carrier.drop_in_progress is None

    # Repeat within 2 m refuses to drop a second kit
    dup = carrier.execute_drop("1-02", 11.0, 20.0)
    assert dup["result"] == "already_delivered" and dup["kits_left"] == 1
    assert carrier.report_extra_person(50.0, 60.0) == {"type": "extra_person", "count": 1, "x": 50.0, "y": 60.0}


def test_seen_twice_tracker() -> None:
    tr = SeenTwice(match_m=10.0)
    d1 = {"px": 100.0, "py": 100.0, "confidence": 0.7, "center_dist": 50.0}
    assert tr.update([d1], 1.0) == []
    evs = tr.update([{"px": 102.0, "py": 100.0, "confidence": 0.8, "center_dist": 45.0}], 1.2)
    assert len(evs) == 1 and evs[0]["kind"] == "new"
    # Significantly closer to image center -> emits "better"
    evs2 = tr.update([{"px": 103.0, "py": 100.0, "confidence": 0.9, "center_dist": 20.0}], 1.4)
    assert len(evs2) == 1 and evs2[0]["kind"] == "better" and evs2[0]["track"] == evs[0]["track"]


def test_landing_compare_gallery_and_minute_windows() -> None:
    rng = np.random.default_rng(7)
    base = np.zeros((240, 320, 3), dtype=np.uint8)
    # Textured synthetic canvas for ORB corners
    for _ in range(80):
        x, y = int(rng.integers(20, 280)), int(rng.integers(20, 200))
        w, h = int(rng.integers(6, 18)), int(rng.integers(6, 18))
        base[y:y + h, x:x + w] = int(rng.integers(100, 255))
    # Drone drifted right (+12 px) and up (-8 px) relative to saved pad frame:
    # pad features sit left (-12 px) and down (+8 px) inside `live` -> steer (-12, +8)
    saved = base
    live = np.roll(np.roll(saved, -12, axis=1), 8, axis=0)
    res = compare(live, saved)
    assert res["ok"] is True
    assert res["dx_px"] == pytest.approx(-12.0, abs=1.5)
    assert res["dy_px"] == pytest.approx(8.0, abs=1.5)

    gallery = TakeoffGallery(step_m=2.0)
    assert gallery.save_takeoff_pictures(4.0, saved)
    assert not gallery.save_takeoff_pictures(4.5, saved)
    assert gallery.save_takeoff_pictures(7.0, live)
    gallery.link_takeoff_pictures()

    px, conn = _make_pixhawk("1")
    assert guide_landing(live, 4.0, gallery, {"focal_px": 1324}, px) is True
    lt = next(args for name, args in conn.mav.calls if name == "landing_target")
    assert lt[3] < 0 and lt[4] > 0  # negative angle_x (left), positive angle_y (back)
    assert guide_landing(live, 0.8, gallery, {"focal_px": 1324}, px) is False

    assert my_minute("1", 5.0) is True
    assert my_minute("1", 25.0) is False
    assert my_minute("2", 65.0) is True
    assert my_minute("3", 125.0) is True


def test_failsafe_helpers() -> None:
    links = Links("1", session=1, on_gcs=False)
    assert watch_gcs(links, 100.0, 30.0) is True
    links.both_ways["wifi"] = 90.0
    assert watch_gcs(links, 100.0, 30.0) is False
    assert early_return(25.0, 20.0, 3.0, 60.0, 120.0, 30.0) is True
    assert early_return(60.0, 20.0, 3.0, 60.0, 120.0, 30.0) is False


def test_drone_app_step_guards_lost_minute_and_strip_advance(tmp_path: Path) -> None:
    mission_cfg, drones = load_mission_bundle()
    px, conn = _make_pixhawk("1")
    lora = FakeLora()
    app = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", px, lora=lora)
    app.health.update(camera=True, vision=True)

    # Launch refused before setup data arrives
    app.handle_message({"type": "order", "order": "launch", "session": 1, "number": 1})
    assert any(m["type"] == "refused" and m["reason"] == "no setup data" for m in app.radio.links.waiting().values())

    # Save real setup data & launch
    bundle = _real_setup()
    assert app.save_setup(bundle) is None
    app.handle_message({"type": "strip_list", "plan_number": 1, "strips": [1, 2]})
    app.handle_message({"type": "order", "order": "launch", "session": 1, "number": 2})
    assert app.state == "TakingOff"
    assert any(c[0] == "command_long" for c in conn.mav.calls)

    # Reach search height, fly strip 1, then advance to strip 2 -> emits strip_result + jump
    app.radio.links.both_ways["wifi"] = 10.0
    px.status.update(armed=True, mode="AUTO", height=30.0)
    app.step(10.0, 0.0)
    assert app.state == "Searching"
    wp1 = bundle["strip_wp_index"]["1"]["1"]
    px.status.update(mission_seq=wp1)
    app.step(11.0, 0.0)
    assert app.logic.current_strip == 1
    px.status.update(mission_seq=wp1 + 2)
    app.step(12.0, 0.0)
    assert any(m["type"] == "strip_result" and m["strip"] == 1 for m in app.radio.links.waiting().values())
    assert any(c[0] == "jump" for c in conn.mav.calls)

    # Lost link at :25 of drone 1's minute must NOT permanently suppress returning at :05
    conn.mav.calls.clear()
    app.step(100.0, 25.0)
    assert app.state == "Searching"
    app.step(101.0, 5.0)
    assert app.state == "Returning"
    assert any(c[0] == "set_mode" for c in conn.mav.calls)

    # Safety pilot latch blocks non-emergency orders while armed
    px.status.update(armed=True, mode="LOITER")
    px._ingest(type("HB", (), {"get_type": lambda s: "HEARTBEAT", "base_mode": 128, "custom_mode": 5})(), time.time())
    assert px.pilot_has_control() is True
    app.handle_message({"type": "order", "order": "hold", "session": 1, "number": 9})
    assert any(m["type"] == "refused" and m["reason"] == "pilot has control" for m in app.radio.links.waiting().values())


def test_media_queue_persists_and_acks(tmp_path: Path) -> None:
    mq = MediaQueue(tmp_path / "outbox")
    path = mq.enqueue_jpeg("detection", "1-01", b"\xff\xd8\xff\xe0test", 123.45)
    assert path.is_file() and path.with_suffix(".json").is_file()

    reloaded = MediaQueue(tmp_path / "outbox")
    item = reloaded.next_picture()
    assert item is not None
    meta, img_path = item
    assert meta["id"] == "1-01" and json.loads(img_path.with_suffix(".json").read_text())["kind"] == "detection"
    reloaded.ack_picture(img_path)
    assert not img_path.exists() and not img_path.with_suffix(".json").exists()


def test_landing_offset_gate_and_x8_delivery_loop(tmp_path: Path) -> None:
    import queue

    mission_cfg, drones = load_mission_bundle()
    px, conn = _make_pixhawk("3", origin=ORIGIN)
    app = DroneApp("3", drones["3"], mission_cfg, tmp_path / "d3", px)
    app._vision_results = queue.SimpleQueue()
    app.save_setup(_real_setup())
    app.radio.links.both_ways["wifi"] = 10.0

    # Altitude gate on landing_offset: ignored at 0.5 m and 20 m, sent at 8 m
    app._vision_results.put({"type": "landing_offset", "dx_px": 10.0, "dy_px": 0.0, "height_m": 0.5})
    app._vision_results.put({"type": "landing_offset", "dx_px": 10.0, "dy_px": 0.0, "height_m": 20.0})
    app._drain_vision(10.0)
    assert not any(c[0] == "landing_target" for c in conn.mav.calls)
    app._vision_results.put({"type": "landing_offset", "dx_px": 10.0, "dy_px": 0.0, "height_m": 8.0})
    app._drain_vision(10.0)
    assert any(c[0] == "landing_target" for c in conn.mav.calls)

    # Full X8 staged delivery: Flying -> Delivering -> 20 -> 10 -> 3.5 m -> side step -> drop
    px.status.update(armed=True, mode="GUIDED", height=20.0, battery=90)
    app.state = "Flying"
    app.handle_message({"type": "targets", "list_number": 1, "targets": [{"id": "1-01", "x": 0.0, "y": 0.0}]})
    app.step(10.0, 0.0)
    assert app.state == "Delivering"
    app.step(11.0, 0.0)  # already at (0, 0) -> enters centre phase

    # Off-centre detection triggers move_by first
    app._vision_results.put({"type": "people", "time": 11.5, "detections": [{"px": 800.0, "py": 360.0, "confidence": 0.9}]})
    app._drain_vision(11.5)
    assert any(c[0] == "move_by" for c in conn.mav.calls)

    # Centred detections step 20 -> descend to 10 -> descend to 3.5 -> sidestep -> drop
    px.status["height"] = 20.0
    app._vision_results.put({"type": "people", "time": 12.0, "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]})
    app._drain_vision(12.0)
    assert app._deliver["phase"] == "descend" and app._deliver["stage"] == 1
    # Premature frame while still at 20 m MUST be ignored
    app._vision_results.put({"type": "people", "time": 12.1, "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]})
    app._drain_vision(12.1)
    assert app._deliver["stage"] == 1

    # Reach 10 m -> descend to 3.5 m
    px.status["height"] = 10.0
    app.step(13.0, 0.0)
    assert app._deliver["phase"] == "centre"
    app._vision_results.put({"type": "people", "time": 13.1, "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]})
    app._drain_vision(13.1)
    assert app._deliver["phase"] == "descend" and app._deliver["stage"] == 2

    # Reach 3.5 m -> sidestep (must NOT drop until side step completes or 3 s elapsed)
    px.status["height"] = 3.5
    app.step(14.0, 0.0)
    app._vision_results.put({"type": "people", "time": 14.1, "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]})
    app._drain_vision(14.1)
    assert app._deliver["phase"] == "sidestep" and app.state == "Delivering"
    assert not any(m["type"] == "delivery" for m in app.radio.links.waiting().values())

    # Move sideways -> drop fires
    px.status["lon"] = ORIGIN[1] + 1e-5
    app.step(15.0, 0.0)
    assert app.state == "Flying"
    assert any(m["type"] == "delivery" and m["result"] == "delivered" and m["kits_left"] == 4 for m in app.radio.links.waiting().values())

    # Edited setup height takes precedence over static drone_cfg
    edited = _real_setup()
    edited["drones"]["3"]["height_m"] = 28
    app.setup = edited
    assert app._active_cfg()["height_m"] == 28

    # Delivery timeout emits out_of_time
    app.handle_message({"type": "targets", "list_number": 2, "targets": [{"id": "1-02", "x": 50.0, "y": 50.0}]})
    app.step(20.0, 0.0)
    assert app.state == "Delivering"
    app.step(20.0 + mission_cfg["delivery_limit_s"] + 1.0, 0.0)
    assert any(m["type"] == "delivery" and m["survivor"] == "1-02" and m["result"] == "out_of_time" for m in app.radio.links.waiting().values())
