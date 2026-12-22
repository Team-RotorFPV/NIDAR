"""Unit & integration tests for drone/ against shared/ and real GCS setup_data/wire protocol."""

from __future__ import annotations

import ast
import asyncio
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
from gcs.planner import make_plan, new_mission, setup_data
from shared.links import Links
from shared.messages import unpack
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
        clock_offset=0.0,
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
            "x": 10.0,
            "y": 20.0,
            "height": 30.0,
            "battery": 90,
            "mode": "AUTO",
            "state": "Searching",
            "armed": True,
            "pilot": False,
            "error": None,
            "strip": 2,
            "plan_number": 7,
            "health": {
                "camera": True,
                "gps": True,
                "wifi": False,
                "lora": True,
                "vision": True,
                "pixhawk_hears_pi": True,
            },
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
    at_turn: list[dict[str, Any]] = []
    release = KitRelease(kits=2, release=lambda: at_turn.append(snapshots[-1]))
    carrier = CarrierLogic(release, save_cb=lambda: snapshots.append(carrier.dump()))

    assert carrier.set_targets([{"id": "1-01", "x": 10.0, "y": 20.0}], list_number=5)
    assert not carrier.set_targets([], list_number=5)
    res = carrier.execute_drop("1-01", 10.0, 20.0)
    assert res == {
        "type": "delivery",
        "survivor": "1-01",
        "result": "delivered",
        "x": 10.0,
        "y": 20.0,
        "kits_left": 1,
    }
    # The delivery was on disk before the spool turned, so a restart at that moment gives no second kit
    restored = CarrierLogic(KitRelease(2, lambda: pytest.fail("second kit")), saved=at_turn[0])
    assert restored.release.kits == 1 and restored.current_target() is None
    assert restored.execute_drop("1-01", 10.0, 20.0)["result"] == "already_delivered"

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
        base[y : y + h, x : x + w] = int(rng.integers(100, 255))
    # Drone drifted right (+12 px) and up (-8 px) relative to saved pad frame:
    # pad features sit left (-12 px) and down (+8 px) inside `live` -> steer (-12, +8)
    saved = base
    live = np.roll(np.roll(saved, -12, axis=1), 8, axis=0)
    res = compare(live, saved)
    assert res["ok"] is True
    assert res["dx_px"] == pytest.approx(-12.0, abs=1.5)
    assert res["dy_px"] == pytest.approx(8.0, abs=1.5)

    gallery = TakeoffGallery()
    assert gallery.save_takeoff_pictures(4.0, saved)
    assert not gallery.save_takeoff_pictures(4.5, saved)
    assert gallery.save_takeoff_pictures(7.0, live)
    gallery.link_takeoff_pictures()

    assert guide_landing(live, 4.0, gallery) is not None
    assert guide_landing(live, 0.8, gallery) is None
    for minute, owner in enumerate(("3", "1", "2")):
        assert [d for d in "123" if my_minute(d, minute * 60 + 5)] == [owner]
        assert not my_minute(owner, minute * 60 + 25)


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
    assert any(
        m["type"] == "refused" and m["reason"] == "no setup data" for m in app.radio.links.waiting().values()
    )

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
    assert app.state == "WaitingToLand"
    from shared.geo import to_gps

    px.status["lat"], px.status["lon"] = to_gps(*bundle["waiting"]["1"], ORIGIN)
    app.step(101.0, 65.0)
    assert app.state == "Returning"
    assert any(c[0] == "set_mode" for c in conn.mav.calls)

    # Safety pilot latch blocks flight orders while armed
    px.status.update(armed=True, mode="LOITER")
    px._ingest(
        type("HB", (), {"get_type": lambda s: "HEARTBEAT", "base_mode": 128, "custom_mode": 5})(), time.time()
    )
    assert px.pilot_has_control() is True
    app.handle_message({"type": "order", "order": "hold", "session": 1, "number": 9})
    assert any(
        m["type"] == "refused" and m["reason"] == "pilot has control" for m in app.radio.links.waiting().values()
    )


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


def test_landing_offset_gate_and_x8_delivery_loop(tmp_path: Path, monkeypatch) -> None:
    import queue

    mission_cfg, drones = load_mission_bundle()
    px, conn = _make_pixhawk("3", origin=ORIGIN)
    app = DroneApp("3", drones["3"], mission_cfg, tmp_path / "d3", px)
    app._vision_results = queue.SimpleQueue()
    app.save_setup(_real_setup())
    app.radio.links.both_ways["wifi"] = 10.0

    app.state = "Landing"
    app.logic.release.release = lambda: None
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

    clock = time.time()
    monkeypatch.setattr(time, "time", lambda: clock)
    # Off-centre detection triggers move_by first
    clock += 0.4
    app._vision_results.put(
        {"type": "people", "time": time.time(), "detections": [{"px": 800.0, "py": 360.0, "confidence": 0.9}]}
    )
    app._drain_vision(11.5)
    assert any(c[0] == "move_by" for c in conn.mav.calls)

    # A fresh frame during the move must not advance the descent.
    px.status.update(lon=ORIGIN[1] + 0.000026, speed=1.1, height_at=clock)
    app._update_carrier(px.snapshot(), 11.8)
    app._step_centre([{"px": 640, "py": 360}], 11.8)
    assert app._deliver["phase"] == "settle"
    px.status.update(speed=0.05, height_at=clock)
    app._update_carrier(px.snapshot(), 11.9)
    clock += 0.5
    px.status.update(height_at=clock)
    app._update_carrier(px.snapshot(), 12.0)
    assert app._deliver["phase"] == "centre"
    # Centred detections step 20 -> descend to 10 -> descend to 3.5 -> sidestep -> drop
    px.status["height"] = 20.0
    clock += 0.4
    app._vision_results.put(
        {"type": "people", "time": time.time(), "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]}
    )
    app._drain_vision(12.0)
    assert app._deliver["phase"] == "descend" and app._deliver["stage"] == 1
    # Premature frame while still at 20 m MUST be ignored
    clock += 0.4
    app._vision_results.put(
        {"type": "people", "time": time.time(), "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]}
    )
    app._drain_vision(12.1)
    assert app._deliver["stage"] == 1

    # Reach 10 m -> descend to 3.5 m
    px.status["height"] = 10.0
    app.step(13.0, 0.0)
    assert app._deliver["phase"] == "centre"
    clock += 0.4
    app._vision_results.put(
        {"type": "people", "time": time.time(), "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]}
    )
    app._drain_vision(13.1)
    assert app._deliver["phase"] == "descend" and app._deliver["stage"] == 2

    # Reach 3.5 m -> sidestep (must NOT drop until side step completes)
    from types import SimpleNamespace

    position = SimpleNamespace(get_type=lambda: "GLOBAL_POSITION_INT", relative_alt=3500, vx=0, vy=0,
                               lat=int(ORIGIN[0] * 1e7), lon=int(ORIGIN[1] * 1e7), hdg=0)
    px.status["heartbeat_at"] = time.time()
    px._ingest(position, time.time())
    assert px.status["height"] == 3.5
    app.step(14.0, 0.0)
    clock += 0.4
    app._vision_results.put(
        {"type": "people", "time": time.time(), "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}]}
    )
    app._drain_vision(14.1)
    assert app._deliver["phase"] == "sidestep" and app.state == "Delivering"
    assert not any(m["type"] == "delivery" for m in app.radio.links.waiting().values())

    # After the sidestep, stale or out-of-band relative altitude must still inhibit release.
    px.status["lon"] += 1e-5
    px.status["height_at"] = time.time() - 2
    app.step(14.5, 0.0)
    assert app._deliver["phase"] == "sidestep"
    px.status.update(height=4.2, height_at=time.time())
    app.step(14.8, 0.0)
    assert app._deliver["phase"] == "sidestep"
    px.status.update(height=3.5, height_at=time.time())
    app.step(15.0, 0.0)
    assert app.state == "Flying"
    assert any(
        m["type"] == "delivery" and m["result"] == "delivered" and m["kits_left"] == 4
        for m in app.radio.links.waiting().values()
    )

    clock += 0.1
    app._vision_results.put({"type": "video", "time": time.time(), "jpeg": b"proof"})
    app.step(15.2, 0.0)
    assert app.media.next_picture()[0]["kind"] == "proof"
    px.status.update(height=8.0)
    app._vision_results.put({"type": "video", "time": time.time(), "jpeg": b"proof"})
    app.step(16.0, 0.0)
    assert app.media.next_picture()[0]["kind"] == "proof_high"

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
    assert any(
        m["type"] == "delivery" and m["survivor"] == "1-02" and m["result"] == "out_of_time"
        for m in app.radio.links.waiting().values()
    )


@pytest.fixture(scope="module")
def setup_bundle():
    return _real_setup()


def ready_app(tmp_path, setup_bundle, drone="1"):
    mission, configs = load_mission_bundle()
    px, conn = _make_pixhawk(drone)
    app = DroneApp(drone, configs[drone], mission, tmp_path / drone, px, lora=FakeLora())
    app.step(1, 0)
    assert app.state == "NotReady"
    if drone == "3":
        app.logic.release.release = lambda: None
    assert app.save_setup(setup_bundle) is None
    app.health.update(camera=True, vision=True)
    app.step(2, 0)
    assert app.state == "Ready"
    return app, px, conn.mav.calls


def command(app, name):
    app.handle_message(dict(type="order", order=name, session=1, number=3))


def test_delayed_arm_and_second_attempt(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle)
    command(app, "launch")
    app.step(3, 1)
    assert app.state == "TakingOff"
    app._arm_at -= 5
    app.step(4, 1)
    assert app._arm_attempts == 2
    px.status.update(armed=True, height=30)
    app.step(5, 1)
    assert app.state == "Searching"
    app.step(6, 1)
    assert app.state != "Returning"
    px.status["battery"] = 21
    app.step(7, 1)
    assert app.state == "WaitingToLand" and calls[-1][0] == "go_to"


def test_refusal_cannot_be_acked_first(tmp_path, setup_bundle):
    app, _, _ = ready_app(tmp_path, setup_bundle)
    app.setup = None
    gcs = Links("1", session=1, on_gcs=True)
    gcs.queue_until_confirmed(dict(type="order", order="launch", id=457))
    (packet,) = gcs.due("lora", 2)
    app.radio.handle_packet(packet, "lora", 2)
    app.radio.handle_packet(packet, "wifi", 2.05)
    app.radio.handle_packet(gcs.beat(dict(type="call"), "lora", 2.1), "lora", 2.1)
    events = [ev for raw in reversed(app.radio.lora.sent) for ev in gcs.receive(raw, "lora", 2.2)]
    assert [(kind, m["id"]) for kind, m in events if kind in ("confirmed", "refused")] == [("refused", 457)]


def test_pilot_and_emergency_cancel_pending_release(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=3.5)
    app.state = "Delivering"
    app._deliver = dict(phase="sidestep", step_at=2)
    command(app, "land_all")
    app.step(6, 1)
    assert app.state == "Landing" and app.logic.release.kits == 5 and app._deliver is None
    px._ingest(
        type("HB", (), {"get_type": lambda s: "HEARTBEAT", "base_mode": 128, "custom_mode": 5})(), time.time()
    )
    calls.clear()
    command(app, "return_all")
    command(app, "land_all")
    assert not calls


def test_motor_that_does_not_answer_keeps_the_kit():
    def dead():
        raise OSError("no answer")

    for release in (dead, None):
        logic = CarrierLogic(KitRelease(5, release))
        logic.set_targets([dict(id="1-01", x=0, y=0)], 1)
        assert logic.execute_drop("1-01", 0, 0)["result"] == "release_failed"
        assert logic.release.kits == 5 and logic.served == [] and logic.current_target() is None


def test_images_drive_coverage_and_ground_tracks(tmp_path, setup_bundle):
    app, px, _ = ready_app(tmp_path, setup_bundle)
    app.state = "Searching"
    app.logic.set_strip_list([1], 1)
    wp = setup_bundle["strip_wp_index"]["1"]["1"]
    s = setup_bundle["strips"][0]
    for i in range(10):
        x, y = [u + (v - u) * i / 10 for u, v in zip(s["start"], s["end"], strict=True)]
        app._update_scout_strip(dict(mission_seq=wp, x=x, y=y))
    assert app.logic.strip_was_covered(1) == (False, 0)
    app.logic.finish_strip(1)
    assert app.logic.full_state()["strips_done"] == []
    app.state = "WaitingToLand"
    app.handle_message(dict(type="strip_list", plan_number=2, strips=[1]))
    assert app.state == "Searching"
    px.status.update(height=30, armed=True)
    for i in range(2):
        px.status["lon"] = ORIGIN[1] + i * 0.00001
        px._record_pose(10 + i)
        det = dict(px=640 - i * 40, py=360, confidence=0.9)
        app._scan(dict(time=10 + i, detections=[det, det.copy()] if not i else [det], jpeg=b"photo"))
        reports = [m for m in app.radio.links.waiting().values() if m["type"] == "person"]
        assert len(reports) == i


def test_real_gcs_and_three_companions_return_in_sequence(tmp_path):
    from gcs.mission_control import MissionControl, READY_ITEMS
    from shared.geo import to_gps
    from shared.messages import ORDERS

    plan = make_plan(boundary_to_metres(load_kml(REF_KML), ORIGIN), ORIGIN, *load_mission_bundle())
    fleet = {d: ready_app(tmp_path, setup_data(plan), d) for d in "123"}
    gcs = MissionControl(tmp_path / "gcs")
    now = time.time()
    orders = []

    def send(kind, **fields):
        for c in gcs.handle(dict(type=kind, **fields), now):
            if c["id"] is None:
                continue
            d, op = c["drone"], c["type"]
            orders.append((d, op))
            if op in ORDERS:
                command(fleet[d][0], op)
            else:
                fleet[d][0].handle_message(c)

    def update(d, point=None, **fields):
        app, px, _ = fleet[d]
        if point:
            fields["lat"], fields["lon"] = to_gps(*point, ORIGIN)
        px.status.update(fields)
        app.radio.links.both_ways["wifi"] = now
        app.step(now, now)
        send("checks", drone=d, items=dict.fromkeys(READY_ITEMS, True))
        send("video", drone=d)
        for link in ("wifi", "lora"):
            send("status", drone=d, link=link, two_way=True, **app.build_status())

    try:
        send("plan", plan=plan)
        for d in "123":
            send("verified", drone=d, checksum=plan["checksum"], fence=True, mission=True, setup=True)
            update(d)
        send("start")
        update("1")
        update("2")
        for d in "123":
            if d == "3":
                send(
                    "person",
                    drone="1",
                    id="1-01",
                    time=now,
                    confidence=0.95,
                    x=60,
                    y=120,
                    height=30,
                    heading=0,
                    roll=0,
                    pitch=0,
                    px=640,
                    py=360,
                )
                send("picture", report="1-01", path="1-01.jpg", time=now)
                send("picture_result", report="1-01", person=True, time=now)
                update(d)
            assert fleet[d][0].state == "TakingOff", orders
            update(
                d, (9, 25), armed=True, height=plan["drones"][d]["height_m"], mode="AUTO" if d != "3" else "GUIDED"
            )
            now += 2.1
            update(d)
        assert [d for d, op in orders if op == "launch"] == list("123")
        send("return_all")
        for d in "312":
            update(d, plan["waiting"][d], mode="GUIDED", battery={"1": 75, "2": 65, "3": 85}[d])
        for d in "321":
            assert fleet[d][0].state == "Landing", orders
            update(d, mode="RTL")
            update(d, (0, 0), armed=False, height=0)
            now += 2.1
            update(d)
        assert gcs.stage == "Done"
        assert [d for d, op in orders if op == "land"] == list("321")
    finally:
        gcs.log.close()


def test_new_list_does_not_cut_the_strip_being_flown(tmp_path, setup_bundle):
    """SOFTWARE.md: a new list is flown from the end of the current strip. A helping scout got one
    strip at a time and dropped each one at 10 %, so its own last strip was never covered."""
    app, px, _ = ready_app(tmp_path, setup_bundle)
    wp = setup_bundle["strip_wp_index"]["1"]
    own, other = (int(n) for n in list(wp)[:2])
    px.status.update(armed=True, mode="AUTO", height=30)
    app.state = "Searching"
    app.logic.set_strip_list([own], 1)
    app._update_scout_strip(dict(mission_seq=wp[str(own)]))
    assert app.logic.current_strip == own
    app.handle_message(dict(type="strip_list", plan_number=2, strips=[other]))  # the GCS adds work
    app._update_scout_strip(dict(mission_seq=wp[str(own)]))
    assert app.logic.current_strip == own and app._jump_pending is None  # still flying its own strip
    app._update_scout_strip(dict(mission_seq=wp[str(own)] + 2))  # the end of that strip
    results = [m for m in app.radio.links.waiting().values() if m["type"] == "strip_result"]
    assert [m["strip"] for m in results] == [own]
    assert app._jump_pending == other


def test_status_far_from_the_plan_still_goes_out(tmp_path, setup_bundle):
    """A Pi with a plan from another place (6400 km away) went silent: its position did not fit in a status."""
    app, px, _ = ready_app(tmp_path, setup_bundle)
    from shared.geo import to_gps

    px.status["lat"], px.status["lon"] = 12.9693861, 79.16415  # Vellore, with a plan made around ORIGIN
    status = unpack(app.radio.send_status("wifi"))
    assert (status["x"], status["y"]) == (None, None)
    assert status["error"] == "far from the plan"
    px.status["lat"], px.status["lon"] = to_gps(120.0, -40.0, ORIGIN)
    status = unpack(app.radio.send_status("wifi"))
    assert (round(status["x"]), round(status["y"]), status["error"]) == (120, -40, None)


def test_wifi_keeps_sending_after_a_status_fails(tmp_path, setup_bundle):
    """One status that cannot be built stopped Wi-Fi status for good, while the connection stayed open."""
    app, _, _ = ready_app(tmp_path, setup_bundle)
    sent, builds = [], iter([ValueError("does not fit"), b"one", b"two", b"three"])

    def build(link, now=None):
        item = next(builds, b"more")
        if isinstance(item, Exception):
            raise item
        return item

    class Socket:
        async def send(self, data):
            sent.append(data)

    app.radio.send_status = build

    async def run():
        loop = asyncio.create_task(app.radio._wifi_send_loop(Socket()))
        await asyncio.sleep(1.2)
        loop.cancel()
        return loop

    task = asyncio.run(run())
    assert task.cancelled()  # still running when stopped, not dead from the error
    assert sent[:2] == [b"one", b"two"]


def silent_pixhawk_then_back(app, px):
    """The Pixhawk says nothing for longer than HEARTBEAT_OLD_S, then talks again."""
    now = time.time()
    app.radio.links.both_ways["wifi"] = now  # the GCS is heard, so the lost-link return stays out of it
    px.status["heartbeat_at"] = now - 10
    app.step(now, now)
    px.status["heartbeat_at"] = now
    app.step(now, now)


def test_silent_pixhawk_drains_video_without_acting_on_vision(tmp_path, setup_bundle):
    import queue

    app, px, _ = ready_app(tmp_path, setup_bundle, "3")
    app._step_centre = lambda *_: pytest.fail("acted on stale pose")
    now = time.time()
    px.status.update(armed=True, mode="GUIDED", height=20, heartbeat_at=now - 10)
    app.state = "Delivering"
    app._deliver = {"phase": "centre", "after": now - 1}
    app._vision_results = queue.SimpleQueue()
    app._vision_results.put({"type": "video", "time": now, "jpeg": b"frame"})
    app._vision_results.put({"type": "people", "time": now, "detections": [{"px": 640, "py": 360}]})
    app.step(time.monotonic(), now)
    assert app._vision_results.empty() and app._last_photo["time"] == now
    assert app._deliver["phase"] == "centre"


def test_short_pixhawk_silence_keeps_waiting_to_land(tmp_path, setup_bundle):
    app, px, _ = ready_app(tmp_path, setup_bundle)
    px.status.update(armed=True, mode="GUIDED", height=30)
    app.state = "WaitingToLand"
    silent_pixhawk_then_back(app, px)
    assert app.state == "WaitingToLand"
    command(app, "land")
    assert app.state == "Landing"


def test_short_pixhawk_silence_does_not_lock_the_x8(tmp_path, setup_bundle):
    app, px, _ = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "Flying"
    silent_pixhawk_then_back(app, px)
    assert app.state == "Flying"
    app.handle_message(dict(type="targets", session=1, number=4, list_number=1, targets=[dict(id="1-01", x=0, y=0)]))
    assert app.logic.current_target()["id"] == "1-01"
    assert not [m for m in app.radio.links.waiting().values() if m["type"] == "refused"]


def test_x8_progress_allows_more_than_five_moves_then_stall_requeues(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0, y=0)], 1)
    app.step(3, 2)
    app.step(4, 3)
    for i, x in enumerate([1200, 1150, 1100, 1050, 1000, 950, 900, 900, 900, 900, 900]):
        now = 5 + i * 2
        app._step_centre([{"px": x, "py": 360}], now)
        assert app._deliver["phase"] == "settle"
        px.status.update(lon=px.status["lon"] + 1e-5, height_at=time.time() - 0.6, speed=0.1)
        app._update_carrier(px.snapshot(), now + 1)
        app._update_carrier(px.snapshot(), now + 1.5)
        assert app._deliver["phase"] == "settle"  # repeated sample
        px.status["height_at"] = time.time()
        app._update_carrier(px.snapshot(), now + 1.6)
    assert len([c for c in calls if c[0] == "move_by"]) == 11
    app._step_centre([{"px": 900, "py": 360}], 28)
    assert any(m.get("result") == "centring_failed" for m in app.radio.links.waiting().values())
    assert app.logic.release.kits == 5


def test_x8_loses_target_climbs_and_searches_again(tmp_path, setup_bundle):
    app, px, _ = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0, y=0)], 1)
    app.step(3, 2)
    app.step(4, 3)
    app.step(10, 4)
    assert app._deliver["phase"] == "search"
    app._step_centre([{"px": 640, "py": 360}], 11)
    px.status.update(height=10)
    app.step(16, 5)
    app.step(22, 6)
    assert app._deliver["stage"] == 0
    px.status.update(height=20)
    app.step(28, 7)
    app.step(34, 8)
    assert app._deliver["phase"] == "search"
    app.step(55, 9)
    assert any(m.get("result") == "target_lost" for m in app.radio.links.waiting().values())


def test_x8_climbs_one_stage_at_a_time_after_losing_target_low(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0, y=0)], 1)
    app.step(3, 2)
    app.step(4, 3)
    centred = [{"px": 640, "py": 360}]
    app._step_centre(centred, 5)
    px.status.update(height=10)
    app.step(11, 4)
    app._step_centre(centred, 12)
    px.status.update(height=3.5, height_at=time.time())
    app.step(18, 5)
    app.step(24, 6)
    assert app._deliver["stage"] == 1 and calls[-1][0] == "go_to"
    px.status.update(height=10)
    app.step(29, 7)
    app.step(35, 8)
    assert app._deliver["stage"] == 0 and calls[-1][0] == "go_to"
    px.status.update(height=20)
    app.step(41, 9)
    app.step(47, 10)
    assert app._deliver["phase"] == "search" and app.logic.release.kits == 5


def test_x8_reacquires_then_searches_and_defers_wait(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "WaitingToLand"
    app.handle_message(dict(type="targets", list_number=1, targets=[dict(id="1-01", x=0, y=0)]))
    app.step(3, 2)
    app.step(4, 3)
    app.step(10, 4)
    assert app._deliver["phase"] == "search"
    command(app, "go_wait")
    app.step(31, 5)
    assert app.state == "WaitingToLand" and app._deliver is None
    assert calls[-1][0] == "go_to"
    assert any(m.get("result") == "nobody_found" for m in app.radio.links.waiting().values())
    assert app.logic.release.kits == 5


def test_detector_passes_imgsz_and_keeps_original_pixels():
    from types import SimpleNamespace

    from drone.detector import find_people

    class FakeArr:
        def __init__(self, data):
            self._data = data

        def tolist(self):
            return self._data

    class FakeBoxes:
        def __init__(self, xyxy, conf, cls):
            self.xyxy = FakeArr(xyxy)
            self.conf = FakeArr(conf)
            self.cls = FakeArr(cls)

        def __len__(self):
            return len(self.conf.tolist())

    seen_calls = []

    class FakeModel:
        def predict(self, image, **kwargs):
            seen_calls.append(kwargs)
            return [SimpleNamespace(boxes=FakeBoxes(
                [[10, 20, 50, 80], [200, 200, 300, 300]],
                [0.8, 0.99],
                [0, 3],
            ))]

    dets = find_people(np.zeros((720, 1280, 3), np.uint8), FakeModel(), min_confidence=0.25, imgsz=(160, 256))
    assert seen_calls == [{"classes": [0], "conf": 0.25, "verbose": False, "imgsz": (160, 256)}]
    assert [(d["px"], d["py"]) for d in dets] == [(30.0, 50.0)]


def test_run_vision_emits_people_before_video_with_imgsz_and_frame_size():
    import queue
    import threading

    from drone import vision

    events = queue.Queue()
    jobs = queue.Queue()
    jobs.put({"job": "centre", "height_m": 20.0})
    order = []

    class FakeCam:
        ok = True

        def __init__(self, source=0, width=1280, height=720):
            self._frame = (time.time(), np.zeros((720, 1280, 3), np.uint8))

        def start(self):
            pass

        def newest_image(self):
            return self._frame

        def close(self):
            pass

    class FakeModel:
        names = {0: "person"}

        def predict(self, image, **kwargs):
            order.append(("predict", kwargs.get("imgsz"), image.shape[:2]))
            return []

    def fake_encode(frame, quality=75):
        order.append(("encode", quality))
        return b"jpg"

    orig_cam, orig_encode = vision.Camera, vision.encode_jpeg
    vision.Camera, vision.encode_jpeg = FakeCam, fake_encode
    try:
        t = threading.Thread(
            target=vision.run_vision,
            args=({"width": 1280, "height": 720}, "m.pt", 0.25, jobs, events, 0, lambda _: FakeModel()),
            daemon=True,
        )
        t.start()
        deadline = time.monotonic() + 2.0
        people_ev = video_ev = None
        while time.monotonic() < deadline and (people_ev is None or video_ev is None):
            try:
                ev = events.get(timeout=0.1)
            except queue.Empty:
                continue
            if ev["type"] == "people":
                people_ev = ev
            elif ev["type"] == "video":
                video_ev = ev
        jobs.put(None)
        t.join(timeout=2.0)
    finally:
        vision.Camera, vision.encode_jpeg = orig_cam, orig_encode

    assert people_ev is not None and video_ev is not None
    assert people_ev["imgsz"] == 256 and people_ev["frame_size"] == (1280, 720)
    assert isinstance(people_ev["infer_s"], float) and people_ev["infer_s"] >= 0.0
    assert order[0] == ("predict", (160, 256), (720, 1280))
    assert order[1][0] == "encode"


def test_vision_stays_on_the_cores_it_is_given(monkeypatch):
    import os
    import queue

    from drone import vision

    order = []

    class FakeCam:
        def __init__(self, **kwargs):
            order.append("camera")

        def start(self):
            pass

        def close(self):
            pass

    monkeypatch.setattr(vision, "Camera", FakeCam)
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {0, 1, 2, 3}, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda _pid, cores: order.append(list(cores)), raising=False)
    for limit, expected in (("2", [[2, 3], "camera"]), (None, ["camera"])):
        order.clear()
        monkeypatch.setenv("OMP_NUM_THREADS", limit) if limit else monkeypatch.delenv("OMP_NUM_THREADS", raising=False)
        jobs = queue.Queue()
        jobs.put(None)
        vision.run_vision({"width": 1280, "height": 720}, None, 0.25, jobs, queue.Queue())
        assert order == expected


def test_x8_enforces_strict_500ms_freshness_with_diagnostics(tmp_path, setup_bundle, monkeypatch, capsys):
    import queue

    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    app._vision_results = queue.SimpleQueue()
    now = 1000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px.status.update(heartbeat_at=now, armed=True, mode="GUIDED", height=20.0, height_at=now, speed=0.05)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0.0, y=0.0)], 1)
    app.step(10.0, now)
    app.step(11.0, now)
    calls.clear()
    assert app._deliver["phase"] == "centre" and app._deliver["stage"] == 0
    assert app._active_vision_job()["imgsz"] == 256

    # Stale frame (>0.50s) is always rejected even if stationary.
    frame_t = now + 0.1
    now += 0.7  # age = 0.60 s
    app._vision_results.put({
        "type": "people", "time": frame_t, "infer_s": 0.55, "imgsz": 256, "frame_size": (1280, 720),
        "detections": [{"px": 800.0, "py": 360.0, "confidence": 0.9}],
    })
    app._drain_vision(11.7)
    assert app._deliver["phase"] == "centre" and not calls
    assert app._deliver["reject_counts"]["stale frame"] == 1
    out = capsys.readouterr().out
    assert "stale frame" in out and "age=0.60s > 0.50s" in out and "infer=0.55s" in out and "imgsz=256" in out

    # Fresh frame (<=0.50s) at 256 is accepted.
    frame_t = now + 0.05
    now += 0.35  # age = 0.30 s
    app._vision_results.put({
        "type": "people", "time": frame_t, "infer_s": 0.27, "imgsz": 256, "frame_size": (1280, 720),
        "detections": [{"px": 800.0, "py": 360.0, "confidence": 0.9}],
    })
    app._drain_vision(12.05)
    assert app._deliver["phase"] == "settle"
    assert any(c[0] == "move_by" for c in calls)


def test_x8_rejects_frame_size_mismatch_and_invalid_pixels_with_diagnostics(tmp_path, setup_bundle, monkeypatch, capsys):
    import queue

    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    app._vision_results = queue.SimpleQueue()
    now = 2000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px.status.update(heartbeat_at=now, armed=True, mode="GUIDED", height=20.0, height_at=now, speed=0.05)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0.0, y=0.0)], 1)
    app.step(10.0, now)
    app.step(11.0, now)
    calls.clear()

    # Wrong frame resolution must be rejected instead of computing bogus offsets.
    now += 0.2
    app._vision_results.put({
        "type": "people", "time": now - 0.1, "infer_s": 0.1, "imgsz": 256, "frame_size": (640, 480),
        "detections": [{"px": 320.0, "py": 240.0, "confidence": 0.9}],
    })
    app._drain_vision(11.2)
    assert app._deliver["phase"] == "centre" and not calls
    assert app._deliver["reject_counts"]["frame size mismatch"] == 1

    # Out-of-bounds pixel must not crash DroneApp.
    app._vision_results.put({
        "type": "people", "time": now - 0.05, "infer_s": 0.1, "imgsz": 256, "frame_size": (1280, 720),
        "detections": [{"px": 1280.0, "py": 360.0, "confidence": 0.9}],
    })
    app._drain_vision(11.3)
    assert app._deliver["reject_counts"]["invalid projection"] == 1

    # Future timestamp rejected distinctly from stale frames.
    app._vision_results.put({
        "type": "people", "time": now + 0.2, "infer_s": 0.1, "imgsz": 256, "frame_size": (1280, 720),
        "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}],
    })
    app._drain_vision(11.4)
    assert app._deliver["reject_counts"]["future frame"] == 1

    out = capsys.readouterr().out
    assert "640x480 != 1280x720" in out
    assert "invalid projection" in out
    assert "future frame" in out
    app.step(17.0, now)
    assert "frame size mismatch=1" in capsys.readouterr().out


def test_x8_prefers_freshest_frame_and_uses_frame_pose_for_offset(tmp_path, setup_bundle, monkeypatch):
    import queue

    from shared.geo import to_gps

    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    app._vision_results = queue.SimpleQueue()
    now = 3000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px.status.update(heartbeat_at=now, armed=True, mode="GUIDED", height=20.0, height_at=now, heading=0.0, speed=0.0)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0.0, y=0.0)], 1)
    app.step(10.0, now)
    app.step(11.0, now)

    # Frame captured at x=0 sees person straight below (0, 0). Drone then drifted +2 m east.
    frame_t = now + 0.1
    px.status.update(lat=ORIGIN[0], lon=ORIGIN[1], height=20.0, height_at=frame_t, heading=0.0, roll=0.0, pitch=0.0)
    px._record_pose(frame_t)
    now = frame_t + 0.25
    lat, lon = to_gps(2.0, 0.0, ORIGIN)
    px.status.update(lat=lat, lon=lon, height=20.0, height_at=now, heading=0.0, roll=0.0, pitch=0.0)
    px._record_pose(now)

    # Queue an older frame with an off-centre detection and a newer frame with the person directly below frame_t.
    app._vision_results.put({
        "type": "people", "time": frame_t - 0.05, "frame_size": (1280, 720),
        "detections": [{"px": 100.0, "py": 360.0, "confidence": 0.9}],
    })
    app._vision_results.put({
        "type": "people", "time": frame_t, "frame_size": (1280, 720),
        "detections": [{"px": 640.0, "py": 360.0, "confidence": 0.9}],
    })
    app._drain_vision(11.35)
    move_calls = [c for c in calls if c[0] == "move_by"]
    assert len(move_calls) == 1
    # set_position_target_local_ned_send args: (..., type_mask, ahead_m, right_m, z, ...)
    assert move_calls[0][1][5] == pytest.approx(0.0, abs=0.05)
    assert move_calls[0][1][6] == pytest.approx(-2.0, abs=0.05)
    assert app._deliver["reject_counts"]["superseded"] == 1


def test_x8_does_not_repeat_a_failed_descent_after_reacquisition(tmp_path, setup_bundle):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20)
    app.state = "Flying"
    app.logic.set_targets([dict(id="1-01", x=0, y=0)], 1)
    app.step(3, 2)
    app.step(4, 3)
    centred = [{"px": 640, "py": 360}]
    app._step_centre(centred, 5)
    px.status.update(height=10)
    app.step(11, 4)
    app.step(17, 5)
    assert app._deliver["stage"] == 0
    px.status.update(height=20)
    app.step(23, 6)
    app._step_centre(centred, 24)
    px.status.update(height=10)
    app.step(30, 7)
    app.step(36, 8)
    assert app._deliver is None and app.logic.release.kits == 5
    assert any(m.get("result") == "target_lost" for m in app.radio.links.waiting().values())


def test_x8_can_divert_once_during_level_transit_only(tmp_path, setup_bundle, monkeypatch):
    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    px.status.update(armed=True, mode="GUIDED", height=20, height_at=time.time())
    app.state = "Flying"
    app.setup = {**app.setup, "fence": [[-100, -100], [100, -100], [100, 100], [-100, 100]]}
    refused = []
    monkeypatch.setattr(app.radio, "refuse", lambda msg, reason: refused.append(msg["list_number"]))

    def send(n, x):
        app.handle_message(dict(type="targets", list_number=n, targets=[dict(id=f"1-{n:02d}", x=x, y=0)]))

    send(1, 90)
    app.step(3, 2)
    assert app.build_status()["state"] == "Flying"
    send(2, 150)
    px.status.update(height=10)
    send(3, 40)
    px.status.update(height=20)
    app._deliver["phase"] = "centre"
    send(4, 40)
    app._deliver["phase"] = "goto"
    assert refused == [2, 3, 4]
    assert app.logic.current_target()["id"] == "1-01"
    send(5, 40)
    assert app._deliver["id"] == app.build_status()["target"] == "1-05"
    assert app._deliver["started"] == 3 and app.build_status()["state"] == "Delivering"
    send(6, 60)
    assert refused[-1] == 6
    assert len([c for c in calls if c[0] == "go_to"]) == 2


def test_bad_order_is_refused_without_crashing_and_invalid_strip_list_rejected(tmp_path, setup_bundle):
    calls = 0

    def boom(msg):
        nonlocal calls
        calls += 1
        raise KeyError("bad strip")

    gcs = Links("1", session=1, on_gcs=True)
    radio = DroneRadio(
        "1", session=1, on_message=boom, on_setup=lambda d: None,
        build_status=lambda: {}, stored_checksum=lambda: None,
    )
    gcs.queue_until_confirmed({"type": "strip_list", "plan_number": 1, "strips": [99], "id": 77})
    (pkt,) = gcs.due("wifi", 0.0)
    assert radio.handle_packet(pkt, "lora", 0.0) is False
    assert radio.handle_packet(pkt, "wifi", 0.1) is False
    assert calls == 1
    refused = [m for m in radio.links.waiting().values() if m["type"] == "refused"]
    assert [(m["order_number"], m["reason"]) for m in refused] == [(1, "other reason")]

    # Invalid strip number is refused before mutating scout state.
    app, _, _ = ready_app(tmp_path, setup_bundle)
    app.handle_message({"type": "strip_list", "plan_number": 5, "strips": [99], "session": 1, "number": 3})
    assert app.logic.strips == [] and app.logic.plan_number is None
    assert any(m["type"] == "refused" for m in app.radio.links.waiting().values())


def test_wifi_sender_drops_rejected_picture_and_keeps_network_failure(tmp_path, monkeypatch):
    import sys
    import types
    from drone.wifi_sender import run_wifi_sender

    mq = MediaQueue(tmp_path / "outbox")
    bad_path = mq.enqueue_jpeg("detection", "1-01", b"\xff\xd8\xffbad", 1.0)
    net_path = mq.enqueue_jpeg("detection", "1-02", b"\xff\xd8\xffnet", 2.0)
    stop = asyncio.Event()
    sent = []

    class FakeWS:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def send(self, data):
            sent.append(data)

        async def recv(self):
            if len(sent) == 2:
                return json.dumps({"ok": False, "error": "corrupt"})
            stop.set()
            raise OSError("dropped")

    monkeypatch.setitem(sys.modules, "websockets", types.SimpleNamespace(connect=lambda *a, **kw: FakeWS()))
    asyncio.run(run_wifi_sender("ws://127.0.0.1:8000/ws/media/1", mq, stop))
    assert not bad_path.exists() and not bad_path.with_suffix(".json").exists()
    assert net_path.exists() and net_path.with_suffix(".json").exists()
    assert mq.next_picture()[0]["id"] == "1-02"


def _other_setup() -> dict[str, Any]:
    """A setup for a different plan, so a different checksum."""
    settings, drones = load_mission_bundle()
    settings = {**settings, "strip_spacing_m": settings["strip_spacing_m"] + 1}
    return setup_data(make_plan(boundary_to_metres(load_kml(REF_KML), ORIGIN), ORIGIN, settings, drones))


def test_a_new_plan_starts_a_fresh_mission_but_a_restart_keeps_progress(tmp_path: Path) -> None:
    mission_cfg, drones = load_mission_bundle()
    first, second = _real_setup(), _other_setup()
    assert first["checksum"] != second["checksum"]

    scout = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", _make_pixhawk("1")[0])
    assert scout.save_setup(first) is None
    assert scout.logic.set_strip_list([1, 2], 2817)
    scout.logic.strips_done.add(1)
    scout.logic.counter = 7
    scout.save_state()
    # The program restarts, or the same plan is sent again: the mission goes on
    scout = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", _make_pixhawk("1")[0])
    assert scout.save_setup(first) is None
    assert (scout.logic.plan_number, scout.logic.strips_done) == (2817, {1})
    # A different plan is a new mission: an old strip must never count as searched, and a low number must be taken
    assert scout.save_setup(second) is None
    assert (scout.logic.plan_number, scout.logic.strips, scout.logic.strips_done) == (None, [], set())
    assert scout.logic.counter == 7  # report IDs stay unique
    assert scout.logic.set_strip_list([3], 769)
    reloaded = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", _make_pixhawk("1")[0])
    assert (reloaded.logic.plan_number, reloaded.logic.strips_done) == (769, set())

    x8 = DroneApp("3", drones["3"], mission_cfg, tmp_path / "d3", _make_pixhawk("3")[0])
    assert x8.save_setup(first) is None
    x8.logic.set_kits(2)
    assert x8.logic.set_targets([{"id": "1-07", "x": 10.0, "y": 20.0}], 2820)
    x8.logic.served.append({"survivor": "1-05", "x": 5.0, "y": 5.0})
    x8.save_state()
    assert x8.save_setup(first) is None
    assert (x8.logic.release.kits, x8.logic.list_number) == (2, 2820)
    assert x8.save_setup(second) is None
    assert x8.logic.release.kits == second["settings"]["kits_per_load"]
    assert (x8.logic.list_number, x8.logic.targets, x8.logic.served) == (None, [], [])
    assert not x8.logic.already_served(5.0, 5.0)
    assert x8.logic.set_targets([{"id": "1-01", "x": 1.0, "y": 2.0}], 768)


def test_a_new_plan_is_refused_in_the_air(tmp_path: Path) -> None:
    mission_cfg, drones = load_mission_bundle()
    px = _make_pixhawk("3")[0]
    x8 = DroneApp("3", drones["3"], mission_cfg, tmp_path / "d3", px)
    assert x8.save_setup(_real_setup()) is None
    x8.logic.set_kits(2)
    px.status.update(armed=True)
    assert x8.save_setup(_other_setup()) == "in the air"
    assert x8.logic.release.kits == 2


def test_the_same_area_planned_again_is_a_new_mission(tmp_path: Path) -> None:
    """The simulation uploads the same KML from the same GPS origin every run, so the plan alone is identical."""
    mission_cfg, drones = load_mission_bundle()
    plan = make_plan(boundary_to_metres(load_kml(REF_KML), ORIGIN), ORIGIN, *load_mission_bundle())
    first, again = setup_data(new_mission(dict(plan))), setup_data(new_mission(dict(plan)))
    assert setup_data(plan)["checksum"] == setup_data(dict(plan))["checksum"]
    assert first["checksum"] != again["checksum"]
    assert verify_setup_checksum(first) and verify_setup_checksum(again)  # the drone accepts the new field
    scout = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", _make_pixhawk("1")[0])
    assert scout.save_setup(first) is None
    scout.logic.strips_done.add(4)
    assert scout.save_setup(again) is None
    assert scout.logic.strips_done == set()


def test_x8_sidestep_avoids_geofence_wall_and_tracks_chosen_axis(tmp_path: Path, setup_bundle) -> None:
    from shared.geo import to_gps

    app, px, calls = ready_app(tmp_path, setup_bundle, "3")
    app.setup = {**app.setup, "fence": [[-10, -10], [10, -10], [10, 10], [-10, 10]]}
    # Near east fence (0.1 m away) facing north: right (+x) hits wall, so X8 must step left (-x).
    lat, lon = to_gps(9.9, 0.0, ORIGIN)
    px.status.update(armed=True, mode="GUIDED", lat=lat, lon=lon, height=3.5, height_at=time.time(), heading=0.0)
    app.state = "Delivering"
    app.logic.set_targets([{"id": "1-01", "x": 9.9, "y": 0.0}], 1)
    app._deliver = dict(
        id="1-01", target={"id": "1-01", "x": 9.9, "y": 0.0}, stage=2, stalled=0, best=999.0,
        acquired=True, recovering=False, reacquired=False, phase="centre", started=1.0, seen_at=1.0,
    )
    app._step_centre([{"px": 640.0, "py": 360.0}], 2.0)
    assert app._deliver["phase"] == "sidestep"
    move_call = [c for c in calls if c[0] == "move_by"][-1]
    assert move_call[1][6] < 0  # right_m is negative -> stepped left away from east fence
    assert app._deliver["step_vec"] == pytest.approx((-1.0, 0.0))

    # Moving 0.45 m left (away from east fence) triggers release cleanly.
    lat2, lon2 = to_gps(9.45, 0.0, ORIGIN)
    px.status.update(lat=lat2, lon=lon2, height=3.5, height_at=time.time())
    app._release(px.snapshot(), 3.0)
    assert any(m["type"] == "delivery" and m["result"] == "delivered" for m in app.radio.links.waiting().values())


def test_new_scout_sortie_clears_only_reassigned_progress():
    logic = ScoutLogic("1", saved={"strips_done": [1, 2], "plan_number": 3})
    for i in range(10):
        logic.record_frame_on_strip(1, i / 10)
    assert logic.set_strip_list([1], 4)
    assert not logic.set_strip_list([2], 3)
    assert logic.full_state()["strips_done"] == [2]
    assert not logic.strip_was_covered(1)[0]
    assert ScoutLogic("1", saved=logic.dump()).full_state()["strips_done"] == [2]
