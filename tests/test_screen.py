"""Automated tests for gcs.image_receiver and gcs.screen (server + UI invariants)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
from fastapi import WebSocket, WebSocketDisconnect
from fastapi.testclient import TestClient

from gcs.mission_state import new_state
from gcs.screen import server as screen_server
from gcs.screen.server import create_app
from shared.settings import DEFAULT_CONFIG_DIR, load_mission_bundle, load_settings


def _make_jpeg(w: int = 32, h: int = 24) -> bytes:
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :, 1] = 200
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


class FakeRuntime:
    """Minimal runtime implementing the exact interface shared with Opus."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        self.drones = load_mission_bundle()[1]
        self.map = load_settings(DEFAULT_CONFIG_DIR / "map.yaml")
        self.state = new_state()
        self.attached_apps: list[Any] = []
        self.actions: list[tuple[str, dict[str, Any]]] = []
        self.video_calls: list[str] = []
        self.picture_calls: list[tuple[str, str, str, str, float]] = []
        self.reject_action: str | None = None
        self.report_data: dict[str, Any] | None = None

    def attach(self, app: Any) -> None:
        self.attached_apps.append(app)

        @app.websocket("/ws/drone/{drone}")
        async def _ws_drone_probe(ws: WebSocket, drone: str) -> None:
            await ws.accept()
            await ws.send_json({"drone": drone})
            await ws.close()

    def snapshot(self) -> dict[str, Any]:
        return {
            **self.state,
            "now": 1700000100.0,
            "ready": {"1": [], "2": ["GPS fix < 3D"], "3": ["Not verified"]},
            "setup": {
                "origin": [12.9716, 79.1586],
                "boundary": [[-200, -6], [200, -6], [200, 244], [-200, 244], [-200, -6]],
                "settings": {"strip_spacing_m": 19},
                "drones": {"1": {"height_m": 30, "speed_mps": 6}},
                "busy": False,
                "error": "",
            },
            "safe_to_load": False,
            "can_launch": ["2"],
        }

    def report(self) -> dict[str, Any] | None:
        return self.report_data

    async def action(self, name: str, data: dict[str, Any]) -> dict[str, Any] | None:
        if self.reject_action == name:
            raise ValueError(f"Rejected {name}")
        self.actions.append((name, data))
        if name == "start":
            self.state["stage"] = "Running"
            self.state["started_at"] = 1700000000.0
        elif name == "return_all":
            self.state["stage"] = "Finishing"
        elif name == "land_all":
            self.state["stage"] = "Emergency"
        return None

    async def video(self, drone: str) -> None:
        self.video_calls.append(drone)
        self.state["drones"][drone]["video_at"] = 1700000100.0

    async def picture(
        self, drone: str, kind: str, sid: str, path: str, image_time: float
    ) -> None:
        self.picture_calls.append((drone, kind, sid, path, image_time))


def _client(runtime: FakeRuntime, host: str = "127.0.0.1") -> TestClient:
    app = create_app(runtime)
    return TestClient(app, base_url="http://127.0.0.1:8000", client=(host, 50000))


def test_attach_and_react_bundle_and_map_endpoints_served(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    import re

    rt = FakeRuntime(tmp_path)
    app = create_app(rt)
    assert len(rt.attached_apps) == 1
    assert rt.attached_apps[0] is app

    client = TestClient(app, base_url="http://127.0.0.1:8000", client=("127.0.0.1", 50000))
    index_resp = client.get("/")
    assert index_resp.status_code == 200
    assert "<title>RescueSwarm</title>" in index_resp.text
    assert '<div id="root"></div>' in index_resp.text

    assets = re.findall(r'/(assets/[^"\']+)', index_resp.text)
    assert len(assets) >= 2
    for asset in assets:
        r = client.get(f"/{asset}")
        assert r.status_code == 200, asset

    # Map metadata & tile caching (without external network calls)
    map_info = client.get("/api/map")
    assert map_info.status_code == 200
    assert set(map_info.json()) == {"attribution", "min_zoom", "max_zoom"}

    monkeypatch.setattr(screen_server, "TILE_DIR", tmp_path / "tiles")
    jpg = _make_jpeg()
    fetches: list[str] = []
    monkeypatch.setattr(screen_server, "_tile", lambda url, file: (fetches.append(url), file.parent.mkdir(parents=True, exist_ok=True), file.write_bytes(jpg), jpg)[3])
    assert client.get("/tiles/18/100/200").content == jpg
    assert len(fetches) == 1
    assert client.get("/tiles/-1/0/0").status_code == 404
    assert client.get("/tiles/10/9999/0").status_code == 404

    # Ensure no external web tile providers or CDNs exist in built UI or source
    ui_src = Path(__file__).resolve().parent.parent / "gcs" / "screen" / "ui" / "src"
    for path in list(ui_src.rglob("*.js")) + list(ui_src.rglob("*.jsx")) + list(ui_src.rglob("*.css")):
        txt = path.read_text(encoding="utf-8")
        assert "openstreetmap" not in txt.lower(), path
        assert "unpkg.com" not in txt.lower(), path
        assert "DEFAULT_ITEMS" not in txt, path


def test_operator_security_guards_and_allowed_actions(tmp_path: Path):
    rt = FakeRuntime(tmp_path)
    local = _client(rt, host="127.0.0.1")

    # Non-loopback host blocked everywhere
    remote = _client(rt, host="192.168.10.50")
    assert remote.get("/").status_code == 403
    assert remote.get("/api/state").status_code == 403
    assert remote.post("/api/action", json={"action": "start"}).status_code == 403

    # Cross-origin and mismatched local-port Origin headers blocked
    assert local.post(
        "/api/action",
        json={"action": "start"},
        headers={"Origin": "https://evil.example"},
    ).status_code == 403
    assert local.post(
        "/api/action",
        json={"action": "start"},
        headers={"Origin": "http://127.0.0.1:9999"},
    ).status_code == 403
    assert local.get("/api/state", headers={"Sec-Fetch-Site": "cross-site"}).status_code == 403

    # Disallowed/arbitrary actions rejected
    for bad in ("drop_kit", "move_drone", "add_survivor", "change_strip", "inject_telemetry"):
        r = local.post("/api/action", json={"action": bad})
        assert r.status_code == 400

    # Agreed human actions succeed and pass exact payload
    assert local.post("/api/action", json={"action": "load_kml", "kml": "<kml/>"}).status_code == 200
    assert local.post("/api/action", json={"action": "plan", "settings": {"hover_limit_s": 45}, "drones": {"1": {"height_m": 30, "speed_mps": 6}}}).status_code == 200
    assert local.post("/api/action", json={"action": "upload"}).status_code == 200
    assert local.post("/api/action", json={"action": "start"}).status_code == 200
    assert local.post("/api/action", json={"action": "late_launch", "drone": "2"}).status_code == 200
    assert local.post("/api/action", json={"action": "kits_loaded"}).status_code == 200
    assert local.post("/api/action", json={"action": "return_all"}).status_code == 200
    assert local.post("/api/action", json={"action": "land_all"}).status_code == 200

    assert [name for name, _ in rt.actions] == [
        "load_kml", "plan", "upload", "start", "late_launch", "kits_loaded", "return_all", "land_all"
    ]
    assert rt.actions[0][1] == {"kml": "<kml/>"}
    assert rt.actions[4][1] == {"drone": "2"}

    # Runtime ValueError maps cleanly to 400
    rt.reject_action = "upload"
    rej = local.post("/api/action", json={"action": "upload"})
    assert rej.status_code == 400
    assert rej.json() == {"ok": False, "error": "Rejected upload"}


def test_media_ws_ip_checks_decodability_and_picture_serving(tmp_path: Path):
    rt = FakeRuntime(tmp_path)
    app = create_app(rt)

    # Wrong drone IP and unknown drone rejected with 1008
    wrong_ip_client = TestClient(app, base_url="http://127.0.0.1:8000", client=("192.168.10.12", 50000))
    with pytest.raises(WebSocketDisconnect) as denied:
        with wrong_ip_client.websocket_connect("/ws/media/1"):
            pass
    assert denied.value.code == 1008

    # Dynamic DHCP mode: when wifi_ip is unset/null, any non-browser client IP may connect
    rt_dhcp = FakeRuntime(tmp_path / "dhcp")
    rt_dhcp.drones["1"]["wifi_ip"] = None
    dhcp_client = TestClient(create_app(rt_dhcp), base_url="http://127.0.0.1:8000", client=("192.168.10.99", 50000))
    with dhcp_client.websocket_connect("/ws/drone/1") as ws_dhcp:
        assert ws_dhcp.receive_json() == {"drone": "1"}

    loopback = TestClient(app, base_url="http://127.0.0.1:8000", client=("127.0.0.1", 50000))
    with pytest.raises(WebSocketDisconnect) as denied:
        with loopback.websocket_connect("/ws/media/4"):
            pass
    assert denied.value.code == 1008

    with pytest.raises(WebSocketDisconnect) as denied:
        with loopback.websocket_connect("/ws/media/1", headers={"Origin": "http://127.0.0.1:8000"}):
            pass
    assert denied.value.code == 1008

    # Both media and control sockets accept the assigned drone.
    drone1 = TestClient(app, base_url="http://127.0.0.1:8000", client=("192.168.10.11", 50000))
    with drone1.websocket_connect("/ws/drone/1") as ws_probe:
        assert ws_probe.receive_json() == {"drone": "1"}

    jpg = _make_jpeg()
    with drone1.websocket_connect("/ws/media/1") as ws:
        # 4-byte JPEG header alone and truncated/corrupt bytes MUST NOT unlock video readiness
        ws.send_bytes(b"\xff\xd8\xff\xe0")
        ws.send_bytes(b"\xff\xd8\xff\xe0not-a-real-jpeg")
        # Send valid picture to ensure loop processed prior frames too
        ws.send_text(json.dumps({"type": "picture", "kind": "detection", "id": "1-01", "image_time": 10.5}))
        ws.send_bytes(jpg)
        ack1 = ws.receive_json()
        assert ack1["ok"] is True
        assert rt.video_calls == []
        assert app.state.image_receiver.latest_frame("1") is None

        # Malformed picture bytes rejected
        ws.send_text(json.dumps({"type": "picture", "kind": "proof", "id": "1-01", "image_time": 11.0}))
        ws.send_bytes(b"\xff\xd8\xff\xe0corrupt")
        bad_ack = ws.receive_json()
        assert bad_ack["ok"] is False

        # Path-traversal id rejected
        ws.send_text(json.dumps({"type": "picture", "kind": "proof_high", "id": "../evil", "image_time": 12.0}))
        ws.send_bytes(jpg)
        bad_id = ws.receive_json()
        assert bad_id["ok"] is False

        # Valid JPEG video frame unlocks video readiness
        ws.send_bytes(jpg)
        for broken in ("not json", "[]", '{"type": "video"}'):
            ws.send_text(broken)
            assert ws.receive_json()["ok"] is False
        ws.send_text(json.dumps({"type": "picture", "kind": "proof_high", "id": "1-01", "image_time": 13.0}))
        ws.send_bytes(jpg)
        ack2 = ws.receive_json()
        assert ack2["ok"] is True

    assert rt.video_calls == ["1"]
    assert [(kind, stamp) for _, kind, _, _, stamp in rt.picture_calls] == [
        ("detection", 10.5), ("proof_high", 13.0),
    ]
    for drone_id, _, sid, rel_path, _ in rt.picture_calls:
        assert drone_id == "1" and sid == "1-01"
        assert not Path(rel_path).is_absolute()
        assert (tmp_path / rel_path).is_file()
        assert loopback.get(f"/api/pictures/{rel_path}").status_code == 200

    # Traversal outside runtime.folder blocked
    assert loopback.get("/api/pictures/../../pyproject.toml").status_code in (403, 404)

    # Video is the newest frame as one short response. An endless stream per drone would hold one of the
    # browser's 6 connections each, and the screen's state requests would wait behind them.
    resp = loopback.get("/api/video/1")
    assert resp.status_code == 200 and resp.headers["content-type"] == "image/jpeg" and resp.content == jpg
    assert loopback.get("/api/video/2").status_code == 404  # no frame yet
    assert loopback.get("/api/video/9").status_code == 404


def test_report_serving_and_export(tmp_path: Path):
    rt = FakeRuntime(tmp_path)
    client = _client(rt)

    assert client.get("/api/report").json() is None
    assert client.get("/api/report/export").status_code == 404

    rt.report_data = {"mission_s": 612.5, "finish_reason": "all work done", "survivors": []}
    assert client.get("/api/report").json() == rt.report_data
    exp = client.get("/api/report/export")
    assert 'attachment; filename="report.json"' in exp.headers["content-disposition"]
    assert exp.json() == rt.report_data
