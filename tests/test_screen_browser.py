"""Headless Chromium Playwright end-to-end test over loopback uvicorn on an ephemeral port."""

from __future__ import annotations

import socket
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import uvicorn
from playwright.sync_api import sync_playwright

from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.mission_control import MissionControl
from gcs.mission_state import LINK_WEAK_S, new_state
from gcs.planner import make_plan
from gcs.screen.server import create_app
from shared.links import LINKS
from shared.settings import DEFAULT_CONFIG_DIR, load_mission_bundle, load_settings

ORIGIN = [-35.363261, 149.165230]
REF_KML = Path(__file__).resolve().parent / "data" / "reference.kml"


def _dummy_tile_jpeg() -> bytes:
    img = np.zeros((16, 16, 3), dtype=np.uint8)
    img[:, :, :] = 32
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


class LivePlanFakeRuntime:
    """Fake runtime backed by a real reference.kml plan for headless browser verification."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        settings, drones = load_mission_bundle()
        self.drones = drones
        self.map = load_settings(DEFAULT_CONFIG_DIR / "map.yaml")
        gps = load_kml(REF_KML)
        self.boundary_gps = gps
        plan = make_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, settings, drones)

        self.state = new_state()
        self.state["stage"] = "Ready"
        self.state["plan"] = plan
        self.state["strips"] = {
            str(s["number"]): {**s, "status": "Waiting", "owner": None, "failed": 0, "percent": None}
            for s in plan["strips"]
        }
        self.state["drones"]["1"].update({"x": 10.0, "y": 20.0, "height": 30.0, "battery": 95, "mode": "AUTO", "armed": False, "links": {"lora": time.time() + 3600, "wifi": time.time() + 3600}})
        self.state["drones"]["2"].update({"x": -2.0, "y": 2.0, "height": 0.0, "battery": 98, "mode": "STABILIZE", "armed": False, "links": {"lora": time.time() + 3600, "wifi": time.time() - 60}})
        self.state["drones"]["3"].update({"x": 2.0, "y": 0.0, "height": 0.0, "battery": 99, "mode": "GUIDED", "armed": False, "kits": 5, "links": {"lora": time.time() + 3600, "wifi": time.time() + 3600}})
        self.state["x8"]["kits"] = 5
        verified = {"checksum": plan["checksum"], "fence": True, "mission": True, "setup": True}
        self.state["drones"]["1"]["verified"] = verified
        self.state["drones"]["2"]["verified"] = {**verified, "fence": False}
        self.control = MissionControl(folder / "control")
        self.control.state.data = self.state
        self.actions: list[tuple[str, dict[str, Any]]] = []
        self.safe_to_load = False

    def attach(self, app: Any) -> None:
        pass

    def _up(self, d: str, now: float) -> dict[str, bool]:
        r = self.state["drones"][d]
        times = {**{link: r["links"].get(link) for link in LINKS}, "video": r["video_at"]}
        return {name: at is not None and now - at < LINK_WEAK_S for name, at in times.items()}

    def snapshot(self) -> dict[str, Any]:
        now = time.time()
        plan = self.state["plan"]
        return {
            **self.state,
            "now": now,
            "ready": {"1": [], "2": ["GPS fix < 3D"], "3": ["Not verified"]},
            "setup": {
                "origin": plan["origin"],
                "boundary": plan["boundary"],
                "boundary_gps": self.boundary_gps,
                "settings": plan["settings"],
                "drones": plan["drones"],
                "busy": False,
                "error": "",
            },
            "up": {d: self._up(d, now) for d in self.drones},
            "safe_to_load": self.safe_to_load,
            "kits_at_base": 7,
            "x8_route": {"now": ["1-01"] if "1-01" in self.state["survivors"] else [], "later": []},
            "safe_to_approach": ["2"],
            "can_launch": ["2"] if self.state["stage"] == "Running" else [],
            "blocked": {
                **{name: {"1": [], "2": ["it is not flying"], "3": []} for name in ("pause", "land", "resume", "restart")},
                "continue": ["nothing is left to do"], "new_mission": [],
            },
        }

    def report(self) -> dict[str, Any] | None:
        return self.control.report()  # the real one, so the page is tested with the real names

    async def action(self, name: str, data: dict[str, Any]) -> dict[str, Any] | None:
        self.actions.append((name, data))
        if name == "start":
            self.state["stage"] = "Running"
            self.state["started_at"] = time.time() - 5.0
            self.state["drones"]["1"].update({"state": "Searching", "armed": True, "strip": 1, "x": 15.0, "y": 80.0})
            self.state["strips"]["1"]["status"] = "Flying"
            self.state["survivors"]["1-01"] = {
                "id": "1-01", "status": "Confirmed", "job": "Queued", "last_failure": "target_lost",
                "x": 45.0, "y": 110.0, "exact": False, "sightings": {},
                "confidence": 0.91, "found_by": "1", "created_at": time.time(),
                "tries": 0, "active_list": None, "not_found_at": None,
                "delivered_at": None, "kit": False, "proofs": [],
            }
            self.state["survivors"]["2-36"] = {
                **self.state["survivors"]["1-01"],
                "id": "2-36", "status": "Doubtful", "job": "Open", "last_failure": None, "number": 1, "rejected": True,
            }
            self.state["x8"]["sent"] = [{"id": "1-01", "x": 45.0, "y": 110.0}]
            self.state["messages"].append({"time": time.time(), "text": "Mission started"})
        elif name == "plan":
            new_s = {**self.state["plan"]["settings"], **data.get("settings", {})}
            new_d = {
                k: {**self.state["plan"]["drones"][k], **data.get("drones", {}).get(k, {})}
                for k in self.state["plan"]["drones"]
            }
            self.state["plan"] = {**self.state["plan"], "settings": new_s, "drones": new_d}
        elif name == "land_all":
            self.state["stage"] = "Emergency"
        elif name == "return_all":
            self.state["stage"] = "Finishing"
        elif name in ("pause", "resume"):
            for d in [data["drone"]] if data.get("drone") else "123":
                self.state["drones"][d]["paused"] = "hover" if name == "pause" else None
                self.state["drones"][d]["heard_at"] = time.time()
        return None

    async def video(self, drone: str) -> None:
        pass

    async def picture(self, drone: str, kind: str, sid: str, path: str, image_time: float) -> None:
        pass


def _start_loopback_uvicorn(app: Any) -> tuple[uvicorn.Server, threading.Thread, int]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", 0))
    sock.listen(16)
    port = sock.getsockname()[1]

    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    server = uvicorn.Server(config)

    def _run() -> None:
        server.run(sockets=[sock])

    thread = threading.Thread(target=_run, daemon=True)
    thread.start()

    deadline = time.monotonic() + 5.0
    while not server.started and time.monotonic() < deadline:
        time.sleep(0.02)
    assert server.started, "Uvicorn failed to start on loopback ephemeral port"
    return server, thread, port


def test_headless_chromium_setup_flight_map_and_hold_cancel(tmp_path: Path):
    rt = LivePlanFakeRuntime(tmp_path)
    app = create_app(rt)
    server, thread, port = _start_loopback_uvicorn(app)
    tile_jpg = _dummy_tile_jpeg()

    page_errors: list[str] = []
    console_errors: list[str] = []
    expecting_abort = False

    try:
        with sync_playwright() as p:
            browser = p.chromium.launch(headless=True)
            page = browser.new_page(viewport={"width": 1366, "height": 768})
            page.on("pageerror", lambda err: page_errors.append(str(err)))
            page.on(
                "console",
                lambda msg: console_errors.append(msg.text)
                if msg.type == "error" and not (expecting_abort and "ERR_FAILED" in msg.text)
                else None,
            )
            page.route("**/tiles/**", lambda route: route.fulfill(status=200, content_type="image/jpeg", body=tile_jpg))

            page.goto(f"http://127.0.0.1:{port}/", wait_until="domcontentloaded")
            page.wait_for_selector(".app.page-Setup")
            theme = lambda: page.evaluate("document.documentElement.dataset.theme")
            assert theme() == "dark"
            page.get_by_role("button", name="Use the light theme").click()
            page.reload()
            page.wait_for_selector(".app.page-Setup")
            assert theme() == "light"  # remembered

            # 1. Setup page shows Ready stage, visible Leaflet map with layers, and spec settings
            assert page.locator(".bar dd").nth(0).text_content() == "Ready"
            map_box = page.locator(".map-box").bounding_box()
            assert map_box is not None and map_box["width"] > 400 and map_box["height"] > 300
            # Wait for Leaflet SVG layers (boundary + fence + 22 strips >= 24 paths)
            page.wait_for_function("document.querySelectorAll('.map-box svg path').length >= 24")

            # Step 4 (Ready) shows uploaded verification and pre-flight problems
            ready_cards = page.locator(".ready")
            assert "Ready" in ready_cards.nth(0).inner_text()
            assert "Plan uploaded and checked" in ready_cards.nth(0).inner_text()
            assert "GPS fix < 3D" in ready_cards.nth(1).inner_text()
            assert "Not ready" in ready_cards.nth(2).inner_text()

            # Step 2: settings editable before Start; preserves 19 m spacing when overlap untouched
            page.locator("button[aria-label='Step 2: Make the plan']").click()
            overlap_inp = page.locator("label.field:has-text('Strip overlap') input")
            overlap_inp.wait_for(state="visible")
            assert not overlap_inp.is_disabled()
            page.locator("label.field:has-text('Starting kits') input").fill("8")

            page.locator("button:has-text('Make plan')").click()
            page.wait_for_timeout(150)
            plan_actions = [d for n, d in rt.actions if n == "plan"]
            assert "strip_spacing_m" not in plan_actions[-1]["settings"]

            assert plan_actions[-1]["settings"]["kits_per_load"] == 8

            # Lower 7-inch height to 20 m without editing overlap -> spacing stays unchanged (19), overlap updates to ~1.7%
            h2_inp = page.locator(".group.drone-2 label.field:has-text('Height') input")
            h2_inp.fill("20")
            assert float(overlap_inp.input_value()) == pytest.approx(1.7, abs=0.1)
            page.locator("button:has-text('Make plan')").click()
            page.wait_for_timeout(150)
            plan_actions = [d for n, d in rt.actions if n == "plan"]
            assert "strip_spacing_m" not in plan_actions[-1]["settings"]
            assert plan_actions[-1]["drones"]["2"]["height_m"] == 20

            # Edit overlap to 20% at 20 m height -> computes effective spacing <= 20*1280/1324*0.80 (~15.46)
            overlap_inp.fill("20")
            page.locator("button:has-text('Make plan')").click()
            page.wait_for_timeout(250)
            plan_actions = [d for n, d in rt.actions if n == "plan"]
            expected_spacing = 20.0 * 1280.0 / 1324.0 * 0.80
            assert plan_actions[-1]["settings"]["strip_spacing_m"] == pytest.approx(expected_spacing, abs=0.02)
            assert float(overlap_inp.input_value()) == pytest.approx(20.0, abs=0.1)

            # 2. Go to Step 4 and click Start -> transitions cleanly to Flight with NO Leaflet/console errors
            page.locator("button[aria-label='Step 4: Start the mission']").click()
            page.locator("button:has-text('Start mission')").click()
            page.wait_for_selector(".app.page-Flight")
            assert page.locator(".bar dd").nth(0).text_content() == "Running"

            flight_map_box = page.locator(".map-box").bounding_box()
            assert flight_map_box is not None and flight_map_box["width"] > 400 and flight_map_box["height"] > 300
            page.wait_for_selector(".survivor-mark")
            assert page.locator(".route.now").count() == 1  # also when the X8 is still on the pad
            page.wait_for_selector(".drone-mark")

            # All 3 drone cards visible with live status and link badges
            assert page.locator(".drone-card").count() == 3
            for d_idx in range(3):
                assert page.locator(".drone-card").nth(d_idx).is_visible()

            assert page.locator(".drone-card", has_text="Safe to approach").count() == 1
            assert page.locator(".drone-card").nth(0).locator(".links .bad").count() == 0
            assert page.locator(".drone-card").nth(1).locator(".links .bad").all_text_contents() == ["Wi-Fi down"]

            # Survivor card and message log populated
            assert "Node 1" in page.locator(".found").inner_text()
            assert "1-01" not in page.locator(".found").inner_text()
            assert "2-36" not in page.locator(".found").inner_text()
            assert "Rejected node 1" in page.locator(".found").inner_text()
            assert "The laptop sees no person. The X8 looks here last." in page.locator(".found").inner_text()
            assert "Node undefined" not in page.locator(".found").inner_text()
            assert "1 confirmed · 1 rejected" in page.locator(".found .pane-head").inner_text()
            page.wait_for_function("document.querySelectorAll('.bar dd')[2].textContent === '1'")  # the number counts up
            assert "Lost sight of person. Retry queued" in page.locator(".found").inner_text()
            assert page.locator(".surv-card").count() == 2
            assert page.locator(".surv-card.unsure").count() == 1
            assert page.locator(".survivor-mark").count() == 2
            assert page.locator(".survivor-mark.unsure").count() == 1
            assert "NaN" not in page.locator(".map-box").inner_text()
            assert "Mission started" in page.locator(".messages").inner_text()

            # Settings locked after Start
            page.locator("nav button:has-text('Setup')").click()
            page.locator("button[aria-label='Step 2: Make the plan']").click()
            assert page.locator("label.field:has-text('Strip overlap') input").is_disabled()
            page.locator("nav button:has-text('Flight')").click()
            page.wait_for_selector(".app.page-Flight")

            # 3. Alarm, safe_to_load & outage/recovery while Running (Launch 7-inch scout visible)
            rt.state["pad"]["alarm_since"] = time.time()
            rt.state["pad"]["blocked"] = {"1": time.time()}
            page.wait_for_selector(".alarm")
            rt.state["drones"]["3"]["kits"] = rt.state["x8"]["kits"] = 1
            rt.safe_to_load = True
            page.wait_for_timeout(500)
            assert page.locator(".load").count() == 0
            launch_btn = page.locator("button:has-text('Launch 7-inch scout')")
            launch_btn.wait_for(state="visible")

            # Connection outage hides safe-to-load, disables launch, keeps alarms & emergency bar
            expecting_abort = True
            page.route("**/api/state", lambda route: route.abort())
            page.wait_for_selector(".alerts .notice.danger:has-text('The GCS does not answer')")
            assert page.locator(".load").count() == 0
            assert launch_btn.is_disabled()
            assert page.locator(".alarm").is_visible()
            assert page.locator(".emergency").is_visible()

            # Recover connection -> safe-to-load and Launch button restore cleanly
            rt.state["pad"]["alarm_since"] = None
            rt.state["pad"]["blocked"] = {}
            page.unroute("**/api/state")
            expecting_abort = False
            page.wait_for_selector(".load")
            assert not launch_btn.is_disabled()
            reload_input = page.locator(".load input")
            reload_input.fill("8")
            assert page.locator(".load button").is_disabled()
            reload_input.fill("6")
            assert "7 aboard / 1 left at base" in page.locator(".load").inner_text()
            page.locator(".load button").click()
            page.wait_for_timeout(200)
            assert ("kits_loaded", {"added": 6}) in rt.actions

            # 4. Hold 2 s emergency button: short press cancels cleanly; full 2 s triggers land_all
            page.screenshot(path=tmp_path / "flight.png")
            page.get_by_role("button", name="Pause all").click()
            page.wait_for_function("document.querySelector('.bar dd').textContent === 'Paused'")
            assert "Paused on the ground" in page.locator(".drone-card").nth(1).inner_text()
            page.locator(".drone-card").nth(0).get_by_role("button", name="Resume").click()
            page.wait_for_function("document.querySelector('.bar dd').textContent === 'Running'")
            page.get_by_role("button", name="Resume all").click()
            page.get_by_role("button", name="Resume all").wait_for(state="detached")
            home = page.locator(".drone-card").nth(1).get_by_role("button", name="Bring home")
            assert home.get_attribute("aria-disabled") == "true" and home.get_attribute("title") == "it is not flying"
            page.locator(".drone-card").nth(2).get_by_role("button", name="Restart").click()
            page.wait_for_timeout(150)
            assert [a for a in rt.actions if a[0] in ("pause", "resume", "restart")] == [
                ("pause", {}), ("resume", {"drone": "1"}), ("resume", {}), ("restart", {"drone": "3"})]

            hold_btn = page.locator("button.hold-button")
            hold_box = hold_btn.bounding_box()
            assert hold_box is not None
            cx = hold_box["x"] + hold_box["width"] / 2
            cy = hold_box["y"] + hold_box["height"] / 2

            page.mouse.move(cx, cy)
            page.mouse.down()
            page.wait_for_timeout(450)
            page.mouse.up()
            page.wait_for_timeout(150)
            assert all(a[0] != "land_all" for a in rt.actions), "Short hold must cancel without firing land_all"

            page.mouse.move(cx, cy)
            page.mouse.down()
            page.wait_for_timeout(2250)
            page.mouse.up()
            page.wait_for_function("document.querySelector('.bar dd')?.textContent === 'Emergency'")
            assert any(a[0] == "land_all" for a in rt.actions)

            # 5. Report view, with the real report
            started = rt.state["started_at"]
            rt.state.update(stage="Done", ended_at=started + 500, finish_reason="time limit")
            for d in ("1", "3"):
                rt.state["drones"][d]["launch"]["state"] = "Clear"
            rt.state["images"]["1-01"] = {"paths": ["pictures/found.jpg"]}
            rt.state["survivors"]["1-01"].update(
                job="Delivered", kit=True, delivered_at=started + 125, sightings={"1-01": {}}, proofs=["pictures/proof.jpg"])
            for name in ("found", "proof"):
                (tmp_path / "pictures").mkdir(exist_ok=True)
                (tmp_path / "pictures" / f"{name}.jpg").write_bytes(tile_jpg)
            page.wait_for_selector(".app.page-Report")
            alert_text = page.locator(".report [role='alert']").inner_text()
            assert "9-inch scout" in alert_text and "X8 carrier" in alert_text
            summary = page.locator(".report").inner_text()
            page.screenshot(path=tmp_path / "report.png")
            assert "Continue is not possible: nothing is left to do." in summary
            assert page.get_by_role("button", name="Continue mission").get_attribute("aria-disabled") == "true"
            assert page.locator("button.hold-button", has_text="Hold to restart mission").is_visible()
            assert "1 of 1 survivors got a kit in 08:20" in summary
            assert "1 rejected" in summary
            assert page.locator(".report tbody tr").count() == 2
            row = page.locator(".report tbody tr").nth(0).inner_text()
            assert "Node 1" in row and "Delivered" in row and "Lost sight" not in row
            assert "-35.36" in row and "149.16" in row and "02:05" in row
            unconfirmed_row = page.locator(".report tbody tr").nth(1).inner_text()
            assert "Rejected node 1" in unconfirmed_row and "The laptop sees no person" in unconfirmed_row
            assert page.locator(".report tbody img").count() == 2

            browser.close()
    finally:
        server.should_exit = True
        thread.join(timeout=5.0)

    assert page_errors == [], f"Uncaught page errors: {page_errors}"
    assert console_errors == [], f"Console errors: {console_errors}"
