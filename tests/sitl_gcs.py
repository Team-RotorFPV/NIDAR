"""Opt-in ArduCopter 4.6.3 integration check, from the NIDAR root.

Run ARDUCOPTER_SITL=/path/to/arducopter python -m pytest tests/sitl_gcs.py -q
on Linux or WSL. Each test owns a clean simulator and a loopback-only UDP socket.
No MAVLink arm, mode change or PARAM_SET commands are used.
"""

import os
import subprocess
import time
from pathlib import Path

import pytest

from gcs import kml_loader, mavlink_link, planner
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]


@pytest.fixture(scope="module")
def plan():
    gps = kml_loader.load_kml(Path(__file__).with_name("data") / "reference.kml")
    xy = kml_loader.boundary_to_metres(gps, ORIGIN)
    return planner.make_plan(xy, ORIGIN, *load_mission_bundle())


def _defaults(drone):
    # Deliberately independent of the production parameter checker. Old and new names, unknown ones are ignored.
    return f"""FRAME_CLASS 1
SERIAL0_PROTOCOL 2
SYSID_THISMAV {drone}
SYSID_MYGCS {200 + drone}
FS_GCS_ENABLE 1
FS_GCS_TIMEOUT 5
FS_OPTIONS 13
AUTO_OPTIONS 3
RTL_ALT {3500 - 500 * drone}
RTL_ALT_FINAL 0
BATT_LOW_MAH {6000 if drone == 3 else 4000}
BATT_CRT_MAH {3000 if drone == 3 else 2000}
BATT_LOW_VOLT 19.5
BATT_CRT_VOLT 18
BATT_FS_LOW_ACT 2
BATT_FS_CRT_ACT 1
FENCE_ENABLE 1
FENCE_TYPE 4
FENCE_ACTION 1
MAV_SYSID {drone}
MAV_GCS_SYSID {200 + drone}
RTL_ALT_M {35 - 5 * drone}
RTL_ALT_FINAL_M 0
PLND_ENABLED 1
PLND_TYPE 1
PLND_STRICT 1
PLND_RET_MAX 2
WPNAV_SPEED {800 if drone == 3 else 1000}
"""


@pytest.mark.parametrize("drone", [1, 2, 3])
def test_readback_and_parameter_checks(tmp_path, drone, plan):
    executable = Path(os.environ["ARDUCOPTER_SITL"]).expanduser().resolve(strict=True)
    defaults = tmp_path / "test.parm"
    defaults.write_text(_defaults(drone), encoding="ascii")
    link = mavlink_link.connect("udpin:127.0.0.1:0", target_system=drone,
                                source_system=249, origin=ORIGIN)
    port = link.conn.port.getsockname()[1]
    cmd = [str(executable), "--model", "quad", "--instance", str(53 + drone),
           "--home", f"{ORIGIN[0]},{ORIGIN[1]},584,353", "--speedup", "4",
           "--serial0", f"udpclient:127.0.0.1:{port}", "--defaults", str(defaults)]
    with (tmp_path / "sitl.log").open("w") as log:
        proc = subprocess.Popen(cmd, cwd=tmp_path, stdin=subprocess.DEVNULL,
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            mavlink_link.wait_heartbeat(link, timeout=10)
            # UDP learns its peer from the first heartbeat. Home comes later.
            mavlink_link.request_telemetry(link)
            deadline = time.monotonic() + 16
            while time.monotonic() < deadline:
                status = mavlink_link.read_status(link)
                if status["home_set"] and (status["gps_fix"] or 0) >= 3:
                    break
                time.sleep(0.05)
            else:
                pytest.fail(f"Missing GPS fix or home after first heartbeat: {status}")
            assert mavlink_link.read_status(link)["armed"] is False
            cfg = plan["drones"][str(drone)]
            params = mavlink_link.check_settings(link, cfg, plan["settings"],
                                                 pi_sysid=200 + drone, timeout=0.4)
            assert params.ok, (params.missing, params.mismatches)
            mission = plan["missions"][str(drone)]
            mavlink_link.clear_old_plans(link)
            mavlink_link.upload_fence(link, plan["fence"])
            if drone != 3:
                mavlink_link.upload_mission(link, mission)
            else:
                assert mission == []
            result = mavlink_link.verify(link, plan["fence"], mission)
            assert result.fence_ok and result.mission_ok, result.errors
            if drone == 1:
                changed = [dict(item) for item in mission]
                changed[3]["alt"] += 5
                bad = mavlink_link.verify(link, plan["fence"], changed)
                assert bad.fence_ok and not bad.mission_ok
            assert mavlink_link.read_status(link)["armed"] is False
            # Hand this isolated socket to the companion after GCS readback.
            from drone.pixhawk import Pixhawk
            link.conn.mav.srcSystem = 200 + drone
            link.conn.mav.srcComponent = 1
            companion = Pixhawk(link.conn, drone_sysid=drone, pi_sysid=200 + drone)
            companion.start()
            try:
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline and not companion.snapshot()["echo_at"]:
                    companion.send_heartbeat()
                    time.sleep(0.1)
                assert companion.snapshot()["echo_at"], "No addressed heartbeat request ACK"
            finally:
                companion.close()
        finally:
            link.close()
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=5)
