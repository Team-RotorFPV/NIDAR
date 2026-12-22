"""The limit test: breaks the links on a fixed timetable, and compares the report with the truth at the end.

    python -m sim.referee [--gcs http://127.0.0.1:8000] [--fly]

It starts counting when the mission starts. --fly also does the work of the operator: area, plan, upload, start and loading
kits. It only reads what the GCS shows; the truth never goes back to the GCS or the drones.
"""

import argparse
import copy
import json
import math
import signal
import sys
import time
import urllib.request
from pathlib import Path

import yaml

from shared.geo import to_metres
from sim.arducopter import HOME

SIM = Path(__file__).parent
FAULTS = SIM / "faults.yaml"
NEAR_M = 5  # merge_m of the mission: two positions this close are the same person
# From second, to second, layer, setting, drones, value
TIMETABLE = [
    (30, 9999, "lora", "loss_pct", (1, 2, 3), 15),
    (30, 9999, "wifi", "loss_pct", (1, 2, 3), 8),
    (30, 9999, "wifi", "delay_ms", (1, 2, 3), 80),
    (90, 135, "wifi", "works", (2,), False),       # a scout goes on with LoRa only
    (180, 215, "lora", "works", (1,), False),
    (240, 290, "wifi", "works", (3,), False),      # the X8 loses Wi-Fi while it delivers
    (330, 375, "wifi", "works", (1,), False),      # both links of a scout, longer than link_lost_s
    (330, 375, "lora", "works", (1,), False),
    (450, 453, "telem2", "works", (2,), False),    # the cable between Pixhawk and Pi
    (540, 600, "wifi", "loss_pct", (1, 2, 3), 40),
    (540, 600, "wifi", "delay_ms", (1, 2, 3), 400),
    (660, 690, "lora", "works", (1, 2, 3), False),  # nobody has LoRa
]


def faults_at(second: float, calm: dict) -> dict:
    """What faults.yaml has to say at this second of the mission. A later line wins."""
    now = copy.deepcopy(calm)
    for start, end, layer, setting, drones, value in TIMETABLE:
        if start <= second < end:
            for d in drones:
                now[layer][setting][d - 1] = value
    return now


def score(report: dict, truth: dict, origin: list[float]) -> dict:
    """Pairs every person with the nearest reported position within NEAR_M, nearest pairs first."""
    said = [{**s, "at": to_metres(s["lat"], s["lon"], origin)} for s in report["survivors"]]
    pairs = sorted((math.dist(s["at"], (p["x"], p["y"])), i, k) for i, s in enumerate(said) for k, p in enumerate(truth["survivors"]))
    found = {}
    for off, i, k in pairs:
        if off <= NEAR_M and k not in found and i not in [j for j, _ in found.values()]:
            found[k] = (i, off)
    used = {i for i, _ in found.values()}

    def nearby(at):
        close = [t["kind"] for t in truth["decoys"] if math.dist(at, (t["x"], t["y"])) <= NEAR_M]
        return close[0] if close else "nothing known"

    return {
        "found": [{"case": truth["survivors"][k]["case"], "off_m": round(off, 1), "status": said[i]["status"], "kit": said[i]["kit"]}
                  for k, (i, off) in sorted(found.items())],
        "missed": [p["case"] for k, p in enumerate(truth["survivors"]) if k not in found],
        "false": [{"what": nearby(s["at"]), "at": [round(v) for v in s["at"]], "status": s["status"], "kit": s["kit"]}
                  for i, s in enumerate(said) if i not in used],
    }


def show(result: dict, report: dict) -> str:
    people = len(result["found"]) + len(result["missed"])
    kits, wasted = sum(p["kit"] for p in result["found"]), sum(p["kit"] for p in result["false"])
    lines = [f"Found {len(result['found'])} of {people} people, {kits} got a kit. {len(result['false'])} false finds, {wasted} kits wasted."]
    if report["mission_s"] is not None:
        lines.append(f"Ended after {report['mission_s'] / 60:.1f} min by {report['finish_reason']}. "
                     f"Strips: {sum(v == 'Done' for v in report['strips'].values())} of {len(report['strips'])}.")
    lines += [f"  found   {p['case']}: {p['off_m']} m off, {p['status']}{', kit' if p['kit'] else ''}" for p in result["found"]]
    lines += [f"  MISSED  {case}" for case in result["missed"]]
    lines += [f"  FALSE   {p['what']} at {p['at']}, {p['status']}{', kit' if p['kit'] else ''}" for p in result["false"]]
    return "\n".join(lines)


class Gcs:
    def __init__(self, address: str):
        self.address = address

    def ask(self, path: str, data: dict | None = None):
        body = None if data is None else json.dumps(data).encode()
        request = urllib.request.Request(self.address + path, body, {"Content-Type": "application/json"})
        with urllib.request.urlopen(request, timeout=10) as answer:
            return json.load(answer)

    def state(self) -> dict | None:
        try:
            return self.ask("/api/state")
        except OSError:
            return None

    def press(self, action: str, **data) -> bool:
        try:
            answer = self.ask("/api/action", {"action": action, **data})
        except OSError as problem:
            answer = {"ok": False, "error": str(problem)}
        print(f"  {action}: {'ok' if answer['ok'] else answer['error']}", flush=True)
        return answer["ok"]


def operate(gcs: Gcs, state: dict) -> None:
    """The next button an operator would press."""
    stage, busy = state["stage"], state["setup"]["busy"]
    if busy:
        return
    if stage == "Setup":
        if state["setup"]["boundary_gps"]:
            if all(f["links"] for f in state["drones"].values()):
                gcs.press("plan")
        else:
            gcs.press("load_kml", kml=(SIM / "field_vit.kml").read_text(encoding="utf-8"))
    elif stage == "Planned" or (stage in ("Uploaded", "Ready") and any(state["ready"].values())):
        print("  not ready:", {d: why for d, why in state["ready"].items() if why}, flush=True)
        gcs.press("upload")
    elif stage == "Ready":
        gcs.press("start")
    elif state["safe_to_load"] and state["kits_at_base"]:
        gcs.press("kits_loaded", added=min(state["kits_at_base"], state["setup"]["settings"]["kits_per_load"]))


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m sim.referee")
    parser.add_argument("--gcs", default="http://127.0.0.1:8000")
    parser.add_argument("--fly", action="store_true", help="press the buttons of the operator too")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())  # stop.ps1. faults.yaml still has to be put back
    truth = json.loads((SIM / "world/hard_truth.json").read_text(encoding="utf-8"))
    origin = [float(v) for v in HOME.split(",")[:2]]
    before = FAULTS.read_bytes()
    calm = written = yaml.safe_load(before)
    gcs, report = Gcs(args.gcs), None
    print("Waiting for the GCS and the start of the mission", flush=True)
    try:
        while True:
            state = gcs.state()
            if state and state["stage"] == "Done":
                report = gcs.ask("/api/report")
                break
            if state and args.fly:
                operate(gcs, state)
            if state and state["started_at"]:
                second = state["now"] - state["started_at"]
                wanted = faults_at(second, calm)
                if wanted != written:
                    FAULTS.write_text(yaml.safe_dump(wanted), encoding="utf-8")
                    written = wanted
                    print(f"{int(second) // 60:02d}:{int(second) % 60:02d} links: {json.dumps(wanted)}", flush=True)
            time.sleep(1 if state and state["started_at"] else 5)
    finally:
        FAULTS.write_bytes(before)
    result = score(report, truth, origin)
    print("\n" + show(result, report), flush=True)


if __name__ == "__main__":
    main()
