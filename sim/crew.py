"""The person at the pad who puts in full batteries before a mission. Runs beside the GCS, on the same computer.

    python -m sim.crew                                 simulation in WSL, from this folder
    python -m sim.crew --ssh spectre@spectre.local     simulation on another computer
"""

import argparse
import json
import re
import subprocess
import time
import urllib.request
from pathlib import Path

FAULTS = Path(__file__).parent / "faults.yaml"
BEFORE_START = ("Setup", "Planned", "Uploaded", "Ready")
FULL_PCT = 95  # battery_full_pct of the mission
PAUSE_S = 20  # until the Pixhawk and the GCS know about the new ones
NUMBERS = re.compile(r"(?m)^(  number: \[)(\d+), (\d+), (\d+)")


def used(state: dict) -> list[str]:
    """Drones that stand disarmed before a mission with a used battery."""
    if state["stage"] not in BEFORE_START:
        return []
    return [d for d, r in state["drones"].items() if r["armed"] is False and r["battery"] is not None and r["battery"] < FULL_PCT]


def with_new_batteries(text: str, drones: list[str]) -> str:
    def count(found: re.Match) -> str:
        return found[1] + ", ".join(str(int(found[1 + n]) + (str(n) in drones)) for n in (1, 2, 3))

    new, times = NUMBERS.subn(count, text)
    if times != 1:
        raise SystemExit("faults.yaml has no line with the battery numbers")
    return new


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m sim.crew")
    parser.add_argument("--ssh", metavar="USER@HOST", help="computer that runs the simulation")
    parser.add_argument("--file", default="nidar-sim/home/NIDAR-sim/sim/faults.yaml", help="its faults.yaml")
    args = parser.parse_args()
    print("The crew is at the pad", flush=True)
    while True:
        try:
            with urllib.request.urlopen("http://127.0.0.1:8000/api/state", timeout=5) as answer:
                drones = used(json.load(answer))
            if drones:
                if args.ssh:
                    text = subprocess.run(["ssh", args.ssh, "cat", args.file], capture_output=True, check=True, timeout=20).stdout.decode()
                    subprocess.run(["ssh", args.ssh, f"cat > {args.file}"], input=with_new_batteries(text, drones).encode(), check=True, timeout=20)
                else:
                    FAULTS.write_text(with_new_batteries(FAULTS.read_text(encoding="utf-8"), drones), encoding="utf-8")
                print(f"New batteries in drone {', '.join(drones)}", flush=True)
                time.sleep(PAUSE_S)
        except (OSError, subprocess.SubprocessError) as problem:
            print(f"Waiting: {problem}", flush=True)
        time.sleep(3)


if __name__ == "__main__":
    main()
