"""The Raspberry Pi of one drone: its own Rotor, with the drone program running inside it.

    python -m sim.rotor N

The first start pairs Rotor with this ArduCopter, the way the Rotor guide describes. Later starts only resume.
"""

import json
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
APP = "nidar"


class Rotor:
    def __init__(self, n: int):
        self.n, self.profile = n, f"NIDAR/Drone{n}"
        self.home = Path.home() / f"nidar-sim/drone{n}/rotor"
        self.address = f"http://127.0.0.1:{8730 + n}/api"
        (self.home / "apps").mkdir(parents=True, exist_ok=True)
        with (self.home / "rotor.log").open("w") as log:
            self.daemon = subprocess.Popen(
                [str(Path.home() / "nidar-sim/bin/rotor"), "daemon"], stdout=log, stderr=log,
                env={**os.environ, "ROTOR_HOME": str(self.home), "ROTOR_PORT": str(8730 + n)},
            )

    def ask(self, op: str, **more) -> dict:
        token = (self.home / "token").read_text()
        request = urllib.request.Request(self.address, json.dumps({"op": op, "id": self.profile, **more}).encode(),
                                         {"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
        answer = json.load(urllib.request.urlopen(request, timeout=120))
        if "error" in answer:
            raise RuntimeError(answer["error"])
        return answer

    def wait(self, what: str, op: str, **more) -> dict:
        said = ""
        while True:
            if self.daemon.poll() is not None:
                raise SystemExit(f"Rotor stopped, see {self.home / 'rotor.log'}")
            try:
                return self.ask(op, **more)
            except (OSError, RuntimeError) as problem:
                if str(problem) != said:
                    said = str(problem)
                    print(f"Waiting for {what}: {said}", flush=True)
                time.sleep(1)

    def install_program(self) -> None:
        """The program and its options are the ones of the real Pi, only with the addresses of the layers."""
        n = self.n
        model = f"nidar-sim/models/yolo26s-aerialperson-{256 if n == 3 else 640}_ncnn_model"
        command = [sys.executable, "-m", "drone.main", "--drone", str(n), "--mavlink", f"udp:127.0.0.1:{14540 + n}",
                   "--gcs", "127.0.0.1", "--port", str(8000 + n), "--lora", f"/tmp/nidar/lora{n}",
                   "--camera", f"http://127.0.0.1:{9000 + n}", "--model", str(Path.home() / model),
                   "--folder", str(Path.home() / f"nidar-sim/drone{n}/pi")]
        (self.home / f"apps/{APP}.json").write_text(json.dumps({
            "directory": str(ROOT), "command": command, "routes": [f"udp:127.0.0.1:{14540 + n}"],
            "env": {"PYTHONPATH": str(ROOT / "sim/stub"), "PYTHONUNBUFFERED": "1", "OMP_NUM_THREADS": "2"}, "stop_seconds": 5, "interrupt": True,
        }, indent=2))

    def connect(self) -> None:
        n, status = self.n, self.wait("Rotor", "status")
        self.install_program()
        if status["active"] == self.profile:
            self.wait("the Pixhawk", "resume")
            return
        self.ask("save", data={
            "profile": "NIDAR", "drone": f"Drone{n}", "sys": n, "links": [f"tcp:127.0.0.1:{15760 + n}"],
            "routes": [f"udp:127.0.0.1:{24560 + n}", f"udp:127.0.0.1:{24550 + n}"], "apps": [APP],
        })
        uid = self.wait("the Pixhawk", "test")["uid"]
        print("Pixhawk found, Rotor reads its settings once", flush=True)
        self.ask("capture", uid=uid)
        self.ask("activate", changes=self.ask("diff"))

    def show_program(self) -> None:
        """Print what the drone program prints, until it ends."""
        seen = {}
        while True:
            answer = self.ask("terminal", app=APP, **seen)
            sys.stdout.buffer.write(bytes(answer["bytes"]))
            sys.stdout.flush()
            seen = {"cursor": answer["cursor"], "generation": answer["generation"]}
            if not answer["running"]:
                return
            time.sleep(0.3)


def wait_for_webcam(n: int) -> None:
    """Wait for the webcam so it is already serving before the drone program starts."""
    print("Waiting for the webcam", flush=True)
    while True:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{9000 + n}", timeout=5) as camera:
                if camera.read(100):
                    return
        except OSError:
            time.sleep(1)


def main() -> None:
    n = int(sys.argv[1])
    rotor = Rotor(n)
    try:
        rotor.connect()
        print(f"Rotor {n} is connected. Its page: http://localhost:{8730 + n}", flush=True)
        wait_for_webcam(n)
        rotor.ask("start", app=APP)
        print(f"Drone program {n} runs inside Rotor {n}", flush=True)
        rotor.show_program()
        print("The drone program ended", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rotor.daemon.terminate()
        rotor.daemon.wait(10)


if __name__ == "__main__":
    main()
