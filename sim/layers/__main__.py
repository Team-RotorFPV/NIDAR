"""One translation layer of one piece of hardware.

    python -m sim.layers telem2|webcam|wifi|lora|battery --drone N      on drone N
    python -m sim.layers wifi|lora --laptop                     on the laptop

What each program has to be told, with N = 1, 2 or 3. sim/rotor.py and sim/tab.sh do that:

    Rotor N        link     tcp:127.0.0.1:1576N    the TELEM2 cable
                   routes   udp:127.0.0.1:1454N    to its drone program, inside the Pi, so no layer
                            udp:127.0.0.1:2456N    to the GCS, through Wi-Fi
                            udp:127.0.0.1:2455N    to Mission Planner, through Wi-Fi
    drone program  --mavlink udp:127.0.0.1:1454N   from its Rotor
                   --gcs 127.0.0.1 --port 800N     Wi-Fi
                   --lora /tmp/nidar/loraN         LoRa board on USB
                   --camera http://127.0.0.1:900N  webcam
    Desktop GCS    --lora socket://127.0.0.1:19100
    ArduCopter     instance N-1, so its port is 5760 + 10 * (N-1)
    Gazebo         camera topic /droneN/camera, RGB. Motor commands on UDP 9102 + 10 * (N-1)
    Battery        between the two, on UDP 9002 + 10 * (N-1), where ArduCopter looks for Gazebo

Between the Wi-Fi of a drone and the Wi-Fi of the laptop: TCP 18000, UDP 3456N and 3455N.
"""

import argparse
import asyncio
from functools import partial
from pathlib import Path

from sim.layers import relay
from sim.layers.faults import Faults
from sim.layers.lora import Air, Board

PORTS = Path("/tmp/nidar")


async def drone(part: str, n: int, faults: Faults, host: str = "127.0.0.1") -> None:
    if part == "telem2":
        await relay.tcp(15760 + n, 5760 + 10 * (n - 1), partial(faults.get, "telem2", "works", n), host=host)
    elif part == "webcam":
        from sim.layers.webcam import Webcam

        from shared.settings import load_drones

        camera = load_drones()[str(n)]["camera"]
        webcam = Webcam(f"/drone{n}/camera", 9000 + n, (camera["width"], camera["height"]), host)  # noqa: F841, it stops when nobody holds it
        await asyncio.Event().wait()
    elif part == "battery":
        from shared.settings import load_drones
        from sim.layers import battery

        port = 10 * (n - 1)
        pack = battery.Battery(battery.POWER[n], load_drones()[str(n)]["battery"]["mah"])
        await asyncio.to_thread(battery.run, pack, 9002 + port, 9102 + port, lambda: (faults.get("battery", "charge_pct", n), faults.get("battery", "number", n)),
                                partial(battery.tell_pixhawk, 5762 + port))
    elif part == "wifi":
        works = partial(faults.get, "wifi", "works", n)
        await relay.tcp(8000 + n, 18000, works, lambda: faults.get("wifi", "delay_ms", n) / 1000, host=host)
        for port in (4560 + n, 4550 + n):
            await relay.udp(20000 + port, ("127.0.0.1", 30000 + port), works,
                            lambda: faults.get("wifi", "delay_ms", n) / 1000, lambda: faults.get("wifi", "loss_pct", n) / 100, host=host)
    else:
        await Board(n, PORTS, tcp_port=19100 + n, host=host).run()


async def laptop(part: str, faults: Faults, mission_planner: str, gcs: str = "127.0.0.1", host: str = "127.0.0.1") -> None:
    if part == "wifi":
        always, never = lambda: True, lambda: 0.0
        await relay.tcp(18000, 8000, always, target_host=gcs)
        for n in (1, 2, 3):
            await relay.udp(34560 + n, (gcs, 14560 + n), always, never, never)
            await relay.udp(34550 + n, (mission_planner, 14550), always, never, never)
    else:
        await asyncio.gather(Air(PORTS, faults).run(), Board(0, PORTS, tcp_port=19100, host=host).run())


async def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m sim.layers")
    parser.add_argument("part", choices=("telem2", "webcam", "wifi", "lora", "battery"))
    parser.add_argument("--drone", type=int, choices=(1, 2, 3))
    parser.add_argument("--laptop", action="store_true")
    parser.add_argument("--host", default="127.0.0.1", help="address the layers listen on, 0.0.0.0 for the network")
    parser.add_argument("--gcs", default="127.0.0.1", help="computer that runs the GCS")
    parser.add_argument("--mission-planner", metavar="IP", default="127.0.0.1", help="computer that runs Mission Planner")
    args = parser.parse_args()
    if args.laptop == bool(args.drone) or (args.laptop and args.part in ("telem2", "webcam", "battery")):
        parser.error("say --drone N, or --laptop for wifi or lora")
    faults = Faults(Path(__file__).parent.parent / "faults.yaml")
    print(f"{args.part} layer of {'the laptop' if args.laptop else f'drone {args.drone}'} is running", flush=True)
    await (laptop(args.part, faults, args.mission_planner, args.gcs, args.host) if args.laptop else drone(args.part, args.drone, faults, args.host))
    await asyncio.Event().wait()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
