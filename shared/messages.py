"""Our own messages as a few bytes. The same bytes go over LoRa and Wi-Fi.

Every message: network, drone, type, session (1 byte each), number (2), content, checksum (2).

Bytes per message, with the estimate of SOFTWARE.md in brackets:
    call 11 + 2 per confirmation (7), order 9 (7), kits 9 (7), strip list 11 + 1 per strip (19 for 12),
    targets 11 + 6 per target (22 for 3), status 27 + 2 per confirmation (20), person 33 (23), strip result 11 (8),
    delivery 16 (12), extra person 13 (10), full state: scout 11 + 1 per 8 strips, X8 12 + 6 per kit (22),
    refused 12 (7)

They are larger because of the checksum, a number that does not wrap during a mission, confirmations that name
the exact messages, the image time in milliseconds, tilt in hundredths of a degree, and separate health bits.
"""

from __future__ import annotations

import binascii
import hashlib
import struct
from pathlib import Path
from typing import Any

Message = dict[str, Any]

NETWORK = 0x52
SLOT_OWNERS = ("3", "1", "2")  # GPS minute modulo three
MAX_BYTES = 255  # one LoRa packet
MAX_STRIPS = 200  # a list of all strips has to fit in one packet
MAX_POSITION_M = 3276.0
MAX_CONFIRMED = 8  # confirmations in one call or status

TYPES = {
    "call": 1, "order": 2, "kits": 3, "strip_list": 4, "targets": 5,
    "status": 16, "person": 17, "strip_result": 18, "delivery": 19, "extra_person": 20, "full_state": 21, "refused": 22,
}
TO_DRONE = ("call", "order", "kits", "strip_list", "targets")
UNCONFIRMED = ("call", "status")  # always sent fresh, so never repeated

ORDERS = ("launch", "go_wait", "land", "hold", "return_all", "land_all", "full_state")
# A newer order makes these older ones obsolete, also when they arrive late over the other link
FLIGHT_ORDERS = ("launch", "go_wait", "land", "hold", "return_all", "land_all")
REPLACES = {
    **{kind: FLIGHT_ORDERS for kind in FLIGHT_ORDERS},
    "go_wait": FLIGHT_ORDERS + ("targets",),
    "return_all": FLIGHT_ORDERS + ("targets", "strip_list"),
    "land_all": FLIGHT_ORDERS + ("targets", "strip_list"),
    "strip_list": ("strip_list", "go_wait"),
    "targets": ("targets", "go_wait"),
    "kits": ("kits",),
    "full_state": ("full_state",),
}

STATES = (
    "Starting", "NotReady", "Ready", "TakingOff", "Locked", "Searching", "NoStrips", "WaitingToLand", "Landing",
    "Returning", "Landed", "Flying", "Hovering", "Delivering", "Loading",
)
MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND", 16: "POSHOLD",
         17: "BRAKE", 21: "SMART_RTL"}
RESULTS = ("delivered", "already_delivered", "nobody_found", "out_of_time", "release_failed", "centring_failed", "target_lost")
HEALTH = ("camera", "gps", "wifi", "lora", "vision", "pixhawk_hears_pi")
FLAGS = HEALTH + ("armed", "pilot", "pixhawk", "heard_lora", "heard_wifi")
# Reasons for a refused order and for the last error. The text is only for the operator
REASONS = (
    "other reason", "not possible in this state", "not ready", "on the ground", "in the air", "did not arm",
    "below 10 m", "pilot has control", "battery low", "no setup data", "Pixhawk not answering", "no GPS",
    "camera not working", "detector not working", "disk error", "kit release failed", "outside the fence",
    "far from the plan",
)
NONE_POS, NONE_U8, NONE_U16 = -32768, 255, 65535
MAX_POSITION_M = 3276.7  # the farthest a position can be from the plan's origin and still fit in a message


def program_version() -> str:
    """The same on two computers only if their shared/ files are the same."""
    digest = hashlib.sha256()
    for file in sorted(Path(__file__).parent.glob("*.py")):
        digest.update(file.name.encode() + file.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()[:12]


def kind(message: Message) -> str:
    """What the rest of the program calls it: an order by its own name, anything else by its type."""
    return message["order"] if message["type"] == "order" else message["type"]


def pack(message: Message) -> bytes:
    """Message to bytes. ValueError if something does not fit, so nothing is ever cut off silently."""
    try:
        head = struct.pack(">BBBBH", NETWORK, int(message["drone"]), TYPES[message["type"]],
                           message["session"], message["number"])
        body = globals()[f"_pack_{message['type']}"](message)
    except (struct.error, KeyError, TypeError, OverflowError) as problem:
        raise ValueError(f"Cannot pack {message.get('type')}: {problem!r}") from problem
    data = head + body
    if len(data) + 2 > MAX_BYTES:
        raise ValueError(f"{message['type']} is too long for one packet")
    return data + struct.pack(">H", binascii.crc_hqx(data, 0xFFFF))


def unpack(data: bytes) -> Message:
    """Bytes to message. ValueError for anything damaged, foreign or unknown."""
    if not 8 <= len(data) <= MAX_BYTES or binascii.crc_hqx(data[:-2], 0xFFFF) != int.from_bytes(data[-2:], "big"):
        raise ValueError("Damaged message")
    network, drone, number_of_type, session, number = struct.unpack(">BBBBH", data[:6])
    name = next((n for n, v in TYPES.items() if v == number_of_type), None)
    if network != NETWORK or drone not in (1, 2, 3) or name is None:
        raise ValueError("Not one of our messages")
    message = {"type": name, "drone": str(drone), "session": session, "number": number}
    reader = _Reader(data[6:-2])
    try:
        message.update(globals()[f"_unpack_{name}"](reader, message["drone"]))
    except (struct.error, IndexError) as problem:
        raise ValueError(f"Damaged {name}") from problem
    if reader.data:
        raise ValueError(f"{name} is too long")
    return message


class _Reader:
    def __init__(self, data: bytes):
        self.data = data

    def take(self, form: str) -> tuple[Any, ...]:
        size = struct.calcsize(">" + form)
        part, self.data = self.data[:size], self.data[size:]
        return struct.unpack(">" + form, part)


# Values

def _metres(value: float | None) -> int:
    return NONE_POS if value is None else round(value * 10)


def _from_metres(value: int) -> float | None:
    return None if value == NONE_POS else value / 10


def _or_none(value: Any, none: int) -> int:
    if value == none:
        raise ValueError(f"{value} is too large")
    return none if value is None else value


def _id(text: str | None) -> int:
    """"1-07" in 2 bytes: 2 bits for the drone and 14 for its counter."""
    if text is None:
        return 0
    drone, counter = (int(part) for part in text.split("-"))
    if not (1 <= drone <= 3 and 0 <= counter < 1 << 14):
        raise ValueError(f"Bad survivor ID {text!r}")
    return drone << 14 | counter


def _from_id(value: int) -> str | None:
    return None if value == 0 else f"{value >> 14}-{value & 0x3FFF:02d}"


def _choice(value: int, names: tuple[str, ...]) -> str:
    if value >= len(names):
        raise ValueError(f"Unknown code {value}")
    return names[value]


def _pack_confirmed(m: Message) -> bytes:
    numbers = m["confirmed"]
    return struct.pack(f">BB{len(numbers)}H", m["confirmed_session"], len(numbers), *numbers)


def _unpack_confirmed(r: _Reader) -> Message:
    session, count = r.take("BB")
    return {"confirmed_session": session, "confirmed": list(r.take(f"{count}H"))}


# GCS to drone

def _pack_call(m: Message) -> bytes:
    return struct.pack(">B", m["heard_lora"] | m["heard_wifi"] << 1) + _pack_confirmed(m)


def _unpack_call(r: _Reader, d: str) -> Message:
    heard, = r.take("B")
    return {"heard_lora": bool(heard & 1), "heard_wifi": bool(heard & 2), **_unpack_confirmed(r)}


def _pack_order(m: Message) -> bytes:
    return struct.pack(">B", ORDERS.index(m["order"]))


def _unpack_order(r: _Reader, d: str) -> Message:
    return {"order": _choice(r.take("B")[0], ORDERS)}


def _pack_kits(m: Message) -> bytes:
    return struct.pack(">B", m["count"])


def _unpack_kits(r: _Reader, d: str) -> Message:
    return {"count": r.take("B")[0]}


def _pack_strip_list(m: Message) -> bytes:
    return struct.pack(f">HB{len(m['strips'])}B", m["plan_number"], len(m["strips"]), *m["strips"])


def _unpack_strip_list(r: _Reader, d: str) -> Message:
    plan, count = r.take("HB")
    return {"plan_number": plan, "strips": list(r.take(f"{count}B"))}


def _pack_targets(m: Message) -> bytes:
    data = struct.pack(">HB", m["list_number"], len(m["targets"]))
    for t in m["targets"]:
        data += struct.pack(">Hhh", _id(t["id"]), _metres(t["x"]), _metres(t["y"]))
    return data


def _unpack_targets(r: _Reader, d: str) -> Message:
    number, count = r.take("HB")
    targets = []
    for _ in range(count):
        sid, x, y = r.take("Hhh")
        targets.append({"id": _from_id(sid), "x": _from_metres(x), "y": _from_metres(y)})
    return {"list_number": number, "targets": targets}


# Drone to GCS

def _pack_status(m: Message) -> bytes:
    """`armed`, `mode`, position and battery are None when the Pi does not hear its Pixhawk."""
    mode = NONE_U8 if m["mode"] is None else next((n for n, name in MODES.items() if name == m["mode"]), None)
    if mode is None:
        mode = int(m["mode"].removeprefix("MODE_"))
    flags = {**{name: m["health"][name] for name in HEALTH}, "armed": m["armed"] is True, "pilot": m["pilot"],
             "pixhawk": m["armed"] is not None, "heard_lora": m["heard_lora"], "heard_wifi": m["heard_wifi"]}
    x8 = int(m["drone"]) == 3
    return struct.pack(
        ">hhhBBBHHHBB", _metres(m["x"]), _metres(m["y"]), _metres(m["height"]), _or_none(m["battery"], NONE_U8), mode,
        STATES.index(m["state"]), sum(bool(flags[name]) << i for i, name in enumerate(FLAGS)),
        _id(m["target"]) if x8 else m["strip"] or 0,
        _or_none(m["list_number"] if x8 else m["plan_number"], NONE_U16),
        _or_none(m["kits"] if x8 else None, NONE_U8),
        NONE_U8 if m["error"] is None else REASONS.index(m["error"]),
    ) + _pack_confirmed(m)


def _unpack_status(r: _Reader, d: str) -> Message:
    x, y, height, battery, mode, state, bits, goal, plan, kits, error = r.take("hhhBBBHHHBB")
    flags = {name: bool(bits >> i & 1) for i, name in enumerate(FLAGS)}
    plan = None if plan == NONE_U16 else plan
    work = {"target": _from_id(goal), "list_number": plan, "kits": None if kits == NONE_U8 else kits} if d == "3" \
        else {"strip": goal or None, "plan_number": plan}
    return {
        "x": _from_metres(x), "y": _from_metres(y), "height": _from_metres(height),
        "battery": None if battery == NONE_U8 else battery,
        "mode": None if mode == NONE_U8 else MODES.get(mode, f"MODE_{mode}"), "state": _choice(state, STATES),
        "armed": flags["armed"] if flags["pixhawk"] else None, "pilot": flags["pilot"],
        "health": {name: flags[name] for name in HEALTH}, "error": None if error == NONE_U8 else _reason(error),
        "heard_lora": flags["heard_lora"], "heard_wifi": flags["heard_wifi"], **work, **_unpack_confirmed(r),
    }


def _pack_person(m: Message) -> bytes:
    milliseconds = round(m["time"] * 1000)
    return struct.pack(
        ">HIHBhhHHhhHH", _id(m["id"]), milliseconds // 1000, milliseconds % 1000, round(m["confidence"] * 200),
        _metres(m["x"]), _metres(m["y"]), round(m["height"] * 10), round(m["heading"] * 10) % 3600,
        round(m["roll"] * 100), round(m["pitch"] * 100), round(m["px"]), round(m["py"]),
    )


def _unpack_person(r: _Reader, d: str) -> Message:
    sid, seconds, ms, confidence, x, y, height, heading, roll, pitch, px, py = r.take("HIHBhhHHhhHH")
    return {
        "id": _from_id(sid), "time": seconds + ms / 1000, "confidence": confidence / 200, "x": _from_metres(x),
        "y": _from_metres(y), "height": height / 10, "heading": heading / 10, "roll": roll / 100, "pitch": pitch / 100,
        "px": px, "py": py,
    }


def _pack_strip_result(m: Message) -> bytes:
    return struct.pack(">BBB", m["strip"], m["covered"], round(m["percent"]))


def _unpack_strip_result(r: _Reader, d: str) -> Message:
    strip, covered, percent = r.take("BBB")
    return {"strip": strip, "covered": bool(covered), "percent": percent}


def _pack_delivery(m: Message) -> bytes:
    return struct.pack(">HBhhB", _id(m["survivor"]), RESULTS.index(m["result"]), _metres(m["x"]), _metres(m["y"]),
                       _or_none(m["kits_left"], NONE_U8))


def _unpack_delivery(r: _Reader, d: str) -> Message:
    sid, result, x, y, kits = r.take("HBhhB")
    return {"survivor": _from_id(sid), "result": _choice(result, RESULTS), "x": _from_metres(x), "y": _from_metres(y),
            "kits_left": None if kits == NONE_U8 else kits}


def _pack_extra_person(m: Message) -> bytes:
    # `count` is its own counter on the X8, because `number` is the number of the message
    return struct.pack(">Bhh", m["count"], _metres(m["x"]), _metres(m["y"]))


def _unpack_extra_person(r: _Reader, d: str) -> Message:
    count, x, y = r.take("Bhh")
    return {"count": count, "x": _from_metres(x), "y": _from_metres(y)}


def _pack_full_state(m: Message) -> bytes:
    if int(m["drone"]) != 3:
        bits = sum(1 << n - 1 for n in m["strips_done"])
        return struct.pack(">HB", _or_none(m["plan_number"], NONE_U16), bits.bit_length() + 7 >> 3) \
            + bits.to_bytes(bits.bit_length() + 7 >> 3, "big")
    data = struct.pack(">HBB", _or_none(m["list_number"], NONE_U16), _or_none(m["kits"], NONE_U8),
                       len(m["served"]))
    for p in m["served"]:
        data += struct.pack(">Hhh", _id(p["survivor"]), _metres(p["x"]), _metres(p["y"]))
    return data


def _unpack_full_state(r: _Reader, d: str) -> Message:
    if d != "3":
        plan, size = r.take("HB")
        bits = int.from_bytes(bytes(r.take(f"{size}B")), "big")
        return {"plan_number": None if plan == NONE_U16 else plan,
                "strips_done": [n + 1 for n in range(bits.bit_length()) if bits >> n & 1]}
    number, kits, count = r.take("HBB")
    served = []
    for _ in range(count):
        sid, x, y = r.take("Hhh")
        served.append({"survivor": _from_id(sid), "x": _from_metres(x), "y": _from_metres(y)})
    return {"list_number": None if number == NONE_U16 else number, "kits": None if kits == NONE_U8 else kits,
            "served": served}


def _pack_refused(m: Message) -> bytes:
    return struct.pack(">BHB", m["order_session"], m["order_number"], REASONS.index(m["reason"]))


def _unpack_refused(r: _Reader, d: str) -> Message:
    session, number, reason = r.take("BHB")
    return {"order_session": session, "order_number": number, "reason": _reason(reason)}


def _reason(code: int) -> str:
    return REASONS[code] if code < len(REASONS) else f"code {code}"
