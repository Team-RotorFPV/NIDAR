"""Packets, the link layer and the LoRa schedule, with injected time and lost, late and repeated packets."""

import asyncio
import random
import time

import pytest
import serial

from gcs.radio_schedule import RadioSchedule
from shared.links import Links, next_session
from shared.lora_link import LoraLink, decode, encode
from shared.messages import HEALTH, MAX_STRIPS, pack, unpack

HEADER = {"drone": "1", "session": 7, "number": 65535}
X8 = {**HEADER, "drone": "3"}
BEAT = {"heard_lora": True, "heard_wifi": False, "confirmed": [1, 65535], "confirmed_session": 9}
STATUS = {
    "type": "status", "x": -120.3, "y": 88.0, "height": 24.9, "battery": 73, "mode": "AUTO", "state": "Searching",
    "armed": True, "pilot": False, "health": {name: i % 2 == 0 for i, name in enumerate(HEALTH)},
    "error": "camera not working", **BEAT,
}
EXAMPLES = [
    ({**HEADER, "type": "call", **BEAT}, 11 + 4),
    ({**HEADER, "type": "order", "order": "land_all"}, 9),
    ({**X8, "type": "kits", "count": 5}, 9),
    ({**X8, "type": "kits", "count": 10}, 9),
    ({**X8, "type": "full_state", "list_number": 3, "kits": 0, "served": [
        {"survivor": f"1-{i:02}", "x": float(i), "y": 2.0} for i in range(1, 11)]}, 72),
    ({**HEADER, "type": "strip_list", "plan_number": 300, "strips": list(range(1, 13))}, 23),
    ({**HEADER, "type": "strip_list", "plan_number": 1, "strips": []}, 11),
    ({**HEADER, "type": "strip_list", "plan_number": 1, "strips": list(range(1, MAX_STRIPS + 1))}, 211),
    ({**X8, "type": "targets", "list_number": 2, "targets": [
        {"id": "1-07", "x": 1.5, "y": -2.0}, {"id": "2-100", "x": 0.0, "y": 240.1}, {"id": "3-01", "x": 9.0, "y": 9.0},
    ]}, 29),
    ({**HEADER, **STATUS, "strip": 9, "plan_number": 4}, 27 + 4),
    ({**X8, **STATUS, "target": "1-07", "list_number": 4, "kits": 0}, 27 + 4),
    ({**X8, **STATUS, "target": None, "list_number": None, "kits": None, "error": None, "armed": None, "mode": None,
      "x": None, "y": None, "height": None, "battery": None, "confirmed": []}, 27),
    ({**HEADER, "type": "person", "id": "1-07", "time": 1766236800.123, "confidence": 0.85, "x": 12.3, "y": -4.5,
      "height": 25.1, "heading": 359.9, "roll": -4.25, "pitch": 3.5, "px": 1279, "py": 0}, 33),
    ({**HEADER, "type": "strip_result", "strip": 200, "covered": False, "percent": 61}, 11),
    ({**X8, "type": "delivery", "survivor": "1-07", "result": "delivered", "x": 1.0, "y": 2.0, "kits_left": 4}, 16),
    ({**X8, "type": "delivery", "survivor": "1-07", "result": "nobody_found", "x": None, "y": None,
      "kits_left": None}, 16),
    ({**X8, "type": "delivery", "survivor": "1-07", "result": "target_lost", "x": 1.0, "y": 2.0, "kits_left": 4}, 16),
    ({**X8, "type": "delivery", "survivor": "1-07", "result": "centring_failed", "x": 1.0, "y": 2.0, "kits_left": 4}, 16),
    ({**X8, "type": "extra_person", "count": 1, "x": 1.0, "y": 2.0}, 13),
    ({**HEADER, "type": "full_state", "plan_number": 4, "strips_done": [1, 9, 22]}, 14),
    ({**HEADER, "type": "full_state", "plan_number": None, "strips_done": []}, 11),
    ({**X8, "type": "full_state", "list_number": 3, "kits": 2, "served": [
        {"survivor": "1-01", "x": 1.0, "y": 2.0}, {"survivor": None, "x": 3.0, "y": 4.0}]}, 12 + 12),
    ({**HEADER, "type": "refused", "order_session": 3, "order_number": 777, "reason": "battery low"}, 12),
]


@pytest.mark.parametrize("message,size", EXAMPLES, ids=[f"{m['type']}-{i}" for i, (m, _) in enumerate(EXAMPLES)])
def test_every_message_survives_and_has_the_documented_size(message, size):
    data = pack(message)
    assert unpack(data) == message
    assert len(data) == size


def test_every_single_damaged_bit_is_noticed():
    data = pack(EXAMPLES[7][0])
    for bit in range(len(data) * 8):
        damaged = bytearray(data)
        damaged[bit // 8] ^= 1 << bit % 8
        with pytest.raises(ValueError):
            unpack(bytes(damaged))
    for cut in range(len(data)):
        with pytest.raises(ValueError):
            unpack(data[:cut])


@pytest.mark.parametrize("change", [
    {"strips": list(range(1, 300))}, {"strips": [256]}, {"plan_number": 70000}, {"strips": None},
])
def test_what_does_not_fit_is_refused_and_not_cut(change):
    with pytest.raises(ValueError):
        pack({**HEADER, "type": "strip_list", "plan_number": 1, "strips": [1], **change})


def test_position_out_of_range_is_refused():
    with pytest.raises(ValueError):
        pack({**X8, "type": "extra_person", "count": 1, "x": 4000.0, "y": 0.0})


# Links


def pair(drone="1", session=1):
    return Links(drone, session, on_gcs=True), Links(drone, 1, on_gcs=False)


def status(**fields):
    return {**{k: v for k, v in STATUS.items() if k not in BEAT}, "strip": 1, "plan_number": 1, **fields}


def order(name):
    return {"type": "order", "order": name}


def news(items):
    return [(what, m.get("order") or m["type"]) for what, m in items]


def test_same_message_on_both_links_is_done_once_and_confirmed():
    gcs, drone = pair()
    number = gcs.queue_until_confirmed(order("land"))
    (a,), (b,) = gcs.due("wifi", 0), gcs.due("lora", 0)
    assert a == b
    (what, m), = drone.receive(a, "wifi", 0)
    assert what == "message"
    assert drone.receive(b, "lora", 0) == []
    assert drone.beat(status(), "lora", 0) and number in gcs.waiting()  # not confirmed before it was handled
    drone.confirm(m)
    assert news(gcs.receive(drone.beat(status(), "lora", 1), "lora", 1)) == [("confirmed", "land"), ("message", "status")]
    assert gcs.waiting() == {} and gcs.due("wifi", 99) == []


def test_lost_confirmation_is_sent_again_when_the_message_is_repeated():
    gcs, drone = pair()
    gcs.queue_until_confirmed(order("land"))
    (_, m), = drone.receive(gcs.due("wifi", 0)[0], "wifi", 0)
    drone.confirm(m)
    for i in range(5):
        drone.beat(status(), "wifi", i)  # all of these are lost
    assert gcs.due("wifi", 0.5) == []
    assert drone.receive(gcs.due("wifi", 5)[0], "wifi", 5) == []
    assert ("confirmed", "land") in news(gcs.receive(drone.beat(status(), "wifi", 6), "wifi", 6))


def test_refused_order_is_not_confirmed_and_names_the_reason():
    gcs, drone = pair()
    gcs.queue_until_confirmed({**order("hold"), "id": 44})
    (_, m), = drone.receive(gcs.due("wifi", 0)[0], "wifi", 0)
    drone.refuse(m, "below 10 m")
    (what, refused), = gcs.receive(drone.due("wifi", 0)[0], "wifi", 0)
    assert (what, refused["id"], refused["reason"]) == ("refused", 44, "below 10 m")
    drone.receive(gcs.beat({"type": "call"}, "wifi", 0), "wifi", 0)
    assert drone.waiting() == {} and gcs.waiting() == {}


@pytest.mark.parametrize("old,new,dropped", [
    ("launch", "return_all", True), ("go_wait", "land_all", True), ("hold", "land", True), ("launch", "full_state", False),
])
def test_order_overtaken_by_a_newer_one_is_not_done(old, new, dropped):
    gcs, drone = pair()
    gcs.queue_until_confirmed(order(old))
    late = gcs.due("lora", 0)[0]
    gcs.queue_until_confirmed(order(new), urgent=True)
    assert news(drone.receive(gcs.due("wifi", 0)[0], "wifi", 0)) == [("message", new)]
    assert news(drone.receive(late, "lora", 1)) == ([] if dropped else [("message", old)])


def test_targets_and_go_wait_overtake_each_other_but_not_the_launch():
    gcs, drone = pair("3")
    packets = {}
    for m in (order("launch"), order("go_wait"), {"type": "targets", "list_number": 1, "targets": []}):
        gcs.queue_until_confirmed(m)
        packets[m.get("order", "targets")] = gcs.due("lora", len(packets), limit=1)[0]
    assert news(drone.receive(packets["targets"], "lora", 0)) == [("message", "targets")]
    assert drone.receive(packets["go_wait"], "lora", 0) == []
    gcs, drone = pair("3")
    gcs.queue_until_confirmed(order("launch"))
    launch = gcs.due("lora", 0)[0]
    gcs.queue_until_confirmed({"type": "targets", "list_number": 1, "targets": []})
    drone.receive(gcs.due("lora", 0, limit=1)[0], "lora", 0)
    assert news(drone.receive(launch, "lora", 0)) == [("message", "launch")]


def test_urgent_message_goes_first():
    gcs, _ = pair()
    for name in ("full_state", "go_wait"):
        gcs.queue_until_confirmed(order(name))
    gcs.due("lora", 0, limit=1)
    assert not gcs.has_urgent("lora")
    gcs.queue_until_confirmed(order("land_all"), urgent=True)
    assert gcs.has_urgent("lora")
    assert unpack(gcs.due("lora", 1, limit=1)[0])["order"] == "land_all"
    assert not gcs.has_urgent("lora")


def test_older_status_is_ignored_and_the_same_one_only_shows_the_link_works():
    gcs, drone = pair()
    drone.receive(gcs.beat({"type": "call"}, "lora", 0), "lora", 0)
    old, new = drone.beat(status(), "lora", 1), drone.beat(status(), "lora", 1)
    assert news(gcs.receive(new, "wifi", 1)) == [("message", "status")]
    assert gcs.receive(old, "lora", 1) == []
    assert news(gcs.receive(new, "lora", 1)) == [("contact", "status")]
    assert "lora" in gcs.both_ways and "wifi" not in gcs.both_ways  # the drone never heard us over Wi-Fi


def test_numbers_go_on_after_they_wrap():
    gcs, drone = pair()
    gcs._number = drone._number = 65530
    for i in range(12):
        assert news(gcs.receive(drone.beat(status(), "wifi", i), "wifi", i))[-1] == ("message", "status")
        gcs.queue_until_confirmed({"type": "strip_list", "plan_number": i, "strips": []})
        (what, m), = drone.receive(gcs.due("wifi", i)[0], "wifi", i)
        assert m["plan_number"] == i
        drone.confirm(m)


def test_restart_uses_a_new_session_and_old_packets_stay_dead(tmp_path):
    file = tmp_path / "session.json"
    assert [next_session(file) for _ in range(3)] == [0, 1, 2]
    gcs, drone = pair(session=1)
    gcs.queue_until_confirmed(order("launch"))
    late = gcs.due("lora", 0)[0]
    (_, m), = drone.receive(gcs.due("wifi", 0)[0], "wifi", 0)
    drone.confirm(m)
    again = Links("1", 2, on_gcs=True)
    again.queue_until_confirmed(order("return_all"))
    assert news(drone.receive(again.due("wifi", 0)[0], "wifi", 0)) == [("restarted", "return_all"), ("message", "return_all")]
    # The confirmation of the old number 1 must not confirm the new number 1
    assert news(again.receive(drone.beat(status(), "wifi", 0), "wifi", 0)) == [("message", "status")]
    assert drone.receive(late, "lora", 1) == []


def test_session_of_a_replaced_drone_is_taken_from_the_setup():
    gcs, _ = pair()
    gcs.receive(Links("1", 90, on_gcs=False).beat(status(), "wifi", 0), "wifi", 0)
    fresh = Links("1", 0, on_gcs=False)
    assert gcs.receive(fresh.beat(status(), "wifi", 1), "wifi", 1) == []
    gcs.expect(0)
    assert news(gcs.receive(fresh.beat(status(), "wifi", 2), "wifi", 2)) == [("message", "status")]


def test_echo_and_other_drones_are_rejected():
    gcs, _ = pair()
    for data in (gcs.beat({"type": "call"}, "lora", 0), Links("2", 1, on_gcs=False).beat(status(), "lora", 0), b"", b"x" * 40):
        with pytest.raises(ValueError):
            gcs.receive(data, "lora", 0)
    assert gcs.peer_session is None and gcs.heard == {}


def test_both_lost_needs_both_links_silent_both_ways():
    gcs, drone = pair()
    drone.receive(gcs.beat({"type": "call"}, "wifi", 0), "wifi", 0)
    gcs.receive(drone.beat(status(), "wifi", 0), "wifi", 0)
    assert not gcs.both_lost(29, 30)
    for t in range(10, 40, 10):  # the drone is still heard, but it does not hear us any more
        gcs.receive(drone.beat(status(), "wifi", t), "wifi", t)
    assert gcs.both_lost(30, 30)
    drone.receive(gcs.beat({"type": "call"}, "lora", 40), "lora", 40)
    gcs.receive(drone.beat(status(), "lora", 40), "lora", 40)
    assert not gcs.both_lost(41, 30)


@pytest.mark.parametrize("seed", range(20))
def test_everything_arrives_once_over_bad_links(seed):
    rng = random.Random(seed)
    gcs, drone = pair()
    sides = {"gcs": (gcs, drone, []), "drone": (drone, gcs, [])}
    flying = []  # (arrival, receiver, link, data)
    wanted = {"gcs": [], "drone": []}
    for step in range(600):
        now = step * 0.2
        for name, (side, other, _) in sides.items():
            if step < 300 and rng.random() < 0.1:
                n = len(wanted[name])
                wanted[name].append(n)
                side.queue_until_confirmed({"type": "kits", "count": n} if name == "gcs" else
                                           {"type": "strip_result", "strip": n + 1, "covered": True, "percent": n})
            for link in ("lora", "wifi"):
                beat = {"type": "call"} if name == "gcs" else status()
                for data in side.due(link, now, 1 if link == "lora" else None) + [side.beat(beat, link, now)]:
                    for _ in range(rng.choice([1, 1, 2])):
                        if rng.random() > 0.5:
                            flying.append((now + rng.random() * 3, name, link, data))
        for item in [f for f in flying if f[0] <= now]:
            flying.remove(item)
            _, sender, link, data = item
            _, receiver, got = sides[sender]
            for what, m in receiver.receive(data, link, now):
                if what == "message" and m["type"] in ("kits", "strip_result"):
                    got.append(m["count"] if m["type"] == "kits" else m["percent"])
                    receiver.confirm(m)
    assert gcs.waiting() == drone.waiting() == {}
    assert sorted(sides["drone"][2]) == wanted["drone"]
    # A newer kits order replaces an older one that is still on its way, so only those may be missing
    assert len(set(sides["gcs"][2])) == len(sides["gcs"][2]) and sides["gcs"][2] == sorted(sides["gcs"][2])
    assert sides["gcs"][2][-1] == wanted["gcs"][-1]


# LoRa board


def test_frames_survive_any_content():
    rng = random.Random(1)
    cases = [b"", b"\0", b"\0\0", b"\1" * 254, b"\1" * 255, b"\1" * 254 + b"\0", b"\0" + b"\2" * 254]
    cases += [bytes(rng.choice([0, 1, 255, rng.randrange(256)]) for _ in range(rng.randrange(256))) for _ in range(500)]
    for data in cases:
        frame = encode(data)
        assert frame.count(0) == 1 and decode(frame[:-1]) == data


class Board:
    """A serial port in memory."""

    def __init__(self):
        self.to_laptop, self.from_laptop, self.gone = bytearray(), bytearray(), False

    @property
    def in_waiting(self):
        return len(self.to_laptop)

    def read(self, size):
        if self.gone:
            raise serial.SerialException("unplugged")
        if not self.to_laptop:
            time.sleep(0.002)
        data = bytes(self.to_laptop[:size])
        del self.to_laptop[:size]
        return data

    def write(self, data):
        if self.gone:
            raise serial.SerialException("unplugged")
        self.from_laptop += data

    def close(self):
        pass


def wait_for(condition, seconds=4.0):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, "never happened"
        time.sleep(0.005)


def test_board_is_opened_again_after_it_was_unplugged():
    boards = [Board(), Board()]
    waiting = list(boards)
    link = LoraLink("COM5", open_port=lambda *args, **kwargs: waiting.pop(0))
    wait_for(lambda: link.is_open)
    boards[0].to_laptop += b"half a frame\0" + encode(b"a\0b")
    got = []
    wait_for(lambda: got.append(link.receive()) or b"a\0b" in got)
    boards[0].gone = True
    assert not link.send(b"lost")
    wait_for(lambda: link.is_open)
    assert link.send(b"again") and boards[1].from_laptop == encode(b"again")
    link.close()


class Radio:
    """The LoRa board and the drones behind it. They answer only when they are called."""

    def __init__(self, drones):
        self.drones, self.inbox, self.log = drones, [], []

    def send(self, data):
        m = unpack(data)
        self.log.append((m["drone"], m.get("order", m["type"])))
        drone = self.drones.get(m["drone"])
        if drone:
            for what, got in drone.receive(data, "lora", 0):
                if what == "message" and got["type"] != "call":
                    drone.confirm(got)
            if m["type"] == "call":
                self.inbox += drone.due("lora", 0, limit=1) + [drone.beat(status(), "lora", 0)]
        return True

    def receive(self):
        return self.inbox.pop(0) if self.inbox else None


def test_polling_gives_everyone_a_turn_and_aborts_go_first():
    links = {d: Links(d, 1, on_gcs=True) for d in "12"}
    radio = Radio({d: Links(d, 1, on_gcs=False) for d in "12"})
    radio.drones["1"].queue_until_confirmed({"type": "strip_result", "strip": 3, "covered": True, "percent": 100})
    reports = []

    def take(data):
        m = unpack(data)
        for what, got in links[m["drone"]].receive(data, "lora", 0):
            if what == "message" and got["type"] != "status":
                reports.append(got["strip"])
                links[m["drone"]].confirm(got)
        return m["drone"] if m["type"] == "status" else None

    clock = iter(range(1, 1000))
    schedule = RadioSchedule(links, radio, take, lambda: next(clock))

    async def run():
        for _ in range(4):
            await schedule.poll(schedule._next())
        assert radio.log == [("1", "call"), ("2", "call"), ("1", "call"), ("2", "call")]
        assert reports == [3] and radio.drones["1"].waiting() == {}
        for d in "12":
            links[d].queue_until_confirmed(order("go_wait"))
        links["2"].queue_until_confirmed(order("land_all"), urgent=True)
        radio.log.clear()
        await schedule.poll(schedule._next())
        assert radio.log == [("2", "land_all"), ("2", "call")]

    asyncio.run(run())


def test_silent_drone_costs_only_its_turn():
    links = {d: Links(d, 1, on_gcs=True) for d in "123"}
    radio = Radio({"3": Links("3", 1, on_gcs=False)})
    radio.drones["3"].beat = lambda *args: b"answer"
    schedule = RadioSchedule(links, radio, lambda data: "3", time.monotonic)

    async def run():
        started = time.monotonic()
        for d in "123":
            await schedule.poll(d)
        return time.monotonic() - started

    assert 0.7 < asyncio.run(run()) < 1.2
