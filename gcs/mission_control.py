"""The mission loop (DIAGRAMS.md 2.1, 2.2 and 3.1). No networking, no waiting.

    control = MissionControl(folder)
    if control.restored: control.recover(now)
    commands = control.handle(event, now)   # for every event
    commands = control.tick(now)            # at least 5 times a second

`now` is UTC in seconds and has to agree with the drones' GPS time, because the landing
minutes are counted with it. The state is on disk before the commands are returned.

Commands are dicts: {"id", "drone", "type", "cancels", "urgent", ...}. The runtime repeats a command on
both links until the drone confirms it, drops the IDs in "cancels", and sends urgent ones first.

    launch, go_wait, land, hold, return_all, land_all, full_state
    kits        count
    strip_list  plan_number, strips: what to fly after the strip it is on now
    targets     list_number, targets: [{"id", "x", "y"}], at most 3. The X8 takes a target off its list when it
                reports a result for it, whatever the result
    cancel      id is None. Nothing to send, only stop repeating the IDs in "cancels"

Events are dicts with "type". From the operator:

    new_kml, plan (plan), start, launch (drone), loaded, return_all, land_all
    pause (drone or all, land), resume (drone or all), continue, restart (drone), new_mission (plan)

From the links. Positions are metres from the origin, angles degrees, times UTC seconds. Every message
has to be passed on once, in order, and an old status may not follow a newer one:

    status         drone, link ("lora" or "wifi"), two_way (the drone hears us on this link), state, mode, x, y,
                   height, battery, armed, pilot, error, health. Scouts: strip (flown now, or on the way to it, or
                   None), plan_number. X8: target, list_number, kits
    confirmed      drone, id of the command
    refused        drone, id of the command, reason
    person         drone, id ("1-07"), time, confidence, x, y, height, heading, roll, pitch, px, py
    strip_result   drone, strip, covered, percent
    delivery       drone, survivor, result (delivered, already_delivered, nobody_found, out_of_time,
                   release_failed, centring_failed, target_lost). With delivered also x, y, kits_left
    extra_person   drone, number, x, y
    full_state     drone. Scouts: plan_number, strips_done. X8: list_number, kits, served [{"survivor", "x", "y"}]
    contact        drone, link: the link works both ways, but there is no newer status
    restarted      drone (its session number changed)

From the Wi-Fi side of the laptop:

    telemetry      drone, and any of lat, lon, height, battery, mode, armed, read from its Pixhawk since the last one
    checks         drone, items: {name: bool}, see READY_ITEMS
    verified       drone, checksum, fence, mission, setup: read back from the drone and compared
    video          drone (a live image arrived)
    picture        report, path, time of the image
    picture_result report, person, time of the image: the answer of survivors.check_image()
    picture_failed report, reason, time of the image: picture check failed without an answer
    proof          survivor, path
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from gcs.dispatcher import Dispatcher
from gcs.mission_state import (
    DRONES, FLYING, LAUNCHING, LINK_WEAK_S, NO_ANSWER_S, PAD, SCOUTS, X8, MissionState, new_launch, new_state,
    write_file,
)
from gcs.pad import Pad
from gcs.strip_manager import StripManager
from gcs.survivors import OPEN_JOBS, Survivors
from shared.geo import distance, to_gps, to_metres
from shared.logger import Logger
from shared.messages import ORDERS

Event = dict[str, Any]
Command = dict[str, Any]

# Reported by the runtime for each drone. Anything missing or old counts as not ready
READY_ITEMS = ("gps", "home", "pi_heartbeat", "camera", "detector", "prearm", "program_version")
CHECKS_OLD_S = 5.0

RECOVER_S = 15.0
ARMED_S = 2.0  # "armed" comes over three paths, so a change counts only once they agree
FULL_HEIGHT_M = 1.5  # this close to its height counts as full height
TIME_MARGIN_S = 5.0

BEFORE_START = ("Setup", "Planned", "Uploaded", "Ready")
STATUS_FIELDS = (
    "state", "mode", "x", "y", "height", "battery", "armed", "pilot", "error", "health",
    "strip", "plan_number", "target", "list_number", "kits",
)
TELEMETRY_FIELDS = ("height", "battery", "mode", "armed")


class MissionControl:
    def __init__(self, folder: str | Path):
        self.state = MissionState(folder)
        self.restored = self.state.load()
        self.log = Logger(folder)
        self.strips = StripManager(self.state)
        self.survivors = Survivors(self.state)
        self.dispatcher = Dispatcher(self.state, self.strips, self.survivors)
        self.pad = Pad(self.state, self.strips, self.dispatcher)
        self._report: str | None = None

    @property
    def stage(self) -> str:
        return self.state["stage"]

    # The loop

    def handle(self, event: Event, now: float) -> list[Command]:
        """Take in one event, then run the loop. A broken event is logged and ignored, the mission goes on."""
        self.log.write(now, "event", event)
        try:
            _check(event)
            getattr(self, f"_on_{event['type']}")(event, now)
        except (AttributeError, KeyError, TypeError, ValueError) as problem:
            self.log.write(now, "error", repr(problem))
            self.state.note(now, f"Event ignored: {problem!r}")
        return self.tick(now)

    def tick(self, now: float) -> list[Command]:
        if self.stage in BEFORE_START:
            self._before_start(now)
        else:
            self._run(now)
        commands = self.state.release()
        for command in commands:
            self.log.write(now, "command", command)
        return commands

    def _run(self, now: float) -> None:
        self._update_contact(now)
        for d in DRONES:
            self._follow_launch(d, now)
        self.strips.observe(now)
        self.survivors.run(now)
        self.dispatcher.observe(now)
        self._update_stage(now)
        if self.stage == "Running":
            self._follow_pauses(now)
            self.strips.run(now)
            self.dispatcher.decide(now)
        else:
            self._send_home(now)
        pad_unused = self.pad.run(now, may_order=self.stage in ("Running", "Finishing"))
        if self.stage == "Running":
            self._launch_next(pad_unused, now)
        self.dispatcher.show_route(now)
        if self.stage == "Done":
            self._save_report()

    # Before Start

    def _before_start(self, now: float) -> None:
        stage = self.stage
        if stage == "Planned":
            available = [d for d in DRONES if self.state.silent_s(d, now) < LINK_WEAK_S]
            if available and all(self._is_verified(d) for d in available):
                stage = "Uploaded"
        if stage in ("Uploaded", "Ready"):
            stage = "Ready" if any(not self.ready_check(d, now) for d in SCOUTS) else "Uploaded"
        self.state.update({"stage": stage})

    def _is_verified(self, d: str) -> bool:
        v = self.state.drone(d)["verified"]
        return bool(v) and v["checksum"] == self.state["plan"]["checksum"] and v["fence"] is True \
            and v["setup"] is True and (d == X8 or v["mission"] is True)

    def ready_check(self, d: str, now: float, *, retrying: bool = False) -> list[str]:
        """Everything that stops this drone from launching, for the operator. Empty means ready.

        Checked again at the moment of every launch. It never touches a drone that is flying.
        """
        r, problems = self.state.drone(d), []
        is_retry = retrying or bool(r["launch"].get("retrying"))
        if self.state["plan"] is None:
            return ["no plan"]
        if not self._is_verified(d):
            problems.append("plan not verified")
        if r["contact_at"] is None or now - r["contact_at"] >= LINK_WEAK_S:
            problems.append("no contact")
        if r["state"] != "Ready":
            problems.append(f"drone says {r['state']}" + (f": {r['error']}" if r["error"] else ""))
        if r["armed"] is not False:
            problems.append("not known to be disarmed")
        if d == X8:
            if r["kits"] is not None and r["kits"] + self.survivors.delivered() > self.state.settings.get("kit_stock", 10):
                problems.append("kit count exceeds remaining stock")
            elif is_retry:
                if (r["kits"] or 0) <= 0:
                    problems.append("0 kits loaded")
            elif r["kits"] != (self.state["x8"]["kits"] if self.state["x8"]["cleared"]
                               else self.state.settings["kits_per_load"]):
                problems.append(f"{r['kits']} kits loaded")
        for link in ("lora", "wifi"):
            if link not in r["links"] or now - r["links"][link] >= LINK_WEAK_S:
                problems.append(f"no answer over {link}")
        if r["video_at"] is None or now - r["video_at"] >= LINK_WEAK_S:
            problems.append("no video")
        flown_x8 = d == X8 and self.state["x8"]["flown"]  # the dispatcher checks its battery for every target
        if not flown_x8:
            min_battery = self.state.settings["battery_low_pct"] + 1 if is_retry else self.state.settings["battery_full_pct"]
            if r["battery"] is None or r["battery"] < min_battery:
                problems.append("battery low" if is_retry else "battery not full")
        if r["checks_at"] is None or now - r["checks_at"] >= CHECKS_OLD_S:
            problems.append("no recent checks")
        else:
            names = set(READY_ITEMS) | set(r["checks"])
            problems += [f"check failed: {name}" for name in sorted(names) if r["checks"].get(name) is not True]
        return problems

    # Operator

    def _on_new_kml(self, event: Event, now: float) -> None:
        if not self._is_locked("KML", now):
            self.state.update({"plan": None, "stage": "Setup"})

    def _on_plan(self, event: Event, now: float) -> None:
        if not self._is_locked("Plan", now):
            self.state.update({"plan": event["plan"], "stage": "Planned"})
            for d in DRONES:
                self.state.set_drone(d, verified=None)

    def _is_locked(self, what: str, now: float) -> bool:
        if self.stage in BEFORE_START:
            return False
        self.state.note(now, f"{what} not changed, the mission has started")
        return True

    def _on_start(self, event: Event, now: float) -> None:
        self.start_mission(now)

    def start_mission(self, now: float) -> bool:
        """Start the mission clock and queue every drone that is ready. The others stay locked."""
        if self.stage in BEFORE_START:
            self._before_start(now)
        if self.stage != "Ready":
            self.state.note(now, f"Start refused in stage {self.stage}")
            return False
        self.state.update({"stage": "Running", "started_at": now})
        self.strips.make_table()
        for d in DRONES:
            problems = self.ready_check(d, now)
            if problems:
                self._not_launched(d, ", ".join(problems), now)
            elif d == X8:
                self.state.update({"x8": {"cleared": True, "kits": self.state.drone(d)["kits"]}})
            elif self.strips.first_list(d, now):
                self.state.set_launch(d, state="Waiting", since=now)
            else:
                self._not_launched(d, "no strip it can fly", now)
        return True

    def _on_launch(self, event: Event, now: float) -> None:
        self.late_launch(event["drone"], now)

    # Pause, resume, continue and restart. Every *_problems() returns what stops it, for the screen. Empty means possible

    def _drones(self, event: Event) -> tuple[str, ...]:
        """One drone, or all if the event names none."""
        return (event["drone"],) if event.get("drone") else DRONES

    def pause_problems(self, d: str, now: float, land: bool = False) -> list[str]:
        r = self.state.drone(d)
        if self.stage != "Running":
            return [f"the mission is in stage {self.stage}"]
        if r["heard_at"] is None:
            return ["it was never heard"]
        if r.get("paused") and (not land or r["paused"] == "land"):
            return ["it is paused already"]
        if land and not self.state.flying(d, now):
            return ["it is not flying"]
        return []

    def _on_pause(self, event: Event, now: float) -> None:
        """Fly to the waiting point and hover there, or land with `land`. The X8 finishes its delivery first."""
        land = bool(event.get("land"))
        drones = [d for d in self._drones(event) if not self.pause_problems(d, now, land)]
        for d in drones:
            self._stop_countdown(d)
            if self.state.drone(d)["launch"]["state"] == "Waiting":
                self.state.set_launch(d, state=None)
            self.state.set_drone(d, paused="land" if land else "hover")
            if d == X8:
                self.dispatcher.forget()
        if drones:
            self.state.note(now, f"{'Coming back' if land else 'Paused'}: drone {', '.join(drones)}")

    def _follow_pauses(self, now: float) -> None:
        m = self.state.settings
        for d in DRONES:
            r = self.state.drone(d)
            if not r.get("paused") or not self.state.flying(d, now) or r["pilot"] or r["lost"]:
                continue
            wait = m["x8_wait_allowance_s"] if d == X8 else m["wait_allowance_s"]
            needed = m["battery_low_pct"] + self.state.percent_for(d, self.state.home_s(d) + wait + self.state.land_s(d))
            if r["paused"] == "hover" and (r["battery"] is None or r["battery"] <= needed):
                self.state.set_drone(d, paused="land")
                self.state.note(now, f"Drone {d} lands during its pause, its battery is needed for the landing")
            finishing_drop = r["state"] == "Delivering" and self.state.order_status(d, "go_wait") == "confirmed"
            # Not before it has left the pad: the way to the waiting point starts low there
            if r["launch"]["state"] == "Clear" and r["state"] not in ("WaitingToLand", "Landing", "Returning") and not finishing_drop:
                self.state.ensure(d, "go_wait", now)

    def resume_problems(self, d: str, now: float) -> list[str]:
        r, user = self.state.drone(d), self.pad.user
        if self.stage != "Running":
            return [f"the mission is in stage {self.stage}"]
        if not r.get("paused"):
            return ["it is not paused"]
        if not self.state.flying(d, now):
            problems = self.ready_check(d, now, retrying=True)
            return [p for p in problems if p != "0 kits loaded"]  # then it waits for a load as usual
        if r["state"] in ("Landing", "Returning") or (user and user["drone"] == d and user["why"] == "Landing"):
            return ["it is landing. Resume it when it is on the ground"]
        return []

    def _on_resume(self, event: Event, now: float) -> None:
        for d in self._drones(event):
            if not self.state.drone(d).get("paused"):
                continue
            problems = self.resume_problems(d, now)
            if problems:
                self.state.note(now, f"Drone {d} stays paused: " + ", ".join(problems))
                continue
            self.state.set_drone(d, paused=None)
            if d == X8:
                self._x8_goes_on(now)
            elif not self.strips.give_list(d, now):
                self.state.note(now, f"Drone {d} has no strip left that it can fly now")
                continue
            elif not self.state.flying(d, now):
                self._queue_scout(d, now, True)
            self.state.note(now, f"Resumed: drone {d}")

    def _x8_goes_on(self, now: float) -> None:
        """It takes targets again. On the ground it launches with the kits it has, after a countdown."""
        self.dispatcher.forget()
        if self.state.flying(X8, now):
            return
        kits = self.state.drone(X8)["kits"] or 0
        self.state.update({"x8": {"cleared": kits > 0, "kits": kits}})
        self.state.set_drone(X8, launch={**new_launch(), "countdown": True, "retrying": True})

    def _flight_problems(self, now: float) -> list[str]:
        """What stops any further flight of this mission."""
        if self.stage not in ("Running", "Done"):
            return [f"the mission is in stage {self.stage}"]
        if now - self.state["started_at"] >= self.state.settings["all_back_by_s"]:
            return ["mission time limit reached"]
        return []

    def _undelivered(self, faults: bool = False) -> list[str]:
        jobs = OPEN_JOBS + (("NotFound", "ReleaseFault") if faults else ("NotFound",))
        return [sid for sid, s in self.survivors.all.items()
                if s["status"] in ("Confirmed", "Doubtful") and s["job"] in jobs and not s["kit"]]

    def continue_problems(self, now: float) -> list[str]:
        problems = self._flight_problems(now)
        if problems:
            return problems
        if self.stage != "Done":
            return ["the mission is still running"]
        if any(self.state.flying(d, now) or self.state.drone(d)["armed"] is not False for d in DRONES
               if self.state.drone(d)["heard_at"] is not None):
            return ["wait until all drones are landed and disarmed"]
        if all(s["status"] == "Done" for s in self.strips.all.values()) and not self._undelivered():
            return ["nothing is left to do"]
        if self._can_continue(now):
            return []
        why = [f"drone {d}: {', '.join(self.ready_check(d, now, retrying=True) or ['no work that fits its battery and the time left'])}"
               for d in DRONES]
        return ["no drone can go on", *why]

    def _can_continue(self, now: float) -> list[str]:
        """The drones that are ready and have unfinished work."""
        ready = [d for d in DRONES if not self.ready_check(d, now, retrying=True)]
        scouts = [d for d in SCOUTS if d in ready and self.strips.work_list(d, now)]
        # A loaded X8 also waits on the pad for people that the scouts still find
        return scouts + [X8] * (X8 in ready and bool(scouts or self._undelivered()))

    def _on_continue(self, event: Event, now: float) -> None:
        """Go on after the end with the strips and people that are left. Finished work stays finished."""
        problems = self.continue_problems(now)
        if problems:
            self.state.note(now, "Not continued: " + ", ".join(problems))
            return
        drones = self._can_continue(now)
        queued = [d for d in drones if d in SCOUTS and self.strips.give_list(d, now)]
        self.state.update({"stage": "Running", "ended_at": None, "finish_reason": None})
        for d in queued:
            self._queue_scout(d, now, True)
        if X8 in drones:
            self._reopen(self._undelivered())
            self._x8_goes_on(now)
        self.state.note(now, f"Mission continues with drone {', '.join(queued + [X8] * (X8 in drones))}")

    def _reopen(self, survivors: list[str]) -> None:
        for sid in survivors:
            self.survivors.set_job(sid, "Open", tries=0, last_failure=None)

    def restart_problems(self, d: str, now: float) -> list[str]:
        problems = self._flight_problems(now)
        if problems:
            return problems
        r = self.state.drone(d)
        if self.state.flying(d, now) or r["armed"] is not False:
            return ["it has to land first"]
        if r["launch"]["state"] == "Waiting":
            return ["it is about to launch"]
        problems = self.ready_check(d, now, retrying=True)
        if d == X8:
            if not self._undelivered(faults=True):
                problems.append("nobody is waiting for a kit")
            if self.dispatcher.kits_at_base():
                problems = [p for p in problems if p != "0 kits loaded"]
        elif not problems and not self.strips.work_list(d, now, again=True):
            problems.append("no strip fits its battery and the time left")
        return problems

    def _on_restart(self, event: Event, now: float) -> None:
        """A scout flies the strips it has left, or all of them if none is. The X8 goes to everyone without a kit."""
        d = event["drone"]
        problems = self.restart_problems(d, now)
        if not problems and d in SCOUTS and not self.strips.give_list(d, now, again=True):
            problems = ["it refused the last strip list, try again in a moment"]
        if problems:
            self.state.note(now, f"Drone {d} not restarted: " + ", ".join(problems))
            return
        self.state.update({"stage": "Running", "ended_at": None, "finish_reason": None})
        self.state.set_drone(d, paused=None)
        if d == X8:
            self._reopen(self._undelivered(faults=True))
            self._x8_goes_on(now)
        else:
            self._queue_scout(d, now, True)
        self.state.note(now, f"Restarted: drone {d}")

    def new_mission_problems(self, now: float) -> list[str]:
        if self.stage in BEFORE_START:
            return ["the mission has not started yet"]
        if self.stage not in ("Done", "Finishing", "Emergency"):
            return ["bring all drones home first, with Return all"]
        # A lost drone cannot say that it is down. The operator sees it, and the button asks for it
        if any((self.state.flying(d, now) or self.state.drone(d)["armed"]) and not self.state.drone(d)["lost"] for d in DRONES):
            return ["wait until all drones are landed and disarmed"]
        return []

    def _on_new_mission(self, event: Event, now: float) -> None:
        """Everything from the start, with the same area and settings. `plan` has a new mission ID, so the drones forget too."""
        problems = self.new_mission_problems(now)
        if problems:
            self.state.note(now, "Mission not restarted: " + ", ".join(problems))
            return
        self._save_report()
        number = 1 + len(list(self.state.folder.glob("report-*.json")))
        for name in ("report", "state"):
            old = self.state.folder / f"{name}.json"
            if old.exists():
                write_file(old.with_name(f"{name}-{number}.json"), old.read_text(encoding="utf-8"))
        self._report = None
        fresh, old = new_state(), self.state.data
        for d in DRONES:
            self.state.cancel(d, *ORDERS, "strip_list", "targets", "kits")
            forget = ("orders", "refused", "launch", "paused", "lost", "verified", "answered_at", "plan_sent", "plan_held",
                      "plan_held_at", "list", "list_held", "list_stale")
            down = {"armed": None} if old["drones"][d]["lost"] else {}
            fresh["drones"][d] = {**old["drones"][d], **{name: fresh["drones"][d][name] for name in forget}, **down}
        fresh["x8"]["list_number"] = old["x8"]["list_number"]  # a late message of the last mission must not count as new
        self.state.data = {**fresh, "stage": "Planned", "plan": event["plan"], "next_id": old["next_id"],
                           "clock_offset": old["clock_offset"]}
        self.dispatcher.forget()
        self.state.note(now, f"New mission with the same plan. The last one is in report-{number}.json")

    def _queue_scout(self, d: str, now: float, retrying: bool) -> None:
        self.state.set_drone(d, launch={**new_launch(), "state": "Waiting", "since": now,
                                       "countdown": True, "retrying": retrying})

    def late_launch(self, d: str, now: float, *, retrying: bool = False) -> list[str]:
        """Launch a drone that was fixed, after a countdown. Returns what stops it, empty if it was accepted."""
        problems = self.launch_problems(d, now, retrying=retrying)
        if not problems and d in SCOUTS and not self.strips.first_list(d, now):
            problems = ["no strip left that it can fly"]
        if problems:
            self.state.note(now, f"Drone {d} cannot launch: " + ", ".join(problems))
        elif d == X8:  # it launches when there is someone to fly to
            self.state.set_drone(d, launch={**new_launch(), "countdown": True, "retrying": retrying})
            self.state.update({"x8": {"cleared": True, "kits": self.state.drone(d)["kits"]}})
        else:
            self._queue_scout(d, now, retrying)
        return problems

    def launch_problems(self, d: str, now: float, *, retrying: bool = False) -> list[str]:
        """What stops a late launch of this drone right now."""
        launch = self.state.drone(d)["launch"]["state"]
        if self.stage != "Running":
            return [f"the mission is in stage {self.stage}"]
        if self.state.drone(d).get("paused"):
            return ["it is paused"]
        if launch != "NotLaunched" and not (launch is None and d in SCOUTS):
            return ["it does not need a late launch"]
        return self.ready_check(d, now, retrying=retrying)

    def _on_loaded(self, event: Event, now: float) -> None:
        if self.stage == "Running" and self.pad.loading_open(now):
            self.dispatcher.kits_loaded(now, event["added"])
            self.pad.free()

    def _on_return_all(self, event: Event, now: float) -> None:
        self.return_all(now)

    def return_all(self, now: float) -> None:
        if self.stage in ("Running", "Recovering", "Finishing"):
            self._finish("return all", now)

    def _on_land_all(self, event: Event, now: float) -> None:
        self.land_all_now(now)

    def land_all_now(self, now: float) -> None:
        """Works in every stage. Before Start it goes to every drone that says it is armed."""
        if self.stage in BEFORE_START:
            for d in DRONES:
                if self.state.drone(d)["armed"]:
                    self.state.ensure(d, "land_all", now)
        elif self.stage != "Done":
            self.state.update({"stage": "Emergency", "resume": None, "finish_reason": "land all now"})
            self._end_pauses()
            self._stop_launches()
            self.state.note(now, "Land all now")

    # What the drones say

    def _observe(self, d: str, now: float, **fields: Any) -> None:
        if "armed" in fields and fields["armed"] != self.state.drone(d)["armed"]:
            fields["armed_at"] = now
        if fields.get("battery") is not None:
            fields["battery_at"] = now
        self.state.set_drone(d, heard_at=now, **fields)

    def _on_status(self, event: Event, now: float) -> None:
        d = event["drone"]
        fields = {name: event[name] for name in STATUS_FIELDS if name in event}
        if event["two_way"]:
            fields.update(contact_at=now, links={**self.state.drone(d)["links"], event["link"]: now})
        self._observe(d, now, status_at=now, **fields)

    def _on_contact(self, event: Event, now: float) -> None:
        links = {**self.state.drone(event["drone"])["links"], event["link"]: now}
        self.state.set_drone(event["drone"], heard_at=now, contact_at=now, links=links)

    def _on_telemetry(self, event: Event, now: float) -> None:
        fields = {name: event[name] for name in TELEMETRY_FIELDS if event.get(name) is not None}
        if event.get("lat") is not None and event.get("lon") is not None and self.state["plan"]:
            fields["x"], fields["y"] = to_metres(event["lat"], event["lon"], self.state["plan"]["origin"])
        self._observe(event["drone"], now, **fields)

    def _on_checks(self, event: Event, now: float) -> None:
        self.state.set_drone(event["drone"], checks=event["items"], checks_at=now)

    def _on_verified(self, event: Event, now: float) -> None:
        names = ("checksum", "fence", "mission", "setup")
        self.state.set_drone(event["drone"], verified={name: event[name] for name in names})

    def _on_video(self, event: Event, now: float) -> None:
        self.state.set_drone(event["drone"], video_at=now)

    def _on_confirmed(self, event: Event, now: float) -> None:
        self.state.answer(event["drone"], event["id"], "confirmed", now)

    def _on_refused(self, event: Event, now: float) -> None:
        """Show the reason, drop the order and plan again."""
        d, reason = event["drone"], event["reason"]
        kind = self.state.answer(d, event["id"], "refused", now)
        if kind is None:
            return
        self.state.note(now, f"Drone {d} refused {kind}: {reason}")
        if kind == "launch":
            self._not_launched(d, reason, now)
        elif kind == "strip_list":
            self.strips.list_refused(d)
        elif kind == "targets":
            self.dispatcher.targets_refused()
        elif kind == "kits":  # the operator has to load and press again
            self.state.update({"x8": {"cleared": False, "kits": self.state.drone(X8)["kits"]}})

    def _on_person(self, event: Event, now: float) -> None:
        if not self._too_early(event, now):
            self.survivors.add_report(event, now)

    def _on_strip_result(self, event: Event, now: float) -> None:
        if not self._too_early(event, now):
            self.strips.add_result(event["drone"], event["strip"], event["covered"], event["percent"], now)

    def _on_delivery(self, event: Event, now: float) -> None:
        if not self._too_early(event, now):
            self.dispatcher.add_result(event, now)

    def _on_extra_person(self, event: Event, now: float) -> None:
        if not self._too_early(event, now):
            self.survivors.add_extra_person(event, now)

    def _too_early(self, event: Event, now: float) -> bool:
        if self.stage in BEFORE_START:
            self.state.note(now, f"Drone {event['drone']} sent {event['type']} before the mission, ignored")
            return True
        return False

    def _on_full_state(self, event: Event, now: float) -> None:
        d = event["drone"]
        if d in SCOUTS and event["plan_number"] != self.state.drone(d)["plan_sent"]:
            return
        names = ("list_number", "kits") if d == X8 else ("plan_number",)
        self._observe(d, now, answered_at=now, **{name: event[name] for name in names})
        if self.stage in BEFORE_START:
            return
        if d == X8:
            self.dispatcher.restore(event, now)
        else:
            self.strips.check_plan(d, now)
            self.strips.restore(d, event["strips_done"], now)

    def _on_restarted(self, event: Event, now: float) -> None:
        d = event["drone"]
        self.state.note(now, f"The program on drone {d} restarted")
        if self.stage in BEFORE_START:
            return
        if d == X8:
            for s in self.survivors.all.values():
                if s["job"] == "Active":
                    self.survivors.set_job(s["id"], "Unknown")
        self.state.ensure(d, "full_state", now)

    def _on_picture(self, event: Event, now: float) -> None:
        self.survivors.add_picture(event["report"], event["path"], event["time"], now)

    def _on_picture_result(self, event: Event, now: float) -> None:
        self.survivors.add_result(event["report"], event["person"], event["time"], now)

    def _on_picture_failed(self, event: Event, now: float) -> None:
        self.survivors.add_failure(event["report"], event["time"], now)

    def _on_proof(self, event: Event, now: float) -> None:
        proofs = self.survivors.all[event["survivor"]]["proofs"]
        self.state.update({"survivors": {event["survivor"]: {"proofs": proofs + [event["path"]]}}})

    # Contact

    def _update_contact(self, now: float) -> None:
        """Lost means neither link got through both ways for 30 s. The drone counts the same 30 s."""
        for d in DRONES:
            r = self.state.drone(d)
            since = max(r["contact_at"] or 0.0, r["launch"]["sent_at"] or 0.0)
            lost = self.state.flying(d, now) and now - since >= self.state.settings["link_lost_s"]
            if lost == r["lost"]:
                continue
            self.state.set_drone(d, lost=lost)
            if lost:
                self.state.note(now, f"Drone {d} lost, both links are silent")
                if d == X8:
                    self.dispatcher.lost()
            elif self.state.flying(d, now):
                self.state.note(now, f"Drone {d} is back")
                self.state.ensure(d, "full_state", now)

    # Launching

    def has_left_pad(self, d: str) -> bool:
        """At full height and at least 15 m from the pad."""
        r, at = self.state.drone(d), self.state.position(d)
        return (
            at is not None and r["height"] is not None
            and r["height"] >= self.state.config(d)["height_m"] - FULL_HEIGHT_M
            and distance(at, PAD) >= self.state.settings["pad_clear_m"]
        )

    def launch_result(self, d: str) -> str | None:
        """Clear, NotLaunched or Unknown. None while it is not decided yet."""
        state = self.state.drone(d)["launch"]["state"]
        return {"Clear": "Clear", "NotLaunched": "NotLaunched", "Unknown": "Unknown", "AssumedFlying": "Unknown"}.get(state)

    def _launch_next(self, pad_unused: bool, now: float) -> None:
        """Launch the next drone that is waiting, or go on with a countdown."""
        user = self.pad.user
        counting = user["drone"] if user and user["why"] == "Launching" else None
        for d in DRONES:
            launch = self.state.drone(d)["launch"]
            if launch["state"] != "Waiting" or not (pad_unused or d == counting):
                continue
            problems = self.ready_check(d, now)
            if d in SCOUTS and not self.strips.settled(d):
                problems.append("strip list not confirmed")
            if problems:
                self._wait_until_ready(d, problems, now)
                return  # nobody overtakes it, after 10 s it is locked and the next one launches
            if self.state["pad"]["blocked"]:
                self._stop_countdown(d)
            elif launch["countdown"] and launch["countdown_until"] is None:
                self.pad.take(d, "Launching", now)
                self.state.set_launch(d, countdown_until=now + self.state.settings["countdown_s"], unready_since=None)
                self.state.note(now, f"Drone {d} launches in {self.state.settings['countdown_s']} s, step away")
            elif not launch["countdown"] or now >= launch["countdown_until"]:
                self.launch(d, now)
            return

    def _wait_until_ready(self, d: str, problems: list[str], now: float) -> None:
        self._stop_countdown(d)
        since = self.state.drone(d)["launch"]["unready_since"]
        if since is None:
            self.state.set_launch(d, unready_since=now, reason=", ".join(problems))
        elif now - since >= NO_ANSWER_S and d != X8:  # the X8 keeps waiting, its survivors are queued
            self._not_launched(d, ", ".join(problems), now)

    def _stop_countdown(self, d: str) -> None:
        self.state.set_launch(d, countdown_until=None)
        if self.pad.user and self.pad.user["drone"] == d and self.pad.user["why"] == "Launching":
            self.pad.free()

    def launch(self, d: str, now: float) -> None:
        """Take the pad and ask for the launch. From here only the drone itself can say what happened."""
        if not self.state.order(d, "launch", now):
            return
        self.pad.take(d, "Launching", now)
        launch = {**new_launch(), "state": "Sent", "since": now, "sent_at": now}
        self.state.set_drone(d, launch=launch, armed=None, armed_at=now, mode=None, state=None, strip=None, target=None)
        if d == X8:
            self.state.update({"x8": {"hover_since": None, "going_home": False, "sent": []}})

    def _follow_launch(self, d: str, now: float) -> None:
        """DIAGRAMS.md 2.2, driven only by what the drone says. Silence never means disarmed."""
        r = self.state.drone(d)
        launch, state = r["launch"], r["launch"]["state"]
        armed = r["armed"] if now - (r["armed_at"] or 0.0) >= ARMED_S else None
        if state not in FLYING:
            if armed:  # for example an order that was given up, but arrived after all
                self.state.note(now, f"Drone {d} is armed without a launch")
                self._stop_countdown(d)
                self.state.set_launch(d, state="Climbing", since=now, climb_since=now, sent_at=now, armed_seen=True)
                if not self.pad.user:
                    self.pad.take(d, "Launching", now)
            return
        if armed and not launch["armed_seen"]:
            self.state.set_launch(d, armed_seen=True)
            if d == X8:
                self.state.update({"x8": {"flown": True}})
        if state == "Clear":
            if armed is False:
                self._landed(d, now)
            return

        silent = now - max(r["heard_at"] or 0.0, launch["sent_at"]) >= NO_ANSWER_S
        waited = now - launch["since"] >= self.state.settings["launch_silent_s"]
        disarmed_again = armed is False and (launch["armed_seen"] or state == "AssumedFlying")
        if r["state"] == "Locked" or disarmed_again:
            self._not_launched(d, r["error"] or "disarmed again", now)
        elif state == "Aborting":  # only "disarmed" ends this, or it refused because it is working after all
            if self.state.order_status(d, "land") == "refused" and self.has_left_pad(d):
                self._set_launch(d, "Clear", now)
            elif self.stage == "Running" and r["state"] != "Landing" and not silent:
                self.state.ensure(d, "land", now)
        elif r["state"] == "Delivering" and not silent:  # to someone close to the pad, so it stays taken
            self.state.set_launch(d, state="Climbing", climb_since=now)
        elif state == "Unknown" and waited and (silent or armed is not False):
            self._set_launch(d, "AssumedFlying", now)
        elif state == "Unknown" and waited:
            self._not_launched(d, "it never started", now)
        elif silent:
            if state != "AssumedFlying":
                self._set_launch(d, "Unknown", now)
        elif armed and (state == "AssumedFlying" or self.has_left_pad(d)):
            self._set_launch(d, "Clear", now)
        elif armed or r["state"] == "TakingOff":
            if launch["climb_since"] is None:
                self.state.set_launch(d, climb_since=now)
            elif now - launch["climb_since"] >= self.state.settings["launch_clear_s"] and self.stage == "Running" \
                    and r["state"] in ("TakingOff", "WaitingToLand"):  # in any other state it refuses to land
                if self.state.order(d, "land", now):
                    self.state.note(now, f"Drone {d} did not leave the pad, told to land")
                    self._set_launch(d, "Aborting", now)
                return
            self._set_launch(d, "Climbing" if r["launch"]["armed_seen"] else "Arming", now)
        elif state == "Sent" and now - launch["sent_at"] >= NO_ANSWER_S:
            self._set_launch(d, "Unknown", now)

    def _set_launch(self, d: str, state: str, now: float) -> None:
        if self.state.drone(d)["launch"]["state"] != state:
            self.state.set_launch(d, state=state, since=now)

    def _not_launched(self, d: str, reason: str, now: float) -> None:
        """Locked until it is fixed and Launch is pressed."""
        self.state.cancel(d, "launch")
        self._stop_countdown(d)
        self.state.set_drone(d, launch={**new_launch(), "state": "NotLaunched", "since": now, "reason": reason})
        self.state.note(now, f"Drone {d} not launched: {reason}")
        if d == X8:
            self.state.update({"x8": {"cleared": False}})

    def _landed(self, d: str, now: float) -> None:
        self.state.set_drone(d, launch=new_launch(), lost=False)
        self.state.note(now, f"Drone {d} landed and disarmed")
        if d == X8:  # from now on people may be next to it
            self.state.update({"x8": {"cleared": False, "hover_since": None, "going_home": False, "sent": []}})

    # Ending

    def time_left(self, d: str, now: float) -> float:
        """Seconds until this drone has to start flying to its waiting point, to be there at 26:00."""
        return self.state.settings["all_back_by_s"] - self.state.elapsed(now) - self.state.home_s(d)

    def _update_stage(self, now: float) -> None:
        if self.stage == "Recovering":
            started = self.state["recovering_since"]
            known = [self.state.drone(d) for d in DRONES if self.state.drone(d)["heard_at"] is not None]
            if all((r["answered_at"] or 0.0) >= started for r in known) or now - started >= RECOVER_S:
                self._recovered(now)
        if self.stage == "Running":
            m = self.state.settings
            flying = [d for d in DRONES if self.state.flying(d, now) and not self.state.drone(d)["lost"]]
            if any(self.time_left(d, now) <= TIME_MARGIN_S for d in flying) or \
                    self.state.elapsed(now) >= m["all_back_by_s"]:
                self._finish("time limit", now)
            elif self.survivors.delivered() >= m.get("kit_stock", 10):
                self._finish("all kits delivered", now)
            elif self.strips.finished() and self.dispatcher.finished(now):
                self._finish("all work done", now)
        if self.stage in ("Finishing", "Emergency") and not any(self.state.flying(d, now) for d in DRONES):
            self.state.update({"stage": "Done", "ended_at": now})
            self.state.note(now, "Mission ended")

    def _finish(self, reason: str, now: float) -> None:
        """Stop new work. Landings, results and tracking go on."""
        self.state.update({"stage": "Finishing", "resume": None, "finish_reason": reason})
        self.state.note(now, f"Finishing: {reason}")
        self._end_pauses()
        self._stop_launches()

    def _end_pauses(self) -> None:
        for d in DRONES:
            self.state.set_drone(d, paused=None)

    def _stop_launches(self) -> None:
        for d in DRONES:
            if self.state.drone(d)["launch"]["state"] == "Waiting":
                self._stop_countdown(d)
                self.state.set_launch(d, state=None)

    def finish_mission(self, now: float) -> None:
        """Send every drone home that is not on its way. The X8 finishes its delivery first."""
        kind = "return_all" if self.state["finish_reason"] == "return all" else "go_wait"
        self.state.update({"x8": {"sent": []}})
        for d in DRONES:
            r, user = self.state.drone(d), self.pad.user
            landing = r["launch"]["state"] == "Aborting" or (user and user["drone"] == d and user["why"] == "Landing")
            home = r["state"] in ("WaitingToLand", "Landing", "Returning")
            finishing_drop = r["state"] == "Delivering" and self.state.order_status(d, kind) == "confirmed"
            if self.state.flying(d, now) and not (landing or home or finishing_drop or r["pilot"]):
                self.state.ensure(d, kind, now)

    def _send_home(self, now: float) -> None:
        """Repeat the order that ends the mission until it is seen to happen. Also while Recovering."""
        stage = self.state["resume"] or self.stage
        if stage == "Finishing":
            self.finish_mission(now)
        elif stage == "Emergency":
            for d in DRONES:
                if self.state.flying(d, now) and self.state.drone(d)["mode"] != "LAND":
                    self.state.ensure(d, "land_all", now)

    # After a restart

    def recover(self, now: float) -> None:
        """Ask every drone for its full state. No new work until all answered, or 15 s passed."""
        if self.stage in BEFORE_START:  # the drones may have changed meanwhile, so check them again
            for d in DRONES:
                self.state.set_drone(d, verified=None)
            self.state.update({"stage": "Planned" if self.state["plan"] else "Setup"})
        if self.stage in BEFORE_START + ("Done",):
            return
        self.state.note(now, "The GCS program restarted")
        for d in DRONES:  # the links forgot what they were repeating
            orders = {
                slot: {**o, "status": "dropped"} if o["status"] == "requested" else o
                for slot, o in self.state.drone(d)["orders"].items()
            }
            self.state.set_drone(d, orders=orders)
            self._stop_countdown_if_waiting(d)
        if self.stage == "Emergency":
            return
        resume = self.state["resume"] if self.stage == "Recovering" else self.stage
        self.state.update({"stage": "Recovering", "resume": resume, "recovering_since": now})
        for d in DRONES:
            self.state.ensure(d, "full_state", now)

    def _stop_countdown_if_waiting(self, d: str) -> None:
        if self.state.drone(d)["launch"]["state"] == "Waiting":
            self._stop_countdown(d)

    def _recovered(self, now: float) -> None:
        """Go on with the mission, and send again what the drones still miss."""
        self.state.update({"stage": self.state["resume"], "resume": None})
        if self.stage != "Running":
            return
        for d in DRONES:
            r, x8 = self.state.drone(d), self.state["x8"]
            dropped = {slot: o for slot, o in r["orders"].items() if o["status"] == "dropped"}
            missing = {
                "strip_list": not self.strips.settled(d),
                "targets": bool(x8["sent"]) and r["list_number"] != x8["list_number"],
                "kits": x8["cleared"] and r["kits"] != x8["kits"],
            }
            for slot, order in dropped.items():
                if missing.get(slot):
                    self.state.order(d, slot, now, **order["content"])
                elif order["type"] == "launch" and r["launch"]["state"] in LAUNCHING \
                        and r["state"] == "Ready" and r["armed"] is False:
                    self._stop_countdown(d)  # it never got the order, so start again, with a warning
                    self.state.set_drone(d, launch={**new_launch(), "state": "Waiting", "since": now, "countdown": True})

    # Report

    def report(self) -> dict[str, Any]:
        """Every survivor with position, pictures and delivery, and how the mission went."""
        s = self.state
        people = []
        for p in self.survivors.all.values():
            lat, lon = to_gps(p["x"], p["y"], s["plan"]["origin"])
            people.append({
                "last_failure": p.get("last_failure"),
                "laptop_detected": self.survivors.latest_answer(p),
                "id": p["id"], "node": p.get("node"), "number": p.get("number"), "rejected": p.get("rejected", False),
                "status": p["status"], "job": p["job"], "kit": p["kit"], "lat": lat, "lon": lon,
                "position_from_x8": p["exact"], "sightings": len(p["sightings"]), "confidence": p["confidence"],
                "found_by": p["found_by"], "found_s": p["created_at"] - s["started_at"],
                "delivered_s": None if p["delivered_at"] is None else p["delivered_at"] - s["started_at"],
                "pictures": [path for i in p["sightings"] for path in s["images"].get(i, {"paths": []})["paths"]],
                "proofs": p["proofs"],
            })
        return {
            "started_at": s["started_at"], "ended_at": s["ended_at"],
            "mission_s": None if s["ended_at"] is None else s["ended_at"] - s["started_at"],
            "finish_reason": s["finish_reason"], "kits_delivered": self.survivors.delivered(),
            "kits_start": s.settings["kits_per_load"], "kits_at_base": self.dispatcher.kits_at_base(),
            "kits_aboard": s["x8"]["kits"],
            "strips": {n: x["status"] for n, x in self.strips.all.items()},
            # The mission also ends when the battery of a silent drone must be empty
            "never_seen_disarmed": [d for d in DRONES if s.drone(d)["launch"]["state"] in FLYING],
            "survivors": people,
        }

    def _save_report(self) -> None:
        text = json.dumps(self.report(), indent=2)
        if text != self._report:  # a result or picture that arrives late still gets in
            write_file(self.state.folder / "report.json", text)
            self._report = text


def _check(event: Event) -> None:
    """NaN or infinity anywhere would spread into positions and orders."""
    if event.get("drone") is not None and event["drone"] not in DRONES:
        raise ValueError(f"Unknown drone {event['drone']!r}")
    if not _is_finite(event):
        raise ValueError(f"{event['type']} with a number that is not finite")


def _is_finite(value: Any) -> bool:
    if isinstance(value, dict):
        return all(map(_is_finite, value.values()))
    if isinstance(value, (list, tuple)):
        return all(map(_is_finite, value))
    return not isinstance(value, float) or math.isfinite(value)
