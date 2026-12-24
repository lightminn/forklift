"""TEST ONLY: the person of the mock day (docs/plans/2026-12-17-mock-day-chain.md 2-4) -- the presses of the console page,
on the hub's one port, in the order of the field sheets. What a person sees with their own eyes (where the truck stands
against the tape, whether the pallet is up) is read from the world's ``truth_now``; everything else from the console.

    python person.py survey  PORT OUT      the lease, [조사 시작], M1-M3 by teleop, [자동 탐사], the lease back, [조사 끝]
    python person.py mode    PORT OUT TO   the hub's mode button
    python person.py look    PORT OUT      the teleop console after the registration: the map, the SLAM position
    python person.py operate PORT OUT      the start confirmed, the pallet registered and confirmed, the job, the answers
Each writes OUT/person_<phase>.json: every press with its answer, and what the person saw. Exit 0: the phase went to its
end; 1: it stopped (``stopped`` names where)."""

from __future__ import annotations

import asyncio
import contextlib
import json
import math
import os
import sys
import time
from pathlib import Path

import yaml
from websockets.asyncio.client import connect

REPO = Path(__file__).resolve().parents[3]
for p in ("src", "tests/integration", "tests/integration/mock_day"):
    sys.path.insert(0, str(REPO / p))

from test_console_hub_hil import Page  # noqa: E402 -- the page's side of console/1
import logins  # noqa: E402
import rt_evidence  # noqa: E402
from world import TRUTH  # noqa: E402

from forklift_core.live.model_peer import model_peer_refusal  # noqa: E402

MARKS = (("M1", 1.0), ("M2", 2.5), ("M3", 4.0))
CLIENT = "person"


class Stopped(Exception):
    pass


class Person(Page):
    def __init__(self, ws, out: Path, log: dict) -> None:
        super().__init__(ws, CLIENT)
        self.out, self.log, self.tick, self.tseq, self.final = out, log, None, 0, None
        self.held = (0.0, 0.0)  # the stick

    def saw(self, what: str, **kw) -> None:
        self.log["events"].append({"mono": time.monotonic(), "what": what, **kw})
        print(what, json.dumps(kw, ensure_ascii=False, default=str)[:400], flush=True)

    async def read(self) -> None:
        async for raw in self.ws:
            if isinstance(raw, bytes):
                continue
            m = json.loads(raw)
            t = m.get("t")
            if t == "welcome":
                self.welcome = m
            elif t == "state":
                self.state = m
            elif t == "real_status":
                self.status = m
            elif t == "real_final":
                self.final = m
            elif t == "tick":
                self.tick = m
                if self.lease is not None:
                    await self.ws.send(json.dumps({"t": "echo", "session_epoch": self.welcome["session_epoch"],
                                                   "lease_id": self.lease, "echo": {"state_seq": m["state_seq"],
                                                                                    "token": m["token"]}}))
            elif t in ("ack", "reject"):
                self.replies[m.get("request_id")] = m
                if isinstance(m.get("lease_id"), str):
                    self.lease = m["lease_id"]

    def truth(self):
        fd = os.open(self.out / "truth_now", os.O_RDONLY)
        try:
            return TRUTH.unpack(os.pread(fd, TRUTH.size, 0))
        finally:
            os.close(fd)

    def looks(self, op: dict) -> str:
        """The answer to the truck's question from where the forks really stand (the model's plant starts them at 0)."""
        return rt_evidence.answer_at(op, self.truth()[5])

    async def request(self, kind: str, /, **fields) -> str:
        """``Page.request`` with a message field of its own called ``kind`` (operator_answer)."""
        own = fields.pop("kind", None)
        if own is None:
            return await super().request(kind, **fields)
        self.seq += 1
        rid = f"{kind}-{self.seq}"
        await self.ws.send(json.dumps({
            "t": kind, "request_id": rid, "session_epoch": self.welcome["session_epoch"],
            "request_token": self.welcome["request_token"], "request_seq": self.seq, "lease_id": self.lease,
            "control_gen": (self.state or self.status)["control_gen"], "kind": own, **fields}))
        return rid

    async def press(self, kind: str, /, *, must: bool = True, timeout: float = 10.0, **fields) -> dict:
        rid = await self.request(kind, **fields)
        end = time.monotonic() + timeout
        while rid not in self.replies:
            if time.monotonic() > end:
                raise Stopped(f"no answer to {kind}")
            await asyncio.sleep(0.02)
        r = self.replies[rid]
        self.saw(f"press {kind}", asked=fields, t=r["t"], reason=r.get("reason"), detail=r.get("detail"))
        if must and r["t"] != "ack":
            raise Stopped(f"{kind}: {r.get('reason')} {r.get('detail') or ''}")
        return r

    async def until(self, pred, timeout: float, what: str) -> None:
        end = time.monotonic() + timeout
        while not pred():
            if time.monotonic() > end:
                raise Stopped(f"{what} (waited {timeout:.0f} s)")
            await asyncio.sleep(0.05)

    # --- by hand -------------------------------------------------------------------------------------------------
    async def hands(self) -> None:
        """The stick at 25 Hz while armed, let go or not, as the page sends it: a stream that stops for 1 s disarms."""
        while True:
            if self.lease is not None and (self.state or {}).get("armed"):
                await self.send_stick(*self.held)
            await asyncio.sleep(0.04)

    async def stick(self, speed: float, curvature: float) -> None:
        self.held = (speed, curvature)

    async def send_stick(self, speed: float, curvature: float) -> None:
        if self.tick is None:
            return
        self.tseq += 1
        await self.ws.send(json.dumps({
            "t": "teleop", "session_epoch": self.welcome["session_epoch"], "lease_id": self.lease,
            "control_gen": self.state["control_gen"], "arm_gen": self.state.get("arm_gen", 0), "seq": self.tseq,
            "echo": {"state_seq": self.tick["state_seq"], "token": self.tick["token"]}, "mode": "direct",
            "deadman": speed != 0.0, "speed_ratio": speed, "curvature_ratio": curvature, "lift_dir": 0}))

    async def arm(self) -> None:
        await self.press("mode_request", to="TELEOP", must=False)
        end, last = time.monotonic() + 120.0, None
        while not (self.state or {}).get("armed"):
            if time.monotonic() > end:
                raise Stopped(f"not armed: {last} {(self.state or {}).get('why')}")
            last = await self.press("arm", must=False)
            await asyncio.sleep(1.0)

    async def drive_to(self, x_goal: float, name: str) -> None:
        """Along the reference line to ``x_goal``, as a person walking beside the truck: slower near the tape, the
        steering against what they see."""
        end, stuck = time.monotonic() + 90.0, None
        while True:
            _t, x, y, yaw, v, _lift, _steer = self.truth()
            left = x_goal - x
            if abs(left) < 0.012 or time.monotonic() > end:
                break
            way = 1.0 if left > 0 else -1.0
            # yaw toward the line in the way it goes: backwards the same wheel angle turns it the other way
            bend = max(-0.6, min(0.6, -1.5 * y - way * 2.0 * math.remainder(yaw, 2 * math.pi)))
            await self.stick(way * max(0.2, min(1.0, abs(left) / 0.4)), bend)
            if stuck is None or abs(x - stuck[0]) > 0.02:
                stuck = (x, time.monotonic())
            elif time.monotonic() - stuck[1] > 20.0:
                raise Stopped(f"the truck does not move on the way to {name}: {(self.state or {}).get('why')} "
                              f"{(self.state or {}).get('permit')}")
            await asyncio.sleep(0.04)
        for _ in range(25):  # the stick let go, until it stands
            await self.stick(0.0, 0.0)
            await asyncio.sleep(0.04)
        _t, x, y, yaw, *_ = self.truth()
        self.saw(f"stands at {name}", x=round(x, 4), y=round(y, 4), yaw_deg=round(math.degrees(yaw), 2))
        if time.monotonic() > end:
            raise Stopped(f"{name} not reached")


@contextlib.asynccontextmanager
async def console(port: int, out: Path, log: dict):
    origin = f"http://127.0.0.1:{port}"
    async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
        p = Person(ws, out, log)
        reader, hands = asyncio.create_task(p.read()), asyncio.create_task(p.hands())
        await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": CLIENT}))
        try:
            await p.until(lambda: p.welcome is not None and (p.state or p.status) is not None, 60, "no console state")
            yield p
        finally:
            log["last_state"] = p.state if p.status is None else p.status
            log["final"] = p.final
            hands.cancel()
            reader.cancel()


async def survey(port: int, out: Path, log: dict) -> None:
    async with console(port, out, log) as p:
        sv = lambda: (p.state or {}).get("survey") or {}  # noqa: E731
        await p.until(lambda: bool(sv()), 30, "no survey card")
        await p.until(lambda: int(sv().get("scans") or 0) > 20 or sv().get("state") == "ready", 30, "no scans")
        await asyncio.sleep(10.0)  # the second terminal's explorer is attached before [조사 시작] (4b, 4-1)
        await p.press("lease_request")
        await asyncio.sleep(2.0)
        await p.press("survey_start")
        await asyncio.sleep(5.0)  # the card's [출발]
        await p.arm()
        for name, x in MARKS:
            await p.drive_to(x, name)
            await asyncio.sleep(1.5)
            if os.environ.get("MOCK_NO_MARKS", "0") == "0":
                await p.press("survey_mark", mark=name)
            await asyncio.sleep(2.5)
        log["survey_before_explore"] = sv()
        await p.press("lease_release", handoff="explore")
        p.lease = None
        done, end = out / "explorer.exit", time.monotonic() + 1500.0
        while not done.exists():  # the second terminal
            if time.monotonic() > end:
                raise Stopped("the explorer did not end in 1500 s")
            await asyncio.sleep(0.5)
        _t, x, y, yaw, *_ = p.truth()
        p.saw("the explorer ended", exit=done.read_text().strip(), x=round(x, 4), y=round(y, 4),
              yaw_deg=round(math.degrees(yaw), 2))
        await asyncio.sleep(2.0)
        await p.press("lease_request")
        if math.hypot(x, y) > 0.05 or abs(math.remainder(yaw, 2 * math.pi)) > math.radians(3):
            await p.arm()  # 4b, 4-4: not on the T -- forward along the line and back onto it, by hand
            await p.drive_to(2.0, "the line")
            await p.drive_to(0.0, "T")
        await asyncio.sleep(3.0)  # standing at T
        await p.press("survey_end")
        await p.until(lambda: sv().get("state") == "ended" and sv().get("record") is not None, 30,
                      f"the record did not complete: {sv()}")
        p.saw("the survey card", **sv())
        log["survey_folder"] = sv().get("folder")
        (out / "survey_folder").write_text(str(sv().get("folder")))
        if (sv().get("record") or {}).get("complete") is not True:
            raise Stopped(f"the survey record is not complete: {sv().get('record')}")


async def mode(port: int, out: Path, log: dict, to: str) -> None:
    """The hub's mode button; pressed again when the mode did not start (up to 4 times, each kept): on this shared host
    the model-peer check refuses while any new process of this user cannot be read (an ssh login)."""
    for n in range(1, 5):
        log["presses"], seen = n, len((out.parent / "log" / "hub.log").read_text())
        if to != "off":
            await quiet_host(log)
        try:
            return await mode_once(port, out, log, to)
        except Stopped as exc:
            log.setdefault("refused_starts", []).append(str(exc)[:600])
            if n == 4 or (log.get("reply") or {}).get("why") not in ("start", "switching") \
                    or "peer_scan_incomplete" not in (out.parent / "log" / "hub.log").read_text()[seen:]:
                raise  # a refusal of the mode itself: the day's finding, not pressed away
        await asyncio.sleep(8.0)


async def quiet_host(log: dict) -> None:
    """Wait (5 min at most) until the same check the mode will make finds every process readable: the rule is kept, only
    the press waits for it."""
    logins.install()
    bench, t0 = json.loads(Path(os.environ["MOCK_DAY_BENCH"]).read_text()), time.monotonic()
    while True:
        unread = []
        why = model_peer_refusal(bench["pts"], bench, detail=unread)
        if why != "peer_scan_incomplete" or time.monotonic() - t0 >= 300.0:
            break
        await asyncio.sleep(2.0)
    log.setdefault("waited_for_host_s", []).append(round(time.monotonic() - t0, 1))
    if why == "peer_scan_incomplete":  # no press can help: the day ends here and says which process it is
        raise Stopped(f"the host has a process the model-peer check cannot read: {unread[-3:]}")


async def mode_once(port: int, out: Path, log: dict, to: str) -> None:
    origin = f"http://127.0.0.1:{port}"
    async with connect(f"ws://127.0.0.1:{port}/hub/api", origin=origin, max_size=None) as ws:
        st = json.loads(await ws.recv())
        await ws.send(json.dumps({"t": "mode", "to": to, "epoch": st["epoch"], "client_id": CLIENT, "request_id": "m1"}))
        end = time.monotonic() + 200.0
        while time.monotonic() < end:
            m = json.loads(await asyncio.wait_for(ws.recv(), 200.0))
            if m.get("t") == "hub_status":
                log["hub"] = m
            elif m.get("t") == "hub_reply":
                log["reply"] = m
                break
        with contextlib.suppress(asyncio.TimeoutError):  # the mode left behind: its stop, told apart from an older one
            while st.get("mode") not in (None, "off") and log["reply"].get("ok"):
                if ((log.get("hub") or {}).get("last_stop") or {}).get("mode") == st["mode"]:
                    break
                m = json.loads(await asyncio.wait_for(ws.recv(), 5.0))
                if m.get("t") == "hub_status":
                    log["hub"] = m
        print("mode", to, json.dumps(log.get("reply")), json.dumps((log.get("hub") or {}).get("last_stop"))[:600], flush=True)
        stop = (log.get("hub") or {}).get("last_stop")
        log["left"] = {"mode": st.get("mode"), "stop": stop}
        if stop is not None and stop.get("mode") == st.get("mode") and (stop.get("killed") or not stop.get("confirmed")):
            log["stop_not_confirmed"] = stop  # the hub goes on; the judgement does not
        if not (log.get("reply") or {}).get("ok"):
            raise Stopped(f"the switch to {to}: {(log.get('reply') or {}).get('why')} {(log.get('hub') or {}).get('failed')}")


async def look(port: int, out: Path, log: dict) -> None:
    """The teleop console after the registration, for 40 s: does the survey map and the live SLAM position come up?"""
    async with console(port, out, log) as p:
        end = time.monotonic() + 40.0
        while time.monotonic() < end:
            s = p.state or {}
            now = {"slam_pose": s.get("slam_pose"), "site_map": s.get("site_map")}
            kept = {"slam": (now["slam_pose"] or {}).get("state"), "map": bool(now["site_map"])}
            if kept != log.get("now"):
                log["now"] = kept
                p.saw("the teleop console shows", **now, truth=p.truth()[1:4])
            await asyncio.sleep(0.5)


async def operate(port: int, out: Path, log: dict) -> None:
    from forklift_core.live.site_pointer import read_pointer

    s10a = yaml.safe_load(Path(read_pointer(os.environ["SLAM_BUNDLE_ROOT"])["s10a"]).read_text())
    pid, did, pose = s10a["pallet"]["id"], s10a["destination"]["id"], s10a["check_pallet_pose"]
    async with console(port, out, log) as p:
        st = lambda: p.status or {}  # noqa: E731
        await p.until(lambda: (st().get("permit") or {}).get("state") == "OFF" and st().get("standing"), 90,
                      "the console did not open")
        await p.press("lease_request")
        if st().get("field_recovery") is not None:  # [현장 복구 #N 완료]: the sheet's line for a record not closed
            log["field_recovery_at_start"] = st()["field_recovery"]
            p.saw("a field recovery is open at the start", id=st()["field_recovery"])
            await p.press("recovery", recovery_id=st()["field_recovery"], action="done")
            await p.until(lambda: st().get("field_recovery") is None, 20, "the field recovery did not close")
        end = time.monotonic() + 60.0  # [시작 위치 확인]
        while (st().get("relocalize") or {}).get("state") != "confirmed":
            gen = st().get("relocalize_generation")
            if gen is not None:
                await p.press("relocalize_confirm", generation=gen, must=False)
            await asyncio.sleep(1.5)
            if time.monotonic() > end:
                raise Stopped(f"the start position was not confirmed: {st().get('relocalize')}")
        p.saw("the start position", relocalize=st().get("relocalize"), pose=st().get("pose"), truth=p.truth()[1:4])
        for check in ("d5_pocket", "imu"):
            await p.press("check_bypass", check=check, on=True)
        reg = await p.press("pallet_register", pallet_id=pid, pose=pose)
        end = time.monotonic() + 60.0  # [시작 확인]: asked again while it is not standing still long enough
        while True:
            await p.until(lambda: isinstance(st().get("still_serial"), int), 30, "no stand")
            r = await p.press("operator_start", must=False, pallet_id=pid, targets_revision=reg["targets_revision"],
                              register_serial=reg["register_serial"], still_serial=st()["still_serial"])
            if r["t"] == "ack":
                break
            if time.monotonic() > end:
                raise Stopped(f"operator_start: {r.get('reason')} {r.get('detail')}")
            await asyncio.sleep(0.5)
        end = time.monotonic() + 60.0  # [보내기]
        while True:
            r = await p.press("mission_submit", must=False, pallet_id=pid, destination_id=did,
                              targets_revision=r.get("targets_revision", reg["targets_revision"]))
            if r["t"] == "ack":
                break
            if time.monotonic() > end:
                raise Stopped(f"mission_submit: {r.get('reason')} {r.get('detail')}")
            await asyncio.sleep(1.0)
        until = os.environ.get("MOCK_UNTIL")  # a mission phase: the person ends the run there
        answered, last, end = set(), None, time.monotonic() + 1700.0
        while p.final is None:
            s = st()
            now = ((s.get("mission") or {}).get("phase"), (s.get("mission") or {}).get("status"), s.get("mode"),
                   (s.get("permit") or {}).get("state"))
            if now != last:
                last = now
                p.saw("phase", phase=now[0], status=now[1], mode=now[2], permit=now[3], truth=p.truth()[1:6],
                      why=s.get("permit"))
            if until and now[0] == until:  # MOCK_UNTIL: the part asked for is done
                raise Stopped(f"asked to end at {until}")
            op = s.get("operator_request")
            if op is not None and op["serial"] not in answered:
                p.saw("the truck asks", kind=op["kind"], truth=p.truth()[1:6])
                await asyncio.sleep(1.0)  # the person looks
                r = await p.press("operator_answer", must=False, kind=op["kind"], serial=op["serial"], verdict=p.looks(op))
                if r["t"] == "ack" or r.get("reason") in ("stale_operator_request", "no_operator_request"):
                    answered.add(op["serial"])
            if now[1] in ("cancelled", "failed") or (now[1] == "idle" and now[3] == "LATCHED"):
                raise Stopped(f"the mission ended before its end: {now} {s.get('permit')} {s.get('mission')}")
            if time.monotonic() > end:
                raise Stopped(f"no end in 1700 s: {now}")
            try:
                await asyncio.wait_for(asyncio.shield(p.ws.wait_closed()), 0.1)
                break  # the run closed its console
            except asyncio.TimeoutError:
                pass
        await asyncio.sleep(0.5)
        p.saw("the final verdict", final=p.final)
        if p.final is None:
            raise Stopped(f"the console closed without a final verdict; last {last}")
        if p.final.get("exit") != 0:
            raise Stopped(f"the run's final verdict: exit {p.final.get('exit')} {p.final.get('verdict')} {p.final.get('reason')}")


def main() -> int:
    phase, port, out = sys.argv[1], int(sys.argv[2]), Path(sys.argv[3])
    log: dict = {"phase": phase, "events": []}
    name = phase if phase != "mode" else f"mode_{sys.argv[4]}_{int(time.monotonic())}"
    code = 0
    try:
        asyncio.run({"survey": survey, "operate": operate, "mode": mode, "look": look}[phase](port, out, log, *sys.argv[4:]))
    except Exception as exc:  # noqa: BLE001 -- where the day stopped is the result
        log["stopped"] = f"{type(exc).__name__}: {exc}"
        print("STOPPED", log["stopped"][:1500], flush=True)
        code = 1
    (out / f"person_{name}.json").write_text(json.dumps(log, ensure_ascii=False, indent=1, default=str))
    return code


if __name__ == "__main__":
    sys.exit(main())
