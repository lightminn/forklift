#!/usr/bin/env python3
"""Truck day 2026-12-21: the standing steering test (order sheet 4, field sheet A) and one timed lift press (8a-2),
driven through the teleop console as an ordinary client (hello, lease, TELEOP, ARM, teleop messages). The wheel speed
ratio is always 0. The board is never opened here and no protection is bypassed.

  steer_lift_run.py --dry-run                 read the state only: no lease, no arm
  steer_lift_run.py steer a1|a2|a3            one set, then end
  steer_lift_run.py lift up|down 1|2|3        one press, then end

The control generation is a fixed chain: every request and teleop message carries the generation this script's own
last request left. A STOP by anyone else moves it, so whatever is sent afterwards is refused by the vehicle
(stale_control), and the script ends at the next state without asking for a rearm."""
import argparse
import asyncio
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

from websockets.asyncio.client import connect

ME = "hwday-steer-lift"
EXPECTED_FAULTS = {"LIFT_SENSOR_INVALID"}
END_EVENTS = {"steering_stuck", "watch_stop", "loop_slow", "clock_rate", "mcu_stopping", "arm_failed", "duty_over_cap",
              "device_busy"}
# told beside a stop of the bridge or the board, which the state names: STOPPED is a person's, the others let go of themselves
STOP_EVENTS = END_EVENTS - {"steering_stuck", "duty_over_cap"}
MAX_DEG = 23.0
SEND_S = 0.05
STATE_OLD_S = 0.7
STANDS_S, ARMS_S, READY_S = 8.0, 3.0, 60.0  # waited for: the confirmed stand, the ARM taken, the board's own
# a fault of these a person looks at; the others (a late command, an encoder's gap) are over by themselves or show again
PERSONS_FAULTS = ("OVERCURRENT", "DRIVER_", "ESTOP", "OUT_OF_RANGE", "CYCLE_OVERRUN", "COMMISSION")
FREE_S = 10.0  # the lift not to be pressed yet (the wheels settling, a stop of the bridge's own) is waited for so long
EVENT_FIRST_S = 0.5  # the state that names an event's cause may come this much after it (STATE_OLD_S ends a run without one)
PRESS_LATE_S = 0.25  # how much later than the first lift message the console may show the press begun


class End(Exception):
    """The run ends here; the reason is printed."""


class Passing(End):
    """An end by a trouble that passes by itself -- a late link, an arming that failed, a reading in doubt: nobody has to clear
    anything, and pallet_round.py begins the stage again from where the truck stands."""
    code = 4


class Refused(End):
    """The console said no to a request (``reason``, ``detail``). ``passes``: for a reason that is over with the trouble, not a person's."""

    def __init__(self, kind, r, passes=False):
        super().__init__(f"{kind} 거부: {r.get('reason')} {r.get('detail') or ''}")
        self.reason, self.detail = r.get("reason"), r.get("detail")
        if passes:
            self.code = Passing.code


# refusals of a moment: the board's states late, the truck not seen to stand yet, the lease or the generation of before a pause
MOMENTS = ("no_feedback", "not_stopped", "no_lease", "lease_reserved", "goto_handoff", "goto_not_ready", "stale_", "busy")


def say(text, big=False):
    now = time.time()
    clock = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"
    line = f"[{clock}] {text}"
    try:
        print(f"\n{'=' * 64}\n   {line}\n{'=' * 64}" if big else line, flush=True)
    except (OSError, ValueError):
        pass  # the terminal went away: the release below must still run


class Client:
    def __init__(self, ws, log):
        self.ws, self.log = ws, log
        self.welcome = self.state = self.tick = None
        self.state_at = 0.0
        self.lease = self.gen = self.arm_gen = None
        self.replies, self.events = {}, []
        self.rseq = self.seq = 0
        self.closed = False
        self.watching = False  # armed and ours: any change of mode, generation, lease or faults ends the run
        self.steer = True
        self.base_faults = set()
        self.hold = 0.0  # the curvature ratio of the steering as it is: every message with nothing held carries it
        self.hold_of = lambda q: 0.0
        self.first_gen = None  # the very first state's: a STOP after it is never cleared here, --rearm or not
        self.press = None  # a lift press's (begin ns, end ns, seconds)
        self.cut = None  # why it ended before its time

    def put(self, kind, **f):
        self.log.write(json.dumps({"wall_ms": int(time.time() * 1000), "mono_ns": time.monotonic_ns(), "e": kind, **f},
                                  ensure_ascii=False) + "\n")

    async def read(self):
        try:
            async for raw in self.ws:
                if isinstance(raw, bytes):
                    continue
                m = json.loads(raw)
                t = m.get("t")
                if t == "welcome":
                    self.welcome = m
                elif t == "tick":
                    self.tick = m
                    if self.lease is not None:
                        await self.send({"t": "echo", "session_epoch": self.epoch, "lease_id": self.lease,
                                         "echo": self.echo()})
                elif t == "state":
                    self.state, self.state_at = m, time.monotonic()
                    if self.first_gen is None:
                        self.first_gen = m["control_gen"]
                    self.put("state", **{k: m.get(k) for k in ("mode", "armed", "control_gen", "arm_gen", "steering_rad",
                                                                "applied", "why", "stop_latch", "last_teleop_reject")},
                             lift=(m.get("parts") or {}).get("lift_jog"), battery=m.get("battery"))
                elif t in ("ack", "reject"):
                    self.replies[m.get("request_id")] = m
                    self.put("reply", msg=m)
                elif t == "event":
                    self.events.append({**m, "at": time.monotonic()})
                    self.put("event", msg=m)
        except Exception as exc:  # noqa: BLE001 -- any end of the connection ends the run
            self.put("read_end", why=f"{type(exc).__name__}: {exc}")
        finally:
            self.closed = True

    @property
    def epoch(self):
        return self.welcome["session_epoch"]

    def echo(self):
        return {"state_seq": self.tick["state_seq"], "token": self.tick["token"]}

    async def send(self, msg):
        await self.ws.send(json.dumps(msg))

    async def request(self, kind, wait_s=3.0, **fields):
        self.rseq += 1
        rid = f"{ME}-{os.getpid()}-{kind}-{self.rseq}"
        msg = {"t": kind, "request_id": rid, "session_epoch": self.epoch}
        if kind != "stop":
            msg.update(request_token=self.welcome["request_token"], request_seq=self.rseq)
            if self.lease is not None:
                msg["lease_id"] = self.lease
            if self.gen is not None:
                msg["control_gen"] = self.gen
        msg.update(fields)
        self.put("request", msg=msg)
        await self.send(msg)
        end = time.monotonic() + wait_s
        while rid not in self.replies:
            if self.closed or time.monotonic() > end:
                raise End(f"{kind} 에 답이 없음") if kind == "stop" else self.trouble(f"{kind} 에 답이 없음")
            await asyncio.sleep(0.01)
        r = self.replies[rid]
        if r["t"] == "ack" and isinstance(r.get("control_gen"), int):
            self.gen = r["control_gen"]
        return r

    async def must(self, kind, **fields):
        r = await self.request(kind, **fields)
        if r["t"] != "ack":
            raise Refused(kind, r, str(r.get("reason")).startswith(MOMENTS) and isinstance(self.trouble(""), Passing))
        return r

    # ---------------------------------------------------------------------------------------------- the watch
    def faults(self):
        return set((self.state.get("why") or {}).get("faults") or ())

    def check(self):
        if self.closed:
            raise Passing("콘솔 연결이 끊김")
        if time.monotonic() - self.state_at > STATE_OLD_S:
            raise Passing(f"상태가 {STATE_OLD_S:.1f} s 넘게 안 옴")
        if not self.watching:
            return
        s, why = self.state, (self.state.get("why") or {}).get("text") or ""
        holder, new = (s.get("lease") or {}).get("holder"), self.faults() - self.base_faults - EXPECTED_FAULTS
        if any(k in f for f in new for k in PERSONS_FAULTS):
            raise End(f"결함: {', '.join(sorted(new))} · {why}")
        if holder not in (ME, None):
            raise End(f"조종권을 {holder} 가 가져감")
        if s["control_gen"] != self.gen or s["mode"] != "TELEOP":
            # STOPPED stays until a person clears it; the bridge's own letting go (a late link, the lease run out), latched
            # until it stands, does not
            raise (End if s["mode"] == "STOPPED" else Passing)(
                f"멈춤 또는 모드 바뀜: mode {s['mode']}, 제어 세대 {self.gen}→{s['control_gen']} · {why}")
        if not s["armed"] or s["arm_gen"] != self.arm_gen or s.get("stop_latch"):
            raise Passing(f"무장이 풀림: {s.get('stop_latch') or ''} {why}")
        if holder is None:
            raise Passing("조종권이 만료됨")
        if new:
            raise Passing(f"결함: {', '.join(sorted(new))} · {why}")
        bad = [e for e in self.events if e.get("kind") in END_EVENTS]
        told = " · ".join(dict.fromkeys(f"{e['kind']} {e.get('reason')}" for e in bad))
        if any(e["kind"] not in STOP_EVENTS for e in bad):
            raise End(f"차가 알린 사건: {told}")
        # the state says what it stopped for, and may come after the event: a person's ends the run above, a late command
        # is begun again from
        if bad and time.monotonic() - bad[0]["at"] > EVENT_FIRST_S:
            raise Passing(f"차가 스스로 멈춤: {told}")
        if self.steer and ((s.get("parts") or {}).get("steering", "ok") != "ok" or not s.get("steering_rad")):
            raise Passing("조향 각도를 읽지 못함")

    def angle(self):
        """The measured steering (rad), or None where the board tells none."""
        v = (self.state or {}).get("steering_rad")
        return None if not v or v[0] is None else float(v[0])

    def q(self):
        """``angle``, which a run goes on: gone since the last ``check``, what took it away ends the run."""
        q = self.angle()
        if q is None and self.watching and self.steer:
            self.check()
        return q

    async def teleop(self, curvature_ratio, *, live, lift=0):
        self.seq += 1
        await self.send({"t": "teleop", "session_epoch": self.epoch, "lease_id": self.lease, "control_gen": self.gen,
                         "arm_gen": self.arm_gen, "seq": self.seq, "echo": self.echo(), "mode": "direct",
                         "deadman": bool(live), "speed_ratio": 0.0, "curvature_ratio": float(curvature_ratio),
                         "lift_dir": int(lift), "drive_input_released": True, "lift_input_released": lift == 0})

    async def neutral(self, seconds):
        """Nothing held: the steering stays where it is, the lift is off."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check()
            await self.teleop(self.hold, live=False)
            await asyncio.sleep(SEND_S)

    # ---------------------------------------------------------------------------------------------- arm, stop
    async def before_arm(self):
        """For another script: the last requests before the ARM."""

    async def stands(self):
        """PAUSED -> TELEOP, which the console takes only once it has seen the truck stand."""
        end = time.monotonic() + STANDS_S
        while True:  # TELEOP waits for the confirmed stand
            r = await self.request("mode_request", to="TELEOP")
            if r["t"] == "ack":
                break
            if not str(r.get("reason")).startswith(("not_stopped", "no_feedback")) or time.monotonic() > end:
                raise self.trouble(f"TELEOP 거부: {r.get('reason')} {r.get('detail') or ''}")
            await asyncio.sleep(0.3)

    def trouble(self, why):
        """What a request that failed ends with: a person's where the bridge is STOPPED or somebody else has the lease meanwhile."""
        s = self.state or {}
        return (End if s.get("mode") == "STOPPED" or (s.get("lease") or {}).get("holder") not in (ME, None) else Passing)(why)

    async def arm(self):
        """PAUSED -> TELEOP -> armed and the board ready, on this script's own generation chain."""
        self.watching = False
        await self.stands()
        self.hold = self.hold_of(self.q())  # else the console's own curvature runs to 0 while nothing is held
        await self.before_arm()
        r = await self.request("arm")
        if r["t"] != "ack":
            raise self.trouble(f"arm 거부: {r.get('reason')} {r.get('detail') or ''}")
        self.arm_gen, self.seq, asked = r["arm_gen"], 0, time.monotonic()
        while not (self.state["armed"] and self.state["arm_gen"] == self.arm_gen):
            self.check()
            if time.monotonic() - asked > ARMS_S:
                raise self.trouble(f"무장 안 됨: {(self.state.get('why') or {}).get('text')}")
            await asyncio.sleep(0.02)
        self.base_faults, self.events, self.watching = self.faults(), [], True
        told, quiet = None, None
        while quiet is None or time.monotonic() - quiet < 1.0:  # the board's own ARM: told by the bridge, else 1 s without a wait line
            self.check()
            if self.state.get("board_ready") == self.arm_gen and not os.environ.get("HWDAY_AS_BEFORE"):
                break
            await self.teleop(self.hold, live=False)
            text = (self.state.get("why") or {}).get("text") or ""
            waiting = "무장 대기" in text
            quiet = None if waiting else (quiet or time.monotonic())
            if waiting and text != told:
                told = text
                say(text)
            if time.monotonic() - asked > READY_S:
                raise self.trouble(f"{READY_S:.0f} s 안에 무장이 끝나지 않음: {text}")
            await asyncio.sleep(SEND_S)
        say(f"무장됨 (이미 있던 결함: {', '.join(sorted(self.base_faults)) or '없음'})")


class Steer:
    def __init__(self, c, smap, limit):
        self.c, self.map, self.limit = c, smap, float(limit)
        self.cmd = None

    def of_measured(self, q):
        k = None if q is None else self.map.curvature(q)
        return 0.0 if k is None else max(-1.0, min(1.0, k / self.limit))

    def ratio(self, deg):
        deg = max(-MAX_DEG, min(MAX_DEG, deg))
        return max(-1.0, min(1.0, self.map.curvature(math.radians(deg)) / self.limit))

    async def go(self, target, seconds, label, *, big=False, hold_s=0.0):
        c = self.c
        start = self.cmd if self.cmd is not None else math.degrees(c.q())
        c.put("segment", label=label, start_deg=start, target_deg=target, seconds=seconds, q_rad=c.q())
        say(f"{label}  (측정 {math.degrees(c.q()):+.1f}°)", big=big)
        t0, off = time.monotonic(), None
        while True:
            c.check()
            el = time.monotonic() - t0
            if el >= seconds + hold_s:
                break
            self.cmd = start + (target - start) * min(1.0, el / seconds)
            c.hold = self.ratio(self.cmd)
            await c.teleop(c.hold, live=True)
            q = math.degrees(c.q())
            if abs(q) > MAX_DEG + 7.0:
                raise End(f"조향이 {q:+.1f}° 로 범위를 넘음")
            off = (off or time.monotonic()) if abs(self.cmd - q) > 12.0 else None
            if off is not None and time.monotonic() - off > 1.5:
                raise End(f"조향이 명령을 못 따라감: 명령 {self.cmd:+.1f}° 측정 {q:+.1f}°")
            await asyncio.sleep(SEND_S)
        self.cmd = float(target)
        c.put("segment_end", label=label, q_rad=c.q())
        say(f"  도착: 명령 {target:+.0f}° 측정 {math.degrees(c.q()):+.1f}°")


async def countdown(c):
    c.hold = c.hold_of(c.q())  # the steering as it stands now, armed
    for n in (3, 2, 1):
        say(f"{n} ...")
        await c.neutral(1.0)


async def run_steer(c, st, which):
    await st.go(0.0, 2.5, "가운데로", hold_s=1.0)
    if which == "a1":
        for i in range(1, 4):
            for name, d in (("왼쪽", MAX_DEG), ("오른쪽", -MAX_DEG)):
                await st.go(d, 2.5, f"A1 {name} {i}/3 시작 → {d:+.0f}°", big=True, hold_s=1.0)
                await st.go(0.0, 2.5, f"A1 {name} {i}/3 가운데로", big=True, hold_s=1.0)
    elif which == "a2":
        leg = MAX_DEG / 3.0  # 3 deg/s
        for i in range(1, 4):
            for name, d in (("→ 왼쪽", MAX_DEG), ("왼쪽에서 방향 바꿈 → 가운데", 0.0), ("→ 오른쪽", -MAX_DEG),
                            ("오른쪽에서 방향 바꿈 → 가운데", 0.0)):
                await st.go(d, leg, f"A2 {i}/3  {name}", big=True, hold_s=2.0)
    else:
        for i in range(1, 4):
            for name, d in (("왼쪽", MAX_DEG), ("오른쪽", -MAX_DEG)):
                await st.go(d, 2.5, f"A3 {name} {i}/3 → {d:+.0f}°", big=True, hold_s=0.7)
                await own_stop(c, f"A3 {name} {i}/3")
                st.cmd = None  # from the measured angle
                await st.go(0.0, 2.5, f"A3 {name} {i}/3 가운데로", hold_s=0.7)


async def own_stop(c, label):
    """This script's own STOP, 2 s, then the ordinary rearm. Only one more generation than before is this STOP's: any
    other STOP makes it more, or makes the rearm's generation stale, and the run ends stopped."""
    c.check()
    before, c.watching = c.gen, False
    q0 = math.degrees(c.q())
    say(f"{label} STOP  (측정 {q0:+.1f}°)", big=True)
    await c.must("stop", source=ME)
    c.gen = before + 1
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        c.check()
        if c.state["control_gen"] > c.gen:
            raise End("다른 곳에서 STOP 을 누름 — 재무장하지 않음")
        await asyncio.sleep(0.02)
    if c.state["mode"] != "STOPPED" or c.state["control_gen"] != c.gen:
        raise End(f"STOP 뒤 상태가 예상과 다름: {c.state['mode']} 세대 {c.state['control_gen']} (예상 {c.gen})")
    q1 = c.q()
    say(f"  2 s 뒤 측정 {'?' if q1 is None else f'{math.degrees(q1):+.1f}°'} (STOP 때 {q0:+.1f}°)")
    c.put("stop_return", label=label, q0_deg=q0, q1_rad=q1)
    r = await c.request("rearm")
    if r["t"] != "ack":
        raise End(f"정지 풀기 거부: {r.get('reason')} {r.get('detail') or ''} — 콘솔에서 이어 주세요")
    await c.arm()


class NotBegun(Passing):
    """A press the console never showed active: the lift did not move, and it may be pressed again after a release."""


async def run_lift(c, st, way, seconds):
    d, key, name = (1, "raise", "올림") if way == "up" else (-1, "lower", "내림")
    view = lambda: (((c.state.get("parts") or {}).get("lift_jog") or {}).get(key) or {})  # noqa: E731
    t0, told = time.monotonic(), None
    while not view().get("available"):
        why = view().get("why")
        if time.monotonic() - t0 > FREE_S:
            raise c.trouble(f"승강 {name} 을 누를 수 없음: {why}")
        if why != told and time.monotonic() - t0 > 1.0:
            told = why
            say(f"  승강을 아직 누를 수 없음({why}) — 풀리면 바로 이어 갑니다")
        await c.neutral(0.1)
    hold = c.hold  # the steering stays where it was at the arming, during the press too
    say(f"승강 {name} {seconds} s 누름 (올림 duty {view().get('duty', '-')})", big=True)
    t0, began, c.cut = time.monotonic(), None, None  # c.cut: what the console showed when the press ended before its time
    try:
        # from the start the console shows, and never longer than that from the first message asking for it
        while time.monotonic() - t0 < seconds + PRESS_LATE_S and (began is None or time.monotonic() - began < seconds):
            c.check()
            if began is None and time.monotonic() - t0 > 1.0:
                raise NotBegun(f"누름이 시작되지 않음: {view().get('why')}")
            await c.teleop(hold, live=True, lift=d)
            if view().get("active"):
                if began is None:
                    began = time.monotonic()
                    c.put("press_begin", way=way)
            elif began is not None:
                c.cut = view().get("why")
                say(f"보드나 콘솔이 먼저 끊음 ({time.monotonic() - began:.2f} s): {c.cut}")
                break
            await asyncio.sleep(0.02)
    finally:
        if not c.closed:
            await c.teleop(hold, live=False)
        c.press = None if began is None else (int(began * 1e9), time.monotonic_ns(), time.monotonic() - began)
    if began is None:
        raise NotBegun(f"누름이 시작되지 않음: {view().get('why')}")
    held = time.monotonic() - began
    c.put("press_end", way=way, held_s=held)
    say(f"놓음: {held:.2f} s 누름", big=True)
    await c.neutral(1.0)


async def release(c):
    """Every way out: nothing held, disarmed, the lease given back. After somebody's STOP the STOPPED mode stays."""
    c.watching = False
    done = []
    for what in ("neutral", "disarm", "paused", "lease_release"):
        try:
            if c.closed or c.lease is None:
                break
            if what == "neutral":
                if c.arm_gen is not None:
                    await c.teleop(c.hold, live=False)
                continue
            if what == "paused":
                if c.state["mode"] == "TELEOP":
                    await c.request("mode_request", to="PAUSED", wait_s=1.0)
                continue
            r = await c.request(what, wait_s=1.5)
            done.append(f"{what} {r['t']}")
        except Exception as exc:  # noqa: BLE001 -- the next step still runs; closing the socket stops the truck anyway
            done.append(f"{what} 실패({exc})")
    c.lease = None
    say("정리: " + (", ".join(done) or "연결이 이미 끊김(차가 스스로 정지·무장 해제)"))


def press_rows(rec, from_ns, to_ns, last=24_000_000):
    """The board's STATE rows of the record's ``last`` bytes (24 MB: about two minutes) between two monotonic times."""
    rows = []
    with open(rec, "rb") as f:
        f.seek(max(0, rec.stat().st_size - last))
        for raw in f:
            if b'"t": "state"' in raw:
                try:
                    m = json.loads(raw)
                except ValueError:
                    continue  # the first, cut line or the one being written
                if from_ns <= m["host_ns"] <= to_ns:
                    rows.append(m)
    return rows


def press_cut(rec, since_ns, way="up"):
    """(what the bridge itself wrote as the reason at the cycle that ended the press made since then, s the board drove
    the lift in it), from the record's last 6 MB (about 30 s). None: the record does not say both -- not every one of
    the board's numbered states (one per 10 ms) from before the press to after its end is there."""
    rows, cycles, d = [], [], 1 if way == "up" else -1
    with open(rec, "rb") as f:
        f.seek(max(0, rec.stat().st_size - 6_000_000))
        for raw in f:
            if b'"t": "state"' in raw or b'"lower_why"' in raw:
                try:
                    m = json.loads(raw)
                except ValueError:
                    continue  # the first, cut line or the one being written
                (rows if m.get("t") == "state" else cycles).append(m)
    rows = [m for m in rows if m["host_ns"] >= since_ns - 100_000_000]
    cycles = [m for m in cycles if m["now_ns"] >= since_ns]
    on = [m["lift"]["mode"] in ("raise", "lower") for m in cycles]  # the motor's way: this truck's goes up on "lower"
    first = next((i for i, m in enumerate(cycles) if on[i] and m["lift"]["dir"] == d), None)
    end = None if first is None else next((i for i in range(first, len(on)) if not on[i]), None)
    # the cycle right after the last that drove it: a row that is missing between them would hold the reason
    if end is None or cycles[end]["now_ns"] - cycles[end - 1]["now_ns"] > (cycles[end]["cycle_gap_ms"] + 5.0) * 1e6 or not rows or rows[0]["host_ns"] > since_ns or rows[-1]["duty_e4"][3] or any(
            m["boot_id"] != o["boot_id"] or (m["state_slot"] - o["state_slot"]) % 65536 != 1
            for o, m in zip(rows, rows[1:], strict=False)):
        return None
    drove = sum((m["mcu_time_us"] - o["mcu_time_us"]) % 2**32 for o, m in zip(rows, rows[1:], strict=False) if o["duty_e4"][3])
    return cycles[end]["lift"]["lower_why"], drove / 1e6


def press_report(a, began_ns, ended_ns, held_s):
    """One line of the press just made, from the console's own record (read only; the board's STATE rows): the duty it
    reached, how long the lift's duty was really on, its current and the lowest battery reading. Printed after the
    release, and added to ``lift_presses.csv`` in the log folder with the press's number."""
    book = Path(a.log_dir) / "lift_presses.csv"
    old = book.read_text(encoding="utf-8").splitlines() if book.exists() else []
    n = max(len(old), 1)
    rows, on, why = [], [], ""
    try:
        for rec in sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)[:3]:
            rows = press_rows(rec, began_ns - 1_000_000_000, ended_ns + 1_000_000_000)
            on = [m for m in rows if m["duty_e4"][3] != 0]
            if on:
                break
    except (OSError, KeyError, TypeError) as exc:
        why = f" ({type(exc).__name__}: {exc})"
    name = "올림" if a.which == "up" else "내림"
    line = f"누름 {n} · {name} {a.seconds} s 요청 · 콘솔 기준 {held_s:.2f} s"
    cells = [n, time.strftime("%H:%M:%S"), a.which, a.seconds, f"{held_s:.3f}"]
    if on:
        duty = max(abs(m["duty_e4"][3]) for m in on) / 1e4
        real = (on[-1]["mcu_time_us"] - on[0]["mcu_time_us"]) / 1e6
        amps = sorted(abs(m["current_ma"][3]) / 1e3 for m in on)
        bat = [m["battery_adc"] for m in on if m.get("battery_adc")]
        rest = [m["battery_adc"] for m in rows if m.get("battery_adc") and m["host_ns"] < on[0]["host_ns"]]
        raw_to_v = 0.0
        try:
            import yaml
            b = yaml.safe_load((Path(a.repo) / "config/real/battery.yaml").read_text(encoding="utf-8"))
            raw_to_v = b["adc_vref_v"] * b["divider_ratio"] / b["adc_full_scale"]
        except (OSError, ImportError, KeyError, ValueError):
            pass
        low = min(bat) * raw_to_v if bat and raw_to_v else None
        idle = sorted(rest)[len(rest) // 2] * raw_to_v if rest and raw_to_v else None
        line += (f" · 보드 duty 최고 {duty:.2f} · 실제 {real:.2f} s · 전류 중앙 {amps[len(amps) // 2]:.2f} A 최대 {amps[-1]:.2f} A"
                 f" · 배터리 최저 {'?' if low is None else f'{low:.2f} V'} (누르기 전 {'?' if idle is None else f'{idle:.2f} V'}, 배율 미실측)")
        cells += [f"{duty:.4f}", f"{real:.3f}", f"{amps[len(amps) // 2]:.3f}", f"{amps[-1]:.3f}",
                  "" if low is None else f"{low:.3f}", "" if idle is None else f"{idle:.3f}"]
    else:
        line += f" · 보드 기록에서 이 누름을 못 찾음{why}"
        cells += [""] * 6
    with open(book, "a", encoding="utf-8") as f:
        if not old:
            f.write("n,time,way,asked_s,console_s,duty_max,board_s,current_med_a,current_max_a,battery_min_v,"
                    "battery_before_v,height_mm\n")
        f.write(",".join(map(str, cells + [""])) + "\n")
    say(line, big=True)


def summary(c):
    s = c.state
    p = s.get("parts") or {}
    jog = p.get("lift_jog") or {}
    q = c.q()
    say(f"모드 {s['mode']} · 무장 {s['armed']} · 조종권 {(s.get('lease') or {}).get('holder') or '비어 있음'} · 제어 세대 "
        f"{s['control_gen']}")
    say(f"조향 {'읽지 못함' if q is None else f'{math.degrees(q):+.1f}°'} (부품 {p.get('steering')}) · 승강 부품 {p.get('lift')} · "
        f"올림 duty {(jog.get('raise') or {}).get('duty')} · 보드 {(p.get('identity') or {}).get('usb_product')}")
    say(f"멈춤 이유: {(s.get('why') or {}).get('text') or '없음'} · 배터리 {s.get('battery')}")


async def main_async(a, log):
    sys.path.insert(0, str(Path(a.repo) / "src"))
    from forklift_core.plant.real_vehicle import load_real_vehicle
    smap = load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml").steering
    url = f"ws://127.0.0.1:{a.port}/api/v1/control"
    async with connect(url, origin=f"http://127.0.0.1:{a.port}", max_size=None, open_timeout=5, close_timeout=1,
                       proxy=None) as ws:
        c = Client(ws, log)
        reader = asyncio.create_task(c.read())
        await c.send({"t": "hello", "api": "console/1", "client_id": ME if not a.dry_run else ME + "-dry"})
        try:
            end = time.monotonic() + 8.0
            while c.welcome is None or c.state is None or c.tick is None:
                if c.closed or time.monotonic() > end:
                    raise End("콘솔이 상태를 보내지 않음(텔레옵 모드인지 확인)")
                await asyncio.sleep(0.05)
            await asyncio.sleep(1.0)
            summary(c)
            if a.dry_run:
                say("dry-run: 조종권도 무장도 요청하지 않고 끝냅니다")
                return 0
            if c.welcome.get("vehicle_id") != "real-forklift" or c.welcome["capabilities"].get("mission"):
                raise End("텔레옵 콘솔이 아님")
            c.steer = a.mode == "steer"
            holder = (c.state.get("lease") or {}).get("holder")
            if holder is not None:
                raise End(f"조종권을 {holder} 가 쥐고 있음 — 콘솔 화면에서 조종권을 반납한 뒤 다시 실행")
            stopped = c.state["mode"] == "STOPPED"
            if stopped and not a.rearm:
                raise End("STOP 상태 — 콘솔에서 정지를 풀거나 --rearm 을 붙여 다시 실행")
            r = await c.must("lease_request")
            c.lease = r["lease_id"]
            if r.get("control_gen") != c.first_gen:  # a STOP since the state read above: never cleared here
                raise End("조종권을 받는 사이 STOP 이나 모드 변경이 있었음 — 다시 확인하고 실행")
            if stopped:
                await c.must("rearm")
            say("조종권 받음. 무장합니다")
            st = Steer(c, smap, c.state["limits"]["curvature_inv_m"])
            c.hold_of = st.of_measured
            await c.arm()
            await countdown(c)
            if a.mode == "steer":
                await run_steer(c, st, a.which)
            else:
                await run_lift(c, st, a.which, a.seconds)
            say("끝: 이 묶음을 마쳤습니다", big=True)
            return 0
        except End as exc:
            c.put("end", why=str(exc))
            say(f"중단: {exc}", big=True)
            return 1
        finally:
            await release(c)
            reader.cancel()
            if c.press is not None:  # disarmed and the lease given back: only reading and printing from here
                try:
                    press_report(a, *c.press)
                except Exception as exc:  # noqa: BLE001 -- the press itself is done and logged
                    say(f"누름 요약 실패: {type(exc).__name__}: {exc}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", nargs="?", choices=("steer", "lift"))
    ap.add_argument("which", nargs="?", choices=("a1", "a2", "a3", "up", "down"))
    ap.add_argument("seconds", nargs="?", type=int, choices=(1, 2, 3))
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true", help="the console is in STOPPED: clear it first")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(Path.home() / "forklift"))
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")),
                    help="where the console records (read for a press's summary line)")
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_scripts" / "logs"))
    a = ap.parse_args()
    if not a.dry_run:
        ok = (a.mode == "steer" and a.which in ("a1", "a2", "a3") and a.seconds is None) or \
             (a.mode == "lift" and a.which in ("up", "down") and a.seconds is not None)
        if not ok:
            ap.error("steer a1|a2|a3, lift up|down 1|2|3, or --dry-run")
    os.makedirs(a.log_dir, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_{a.mode or 'dry'}_{a.which or 'run'}_{os.getpid()}.jsonl"

    async def go():
        task = asyncio.current_task()
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            asyncio.get_running_loop().add_signal_handler(s, task.cancel)
        with open(path, "x", encoding="utf-8", buffering=1) as log:
            return await main_async(a, log)

    try:
        code = asyncio.run(go())
    except asyncio.CancelledError:
        say("중단: Ctrl+C 또는 종료 신호", big=True)
        code = 130
    except Exception as exc:  # noqa: BLE001
        say(f"중단: {type(exc).__name__}: {exc}", big=True)
        code = 1
    say(f"기록 {path}")
    return code


if __name__ == "__main__":
    sys.exit(main())
