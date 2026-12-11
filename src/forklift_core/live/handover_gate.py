"""The console hub's hand-over gate (docs/plans/2026-12-10-console-hub.md 3).

When the hub switches modes, the closing child's stop is not proof that the truck stands, so every hub-started child
(teleop, bench, operating) holds its motion permissions until its own connection has seen a stand:

- a continuous window of STATEs of one MCU boot, each with the outputs off (``DISARMED``, ``FAULT``, ``ESTOP`` --
  a part fault latches ``FAULT`` and a DISARM does not clear it, while a DEGRADE teleop may arm from it: Codex
  PR-1a r1 P2-1), no more than ``SAMPLE_GAP_S`` apart (MCU time);
- every wheel that can be read still: its count within ``COUNT_TOL`` of the window's first STATE, ``STAND_S`` long;
  a wheel with its own fault bit (stuck / polarity / jump) is left out, the other one is still checked (r1 P1-1);
- with no wheel readable (both wheels' bits, or the shared ``ENCODER_GAP``) the window needs ``NO_WHEEL_STAND_S`` of
  outputs off instead -- the same waiver a DEGRADE teleop already takes for its own unmeasured arming (plan 3,
  PR-1a change to Codex plan round 3).

A link loss, reboot, gap, other mode or wheel motion restarts the window. Once open the gate stays open: what the
child does afterwards is its own normal start sequence.

No automatic start DISARM is sent while the newest fresh STATE says ``ARMED`` or ``STOPPING``: the firmware brakes a
``STOPPING`` to its end and turns it ``DISARMED`` by itself, and the dead child's last DRIVE cannot act past its
expiry; a DISARM sent then could cut that brake short. ``FAULT``/``ESTOP``/``BOOT`` have their outputs off, so the
new child's DISARM (which clears the latch) may go.

The closing child reports its stop verdict to the hub as one JSON line on ``--hub-fd`` (:func:`write_close_verdict`).
"""

from __future__ import annotations

import json
import os

from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.plant.bench_session import seq_reached

STAND_S = 0.5
NO_WHEEL_STAND_S = 3.0
SAMPLE_GAP_S = 0.1
FRESH_S = 0.2  # the newest STATE's receipt age for a start DISARM decision
COUNT_TOL = 2  # quadrature jitter at a stand

_SPEED_BITS = (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R
               | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_STUCK_R
               | FaultFlag.ENCODER_POLARITY_L | FaultFlag.ENCODER_POLARITY_R)
_WHEEL_BITS = (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_POLARITY_L,
               FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_R | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_R)
OUTPUTS_OFF = (Mode.DISARMED, Mode.FAULT, Mode.ESTOP)


def _wheel_faults(st) -> FaultFlag:
    return FaultFlag(int(st.fault_flags) & int(_SPEED_BITS))


def _readable(st) -> tuple[bool, bool]:
    return tuple(not (int(st.fault_flags) & int(b)) for b in _WHEEL_BITS)


def _count_diff(a: int, b: int) -> int:
    d = (int(a) - int(b)) & 0xFFFFFFFF
    return d - (1 << 32) if d >= (1 << 31) else d


class HandoverGate:
    """Feed every received STATE with :meth:`on_state`; ask :meth:`disarm_hold` before an automatic DISARM and
    :meth:`motion_hold` before any ARM (None: allowed, else the reason for the console)."""

    def __init__(self) -> None:
        self.opened = False
        self.evidence: dict | None = None
        self._last = None  # (host_ns, state)
        self._win = None  # dict: first STATE's MCU us, host ns, counts, whether every STATE had both wheels
        self.restarts = 0
        self.last_restart: str | None = None

    def _restart(self, why: str) -> None:
        if self._win is not None:
            self.restarts += 1
            self.last_restart = why
        self._win = None

    def lost(self, why: str = "link_lost") -> None:
        """The link to the board dropped: the window starts again from the next STATE."""
        self._last = None
        self._restart(why)

    def on_state(self, host_ns: int, st) -> None:
        prev, self._last = self._last, (int(host_ns), st)
        if self.opened:
            return
        if prev is not None:
            p = prev[1]
            if p.boot_id != st.boot_id:
                self._restart("reboot")
            elif (st.mcu_time_us - p.mcu_time_us) / 1e6 > SAMPLE_GAP_S:
                self._restart("gap")
        if st.mode not in OUTPUTS_OFF:
            self._restart(f"mode_{Mode(st.mode).name.lower()}")
            return
        faults = _wheel_faults(st)
        ok = _readable(st)
        w = self._win
        if w is not None:
            # a wheel read in this STATE and since the window began must not have moved; one that lost its reading is
            # left out from then on (its count may be held or re-based), the other one keeps being checked (r1 P1-1)
            w["ok"] = (w["ok"][0] and ok[0], w["ok"][1] and ok[1])
            moved = any(w["ok"][i] and abs(_count_diff(c, w["counts"][i])) > COUNT_TOL
                        for i, c in enumerate((st.wheel_count_left, st.wheel_count_right)))
            if moved:
                self._restart("wheels_moved")
                w = None
        if w is None:
            w = self._win = {"mcu_us": int(st.mcu_time_us), "host_ns": int(host_ns),
                             "counts": (int(st.wheel_count_left), int(st.wheel_count_right)), "ok": ok,
                             "faults": FaultFlag(0)}
        w["faults"] |= faults
        w["wheels"] = w["ok"][0] or w["ok"][1]
        span = (st.mcu_time_us - w["mcu_us"]) / 1e6
        if span >= (STAND_S if w["wheels"] else NO_WHEEL_STAND_S):
            self.opened = True
            self.evidence = {"kind": ("wheels_still" if all(w["ok"]) else "one_wheel_still") if w["wheels"]
                             else "outputs_off_only", "stand_s": round(span, 3),
                             "wheels_read": ["left" if w["ok"][0] else None, "right" if w["ok"][1] else None],
                             "boot": int(st.boot_id), "since_host_ns": w["host_ns"], "until_host_ns": int(host_ns),
                             "wheel_faults": [f.name for f in FaultFlag if f & w["faults"]],
                             "restarts": self.restarts}

    def _fresh(self, now_ns: int):
        if self._last is None or (now_ns - self._last[0]) / 1e9 > FRESH_S:
            return None
        return self._last[1]

    def disarm_hold(self, now_ns: int) -> str | None:
        if self.opened:
            return None
        st = self._fresh(now_ns)
        if st is None:
            return "handover:no_state"
        if st.mode in (Mode.ARMED, Mode.STOPPING):
            return f"handover:board_{Mode(st.mode).name.lower()}"
        return None

    def motion_hold(self, now_ns: int) -> str | None:
        if self.opened:
            return None
        if self._last is None:
            return "handover:no_state"
        w = self._win
        if w is None:
            return "handover:waiting_disarmed"
        return "handover:standing" if w["wheels"] else "handover:no_wheel_measurement"

    def view(self, now_ns: int) -> dict:
        w = self._win
        need = STAND_S if (w is None or w["wheels"]) else NO_WHEEL_STAND_S
        span = 0.0 if (w is None or self._last is None) else (self._last[1].mcu_time_us - w["mcu_us"]) / 1e6
        return {"opened": self.opened, "reason": self.motion_hold(now_ns), "stand_s": round(span, 3),
                "need_s": need, "restarts": self.restarts, "last_restart": self.last_restart,
                "wheel_faults": [] if w is None else [f.name for f in FaultFlag if f & w["faults"]],
                "evidence": self.evidence}


def disarm_answered(state, disarm_seq: int | None, fresh: bool) -> str | None:
    """The closing child's own stop evidence: None when the board's newest fresh STATE acknowledged ``disarm_seq``
    (``last_rx_seq`` reached it) and is out of motion (DISARMED, FAULT, ESTOP), else why not. STOPPING is not yet
    a stop: the brake is still running."""
    if disarm_seq is None:
        return "no_disarm"
    if state is None:
        return "no_state"
    if not fresh:
        return "stale"
    if not seq_reached(int(state.last_rx_seq), int(disarm_seq)):
        return "not_acknowledged"
    if state.mode not in (Mode.DISARMED, Mode.FAULT, Mode.ESTOP):
        return f"board_{Mode(state.mode).name.lower()}"
    return None


def write_close_verdict(fd: int | None, *, mode: str, stop: str, reason: str | None, detail: dict | None = None) -> None:
    """The closing child's stop verdict for the hub: one JSON line on ``fd`` (``stop``: confirmed | unconfirmed).
    No fd: nothing. A write error is swallowed -- the child's own close must go on."""
    if fd is None:
        return
    # bounded like hub_end: the hub reads after the child ended (Codex PR-3 r3 P2-2)
    row = {"t": "hub_close", "mode": mode, "stop": stop, "reason": None if reason is None else str(reason)[:300]}
    if detail is not None:
        row["detail"] = detail if len(json.dumps(detail, default=str)) <= 1000 else {"truncated": True}
    try:
        os.write(int(fd), (json.dumps(row, separators=(",", ":")) + "\n").encode())
    except OSError:
        pass


def read_close_verdict(text: str) -> dict | None:
    """The hub's reading of the child's ``--hub-fd`` output: the last ``hub_close`` line, or None."""
    found = None
    for line in (text or "").splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict) and row.get("t") == "hub_close":
            found = row
    return found


END_ITEMS_MAX, END_ITEM_MAX, END_LINE_BYTES = 24, 200, 3500  # a hub_end line stays under one page (PIPE_BUF 4096)


def write_end_reason(fd: int | None, *, mode: str, why: list[str]) -> None:
    """Why a child ended, for the hub's top row (console hub PR-3): one ``hub_end`` JSON line on ``fd`` -- the
    operating run's refusal list in its own words, or its end reason. No fd or nothing to say: nothing. A write error
    is swallowed (the child's own end goes on)."""
    if fd is None or not why:
        return
    # bounded far below a pipe's buffer: the hub reads it after the child ends (Codex PR-3 r1 P2-4)
    items = [str(w)[:END_ITEM_MAX] for w in why[:END_ITEMS_MAX]]
    if len(why) > END_ITEMS_MAX:
        items.append(f"+{len(why) - END_ITEMS_MAX} more")
    def line(rows):
        return (json.dumps({"t": "hub_end", "mode": mode, "why": rows}, separators=(",", ":"), ensure_ascii=False)
                + "\n").encode()

    # bytes, not characters (Korean is three each; Codex PR-3 r2 P2-4): the last reasons go until the line fits
    total = len(why)
    while len(line(items)) > END_LINE_BYTES and len(items) > 1:
        items = items[:-2] if items[-1].startswith("+") else items[:-1]
        items.append(f"+{total - len(items)} more")
    data = line(items)
    if len(data) > END_LINE_BYTES:
        data = line([items[0].encode()[:END_LINE_BYTES // 2].decode(errors="ignore")])
    try:
        os.write(int(fd), data)
    except OSError:
        pass


def read_end_reason(text: str) -> list[str] | None:
    """The last ``hub_end`` line's reasons, or None."""
    found = None
    for line in (text or "").splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict) and row.get("t") == "hub_end" and isinstance(row.get("why"), list):
            found = [str(w) for w in row["why"]]
    return found


__all__ = ["COUNT_TOL", "FRESH_S", "HandoverGate", "disarm_answered", "NO_WHEEL_STAND_S", "SAMPLE_GAP_S", "STAND_S",
           "read_close_verdict", "read_end_reason", "write_close_verdict", "write_end_reason"]
