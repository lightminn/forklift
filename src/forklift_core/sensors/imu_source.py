"""The real D435i accelerometer as the IMU watch's source (docs/design/2026-11-25-real-sources-pr7.md 5, 7b;
config/real/imu.yaml).

The SDK's callback (``on_sample``, the signature of ``tools/imu_record.RealSenseSource.start``) only stamps the host
monotonic time and queues the sample: depth work or a slow loop never holds the callback up. The loop thread reads
``samples(upto_ns, limit)`` -- ``(gen, lo, hi, accel)`` in receipt order, at most ``limit``, only those received up to
``upto_ns`` -- and ``generation()``, the 5b source contract with the producer generation and the acquisition
interval added (design 5):

- the interval is ``[receipt - delay_bound, receipt]``: the sample cannot be received before it was taken, and the
  bound is the measured transport delay. A clock fit's residual is no interval (design 3.1), so the device time is
  used for continuity only. Until the bound is measured the source is diagnostic: ``operating=True`` is refused and
  the observe run records intervals under the provisional bound;
- a new generation on no accel sample for ``receive_gap_s`` (decided from one receipt history on the callback's
  side, seen by ``generation()`` with no sample as a restart must be) -- the same device clock goes on. A receive
  gap, an overflow hole and a loss stay in the queue where they happened, so the samples before them keep the old
  generation, and ``generation()`` counts every boundary already queued. After a receive gap only samples with
  ``lo`` not before it count (design 3.1). A wrap of the 32-bit device time is a forward step;
- a new device clock -- ``lost()`` (the device gone), the device time going back more than ``restart_back_us`` (a
  restart), its source changing: a new generation, and the source stops (``stopped``; nothing is given from then on,
  the rest recorded). 7b never reopens the device;
- a queue overflow (the loop stood for ``queue_max`` samples): a new generation at the hole, the reading goes on;
- a sample received late: its delay (receipt minus device time) over the clock's least one by more than the bound + 1
  ms + 100 ppm of their device time apart. It alone is dropped (``bound_broken``) and the reading goes on: this program
  held up for 0.1 s receives a few of them (truck 2026-12-28, three starts of three). Late ones and nothing else for
  ``LATE_LASTS_S``: the clocks are apart (``bound_broken``, a new generation), nothing is given until a sample is in
  time again. A sample earlier than one given before by more than that says the one given was late: a new generation
  from here on;
- dropped and counted: gyro samples (the watch reads accel), a receipt not after the last one taken
  (``not_newer``), samples with no device time, the same device time again (``dup``), a small step back
  (``late``), a sample that may predate the latest boundary (``before_boundary``). The device time is the frame
  metadata's (a 32-bit counter), else ``get_timestamp()`` in the device clock domain at its full value (the
  Jetson's RSUSB build of 2026-11-17 gave no metadata);
- a read takes at most ``limit`` queue items (samples whatever their verdict, and boundaries), and
  ``last_read_capped`` says more were due (the loop treats it as its own capped read).

With ``record=True`` every accel sample taken off the queue becomes a row (``drain_rows``): its raw fields, its
verdict, generation and interval; a generation change is an ``imu_gen`` row. Feeding a record's raw fields to a new
source gives the same rows (``replay``) -- the 7r replay reads these.
"""

from __future__ import annotations

import math
import re
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import yaml

__all__ = ["IMU_YAML", "ImuSource", "ImuSourceConfig", "ImuSourceLost", "ImuTimingApproval", "fits_watch",
           "imu_timing_approval", "load_imu_source_config", "replay"]

IMU_YAML = Path(__file__).resolve().parents[3] / "config" / "real" / "imu.yaml"
WRAP_US = 1 << 32
MISMATCH_SLACK_NS = 1_000_000  # the delay spread allowed between two samples: the bound + 1 ms + DRIFT x their
DRIFT = 1e-4  # device time apart (100 ppm of device clock drift against the host's)
MARKS_PER_CALL = 64  # boundaries applied by one generation() call
DIAG_BIN_NS = 100_000  # the delay spread's histogram bin (0.1 ms): p99 is read from it in bounded memory
LATE_LASTS_S = 0.5  # late samples only, for so long by their receipts: no hold-up of this program, the clocks are apart
LOCK_POLL_S = 0.002  # a read waiting on the queue lock looks at the owner's loss probe this often (5b-2b r2 P2)


@dataclass(frozen=True)
class ImuSourceConfig:
    accel_hz: int
    gyro_hz: int
    delay_bound_s: float | None  # None: not measured -> diagnostic only
    measured: bool
    provisional_delay_bound_s: float
    restart_back_us: int
    receive_gap_s: float
    queue_max: int


def _pos(v, name, *, allow_none=False):
    if v is None and allow_none:
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"imu source config: {name}") from None
    if isinstance(v, bool) or not math.isfinite(f) or f <= 0:
        raise ValueError(f"imu source config: {name}")
    return f


def _int(v, name):
    if isinstance(v, bool) or not isinstance(v, int) or v <= 0:
        raise ValueError(f"imu source config: {name}")
    return v


def load_imu_source_config(path: str | Path = IMU_YAML) -> ImuSourceConfig:
    return imu_source_config_from(yaml.safe_load(Path(path).read_text(encoding="utf-8")))


def imu_source_config_from(raw) -> ImuSourceConfig:
    """The parsed ``imu.yaml`` (a caller that hashed the bytes it parsed: the judged bytes are the used bytes)."""
    if not isinstance(raw, dict) or raw.get("schema") != "imu_source/1":
        raise ValueError("imu source config: schema")
    s, t, g = raw["stream"], raw["timing"], raw["generation"]
    cfg = ImuSourceConfig(
        accel_hz=_int(s["accel_hz"], "stream.accel_hz"), gyro_hz=_int(s["gyro_hz"], "stream.gyro_hz"),
        delay_bound_s=_pos(t.get("delay_bound_s"), "timing.delay_bound_s", allow_none=True),
        measured=t.get("measured") is True,
        provisional_delay_bound_s=_pos(t["provisional_delay_bound_s"], "timing.provisional_delay_bound_s"),
        restart_back_us=_int(g["restart_back_us"], "generation.restart_back_us"),
        receive_gap_s=_pos(g["receive_gap_s"], "generation.receive_gap_s"),
        queue_max=_int(raw["queue_max"], "queue_max"))
    if cfg.measured and cfg.delay_bound_s is None:
        raise ValueError("imu source config: measured without timing.delay_bound_s")
    return cfg


APPROVAL_KEYS = ("basis", "decision_id", "basis_doc", "applies_to")
BASES = ("engineering", "stand")
_STAND_RECORD = re.compile(r"real_calibrate:imu-stand:[0-9a-f]{12}")  # decision_id under basis: stand


@dataclass(frozen=True)
class ImuTimingApproval:
    """The delay bound's approval other than a measurement, for one owner capture (``profile_sha256``): a lead's
    exception decision with its document (``engineering``; design 2.3, 5b-2b), or a stand on the level floor
    (``stand``: ``decision_id`` names its record; ``station/imu_stand``)."""
    basis: str
    decision_id: str
    basis_doc: str
    profile_sha256: str
    delay_bound_s: float


def _hex64(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v)


def imu_timing_approval(raw) -> ImuTimingApproval | None:
    """The parsed ``imu.yaml``'s ``timing`` approval, or None (``basis: null``, or an older file without the keys).
    Kept out of ``ImuSourceConfig`` so a record's config header keys stay what they were (design 2.3). ``engineering``
    needs ``decision_id``, ``basis_doc``, ``applies_to: {profile_sha256}`` and a bound, and never comes with
    ``measured: true`` (Codex 5b-2 plan round 2 P2-4); with ``basis: null`` the other three are null
    (``applies_to`` also as ``{profile_sha256: null}``, the one-line form a tool can fill in). ``stand``
    (``real_calibrate imu-stand``) needs the same four and is no measurement of the delay either: ``decision_id`` is
    its record, ``real_calibrate:imu-stand:<sha12>``."""
    t = raw["timing"] if isinstance(raw, dict) and isinstance(raw.get("timing"), dict) else None
    if t is None:
        raise ValueError("imu timing approval: timing")
    basis = t.get("basis")
    if basis is None:
        if any(t.get(k) is not None and not (k == "applies_to" and t[k] == {"profile_sha256": None})
               for k in APPROVAL_KEYS[1:]):
            raise ValueError("imu timing approval: decision_id, basis_doc and applies_to need a basis")
        return None
    if basis not in BASES:
        raise ValueError(f"imu timing approval: timing.basis must be one of {BASES} or null (a measurement is "
                         "timing.measured)")
    what = "a stand" if basis == "stand" else f"an {basis}"
    if t.get("measured") is True:
        raise ValueError(f"imu timing approval: {what} basis is never measured: true")
    for k in ("decision_id", "basis_doc"):
        if not isinstance(t.get(k), str) or not t[k].strip():
            raise ValueError(f"imu timing approval: {what} basis needs timing.{k}")
    if basis == "stand" and not _STAND_RECORD.fullmatch(t["decision_id"]):
        raise ValueError("imu timing approval: a stand basis names its record as real_calibrate:imu-stand:<sha12>")
    a = t.get("applies_to")
    if not isinstance(a, dict) or set(a) != {"profile_sha256"} or not _hex64(a["profile_sha256"]):
        raise ValueError("imu timing approval: timing.applies_to must be exactly {profile_sha256} as sha256 hex")
    bound = _pos(t.get("delay_bound_s"), "timing.delay_bound_s", allow_none=True)
    if bound is None:
        raise ValueError(f"imu timing approval: {what} basis needs timing.delay_bound_s")
    return ImuTimingApproval(basis=basis, decision_id=t["decision_id"], basis_doc=t["basis_doc"],
                             profile_sha256=a["profile_sha256"], delay_bound_s=bound)


class ImuSourceLost(RuntimeError):
    """An operating source's read after the owner's loss probe was set: the read gives no batch (the loop asks the
    generation in the same tick, design 2.3 / 5b-2 plan round 9)."""

    def __init__(self, reason: str) -> None:
        super().__init__(f"imu_source_lost:{reason}")
        self.reason = reason


def fits_watch(cfg: ImuSourceConfig, gap_max_s: float, *, bound_s: float | None = None,
               accel_hz: float | None = None) -> bool:
    """An armed watch can hold on this source: a sample's end minus the previous one's start -- one accel period
    (``accel_hz``: the profile actually opened, else the requested one) plus the delay bound -- stays within the
    watch's gap limit (otherwise every sample is ``watch_imu_gap``). Uneven receipt widens it further: the record's
    neighbouring receipts tell by how much."""
    b = cfg.delay_bound_s if bound_s is None else bound_s
    hz = cfg.accel_hz if accel_hz is None else accel_hz
    return b is not None and hz is not None and hz > 0 and b + 1.0 / hz <= gap_max_s


def _device_us(dev_us, ts_ms, dom):
    """The sample's device time in µs and where it came from: the frame's hardware timestamp metadata (a 32-bit
    counter), else -- on a build without metadata support, as the Jetson's RSUSB librealsense of 2026-11-17 (every
    ``dev_us`` null) -- ``get_timestamp()`` when its domain is the device clock, kept at its full value (folding it
    to 32 bits would hide a jump of a whole turn, Codex 7b round 2 P1-4); else none."""
    if not isinstance(dev_us, bool) and isinstance(dev_us, int) and 0 <= dev_us < WRAP_US:
        return dev_us, "metadata"
    if dom == "hardware_clock" and not isinstance(ts_ms, bool) and isinstance(ts_ms, (int, float)) \
            and math.isfinite(ts_ms) and ts_ms >= 0:
        return int(round(ts_ms * 1000)), "ts_ms"
    return None, None


def _device_step(last: int, dev: int, src: str, folded: bool) -> tuple[int, bool]:
    """The signed step in µs from ``last`` to ``dev``, and whether the clock is now known to be folded at 32 bits. A
    32-bit counter's step (``metadata``) is taken modulo a turn; so is a ``ts_ms`` already seen folding while both
    values stay inside 32 bits (a late sample from before the fold is a small step back -- Codex 7b round 3 P2 --
    but a value outside them steps as it is: round 4 P1-3); a full ``ts_ms`` value otherwise steps as it is, the
    first fold being both values on either side of the 32-bit boundary."""
    m = (dev - last) % WRAP_US
    inside = 0 <= last < WRAP_US and 0 <= dev < WRAP_US
    if src == "metadata" or (folded and inside):
        return (m if m <= WRAP_US // 2 else m - WRAP_US), folded
    raw = dev - last
    if raw < 0 and inside and last >= WRAP_US // 2 and dev < WRAP_US // 2 and m <= WRAP_US // 2:
        return m, True
    return raw, folded


class ImuSource:
    def __init__(self, cfg: ImuSourceConfig, *, operating: bool, record: bool = False, now_ns=time.monotonic_ns,
                 approval: ImuTimingApproval | None = None, loss_probe=None):
        """``approval``: a verified ``imu_timing_approval`` for this config's bound -- an operating source stands on
        it or on a measured bound (design 2.3; whether it fits the opened owner is C7's). ``loss_probe``: the
        owner's lock-free ``loss_probe()`` -- ``generation()`` and ``samples()`` read it before and after their
        work, the loss then being this source's final boundary at once (5b-2 plan rounds 7-9)."""
        if approval is not None and (cfg.delay_bound_s is None or approval.delay_bound_s != cfg.delay_bound_s):
            raise ValueError("imu_source:approval_not_for_config")
        if operating and (cfg.delay_bound_s is None or not (cfg.measured or approval is not None)):
            raise ValueError("imu_source:delay_unmeasured")  # design 5: diagnostic until the bound is measured
        self.cfg, self.operating, self._now = cfg, operating, now_ns
        self.approval = approval
        self._probe = loss_probe
        self._probe_seen = False
        bound = cfg.delay_bound_s if cfg.delay_bound_s is not None else cfg.provisional_delay_bound_s
        self.bound_ns = int(round(bound * 1e9))
        self._gap_ns = int(round(cfg.receive_gap_s * 1e9))
        self._lock = threading.Lock()
        # in receipt order: ("s", host_ns, dev_us, ts_ms, dom, xyz) samples and ("m", host_ns, why, until_ns, n,
        # final, at_ns) generation boundaries -- a receive gap, an overflow hole or a loss sits where it happened, so
        # the samples before it keep the old generation (Codex 7b round 1 P1-2). ``until_ns``: the latest instant it
        # covers; ``n``: the generations it stands for (merged boundaries keep their count, round 4 P3); ``final``:
        # the source stops there (a loss); ``at_ns``: when ``why`` itself happened (the record's time, round 5 P3). Adjacent boundaries are merged, so the queue never holds more boundaries
        # than samples + 1 and every field stays one value (round 3-4 P2: the callback's work under the lock is
        # bounded). Receipt times and receive gaps are decided here, on the callback's side, from one monotonic
        # receipt history (round 2 P1-2, round 4 P2)
        self._queue: deque = deque()
        self._nq = 0  # samples in the queue
        self._npend = 0  # generations the queued boundaries stand for
        self._last_rx: int | None = None  # newest accel receipt (callback side)
        self._gap_marked: int | None = None  # the receipt whose following gap is already a boundary
        self._lost_open = False  # a loss reported and no sample received since: more reports are the same loss
        # loop side
        self._gen = 1
        # the last generation() answer and, once the loop has seen the owner's probe set, the one past it: answers
        # never go back and a seen loss is a new generation whatever the queue's counters say mid-update (5b-2b r2 P1)
        self._answered: int | None = None
        self._loss_floor: int | None = None
        self._seen = self._gen  # the newest generation the loop was given: an answer or a sample's tag
        self.generation_why: str | None = None
        self._boundary_ns: int | None = None  # the latest boundary's time: a new sample's lo must not precede it
        # why the source gives nothing more: a change of device clock -- a loss, a restart, a new time source (round 4
        # P1-1: 7b never reopens the device, so whatever arrives after is of unknown provenance). Recorded; the run must
        # be started again
        self.stopped: str | None = None
        self.last_generation_ns: int | None = None  # the instant of the last generation() call
        self.last_read_capped = False  # the last read stopped at its budget with more due (round 1 P2)
        self._clk_last: int | None = None  # the last device time of this clock (as ``_device_us`` gives it)
        self._clk_src: str | None = None
        self._clk_folded = False
        self._clk_ext = 0  # its unwrapped µs since the first
        # the delay envelope in integers (10 x ns, so 100 ppm of a device time in µs is the µs value itself; round 3
        # P2): min of 10 * off - ext_us and max of 10 * off + ext_us, off = host_ns - 1000 * ext_us
        self._min_b: int | None = None
        self._max_a: int | None = None
        self._late_since: int | None = None  # the receipt of the first of the late samples running now
        self._apart = False  # they lasted: the clocks are apart, until a sample is in time again
        self._last_taken: int | None = None  # the last accepted receipt (``hi`` only increases)
        self.counts = {"accepted": 0, "gyro": 0, "missing_dev": 0, "dev_from_ts": 0, "dup": 0, "late": 0,
                       "not_newer": 0, "before_boundary": 0, "bound_broken": 0, "stopped": 0, "overflow": 0,
                       "lost": 0, "generations": 0}
        self._record = record
        self._rows: list = []
        self._gyro: deque | None = None  # ``keep_gyro``: the raw gyro samples since the last ``drain_gyro``
        # 5b-2b withdrawal input (design 2.3): each judged sample's delay spread against the earlier samples of its
        # device clock -- the quantity the mismatch judgement holds to the bound -- as a max and a bounded histogram
        self._diag_n, self._diag_max, self._diag_hist, self._diag_mismatch = 0, None, {}, None
        self._diag_late, self._diag_late_max = 0, None  # the late samples dropped, and the latest of them

    @property
    def gone(self) -> bool:
        """The device itself is lost: nothing comes any more, and nothing it gave is a passing lateness."""
        return str(self.stopped or "").startswith("lost:") or self._probe is not None and self._probe() is not None

    @property
    def bound_broken(self) -> bool:
        """The clocks are apart now: every sample of the last ``LATE_LASTS_S`` came late. Over at the first in time."""
        return self._apart

    # --- the SDK side: queue only ----------------------------------------------------------------------------------
    def on_sample(self, stream, dev_us, ts_ms, dom, xyz) -> None:
        self.push(None, stream, dev_us, dom, xyz, ts_ms=ts_ms)

    def push(self, host_ns, stream, dev_us, dom, xyz, *, ts_ms=None) -> None:
        """One sample as received at ``host_ns`` (None: now, read under the queue's lock -- the callback), or a
        record's raw fields."""
        with self._lock:
            if stream != "a":
                self.counts["gyro"] += 1
                if self._gyro is not None:
                    self._gyro.append((int(self._now()) if host_ns is None else int(host_ns), dev_us, *xyz))
                return
            host = int(self._now()) if host_ns is None else int(host_ns)
            self._mark_gap(host)
            if self._nq >= self.cfg.queue_max:
                self._drop_oldest()
            self._queue.append(("s", host, dev_us, ts_ms, dom, tuple(xyz)))
            self._nq += 1
            self._last_rx = host if self._last_rx is None else max(self._last_rx, host)
            self._lost_open = False

    def _mark_gap(self, now: int) -> None:
        """(under the lock) no accel sample received for ``receive_gap_s`` before ``now``: one boundary at the last
        receipt + the gap, whether a quiet tick or the next sample sees it first (round 3 P1-1)."""
        if self._last_rx is not None and self._gap_marked != self._last_rx and now > self._last_rx + self._gap_ns:
            self._gap_marked = self._last_rx
            at = self._last_rx + self._gap_ns
            self._add_mark(("m", at, "receive_gap", at, 1, False, at), at_head=False)

    def _add_mark(self, mark, *, at_head: bool) -> None:
        """(under the lock) a boundary at the head or the tail, merged into a boundary already there."""
        self._npend += mark[4]
        i = 0 if at_head else -1
        if self._queue and self._queue[i][0] == "m":
            _k, h, why, until, n, final, at = self._queue[i]
            _k2, nh, nwhy, nuntil, nn, nfinal, nat = mark
            # one reason with its own time: a final one over a non-final one, else the one earlier in the queue (a
            # mark added at the head comes before the one there -- round 6 P2)
            if (nfinal and not final) or (nfinal == final and at_head):
                why, at = nwhy, nat
            self._queue[i] = ("m", min(h, nh), why, max(until, nuntil), n + nn, final or nfinal, at)
            return
        if at_head:
            self._queue.appendleft(mark)
        else:
            self._queue.append(mark)

    def _drop_oldest(self) -> None:
        """(under the lock) the oldest sample out -- behind at most one boundary, as boundaries are merged -- and a
        boundary at the hole covering up to the dropped sample's receipt (round 3 P2)."""
        head = None
        if self._queue and self._queue[0][0] == "m":
            head = self._queue.popleft()
            self._npend -= head[4]
        if self._queue and self._queue[0][0] == "s":
            e = self._queue.popleft()
            self._nq -= 1
            self.counts["overflow"] += 1
            self._add_mark(("m", e[1], "overflow", e[1], 1, False, e[1]), at_head=True)
        if head is not None:
            self._add_mark(head, at_head=True)

    def _probed_locked(self) -> str | None:
        """(under the lock) the owner's loss probe: once set, the loss is queued as ``lost()`` queues it (a loss
        already reported is the same loss) and its reason returned."""
        p = self._probe
        why = None if p is None else p()
        if why is None:
            return None
        if not self._probe_seen:
            self._probe_seen = True
            if not self._lost_open:
                self.counts["lost"] += 1
                self._lost_open = True
                now = int(self._now())
                self._add_mark(("m", now, "lost:" + str(why), now, 1, True, now), at_head=False)
        return str(why)

    def lost(self, why: str, at_ns: int | None = None) -> None:
        """The device gone (from any thread): a final boundary after the samples received so far. Reported again
        before any sample is received, it is the same loss (counted only -- round 2 P2, round 3 P3). ``at_ns``: when
        it happened (a replay puts a recorded loss back at its own time -- PR 7 7r); None: now."""
        with self._lock:
            self.counts["lost"] += 1
            if self._lost_open:
                return
            self._lost_open = True
            now = int(self._now()) if at_ns is None else int(at_ns)
            self._add_mark(("m", now, "lost:" + str(why), now, 1, True, now), at_head=False)

    # --- the loop side ---------------------------------------------------------------------------------------------
    def _new_generation(self, why: str, host_ns: int | None, n: int = 1) -> None:
        self._gen += n
        self.generation_why = why
        self.counts["generations"] += n
        if self._record:
            self._rows.append({"t": "imu_gen", "gen": self._gen, "why": why, "host_ns": host_ns})

    def _stop(self, why: str, host_ns: int) -> None:
        if self.stopped is None:
            self.stopped = why
            self._new_generation(why, host_ns)

    def _apply_mark(self, mark) -> None:
        _k, _host, why, until, n, final, at = mark
        self._new_generation(why, at, n)
        self._boundary_ns = until if self._boundary_ns is None else max(self._boundary_ns, until)
        if final and self.stopped is None:
            self.stopped = why

    def pending(self) -> int:
        """Queue items (samples and boundaries) not yet taken by the loop side: a replay's end waits for none left
        (PR 7 7r plan 2: the last loss may sit behind the read budget)."""
        with self._lock:
            return len(self._queue)

    @property
    def gen(self) -> int:
        """The generation of the samples given so far (no check made)."""
        return self._gen

    def generation(self) -> int:
        """The producer's current generation: the samples' own plus every generation the boundaries already queued
        stand for -- a loss behind a sample still waiting counts at once (round 2 P1-1). A receive gap seen now is
        queued first; boundaries at the head of the queue are applied (at most ``MARKS_PER_CALL``) -- each with no
        new sample (design 5, Codex round 5 P2)."""
        now = int(self._now())
        self.last_generation_ns = now  # a record keeps it: a gap seen with no sample after it replays (round 5 P2)
        marks = []
        if not self._lock_or_probe():
            return self._answer(None)
        try:
            self._probed_locked()
            self._mark_gap(now)
            while self._queue and self._queue[0][0] == "m" and len(marks) < MARKS_PER_CALL:
                m = self._queue.popleft()
                self._npend -= m[4]
                marks.append(m)
            pending = self._npend
        finally:
            self._lock.release()
        for m in marks:
            self._apply_mark(m)
        if self._probe is not None:  # read again right before the answer: a loss raised while this read ran (5b-2b)
            if not self._lock_or_probe():
                return self._answer(None)
            try:
                self._probed_locked()
                pending = self._npend
            finally:
                self._lock.release()
        return self._answer(self._gen + pending)

    def _lock_or_probe(self) -> bool:
        """Take the queue lock (True) -- or, with the owner's probe set, give up on it while another thread holds it
        (False), even when the probe is set only while this read already waits (Codex 5b-2b round 2 P2): the tick
        that sees the loss never waits on the lock. Without a probe it simply waits."""
        p = self._probe
        if p is None:
            self._lock.acquire()
            return True
        while True:
            if p() is not None:
                return self._lock.acquire(blocking=False)
            if self._lock.acquire(timeout=LOCK_POLL_S):
                return True

    def _answer(self, counted: int | None) -> int:
        """The generation handed out: ``counted`` (the samples' own plus the queued boundaries; None when the lock
        was given up on a set probe), never below an earlier answer, and once the probe is seen set at least one past
        the answer before it -- a loss read between ``lost()``'s flag and its boundary is still a new generation
        (Codex 5b-2b round 2 P1). The boundary, once queued, counts to the same number."""
        p = self._probe
        if self._loss_floor is None and p is not None and p() is not None:
            self._loss_floor = self._seen + 1
        got = [v for v in (counted, self._loss_floor, self._answered) if v is not None]
        self._answered = max(got)
        self._seen = max(self._seen, self._answered)
        return self._answered

    def samples(self, upto_ns: int, limit: int) -> list:
        """``(gen, lo, hi, accel)`` of the accel samples received up to ``upto_ns``, oldest first. At most ``limit``
        queue items -- samples whatever their verdict, and boundaries -- are taken per call (the read cost, design
        3.3); ``last_read_capped`` says that more were due."""
        out = []
        taken = 0
        self.last_read_capped = False
        self._raise_if_probed()
        polls = self.operating and self._probe is not None
        while True:
            if polls:
                if not self._lock_or_probe():
                    self._raise_if_probed()  # the probe set while the lock is held elsewhere: no batch
            else:
                self._lock.acquire()
            try:
                if not self._queue or self._queue[0][1] > int(upto_ns):
                    break
                if taken >= int(limit):
                    self.last_read_capped = True
                    break
                e = self._queue.popleft()
                if e[0] == "s":
                    self._nq -= 1
                else:
                    self._npend -= e[4]
            finally:
                self._lock.release()
            taken += 1
            if e[0] == "m":
                self._apply_mark(e)
                continue
            item = self._take(*e[1:])
            if item is not None:
                out.append(item)
        self._raise_if_probed()  # right before the batch is given: a loss raised during the read drops it (5b-2b)
        if out:
            self._seen = max(self._seen, out[-1][0])
        return out

    def _raise_if_probed(self) -> None:
        """An operating source's read once the owner's probe is set: no batch, ``ImuSourceLost`` (the loop's
        exception path asks ``generation()`` in the same tick, whatever the cap). An observation source records on
        through the loss marker instead (5b-2 plan round 10 P3)."""
        if not self.operating or self._probe is None:
            return
        why = self._probe()  # lock-free: a set probe raises whoever holds the queue lock (Codex 5b-2b r1 P2-1)
        if why is None:
            return
        if self._lock.acquire(blocking=False):
            try:
                self._probed_locked()  # the loss queued now when the lock is free; else at the next generation()
            finally:
                self._lock.release()
        raise ImuSourceLost(str(why))

    def _take(self, host, dev_us, ts_ms, dom, xyz):
        dev, dev_src = _device_us(dev_us, ts_ms, dom)
        verdict = self._verdict(host, dev, dev_src)
        item = None
        if verdict == "ok":
            self._last_taken = host
            self.counts["accepted"] += 1
            if dev_src == "ts_ms":
                self.counts["dev_from_ts"] += 1
            item = (self._gen, host - self.bound_ns, host, xyz)
        else:
            self.counts[verdict] += 1
        if self._record:
            self._rows.append({"t": "imu", "host_ns": host, "dev_us": dev_us, "ts_ms": ts_ms, "dom": dom,
                               "x": xyz[0], "y": xyz[1], "z": xyz[2], "dev": dev, "dev_src": dev_src,
                               "verdict": verdict, "gen": self._gen,
                               "lo": None if item is None else item[1], "hi": None if item is None else item[2]})
        return item

    def _verdict(self, host, dev, src) -> str:
        if self._last_taken is not None and host <= self._last_taken:
            return "not_newer"  # a receipt going back is never given (round 1 P2), whatever the device time says
        if self.stopped is not None:
            return "stopped"
        if dev is None:
            return "missing_dev"
        if self._clk_last is not None and src != self._clk_src:
            self._stop("device_time_source", host)  # a new device clock (round 4 P1-1)
            return "stopped"
        ext = 0
        folded = self._clk_folded
        if self._clk_last is not None:
            step, folded = _device_step(self._clk_last, dev, src, self._clk_folded)
            if step == 0:
                return "dup"  # the same frame again, whether or not its first copy was counted
            if step < 0:
                if -step <= self.cfg.restart_back_us:
                    return "late"
                self._stop("device_restart", host)  # a new device clock (round 4 P1-1)
                return "stopped"
            ext = self._clk_ext + step
        # every sample of the device clock against one delay bound (round 2 P1-3) -- a sample not counted after a
        # boundary included, as the clock goes on across receive gaps and overflows (round 4 P1-2): any two samples
        # i, j must have |off_j - off_i| <= bound + 1 ms + 100 ppm * |t_j - t_i|
        off10 = 10 * (host - 1000 * ext)
        b, a = off10 - ext, off10 + ext
        tol10 = 10 * (self.bound_ns + MISMATCH_SLACK_NS)
        if self._min_b is not None:
            self._note_spread(max(b - self._min_b, self._max_a - a, 0))
        self._clk_last, self._clk_src, self._clk_ext, self._clk_folded = dev, src, ext, folded
        if self._min_b is not None and b - self._min_b > tol10:
            # received late: its interval would not hold it. The envelope stays as it was, the next is judged on it
            self._note_late(host, b - self._min_b)
            return "bound_broken"
        self._late_since, self._apart = None, False
        if self._max_a is not None and self._max_a - a > tol10:
            # the late one was given before (the clock's first, say): what came until now is not joined to this
            self._diag_late += 1
            spread_ns = -(-(self._max_a - a) // 10)
            self._diag_late_max = spread_ns if self._diag_late_max is None else max(self._diag_late_max, spread_ns)
            self._min_b = self._max_a = None
            self._new_generation("late_before", host)
        self._min_b = b if self._min_b is None else min(self._min_b, b)
        self._max_a = a if self._max_a is None else max(self._max_a, a)
        if self._boundary_ns is not None and host - self.bound_ns < self._boundary_ns:
            # may have been taken before the latest generation boundary (design 3.1: after a boundary is lo >= it,
            # round 2 P1-2): not counted toward the new generation
            return "before_boundary"
        return "ok"

    def _note_late(self, host: int, spread10: int) -> None:
        spread_ns = -(-spread10 // 10)
        self._diag_late += 1
        self._diag_late_max = spread_ns if self._diag_late_max is None else max(self._diag_late_max, spread_ns)
        self._late_since = host if self._late_since is None else self._late_since
        if not self._apart and host - self._late_since >= LATE_LASTS_S * 1e9:
            self._apart = True
            if self._diag_mismatch is None:
                self._diag_mismatch = spread_ns  # withdrawal evidence (plan step 6): the bound itself does not hold
            self._new_generation("clock_mismatch", host)

    def _note_spread(self, spread10: int) -> None:
        """``spread10``: the spread in the judgement's own units (10 x ns); kept rounded up in ns."""
        spread_ns = -(-spread10 // 10)
        self._diag_n += 1
        self._diag_max = spread_ns if self._diag_max is None else max(self._diag_max, spread_ns)
        k = spread_ns // DIAG_BIN_NS
        self._diag_hist[k] = self._diag_hist.get(k, 0) + 1

    def delay_diag(self) -> dict:
        """The withdrawal input (design 2.3, 5b-2 plan step 6): over the judged samples of this device clock, the
        delay spread's max and p99 (bin upper edge) against half the bound, the spread the clocks were
        first seen apart at (late samples that lasted), the late samples dropped and the latest of them, whether the
        clocks are apart now, and why the source stopped. ``exceeded`` None: no sample judged yet (undecidable). Under a ``stand``
        basis the half is no limit: that bound was chosen with the spread known, and only a broken bound withdraws it.
        Loop side only."""
        half = self.bound_ns // 2
        over = self._diag_max is not None and self._diag_max > half \
            and not (self.approval is not None and self.approval.basis == "stand")
        p99 = None
        if self._diag_n:
            need, seen = 0.99 * self._diag_n, 0
            for k in sorted(self._diag_hist):
                seen += self._diag_hist[k]
                if seen >= need:
                    p99 = min((k + 1) * DIAG_BIN_NS, self._diag_max)
                    break
        exceeded = None if not self._diag_n else bool(over or self._diag_mismatch is not None)
        return {"n": self._diag_n, "bound_ns": self.bound_ns, "half_bound_ns": half, "max_ns": self._diag_max,
                "p99_ns": p99, "exceeded": exceeded, "mismatch_ns": self._diag_mismatch, "late_n": self._diag_late,
                "late_max_ns": self._diag_late_max, "apart": self._apart, "stopped": self.stopped}

    GYRO_KEPT = 2000  # the most gyro samples held between two drains (10 s at 200 Hz; the oldest go first)

    def keep_gyro(self, on: bool) -> None:
        """Hold the raw gyro samples for ``drain_gyro`` from now on, or drop them as ever (the default). The loop's, each tick: it
        waits for the lock only where something changes."""
        if bool(on) == (self._gyro is not None):
            return
        with self._lock:
            self._gyro = deque(maxlen=self.GYRO_KEPT) if on else None

    def drain_gyro(self) -> list:
        """The raw gyro samples since the last call, in receipt order: (host_ns, dev_us, x, y, z) in rad/s, the camera's
        own axes. For the record and the held heading -- no stop is judged by them. With the lock held elsewhere for longer than a
        sample takes, none: they are there at the next call (HIL 2027-01-02: the drive loop stood with a thread held up for 0.6 s)."""
        if not self._lock.acquire(timeout=LOCK_POLL_S):
            return []
        try:
            out = list(self._gyro or ())
            if out:
                self._gyro.clear()
        finally:
            self._lock.release()
        return out

    def drain_rows(self) -> list:
        rows, self._rows = self._rows, []
        return rows


def replay(cfg: ImuSourceConfig, rows, *, last_generation_ns: int | None = None) -> ImuSource:
    """A recording source fed with the raw fields of a record's ``imu`` rows (an observe record's or an
    ``imu_record/1`` file's, whose ``s`` names the stream), each taken off the queue as it comes, asked its
    generation where the record shows a receive gap and at ``last_generation_ns`` (default: the observe record's
    end row, ``imu.last_generation_ns``): its
    ``drain_rows()`` are the rows the record holds. A receive gap is decided from the receipts and that instant, so
    it replays, a gap after the last sample included (round 5 P2); not raw input, so not replayed: a loss and queue
    overflows."""
    clock = {"ns": 0}
    src = ImuSource(cfg, operating=False, record=True, now_ns=lambda: clock["ns"])
    for r in rows:
        if r.get("t") == "imu_gen" and r.get("why") == "receive_gap" and r.get("host_ns") is not None:
            # asked where the record saw it (a quiet tick's call), in row order (round 6 P2); a gap the next
            # sample's receipt opened is the same boundary, opened once
            clock["ns"] = int(r["host_ns"]) + 1
            src.generation()
        elif r.get("t") == "imu":
            clock["ns"] = int(r["host_ns"])
            src.push(int(r["host_ns"]), r.get("s", "a"), r.get("dev_us"), r.get("dom"), (r["x"], r["y"], r["z"]),
                     ts_ms=r.get("ts_ms"))
            src.samples(int(r["host_ns"]), 1 << 30)
        elif r.get("t") == "end" and last_generation_ns is None:
            last_generation_ns = ((r.get("imu") or {}).get("last_generation_ns"))
    if last_generation_ns is not None:
        clock["ns"] = int(last_generation_ns)
        src.generation()
    return src
