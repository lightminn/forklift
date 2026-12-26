"""The teleop bridge CLI's DEGRADE session (docs/plans/2026-12-04-teleop-degraded-parts.md 2.4, 2.6-2.8): the parts
file, the console's part-off and duty-cap requests, the state message's parts and permit, the scan permit fed the
bridge's part reading first, and the lidar left unconfigured instead of refusing the start."""

from __future__ import annotations

import hashlib
import math
import sys
from pathlib import Path

import pytest

from test_teleop_bridge_survey import Console, NoDevice, _state

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402

from forklift_core.live import real_teleop as rt  # noqa: E402


def rig(**kw):
    b = tb.Bridge(NoDevice(), safety_watch=False, **kw)
    c = Console(b)
    now = [1_000_000_000]

    def cycles(n):
        for _ in range(n):
            c.pump()
            b.cycle(now[0])
            now[0] += 20_000_000
        c.pump()
    return b, c, cycles


def leased(b, c, cycles):
    cycles(2)
    c.request("lease_request")
    cycles(2)
    assert c.lease


def test_a_degrade_bridge_loads_the_parts_file_and_opens_its_requests():
    b, c, cycles = rig(degrade=True, duty_cap=0.2)
    assert b.core.degrade and b.arbiter.config.speed_unmeasured_ok and b.arbiter.config.parts_requests
    raw = (REPO / "config" / "real" / "teleop_parts.yaml").read_bytes()
    assert b.core.parts.sha256 == hashlib.sha256(raw).hexdigest()
    assert b.core.parts.config.duty_sign == b.vehicle.wheel_duty_sign
    assert b.core.kff == rt.open_loop_kff(b.vehicle) and b.core.duty_cap == 0.2


def test_parts_set_and_duty_cap_set_take_effect_with_no_confirmation():
    b, c, cycles = rig(degrade=True)
    leased(b, c, cycles)
    c.request("parts_set", part="steering", off=True)
    cycles(1)
    assert c.replies[-1]["t"] == "ack" and b.core.part_off["steering"] is True
    assert c.replies[-1]["parts"]["off"]["steering"] is True
    c.request("duty_cap_set", value=1.2)
    cycles(1)
    assert c.replies[-1]["t"] == "ack" and b.core.duty_cap == 1.00
    c.request("parts_set", part="mt_left", off=True)
    cycles(1)
    assert b.core.mt.status(0).reason == "off"


def test_the_stick_reaches_the_full_duty_and_a_cap_under_080_leaves_it_at_8_rad_s():
    """The full stick is 10 rad/s at the start's cap of 1.0 (user 2026-12-21, 12-23), half a stick half of it; lowered, the
    stick follows the cap down to 0.80 (8 rad/s, what an older board applies) and no further. The goto client's limits do not follow the cap, and the hand's come back with it."""
    b, c, cycles = rig(degrade=True)
    leased(b, c, cycles)
    lim = lambda: b.arbiter.drive.limits  # noqa: E731
    assert lim().direct_forward_mps == lim().direct_reverse_mps == lim().loaded_mps == pytest.approx(1.27)
    for value, mps in ((0.3, 1.016), (1.0, 1.27), (0.9, 1.143), (0.8, 1.016)):
        c.request("duty_cap_set", value=value)
        cycles(1)
        assert lim().direct_forward_mps == pytest.approx(mps) and b.arbiter.config.teleop_limits == lim() == b.limits
    from types import SimpleNamespace

    client = SimpleNamespace(held=True, step=lambda _now, _arbiter: None, outline=lambda: None, narrow=lambda: False, fix=None, events=[])
    client.strict = lambda _arbiter: client.held
    b.goto = client
    b._goto_step(2_000_000_000)  # noqa: SLF001 -- the goto client takes the lease
    held = lim()
    assert held == b.strict_limits and held.direct_forward_mps <= 0.5
    b._parts_request("duty_cap_set", {"value": 1.0}, 2.0)  # noqa: SLF001
    assert lim() == held and b.core.duty_cap == 1.0
    client.held = False
    b._goto_step(2_020_000_000)  # noqa: SLF001 -- and gives it back
    assert lim().direct_forward_mps == pytest.approx(1.27)


def test_the_state_message_carries_open_loop_the_cap_and_the_parts():
    b, c, cycles = rig(degrade=True, duty_cap=0.3)
    cycles(10)
    st = c.states[-1]
    assert st["parts"]["degrade"] is True and st["parts"]["duty_cap"] == 0.3
    assert any("개루프(DEGRADE)" in n and "0.30" in n for n in st.get("guidance", ()))  # below, folded (2026-12-08)
    assert st["escape_offer"] is None


def test_without_degrade_nothing_of_it_is_there():
    b, c, cycles = rig()
    leased(b, c, cycles)
    assert not b.core.degrade and not b.arbiter.config.parts_requests
    c.request("parts_set", part="steering", off=True)
    cycles(2)
    assert not any(r.get("of") == "parts_set" for r in c.replies)
    assert c.states[-1].get("parts") is None


class StubPermit:
    def __init__(self):
        self.calls = []
        self.why = "no_scan_yet"

    def health(self):
        return self.why

    def on_state(self, sample, delay_s, parts=None):
        self.calls.append(parts)

    def poll(self, now_ns):
        pass

    def record_view(self):
        return {}

    def __call__(self, curvatures, direction, check):
        return 0.0, "no_scan_yet"


def test_the_scan_permit_gets_the_parts_reading_of_each_state_first():
    permit = StubPermit()
    b, _c, _cycles = rig(degrade=True, scan_permit=permit)
    b._on_state(_state(1_000_000), 1_000_000_000)  # noqa: SLF001
    assert permit.calls == [{"steering_unknown": False, "mt_missing": (False, False)}]
    assert b.core.mt._last_t == 1.0  # noqa: SLF001 -- the MT reading took it before the permit did


def test_without_degrade_the_scan_permit_is_called_as_before():
    permit = StubPermit()
    b, _c, _cycles = rig(scan_permit=permit)
    b._on_state(_state(1_000_000), 1_000_000_000)  # noqa: SLF001
    assert permit.calls == [None]


def test_an_unmeasured_lidar_mount_leaves_the_lidar_unconfigured_in_degrade(tmp_path, monkeypatch):
    from dataclasses import replace

    from forklift_core.sensors import lidar_cfg

    sock, real = str(tmp_path / "s.sock"), lidar_cfg.load_lidar_config
    (mount, mask), note = tb.lidar_setup(sock, None, None, degrade=True)  # as shipped: by tape, turned round
    assert mount == pytest.approx((0.21, 0.0, 1.05, math.pi)) and mask == [] and note is None
    monkeypatch.setattr(lidar_cfg, "load_lidar_config", lambda *a, **k: replace(real(*a, **k), mount_measured=False))
    got = tb.lidar_setup(sock, None, None, degrade=True)
    assert got == (None, "mount_unmeasured")


def test_the_lidar_note_is_shown():
    b, c, cycles = rig(degrade=True, lidar_note="mount_unmeasured")
    cycles(10)
    assert any("라이다 미구성" in n and "장착 미측정" in n for n in c.states[-1].get("guidance", ()))


def test_the_parts_table_has_the_lidar_and_the_unused_sensors():
    b, c, cycles = rig(degrade=True, lidar_note="mount_unmeasured")
    cycles(10)
    p = c.states[-1]["parts"]
    assert p["lidar"] == {"state": "unconfigured", "reason": "mount_unmeasured"}
    assert p["imu"] == "unused" and p["camera"] == "unused"
    b, c, cycles = rig(degrade=True)  # no scan source given: unconfigured too
    cycles(3)
    assert c.states[-1]["parts"]["lidar"] == {"state": "unconfigured", "reason": "not_given"}
    permit = StubPermit()
    b, c, cycles = rig(degrade=True, scan_permit=permit)  # before any drive asks: the permit's own health
    cycles(3)
    assert c.states[-1]["parts"]["lidar"] == {"state": "unjudgeable", "reason": "no_scan_yet"}
    assert any("라이다 판단 불가(no_scan_yet)" in n for n in c.states[-1]["guidance"])
    permit.why = None
    cycles(3)
    assert c.states[-1]["parts"]["lidar"] == {"state": "ok", "reason": None}


class Connecting(NoDevice):
    """A device whose openings name a board (ReconnectingLink's "connected" event)."""

    def __init__(self, products):
        self.products = list(products)

    def receive(self, host, now_ns):
        from forklift_core.plant.mcu_host import HostEvent

        if not self.products:
            return []
        product, serial = self.products.pop(0)
        return [HostEvent("connected", {"path": "/dev/x", "product": product, "serial": serial})]


def test_the_record_names_the_board_of_each_opening_once():
    import io
    import json

    b = tb.Bridge(Connecting([("fw A", "s1"), ("fw A", "s1"), ("fw A", "s2"), ("fw B", "s2")]), safety_watch=False, degrade=True,
                  record=io.StringIO())
    for k in range(5):
        b.cycle(1_000_000_000 + k * 20_000_000)
    rows = [json.loads(x) for x in b.record.sink.getvalue().splitlines()]
    # another board with the same image is another board (Codex attended r1 P1-5)
    assert [(r["product"], r["serial"]) for r in rows if r.get("t") == "usb_product"] == [
        ("fw A", "s1"), ("fw A", "s2"), ("fw B", "s2")]
    assert b.usb_product == "fw B"


def test_the_record_says_who_stopped_the_session():
    """The stop check (attended_stop) tells a pressed STOP from the bridge's own by ``stopped_by``; one pressed while
    already stopped is in the record too."""
    import io
    import json

    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True, record=io.StringIO())
    b.cycle(1_000_000_000)
    for k, why in ((1, "stop:console"), (3, "stop:console"), (5, None)):
        if why is not None:
            b.arbiter.stop(1.0 + k * 0.02, why)
        b.cycle(1_000_000_000 + k * 20_000_000)
        b.cycle(1_000_000_000 + (k + 1) * 20_000_000)
    rows = [json.loads(x) for x in b.record.sink.getvalue().splitlines()]
    cycles = [r for r in rows if "now_ns" in r]
    assert [r.get("stopped_by") for r in cycles] == [None, "stop:console", None, "stop:console", None, None, None]
    assert all("stop" not in r for r in cycles) and cycles[1]["mode"] == "STOPPED"


def test_the_vehicle_files_duty_sign_is_the_one_the_session_reads():
    """Codex impl review P1-7: the DEGRADE session leaves config/real/vehicle.yaml (its hash is S10's evidence) as it
    was and reads the duty sign from it -- since 2026-12-08 the user's R -1 (the reversed wheel)."""
    raw = (REPO / "config" / "real" / "vehicle.yaml").read_text()
    before = raw
    b, _c, _cycles = rig(degrade=True)
    assert tuple(b.vehicle.wheel_duty_sign) == (1, -1)
    assert (REPO / "config" / "real" / "vehicle.yaml").read_text() == before


class EvConsole(Console):
    """The console with the session's events kept."""

    def __init__(self, b):
        super().__init__(b)
        self.events = []

    def pump(self):
        for _conn, msg in self.ch.take_out():
            if msg.get("t") == "state":
                self.states.append(msg)
            elif msg.get("t") == "event":
                self.events.append(msg)
            elif "request_id" in msg:
                self.replies.append(msg)


class Failing(NoDevice):
    """A device whose host reports given ARM failures, one per receive."""

    def __init__(self, details):
        self.details = list(details)

    def receive(self, host, now_ns):
        from forklift_core.plant.mcu_host import HostEvent

        return [HostEvent("arm_failed", self.details.pop(0))] if self.details else []


def test_an_arm_timeout_names_the_boards_last_refusal_or_says_the_cause_is_unknown():
    """Codex impl review P2-3 (plan 1.1-1.2): a repeated LATCHED and an old board's silence differ on the console
    and in the record."""
    import io
    import json

    b = tb.Bridge(Failing([{"reason": "arm_timeout", "last_reject": "latched"}, {"reason": "arm_timeout"},
                           {"reason": "arm_timeout", "last_reject": "none"}, {"reason": "rejected: bad_value"}]),
                  safety_watch=False, degrade=True, record=io.StringIO())
    c = EvConsole(b)
    for k in range(5):
        b.cycle(1_000_000_000 + k * 20_000_000)
        c.pump()
    texts = [e["reason"] for e in c.events if e.get("kind") == "arm_failed"]
    assert len(texts) == 4
    assert "latched" in texts[0] and "원인 미확인" not in texts[0]
    assert "원인 미확인" in texts[1] and "원인 미확인" in texts[2]
    assert "bad_value" in texts[3]
    rows = [json.loads(x) for x in b.record.sink.getvalue().splitlines()]
    got = [(r["reason"], r.get("last_reject")) for r in rows if r.get("t") == "arm_failed"]
    assert got == [("arm_timeout", "latched"), ("arm_timeout", None), ("arm_timeout", "none"),
                   ("rejected: bad_value", None)]


def test_without_degrade_an_arm_failure_is_no_console_event():
    b = tb.Bridge(Failing([{"reason": "arm_timeout"}]), safety_watch=False)
    c = EvConsole(b)
    b.cycle(1_000_000_000)
    c.pump()
    assert not [e for e in c.events if e.get("kind") == "arm_failed"]


def test_the_state_keeps_its_own_permit_and_carries_the_degrade_permit_beside_it():
    """P2-4: the arbiter's permit (limit_mps) is not overwritten; the session's reading of it is degrade_permit."""
    b, c, cycles = rig(degrade=True)
    cycles(10)
    st = c.states[-1]
    assert "latched" not in (st.get("permit") or {})
    assert set(st["degrade_permit"]) >= {"reason", "latched", "cap_mps"}


def test_the_parts_carry_the_applied_duty_the_board_identity_and_the_reverse_wait():
    """P2-4: what the console shows of the session: the duty the board applied, which board and host build it is,
    the calibration in force, and a reversal waiting."""
    b, c, cycles = rig(degrade=True)
    b._on_state(_state(1_000_000), 1_000_000_000)  # noqa: SLF001
    cycles(10)
    p = c.states[-1]["parts"]
    assert p["applied_duty"] == [0.0, 0.0]
    assert p["identity"] == {"usb_product": None, "host_commit": tb.host_commit(),
                             "calibration_id": b.vehicle.calibration_id}
    assert p["reverse_wait"] is False
    b.arbiter.drive.reverse_wait = True
    cycles(5)
    assert c.states[-1]["parts"]["reverse_wait"] is True
    # the board's own reversal wait holding the output shows the same (Codex impl review round 33 P2)
    b.arbiter.drive.reverse_wait = False
    out = b.core._output  # noqa: SLF001

    def held(*a, **k):
        v = out(*a, **k)
        b.core._board_hold = True  # noqa: SLF001
        return v
    b.core._output = held  # noqa: SLF001
    cycles(5)
    assert c.states[-1]["parts"]["reverse_wait"] is True


class Revoking(NoDevice):
    def __init__(self, details):
        self.details = list(details)

    def receive(self, host, now_ns):
        from forklift_core.plant.mcu_host import HostEvent

        return [HostEvent("authorization_revoked", self.details.pop(0))] if self.details else []


def test_an_armed_board_that_never_confirms_the_zero_is_named_too():
    """Codex impl review round 2 P2-5: the MCU answered ARMED but the first zero DRIVE was never seen -- the host
    revokes with arm_timeout; the console and the record say so (other revokes stay as they were)."""
    import io
    import json

    b = tb.Bridge(Revoking([{"reason": "arm_timeout", "zero_seen": False}, {"reason": "disarm", "zero_seen": True},
                            {"reason": "mode_stopping", "zero_seen": False},
                            {"reason": "mode_stopping", "zero_seen": True}]),
                  safety_watch=False, degrade=True, record=io.StringIO())
    c = EvConsole(b)
    for k in range(5):
        b.cycle(1_000_000_000 + k * 20_000_000)
        c.pump()
    texts = [e["reason"] for e in c.events if e.get("kind") == "arm_failed"]
    assert len(texts) == 2 and all("정지 명령 확인 없음" in t for t in texts)
    assert "시간 초과" in texts[0] and "mode_stopping" in texts[1]
    assert "송신 전 만료" in tb.arm_failed_text({"reason": "zero_expired", "zero_seen": False}, "armed")
    rows = [json.loads(x) for x in b.record.sink.getvalue().splitlines()]
    assert [(r["after"], r["reason"]) for r in rows if r.get("t") == "arm_failed"] == \
        [("armed", "arm_timeout"), ("armed", "mode_stopping")]


class Feeding(NoDevice):
    """A device whose receive hands the host the STATEs queued for it."""

    def __init__(self):
        self.pending = []

    def receive(self, host, now_ns):
        from forklift_core.mcu_link.messages import encode

        out = []
        while self.pending:
            out += host.on_bytes(encode(self.pending.pop(0), 1), now_ns)
        return out


def test_an_mt_switched_off_reaches_the_scan_with_the_state_of_the_same_cycle():
    """Codex impl review round 3 P2-2: the console's MT off and a STATE in one cycle -- the request is taken before
    the receive, so the scan permit's odometry already leaves that MT out."""
    permit = StubPermit()
    dev = Feeding()
    b = tb.Bridge(dev, safety_watch=False, degrade=True, scan_permit=permit)
    c = Console(b)
    now = [1_000_000_000]

    def cycle():
        c.pump()
        b.cycle(now[0])
        now[0] += 20_000_000
        c.pump()
    for _ in range(2):
        cycle()
    c.request("lease_request")
    cycle()
    cycle()
    assert c.lease
    c.request("parts_set", part="mt_left", off=True)
    dev.pending.append(_state(5_000_000))
    cycle()
    assert permit.calls and permit.calls[-1]["mt_missing"] == (True, False), permit.calls


def test_a_profile_channel_takes_the_degrade_split():
    """Codex impl review round 13 P1-3: a DEGRADE session's Link.begin hands the channels its split -- the drive
    profile's channels take it (and still rewrite the latest values)."""
    class Runner:
        def rewrite(self, m):
            return {**m, "profiled": True}
    ch = tb.ProfileChannels(Runner())
    seen = []
    out = ch.take_cycle(lambda ordered: (seen.append(list(ordered)) or ordered, []))
    assert seen == [[]] and len(out) == 4


def test_a_profile_session_is_never_degrade():
    """Codex impl review rounds 14-17: a profile's trials rest on the measured speed and steering -- like a survey, a
    profile session drives as before, and the bridge refuses the two together."""
    assert tb.session_degrade(no_degrade=False, surveying=False, profile=None) is True
    assert tb.session_degrade(no_degrade=False, surveying=False, profile="p.yaml") is False
    assert tb.session_degrade(no_degrade=False, surveying=True, profile=None) is False
    assert tb.session_degrade(no_degrade=True, surveying=False, profile=None) is False
    with pytest.raises(ValueError, match="profile"):
        tb.Bridge(NoDevice(), safety_watch=False, profile=object(), degrade=True)


def test_the_header_records_the_cap_the_core_applies():
    """Codex impl review round 18 P2-2: a start cap outside the range is recorded as clamped, as the core applies
    it."""
    assert tb.teleop_identity(True, 0.01, None)["duty_cap"] == 0.05
    assert tb.teleop_identity(True, 2.0, None)["duty_cap"] == 1.00
    assert tb.teleop_identity(False, 0.01, None)["duty_cap"] is None


def test_an_unreadable_parts_file_stops_before_the_record_is_made(tmp_path, monkeypatch, capsys):
    """Codex impl review round 21 P2: the parts file's identity is read before the record exists -- a file that
    cannot be read stops the start with no half-made record."""
    monkeypatch.setattr(tb, "TELEOP_PARTS_YAML", tmp_path / "gone.yaml")
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", "/dev/null", "--port", "0", "--record", str(rec), "--duration-s", "0.1"])
    assert code == 2 and "cannot be identified" in capsys.readouterr().err
    assert not rec.exists()


def test_a_parts_file_that_does_not_parse_stops_before_the_record_is_made(tmp_path, monkeypatch, capsys):
    """Codex impl review round 22 P2: the parts file is read and checked once, before the record exists -- a file
    that does not parse stops the start with its reason and no half-made record; the bridge takes that same
    parse (no second read)."""
    bad = tmp_path / "parts.yaml"
    bad.write_text((REPO / "config" / "real" / "teleop_parts.yaml").read_text().replace("right: true", "right: fasle")
                   .replace("right: false", "right: fasle"))
    monkeypatch.setattr(tb, "TELEOP_PARTS_YAML", bad)
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", "/dev/null", "--port", "0", "--record", str(rec), "--duration-s", "0.1"])
    assert code == 2 and "cannot be identified" in capsys.readouterr().err
    assert not rec.exists()


def test_the_record_of_a_session_is_kept_on_disk_while_it_runs(tmp_path, monkeypatch):
    """2026-12-22: the attended stop check reads the record that the main power cut ended."""
    class Made(Exception):
        pass

    def writer(sink, **kw):
        sink.close()
        raise Made(kw)

    monkeypatch.setattr(tb, "start_kernels", lambda: {"mode": "python", "warm_up_s": 0.0, "cache": None})
    monkeypatch.setattr(tb, "RecordWriter", writer)
    with pytest.raises(Made) as made:
        tb.main(["--device", "/dev/null", "--port", "0", "--record", str(tmp_path / "r.jsonl"), "--duration-s", "0.1"])
    assert made.value.args[0] == {"sync_every_s": 0.2}


def test_the_bridge_takes_the_parts_it_is_given():
    """The parts the CLI read once go to the bridge as they are: the file is not read again."""
    good = tb.load_parts(tb.TELEOP_PARTS_YAML, duty_sign=tb.load_real_vehicle(tb.VEHICLE_YAML).wheel_duty_sign)
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True, parts=good)
    assert b.parts is good and b.core.parts is good
    ident = tb.teleop_identity(True, 0.3, None, parts=good)
    assert ident["parts"]["sha256"] == good.sha256


def test_the_bridge_takes_the_duty_sign_from_its_own_vehicle():
    """Codex impl review round 23 P1: the parts the CLI read carry the duty sign of the vehicle file as it was then;
    the bridge's MT reading uses the vehicle the bridge loaded (one source, plan 2.2) -- a sign changed between the
    two reads cannot make a sound MT read as reversed."""
    from dataclasses import replace

    good = tb.load_parts(tb.TELEOP_PARTS_YAML, duty_sign=(-1, -1))
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=True, parts=good)
    # the file's sign (R -1 since 2026-12-08), not the parts' (-1, -1)
    assert tuple(b.parts.config.duty_sign) == tuple(b.vehicle.wheel_duty_sign) == (1, -1)
    assert b.core.parts is b.parts and b.parts.sha256 == good.sha256
    assert replace(good, config=b.parts.config) == b.parts



class OneWheelPermit(StubPermit):
    """A permit whose odometry runs on L after the first STATE (R's MT missing)."""

    def __init__(self):
        super().__init__()
        self.odo_mode = "both"

    def on_state(self, sample, delay_s, parts=None):
        super().on_state(sample, delay_s, parts)
        if len(self.calls) >= 2:
            self.odo_mode = "single_wheel_L"

    def single_wheel(self):
        return "L" if self.odo_mode == "single_wheel_L" else None


def test_one_wheel_odometry_is_a_console_line_and_a_record_row():
    """Lead 2026-12-09: '한쪽 바퀴 오도메트리(정확도 낮음)' on the console while the scan permit runs on one wheel,
    and 'odometry: single_wheel_L' in the record when it starts."""
    permit = OneWheelPermit()
    b, _c, _cycles = rig(degrade=True, scan_permit=permit)
    rows = []
    b.record = type("R", (), {"put_row": lambda self, r: rows.append(r), "put_state": lambda self, *a: None})()
    b._on_state(_state(1_000_000), 1_000_000_000)  # noqa: SLF001
    assert not any("한쪽 바퀴" in n for n in b.degrade_notes()) and rows == []
    b._on_state(_state(1_020_000), 1_020_000_000)  # noqa: SLF001
    assert any(n.startswith("한쪽 바퀴 오도메트리(정확도 낮음) — L 바퀴") for n in b.degrade_notes())
    assert [r for r in rows if r.get("t") == "odometry_mode"] == [
        {"t": "odometry_mode", "odometry": "single_wheel_L", "was": "both", "host_ns": 1_020_000_000}]


def test_lift_settings_that_cannot_be_read_never_turn_the_motor_round(tmp_path, monkeypatch, capsys):
    """Lift by drive time, Codex PR 2 r1 P1-2: what was read last stays; with nothing read, no press at all."""
    from types import SimpleNamespace

    path = tmp_path / "lift_timed.yaml"
    monkeypatch.setattr(tb, "LIFT_TIMED_YAML", path)
    bridge = SimpleNamespace()
    assert tb.Bridge._lift_press(bridge) is None and "off without" in capsys.readouterr().err
    good = (tb.REPO / "config" / "real" / "lift_timed.yaml").read_text(encoding="utf-8")
    path.write_text(good.replace("reverse: false", "reverse: true"), encoding="utf-8")
    assert tb.Bridge._lift_press(bridge).reverse
    path.write_text("schema: lift_ti", encoding="utf-8")
    assert tb.Bridge._lift_press(bridge).reverse and "as read before" in capsys.readouterr().err
