"""The S6 teleop bridge in a DEGRADE session end to end (docs/plans/2026-12-04-teleop-degraded-parts.md 3.3 (a)): the
CLI's Bridge against the firmware core built as the MCU model over a pty, with the model's part injections -- the KTHs
invalid, the MT counts frozen from the boot or from a given time, a burst of counts before the arm. What it proves: a
missing part takes away only what rests on it -- the truck arms, drives both ways under the operator's cap and stops on
STOP; not a real motor's direction or stopping (the model's plant is synthetic)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

from forklift_core.live import real_teleop as rt
from forklift_core.mcu_link.messages import Drive, FaultFlag, Mode

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
import rt_evidence  # noqa: E402
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build
from test_teleop_bridge import run, tb  # noqa: E402,F401 -- the end-to-end harness and its fixture

KFF = rt.open_loop_kff(tb.load_real_vehicle(tb.VEHICLE_YAML))


def stops(r, since=0):
    return [w for x in r.recs[since:] for w in (x.get("stop"), x.get("pause")) if w]


def wheel_peak(r, since=0):
    """The largest wheel target of the nonzero DRIVEs sent since ``since``."""
    return max((max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) for m in r.nonzero(since)), default=0.0)


def axis_wheels(path):
    """The model plant's own wheel rates (rad/s) per tick from --axis-log."""
    return [(float(f[5]), float(f[6])) for f in rt_evidence.axis_lines(path)]


def test_no_kth_and_frozen_encoders_arm_drive_both_ways_and_stop(run, tmp_path):
    """Both KTHs invalid from the boot and both MT counts frozen: the DEGRADE ARM is accepted, the first zero DRIVE
    goes with steering 0, the model's wheels turn forward and then back under the cap, the parts table shows the
    steering and the lift missing and the MTs moving-unconfirmed, and STOP disarms."""
    axis = tmp_path / "axis.log"
    r = run("--kth-invalid-at-ms", "M:0", "--kth-invalid-at-ms", "H:0", "--encoder-frozen", "0",
            "--encoder-frozen", "1", "--axis-log", str(axis), floor=tb.no_scan, degrade=True)
    r.to_ready()
    assert r.b.host.state.mode == Mode.ARMED and r.b.host.steering_zeroed
    first = next(m for _t, m in r.dev.sent if isinstance(m, Drive))
    assert first.steering_rad == 0.0
    n = len(r.dev.sent)
    r.cycles(60, teleop={"speed_ratio": 1.0})
    parts = r.recs[-1]["parts"]
    assert parts["steering"] == "unknown" and parts["lift"] == "missing", parts
    assert [w["state"] for w in parts["mt"]["wheels"]] == ["unconfirmed", "unconfirmed"], parts["mt"]
    fwd = r.nonzero(n)
    assert fwd and all(m.left_wheel_rad_s > 0 and m.steering_rad == 0.0 for m in fwd)
    n2 = len(r.dev.sent)
    r.cycles(100, teleop={"speed_ratio": -1.0})  # the open-loop direction change waits REVERSE_HOLD_S first
    back = r.nonzero(n2)
    # the forward output brakes on the slew (never rising), then the reverse after the wait
    fwd_tail = [m.left_wheel_rad_s for m in back if m.left_wheel_rad_s > 0]
    assert all(b <= a + 1e-9 for a, b in zip(fwd_tail, fwd_tail[1:]))
    assert back[-1].left_wheel_rad_s < 0 and any(m.left_wheel_rad_s < 0 for m in back)
    assert wheel_peak(r, n) * KFF <= r.b.core.duty_cap + 1e-9
    assert not stops(r), stops(r)
    r.c.stop()
    r.cycles(30)
    assert r.b.arbiter.mode == "STOPPED" and r.b.host.state.mode == Mode.DISARMED
    rates = axis_wheels(axis)
    assert max(w for w, _ in rates) > 0.5 and min(w for w, _ in rates) < -0.5  # the plant turned both ways


def test_r1_raises_and_l1_lowers_the_forks_without_the_lift_encoder(run, tmp_path, monkeypatch):
    """Lift by drive time (docs/plans/2026-12-17-lift-by-drive-time.md 3), through the firmware core: the lift KTH
    invalid from the boot, R1 raises the model's forks at the file's duty for at most 3 s a press, L1 lowers them, the
    wheels stand -- and the console's record gives hwday/lift_timed.py the two presses."""
    axis = tmp_path / "axis.log"
    timed = tmp_path / "lift_timed.yaml"  # the model's motor is wired the usual way; the truck's file says reversed
    timed.write_text("schema: lift_timed/1\nmeasured: false\nup_duty: 0.15\ndown_duty: 0.06\nreverse: false\n"
                     "empty: null\nloaded: null\nstart_delay_s: 0.0\ntop_m: null\nbattery_v: null\nsink_m_per_min: null\n")
    monkeypatch.setattr(tb, "LIFT_TIMED_YAML", timed)
    r = run("--kth-invalid-at-ms", "H:0", "--axis-log", str(axis), floor=tb.no_scan, degrade=True)
    r.b.core.lift_open_board = True  # the product string's ol=1, which a pty has none of
    r.to_ready()

    def hands(way):
        return {"speed_ratio": 0.0, "lift_dir": way, "lift_input_released": way == 0, "drive_input_released": True}

    def forks(first=False):
        """The model's fork height on the log's first or last whole line. Only that end is read: parsing the whole log
        between two cycles stalled the bridge for 195 ms, the link went stale and the arming ended (2026-12-21)."""
        with axis.open("rb") as f:
            if not first:
                f.seek(max(0, axis.stat().st_size - 4096))
            whole = [x.split() for x in f.read(4096).split(b"\n")[1:-1]]
        return float(next(x[3] for x in (whole if first else reversed(whole)) if len(x) >= 9))

    r.cycles(80, teleop=hands(0))
    assert r.c.states[-1]["lift_dirs"] == [-1, 1]  # the console greys R1 out without the +1
    n, duties = len(r.dev.sent), []
    r.cycles(50, teleop=hands(1), until=lambda rec: duties.append(r.b.host.state.duty_e4[3]) and False)
    assert max(duties) == pytest.approx(1500, abs=1), duties[-5:]
    r.cycles(30, teleop=hands(0))
    up = forks()
    assert r.b.host.state.duty_e4[3] == 0 and up > forks(first=True) + 0.003
    r.cycles(50, teleop=hands(-1))
    r.cycles(30, teleop=hands(0))
    assert forks() < up - 0.001
    r.cycles(250, teleop=hands(1))  # held past the board's 3 s
    assert r.b.host.state.duty_e4[3] == 0
    assert not r.nonzero(n) and r.b.host.state.mode == Mode.ARMED


def test_no_scan_drives_under_the_cap_and_no_escape_is_offered(run):
    """A DEGRADE session with no scan source drives at the operator's cap (no_scan is unjudgeable); a wall behind
    at a stand offers no escape."""
    r = run(floor=tb.no_scan, degrade=True)
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero(n) and wheel_peak(r, n) * KFF <= r.b.core.duty_cap + 1e-9
    assert r.b.core.offer is None and r.b.core.offer_view() is None
    assert any("개루프(DEGRADE)" in x for x in r.b.notes(r.recs[-1]["now_ns"]))


def test_a_wall_behind_offers_no_escape_and_the_forward_request_drives(run):
    """Codex impl review P2-6: the escape's own case -- a wall behind the truck at a stand (test_teleop_bridge's
    wall escape) -- in a DEGRADE session: no offer is made and none reaches the console; the forward request is
    not held by the unasked direction and drives under the cap."""
    r = run(floor=lambda c, d, v: (1.0, "ok") if d > 0 else (0.0, "blocked_behind"), degrade=True)
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(60, teleop={"speed_ratio": 1.0})
    assert r.b.core.offer is None and r.b.core.offer_view() is None
    assert r.nonzero(n) and wheel_peak(r, n) * KFF <= r.b.core.duty_cap + 1e-9


def test_an_obstacle_ahead_right_after_the_degrade_arm_gives_no_forward_duty(run):
    """P2-6 (plan 3.3 (a)), through the real scan permit (scans cast from its own odometry, the layer built across
    the ARM): the wheels never turned since the boot (both MTs unobserved), a box ahead -- the first forward requests
    after the DEGRADE ARM move nothing, on the layer's judgement (not an unjudgeable reason); the arming stays."""
    from test_teleop_bridge import LIDAR, CastFeed, bscan_t

    feed = CastFeed([bscan_t.BOX_AHEAD])
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps, degrade=True)
    feed.permit = permit
    r = run(scan_permit=permit, degrade=True)
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero(n) == [] and r.b.host.state.mode == Mode.ARMED
    assert [w["state"] for w in r.recs[-1]["parts"]["mt"]["wheels"]] == ["unobserved", "unobserved"]
    why = r.b.core.permit_view()["reason"]
    assert not why.startswith("unjudgeable"), (why, permit.status())
    assert permit.status()["scans_used"] > 10


def test_with_the_advisory_the_same_box_is_shown_and_the_wheels_turn(run):
    """User 2026-12-08 (the person's judgement first in DEGRADE teleop): the same box through the real scan permit is
    a judged obstacle shown on the top line, and the forward requests get the operator's cap."""
    from test_teleop_bridge import LIDAR, CastFeed, bscan_t

    feed = CastFeed([bscan_t.BOX_AHEAD])
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps, degrade=True)
    feed.permit = permit
    r = run(scan_permit=permit, degrade=True, obstacle_advisory=True)
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero(n) and r.b.host.state.mode == Mode.ARMED
    assert r.b.core.permit_view()["reason"].startswith("advisory:"), permit.status()
    assert r.b.why_view()["text"].startswith("장애물 있음(사람 판단)")


FREEZE_MS = 60_000  # the model's time the MT counts stop at, past any rate check seen (ws1 under load: ~50 s)
ARM_LEAD_MS = 8_000  # to_ready starts this long before the freeze (its lease, stand and ARM: ~2 s, 6 s allowed)


def stop_evidence(r, since=0):
    """The stop records with the cycle gaps around them: a harness stall shows as the MCU's own command timeout (a
    DRIVE lives 100 MCU ms, mcu_stopping) or, past the host's 150 ms cap, as a stale host_gap (mcu_disarmed)."""
    recs = r.recs[since:]
    out = []
    for i, x in enumerate(recs):
        if x.get("stop") or x.get("pause"):
            # per cycle before it: (cycle gap, what was left of the teleop deadline the MCU's DRIVE follows), in ms
            gaps = [(y.get("cycle_gap_ms"), y.get("teleop_left_ms")) for y in recs[max(0, i - 15):i + 1]]
            out.append({"stop": x.get("stop") or x["pause"], "stale": x.get("stale_detail"), "gap_and_left_ms_before": gaps})
    return {"stops": out, "max_gap_ms": max((y["cycle_gap_ms"] for y in recs if y.get("cycle_gap_ms") is not None),
                                            default=None), "cycles": len(recs)}


def test_an_encoder_lost_mid_drive_keeps_driving_and_the_next_arm(run):
    """The MT counts stop while the truck drives: no stop, still armed, the speed unmeasured; after STOP, the next
    DEGRADE ARM is accepted.

    The truck is armed only from shortly before the freeze (lead 2026-12-13): arming right after the rate check and
    driving to the freeze kept it armed 30-40 s, and one harness stall past a DRIVE's 100 MCU ms life in that time
    stopped it (ws1 job 27527: mcu_disarmed on a 219 ms host gap; the #942 run: mcu_stopping) -- a load artefact the
    other tests' 1-2 s drives rarely meet."""
    r = run("--encoder-frozen", f"0:{FREEZE_MS}", "--encoder-frozen", f"1:{FREEZE_MS}", floor=tb.no_scan,
            degrade=True)
    lead_us = (FREEZE_MS - ARM_LEAD_MS) * 1_000
    r.cycles(5000, until=lambda rec: r.b.host.state is not None and r.b.host.state.mcu_time_us > lead_us)
    assert r.b.host.state is not None and r.b.host.state.mcu_time_us > lead_us, "the model never reached the lead"
    r.to_ready()
    assert r.b.host.state.mcu_time_us < (FREEZE_MS - 2_000) * 1_000, "to_ready ran into the freeze: raise ARM_LEAD_MS"
    armed_at, sent_at = len(r.recs), len(r.dev.sent)
    gap_bits = []  # an armed STATE with ENCODER_GAP: the model's tick ran past the read-gap limit (~31 ms) under load
    after = {}  # every armed STATE after the freeze: its MCU time -> both wheels' applied duty

    def past(ms):
        def until(_rec):
            for smp in r.b.core.samples:
                s = smp.state
                if s.mode == Mode.ARMED and s.fault_flags & FaultFlag.ENCODER_GAP:
                    gap_bits.append(s.mcu_time_us)
                if s.mode == Mode.ARMED and s.mcu_time_us > FREEZE_MS * 1_000:
                    after[s.mcu_time_us] = (s.duty_e4[0], s.duty_e4[1])
            return r.b.host.state.mcu_time_us > ms * 1_000
        return until

    # mid drive (Codex r1 P2): before the freeze the truck is armed, driving and measured
    r.cycles(1000, teleop={"speed_ratio": 0.5}, until=past(FREEZE_MS - 300))
    assert not stops(r) and r.b.host.state.mode == Mode.ARMED, stop_evidence(r, armed_at)
    assert r.b.host.state.mcu_time_us < FREEZE_MS * 1_000, "the freeze passed before the measured check"
    # any cycle measured forward (Codex r2 P2: not the last one alone -- a 27 ms STATE gap leaves one cycle unmeasured).
    # Left open (Codex r3): an ENCODER_GAP before the first measured cycle (a ~31 ms model tick in the drive's first
    # ~0.5 s) makes both MTs missing for the arming and fails this premise -- a load artefact, rare in that window
    assert r.nonzero(sent_at) and any(x.get("speed") and x["speed"]["signed"] > 0.05 for x in r.recs[armed_at:]), \
        [x.get("speed_invalid") for x in r.recs[-5:]]
    r.cycles(1000, teleop={"speed_ratio": 0.5}, until=past(FREEZE_MS + 500))
    st = r.b.host.state
    counts = (st.wheel_count_left, st.wheel_count_right)
    r.cycles(1000, teleop={"speed_ratio": 0.5}, until=past(FREEZE_MS + 1_500))
    st = r.b.host.state
    assert st.mcu_time_us > (FREEZE_MS + 1_000) * 1_000
    assert not stops(r) and st.mode == Mode.ARMED, stop_evidence(r, armed_at)
    # keeps driving on frozen counts (Codex r2/r3 P2): every armed STATE since the freeze applies both wheels' duty
    # (a pause and a resume would leave the end alike), and the counts stand still
    zero = sorted(t for t, d in after.items() if d[0] == 0 or d[1] == 0)
    assert len(after) > 50 and not zero, (len(after), zero[:5])
    assert (st.wheel_count_left, st.wheel_count_right) == counts, "the counts moved after the freeze"
    states = {w["state"] for w in r.recs[-1]["parts"]["mt"]["wheels"]}
    # a STATE with ENCODER_GAP in this arming makes both MTs missing for the arming (teleop_parts): the model's late
    # tick, not the freeze -- the stop, duty and count checks above still hold, only the MT state is then the gap's
    assert states == {"unconfirmed"} or (gap_bits and states == {"missing"}), (states, len(gap_bits))
    assert r.recs[-1]["speed"] is None and r.recs[-1]["speed_invalid"], r.recs[-1].get("speed_invalid")  # unmeasured
    r.c.stop()
    r.cycles(30)
    assert r.b.host.state.mode == Mode.DISARMED
    r.cycles(60)  # the stop's latch clears on the unmeasured stand
    r.c.request("rearm")  # STOPPED -> PAUSED on the unmeasured stand's waiver
    r.cycles(5)
    assert r.b.arbiter.mode == "PAUSED", r.b.arbiter.mode
    r.c.request("mode_request", to="TELEOP")
    r.cycles(5)
    r.c.request("arm")
    r.cycles(120, until=lambda rec: rec["phase"] == "ready")
    assert r.b.core.phase == "ready" and r.b.host.state.mode == Mode.ARMED


def test_a_count_burst_before_the_arm_is_reported_and_degrade_arms(run):
    """A burst of counts on one wheel before the arm (the model's hand turn, fast): reported, never latched (plan
    2026-12-11-fw-minimal-stops row 14) -- the board stays DISARMED with the jump bit, and the DEGRADE ARM is taken."""
    r = run("--hand-turn-wheel", "0", "--hand-turn-revs", "20", "--hand-turn-ms", "300", "--hand-turn-duration-ms",
            "5", floor=tb.no_scan, degrade=True)
    seen = []  # the accepted STATEs' history (Codex fw r2 P2): the bit is held a second, a late cycle may miss it

    def burst(_rec):
        for smp in r.b.core.samples:
            st = smp.state
            assert st.mode != Mode.FAULT, st
            if st.mode == Mode.DISARMED and st.fault_flags & FaultFlag.ENCODER_JUMP_L:
                seen.append(st)
        return bool(seen)

    r.cycles(200, until=burst)
    assert seen, r.b.host.state
    r.to_ready()
    assert r.b.host.state.mode == Mode.ARMED


@pytest.mark.parametrize("opt", ["--encoder-frozen", "--wheel-current-at-ms", "--kth-invalid-at-ms",
                                 "--kth-invalid-armed"])
def test_an_injection_option_given_last_with_no_value_refuses_to_start(mcu_model, opt):
    """Codex impl review P3: the model never starts as a plain one when an injection lost its value."""
    import os
    import pty
    import subprocess

    master, slave = pty.openpty()
    try:
        p = subprocess.run([str(mcu_model), "--link", os.ttyname(slave), opt], capture_output=True, text=True,
                           timeout=10)
    finally:
        os.close(master)
        os.close(slave)
    assert p.returncode == 2, (p.returncode, p.stderr)


def test_a_parts_file_changed_while_starting_is_recorded_and_the_drive_goes_on(mcu_model, tmp_path, monkeypatch,  # noqa: F811
                                                                               capsys):
    """Codex impl review round 20 P2: the header and the bridge read config/real/teleop_parts.yaml at two moments --
    a header naming another parts file than the one the bridge loaded is recorded with the loaded file's hash, and
    a plain drive goes on (user 2026-12-05; a survey or profile still refuses)."""
    import hashlib
    import json

    from test_teleop_bridge import Model, PtyDevice

    m = Model(mcu_model)
    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))
        real = tb.teleop_identity

        def stale(*a, **kw):
            out = real(*a, **kw)
            out["parts"] = {**out["parts"], "sha256": "0" * 64}  # the header saw another parts file
            return out

        monkeypatch.setattr(tb, "teleop_identity", stale)
        rec = tmp_path / "run.jsonl"
        code = tb.main(["--device", "pty", "--port", "0", "--record", str(rec), "--duration-s", "1.0"])
        err = capsys.readouterr().err
        assert code == 0 and "configuration changed" in err and "teleop_parts" in err, err
        rows = [json.loads(x) for x in rec.read_text().splitlines()]
        row = next(r for r in rows if r.get("t") == "config_changed")
        assert row["what"] == ["teleop_parts"]
        assert row["now"]["teleop_parts"] == hashlib.sha256(tb.TELEOP_PARTS_YAML.read_bytes()).hexdigest()
        assert not any(r.get("t") == "refused" for r in rows)
    finally:
        m.close()


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))


def test_degrade_keeps_the_vehicles_speed_limit_and_unknown_only_shown(run):
    """Lead 2026-12-09 (user: 0.5 m/s, the person's judgement first): an advisory-only DEGRADE scan permit keeps
    the command cap the vehicle's and places every covered scan; its table is drawn at 0.3 so the display shows the
    free floor, and whatever it leaves unknown is advisory -- the wheels turn on an empty floor. A judging permit
    (A') draws it at 0.3 too and caps the commands under it."""
    from test_teleop_bridge import LIDAR, CastFeed, bscan_t

    feed = CastFeed([])
    vmax = rt.vehicle_max_axle_mps(bscan_t.VEH)  # what the CLI gives a DEGRADE permit (no teleop speed cap)
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=vmax, degrade=True, advisory_only=True)
    feed.permit = permit
    assert permit.timing["v_table_mps"] == 0.3 and vmax == pytest.approx(1.27)  # 10 rad/s x 0.127 m
    assert permit.command_cap_mps() == vmax
    r = run(scan_permit=permit, degrade=True, obstacle_advisory=True)
    # the vehicle's own maximum, the overspeed bound raised with it (user 2026-12-09, teleop_speed_caps)
    assert (r.b.cap, r.b.overspeed_mps) == pytest.approx(
        rt.teleop_speed_caps(0.5, r.b.params, degrade=True, degrade_max_mps=vmax,
                             degrade_wheel_mps=rt.vehicle_max_wheel_mps(bscan_t.VEH),
                             degrade_phys_mps=rt.vehicle_physical_wheel_mps(bscan_t.VEH)))
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(60, teleop={"speed_ratio": 1.0})
    assert r.nonzero(n) and r.b.host.state.mode == Mode.ARMED
    why = r.b.core.permit_view()["reason"]
    assert why is None or why.startswith("advisory:"), (why, permit.status())
    assert permit.snapshot is not None and int((permit.snapshot.state == 1).sum()) > 0  # FREE cells to show
    judging = bscan_t.bs.ScanPermit(CastFeed([]), mount=LIDAR.mount, config_path=bscan_t.CONFIG,
                                    vehicle=bscan_t.VEH, v_max_mps=0.5)
    assert judging.timing["v_table_mps"] == 0.3 and judging.command_cap_mps() < 0.3


def test_degrade_has_no_teleop_speed_cap_and_judging_teleop_keeps_its_own(run):
    """User 2026-12-09, "no teleop speed cap": DEGRADE commands up to the vehicle's own maximum (the full duty over kff
    on the smaller wheel, 10 rad/s x 0.127 m; user 2026-12-23) and the overspeed bound rises with it; the speed is the person's duty cap and stick.
    Without DEGRADE the cap stays under the 0.5 limit by the error width and the bound is 0.5."""
    from forklift_core.plant.real_vehicle import load_real_vehicle

    veh = load_real_vehicle(tb.REPO / "config" / "real" / "vehicle.yaml")
    r = run(floor=tb.no_scan, degrade=True)
    vmax = rt.vehicle_max_axle_mps(veh)
    _cap, bound = rt.teleop_speed_caps(veh.teleop_speed_limit_mps, r.b.params, degrade=True, degrade_max_mps=vmax,
                                       degrade_wheel_mps=rt.vehicle_max_wheel_mps(veh),
                                       degrade_phys_mps=rt.vehicle_physical_wheel_mps(veh))
    assert r.b.cap == vmax == pytest.approx(1.27)
    assert r.b.limits.direct_forward_mps == r.b.limits.direct_reverse_mps == pytest.approx(1.27)  # the full duty
    assert r.b.core.limit_mps == pytest.approx(bound) and bound > rt.vehicle_physical_wheel_mps(veh) > 2.1
    assert r.b.strict_overspeed_mps == 0.5  # drive to a spot keeps its own
    # the operator's open-loop duty cap is the speed's limit: at its top (1.0 / kff 0.1 x radius = 1.27 m/s) the
    # command reaches the vehicle's maximum; lowered and raised again on the console it goes along
    r.b._parts_request("duty_cap_set", {"value": 0.8}, 0.0)  # noqa: SLF001 -- as the console asks
    assert r.b.arbiter.drive.limits.direct_forward_mps == pytest.approx(1.016)
    r.b._parts_request("duty_cap_set", {"value": 1.0}, 0.0)  # noqa: SLF001
    assert r.b.core.duty_cap == 1.0 and r.b.arbiter.drive.limits.direct_forward_mps == pytest.approx(1.27)
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(90, teleop={"speed_ratio": 1.0})
    assert not stops(r) and r.b.host.state.mode == Mode.ARMED
    assert max(rec["target_mps"] for rec in r.recs[-20:]) > 1.1  # past the old 0.5
    drives = [m for m in r.nonzero(n) if isinstance(m, Drive)]
    wheel = max(abs(m.left_wheel_rad_s) for m in drives)
    assert veh.wheel_rate_limit_rad_s + 0.5 < wheel <= 1.0 / veh.wheel_kff_duty_per_rad_s + 1e-6
    assert max(abs(x) for x in r.b.host.state.duty_e4[:2]) > 9000  # and the board applies it
    plain = run(floor=tb.no_scan)
    assert plain.b.cap == pytest.approx(rt.command_cap_mps(0.5, plain.b.params)) and plain.b.cap < 0.3
    assert plain.b.core.limit_mps == 0.5


def test_degrade_a_hard_turn_at_a_high_duty_cap_keeps_every_drive(run):
    """Codex no-cap r1 P2: the wheel rate limit lowers the speed in a turn first; the duty cap's cut must scale that
    speed, not the asked one, or the wheel target lands a hair over the cap and the send gate drops every DRIVE until
    the board stops (mcu_stopping)."""
    r = run(floor=tb.no_scan, degrade=True)
    assert r.b.core.set_duty_cap(0.79) == 0.79
    r.to_ready()
    n = len(r.dev.sent)
    r.cycles(100, teleop={"speed_ratio": 1.0, "curvature_ratio": 1.0})
    assert not stops(r) and r.b.host.state.mode == Mode.ARMED, stops(r)
    drives = [m for m in r.nonzero(n) if isinstance(m, Drive)]
    top = max(max(abs(m.left_wheel_rad_s), abs(m.right_wheel_rad_s)) for m in drives)
    assert top * KFF <= 0.79 + 1e-6 and len(drives) > 60
