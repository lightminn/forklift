"""S1–S6 bring-up tool ① against the firmware core on a fake board (the P0-7 MCU model, pty). What this proves is the
design's section 5 scope: framing, arming to ready, the step and the scenarios' software timelines, the cleanup and
the record -- not physical braking, currents, IWDG or stopping distance (the model's wheel is synthetic)."""

import io
import json
import os
import shutil
import signal
import subprocess
import sys
import time
import tty
from pathlib import Path

import pytest

from forklift_core.mcu_link.messages import Mode

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import bringup  # noqa: E402
from real_mcu_link import TtyLink, service_fd  # noqa: E402


@pytest.fixture(scope="module")
def mcu_model(tmp_path_factory) -> Path:
    if shutil.which("cmake") is None or (shutil.which("cc") is None and shutil.which("gcc") is None):
        pytest.skip("cmake or a C compiler missing")
    build = tmp_path_factory.mktemp("mcu_model_build")
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    for cmd in (["cmake", "-S", str(REPO / "firmware"), "-B", str(build), "-DFW_MCU_MODEL=ON",
                 f"-DFW_PYTHON={sys.executable}"], ["cmake", "--build", str(build), "--target", "mcu_model", "-j2"]):
        r = subprocess.run(cmd, capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
    return build / "mcu_model"


class PtyLink:
    """The bench's link on a pty master, with the bring-up TX gate."""

    def __init__(self, fd: int) -> None:
        self.tty, self.tx_enabled = TtyLink(fd), True

    def service(self, host, now_ns):
        return service_fd(self.tty, host, now_ns, tx_enabled=self.tx_enabled)

    # the tool's one release path (P4b-1 1-5): no recovery claim here, so it always succeeds; the pty itself is the
    # fixture's to close
    ended = None
    abandoned = False

    def close(self, why: str = "exit") -> bool:
        return True


@pytest.fixture
def bench(mcu_model):
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    proc = subprocess.Popen([str(mcu_model), "--link", os.ttyname(slave)])
    out = io.StringIO()
    b = bringup.Bench(PtyLink(master), out)
    yield b
    proc.send_signal(signal.SIGTERM)
    proc.wait(timeout=5)
    os.close(master)
    os.close(slave)


def rows(b, kind):
    return [json.loads(x) for x in b.out.getvalue().splitlines() if json.loads(x)["t"] == kind]


def test_record_keeps_every_state_with_its_build_bits_and_reset_cause(bench):
    bench.run_until(lambda: len(bench.samples) >= 20, 3.0)
    states = rows(bench, "state")
    assert len(states) == len(bench.samples) >= 20
    assert states[0]["reset_cause"] == "POWER" and states[0]["mode"] in ("BOOT", "DISARMED")
    ts = [s["mcu_time_us"] for s in states]
    assert ts == sorted(ts)


def test_a_step_arms_to_ready_steps_and_disarms(bench):
    session = bringup.Session(bench, 1.0)
    res = bringup.run_step(bench, session, "both", 0.8)
    assert res["result"] == "ok", res
    assert res["rise_s"] is not None and res["input_delay_host_s"] is not None and res["input_delay_host_s"] >= 0
    assert bench.state.mode == Mode.DISARMED and rows(bench, "cleanup")[-1]["confirmed"]


def test_the_step_is_accepted_by_any_of_its_seqs_when_a_state_skips_the_first():
    """ws1 19006: under load two DRIVEs land between STATEs and no STATE names the step's first seq (STATE carries
    only the last received seq). The acceptance is the first STATE naming any seq the step hold sent."""
    from types import SimpleNamespace as NS

    def smp(seq, us, host):
        return NS(state=NS(last_rx_seq=seq, mcu_time_us=us), host_ns=host)

    samples = [smp(3, 1000, 10), smp(4, 2000, 20), smp(6, 3000, 30), smp(7, 4000, 40)]
    assert bringup.mcu_time_of_acceptance(samples, [5, 6, 7]) == (3000, 30, 6)
    assert bringup.mcu_time_of_acceptance(samples, [8, 9]) == (None, None, None)
    assert bringup.mcu_time_of_acceptance(samples, []) == (None, None, None)
    # a STATE from before the hold naming a reused seq never answers (Codex review)
    assert bringup.mcu_time_of_acceptance(samples, [4, 7], start=2) == (4000, 40, 7)


def test_a_target_over_the_cap_is_refused_before_anything_moves(bench):
    session = bringup.Session(bench, 1.0)
    session.arm(2.0)
    with pytest.raises(bringup.Refused):
        session.send(1.5, 0.0, time.monotonic_ns() + 10**8)
    assert session.cleanup()


def _smp(host_ns, *, boot=1, mode=Mode.ARMED, seq=3, duty=(500, 500, 0, 0), rate=0.5):
    from types import SimpleNamespace as NS
    return NS(host_ns=host_ns, state=NS(boot_id=boot, mode=mode, last_rx_seq=seq, duty_e4=duty,
                                        wheel_rate_left_rad_s=rate, wheel_rate_right_rad_s=rate))


def test_the_speed_at_the_event_is_the_last_state_before_it():
    """Slower by the time the last DRIVE goes out than when the roll was confirmed: the event's own speed counts."""
    s = [_smp(10, rate=0.50), _smp(20, rate=0.45), _smp(40, rate=0.2)]
    assert bringup.rate_at_event(s, 1, 30) == [0.45, 0.45]
    assert bringup.rate_at_event(s, 1, None) is None and bringup.rate_at_event(s, 2, 30) is None


def test_the_output_off_time_waits_for_the_board_to_take_this_disarm():
    off = (0, 0, 0, 0)
    s = [_smp(40, duty=off), _smp(50, mode=Mode.DISARMED, seq=3, duty=off), _smp(55, boot=2, mode=Mode.DISARMED, seq=7, duty=off),
         _smp(60, mode=Mode.DISARMED, seq=7, duty=off)]
    assert bringup.duty_zero_sample(s, "disarm", 1, 7).host_ns == 60
    assert bringup.duty_zero_sample(s, "disarm", 1, None) is None  # no known DISARM: nothing to judge
    assert bringup.duty_zero_sample(s, "tx_cut", 1, None).host_ns == 40  # an expiry has no frame to wait for


@pytest.mark.parametrize("kind", ["tx_cut", "expiry", "disarm"])
def test_a_scenario_records_its_software_timeline_without_aborting_on_the_expected_stop(bench, kind):
    session = bringup.Session(bench, 1.0)
    res = bringup.run_scenario(bench, session, kind, 0.8)
    assert res["result"] == "ok" and res["rolling_confirmed"], json.dumps(res, default=str)  # pytest cuts a dict short
    # the event comes at the asked speed, not as the wheels pass half of it on the way up (a 0.06 m/s floor stop would
    # else be judged from 0.03 m/s), and the result says the speed it came at
    assert len(res["rate_at_event_rad_s"]) == 2 and min(res["rate_at_event_rad_s"]) > 0.9 * 0.8, res
    sw = res["software"]
    assert sw["mode_change_ms"] is not None and sw["mode_change_ms"] >= 0
    if kind == "tx_cut":
        assert res["worst_case"]["met"] and res["worst_case"]["accepted"]
        assert sw["mode_change_ms"] >= 100  # the last DRIVE's validity (cap 150 ms) runs out first
    if kind == "disarm":
        assert sw["duty_zero_ms"] is not None and sw["duty_zero_ms"] >= 0 and res["disarm_seq"] is not None
    assert bench.state.mode == Mode.DISARMED
    assert session.aborted is None


def test_the_verdict_takes_only_external_measurements():
    v = bringup.verdict("tx_cut", {"stop_time_ms": "420", "stop_distance_mm": "unavailable"}, floor=True)
    assert v["stop_time_ms"]["pass"] is True and v["stop_distance_mm"] == {"value": "unavailable", "limit": 100.0,
                                                                           "pass": None}
    assert "output_response_ms" not in v  # the link loss has no 0.1 s output-response bound (plan 3.4)
    assert bringup.verdict("disarm", {"output_response_ms": "150"})["output_response_ms"]["pass"] is False


def test_a_stand_stop_is_a_reference_against_the_threshold_never_a_pass():
    """Lead decision 2026-11-12: lifted wheels have no body inertia or floor drag."""
    v = bringup.verdict("disarm", {"stop_time_ms": "620", "stop_distance_mm": "40", "output_response_ms": "30"})
    assert v["stop_time_ms"] == {"value": 620.0, "limit": 500.0, "pass": None, "reference": "stand",
                                 "over_limit": True, "note": bringup.STAND_NOTE}
    assert v["stop_distance_mm"] == {"value": 40.0, "limit": 100.0, "pass": None, "reference": "stand",
                                     "over_limit": False}
    assert v["output_response_ms"]["pass"] is True  # the output response is judged on the stand too
    floor = bringup.verdict("disarm", {"stop_time_ms": "620"}, floor=True)
    assert floor["stop_time_ms"] == {"value": 620.0, "limit": 500.0, "pass": False}


# --- Codex impl review: the cleanup and the record are independent of what goes wrong ---

def _args(**kw):
    import argparse
    base = dict(cmd="step", wheel="both", target=0.8, yes=True, floor=False, power_switch_reachable=False,
                kind="tx_cut", rate=0.8, output_response_ms=None, stop_time_ms=None, stop_distance_mm=None)
    return argparse.Namespace(**{**base, **kw})


def test_an_interrupt_right_after_the_arm_still_disarms(bench, monkeypatch):
    """P1-1: ARM written, Ctrl-C before a new STATE (the cached one still DISARMED) -- the cleanup runs."""
    real_arm = bringup.Session.arm

    def arm_then_interrupt(self, budget_s):
        b = self.b
        b.run_until(lambda: b.state is not None and b.state.mode == Mode.DISARMED, 3.0)
        self.steer_hold, self.test_end_ns = b.state.steering_rad, time.monotonic_ns() + 10**9
        self.arm_requested = True
        b.host.request_arm(time.monotonic_ns())
        b.run_until(lambda: any(k == "ARM" for k, _t, _m in b.written.values()), 1.0)
        raise KeyboardInterrupt()

    monkeypatch.setattr(bringup.Session, "arm", arm_then_interrupt)
    res = bringup.execute(_args(), bench)
    monkeypatch.setattr(bringup.Session, "arm", real_arm)
    assert res["result"] == "aborted" and "KeyboardInterrupt" in res["why"] and res["cleanup_confirmed"] is True
    assert any(k == "DISARM" for k, _t, _m in bench.written.values())


class _FullDisk(io.StringIO):
    def write(self, s):
        raise OSError(28, "No space left on device")


def test_a_failing_record_never_stops_the_disarm(mcu_model):
    """P1-2: the record cannot be written at all -- the run and its DISARM go on."""
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    proc = subprocess.Popen([str(mcu_model), "--link", os.ttyname(slave)])
    try:
        b = bringup.Bench(PtyLink(master), _FullDisk())
        res = bringup.execute(_args(), b)
        assert res["result"] == "ok" and res["cleanup_confirmed"] and b.record_errors > 0
    finally:
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=5)
        os.close(master)
        os.close(slave)


def test_cpr_from_a_known_hand_turn(mcu_model):
    """P2-11: the model turns the left wheel two revolutions, independent of the drive; the CLI's record gives the
    counts per revolution. This checks the arithmetic, not a calibration (model and tool share the header's CPR)."""
    import yaml

    cfg = yaml.safe_load((REPO / "config" / "real" / "vehicle.yaml").read_text())
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    proc = subprocess.Popen([str(mcu_model), "--link", os.ttyname(slave), "--hand-turn-wheel", "0",
                             "--hand-turn-revs", "2", "--hand-turn-ms", "300", "--hand-turn-duration-ms", "1500"])
    try:
        b = bringup.Bench(PtyLink(master), io.StringIO())
        # on the model's own clock (its STATE time is from its start, like the hand turn's 300 + 1500 ms): a slow
        # start on a loaded host cut a fixed 2.3 s wall window short of the turn's end (9 counts short on ws1)
        assert b.run_until(lambda: b.state is not None and b.state.mcu_time_us >= 2_100_000, 15.0), b.state
        from forklift_core.plant.bringup import wheel_cpr
        from forklift_core.plant.real_vehicle import load_real_vehicle

        expected = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml").counts_per_wheel_rev[0]
        res = wheel_cpr(b.samples, (2, 0), (+1, +1))
        assert res.valid and abs(res.cpr[0] - expected) <= 2, (res, expected)
        assert cfg is not None
    finally:
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=5)
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize("raw", ["-1", "-inf", "inf", "nan", "fast"])
def test_an_invalid_external_value_never_passes(raw):
    """Codex review: only 'unavailable' or a finite value >= 0."""
    for floor in (True, False):
        with pytest.raises(ValueError):
            bringup.verdict("disarm", {"stop_time_ms": raw}, floor=floor)
    with pytest.raises(ValueError):
        bringup.verdict("disarm", {"output_response_ms": raw})


def test_an_invalid_external_value_is_refused_before_the_arm(bench):
    res = bringup.execute(_args(cmd="scenario", kind="disarm", stop_distance_mm="-150"), bench)
    assert res["result"] == "refused" and "stop_distance_mm" in res["why"]
    assert not any(k == "ARM" for k, _t, _m in bench.written.values())
