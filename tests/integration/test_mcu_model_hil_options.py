"""PR 6a-2 (docs/design/2026-11-20-real-hil-6a.md 1, 6): the MCU model's HIL options -- ``--hil-plant`` (the
HIL_PLANT and OUTPUTS_LOCKED build bits together), ``--state-silent-at-ms``/``--state-silent-ms`` (STATE stops, commands
still taken), ``--accept-log`` (each frame the core handled: its prior mode and active expiry, its verdict) and
``--axis-log`` (each MCU tick's wall gap, mode, lift, steering and wheel speeds)."""

import os
import re
import shutil
import signal
import subprocess
import sys
import time
import tty
from pathlib import Path

import pytest

from forklift_core.mcu_link.framing import BODY_MAX
from forklift_core.mcu_link.messages import (
    ARM_DEGRADE,
    Arm,
    ClearFaults,
    Disarm,
    Drive,
    FaultFlag,
    LinkDecoder,
    McuState,
    StateFlag,
    encode,
)

_ENCODED_MAX = BODY_MAX + 1  # the framing module's bound on an encoded frame

REPO = Path(__file__).resolve().parents[2]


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


class Model:
    def __init__(self, exe, *args):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.proc = subprocess.Popen([str(exe), "--link", os.ttyname(self.slave), *map(str, args)])
        self.dec = LinkDecoder()
        self.raw = b""

    def states(self, seconds):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                data = os.read(self.master, 4096)
            except BlockingIOError:
                time.sleep(0.002)
                continue
            self.raw += data
            out += [r.message for r in self.dec.feed(data, time.monotonic_ns()) if isinstance(r.message, McuState)]
        return out

    def send(self, msg, seq):
        os.write(self.master, encode(msg, seq))

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
            self.proc.wait(timeout=5)
        os.close(self.master)
        os.close(self.slave)


def test_hil_plant_sets_both_build_bits(mcu_model):
    m = Model(mcu_model, "--hil-plant", 1)
    try:
        sts = m.states(0.3)
        assert sts
        assert all(s.flags & StateFlag.HIL_PLANT and s.flags & StateFlag.OUTPUTS_LOCKED for s in sts)
        assert not any(s.flags & StateFlag.COMMISSION_BUILD for s in sts)
    finally:
        m.close()


def test_hil_plant_with_a_commission_build_is_refused(mcu_model):
    m = Model(mcu_model, "--hil-plant", 1, "--commission-build", 1)
    try:
        assert m.proc.wait(timeout=5) != 0
    finally:
        m.close()


def test_the_trucks_own_words_no_estop_input_and_the_battery(mcu_model):
    """The truck's image since 2026-12-23: STATE says estop_unwired, the waiver lets it arm; PC5's battery counts."""
    m = Model(mcu_model, "--estop-waived", 1, "--battery-adc", 22536, "--duration-ms", 3000)
    try:
        st = m.states(0.5)[-1]
        assert st.flags & StateFlag.ESTOP_UNWIRED and not st.flags & StateFlag.OUTPUTS_LOCKED and st.battery_adc == 22536
    finally:
        m.close()
    m = Model(mcu_model, "--duration-ms", 3000)
    try:
        st = m.states(0.5)[-1]
        assert not st.flags & StateFlag.ESTOP_UNWIRED and st.battery_adc == 0
    finally:
        m.close()


@pytest.mark.parametrize("stall_ms, late", [(60, False), (400, True)])
def test_a_board_told_to_catch_up_runs_the_cycles_a_busy_host_kept_from_it(mcu_model, stall_ms, late):
    """The truck's own board was never late (300 min of STATEs, 2026-12-22 to 24: 10.0 ms each); the model on a loaded
    host was, by 29-32 ms, and ended runs. A stall longer than its bound is one, as before."""
    m = Model(mcu_model, "--catch-up-ms", 200, "--duration-ms", 6000)
    try:
        seen = m.states(0.3)
        assert seen
        m.proc.send_signal(signal.SIGSTOP)
        time.sleep(stall_ms / 1e3)
        m.proc.send_signal(signal.SIGCONT)
        seen += m.states(0.5)
    finally:
        m.close()
    steps = [b.mcu_time_us - a.mcu_time_us for a, b in zip(seen, seen[1:])]
    assert (max(steps) > 300_000) is late and (late or max(steps) < 20_000), max(steps)
    if not late:  # caught up: its clock is the host's again
        assert seen[-1].mcu_time_us - seen[0].mcu_time_us > 750_000 + stall_ms * 1000


def test_a_board_catching_up_takes_a_command_no_earlier_than_it_was_sent(mcu_model):
    """Taken in the first cycle caught up, a command was handled before it was written: the host's clock check said so and
    held the truck (``link:clock_rate``, the round-trip mock of 2026-12-27)."""
    m = Model(mcu_model, "--catch-up-ms", 200, "--duration-ms", 6000)
    try:
        ahead = []  # how far the host's clock is ahead of the board's, us; a late reading only makes it more
        for _ in range(20):
            ahead += [time.monotonic_ns() / 1e3 - s.mcu_time_us for s in m.states(0.01)[-1:]]
        m.proc.send_signal(signal.SIGSTOP)
        time.sleep(0.05)
        sent = time.monotonic_ns() / 1e3
        m.send(Disarm(), 4321)
        time.sleep(0.02)
        m.proc.send_signal(signal.SIGCONT)
        took = [s.mcu_time_us for s in m.states(0.5) if s.last_rx_seq == 4321]
    finally:
        m.close()
    assert ahead and took and took[0] >= sent - min(ahead), (took[:1], sent - min(ahead))


def test_state_silence_keeps_taking_commands(mcu_model, tmp_path):
    log = tmp_path / "accept.log"
    m = Model(mcu_model, "--state-silent-at-ms", 300, "--state-silent-ms", 300, "--accept-log", log)
    try:
        seen, end = [], time.monotonic() + 5.0
        while (not seen or seen[-1].mcu_time_us < 290_000) and time.monotonic() < end and m.proc.poll() is None:
            seen += m.states(0.01)
        assert seen and seen[-1].mcu_time_us >= 290_000
        time.sleep(0.1)  # inside the window (300-600 ms of the model's clock)
        m.send(Disarm(), 4321)
        seen += m.states(0.6)
        quiet = [s for s in seen if 301_000 <= s.mcu_time_us < 599_000]
        assert not quiet  # none measured in it, none queued before it sent late in it
        after = [s for s in seen if s.mcu_time_us >= 600_000]
        assert after and after[0].last_rx_seq == 4321
    finally:
        m.close()
    rows = [r.split() for r in log.read_text().splitlines()]
    took = [r for r in rows if r[1] == "4321"]
    assert took and 300_000 <= int(took[0][0]) < 600_000  # handled inside the silence


def test_accept_log_names_each_handled_frame_with_its_prior_mode(mcu_model, tmp_path):
    log = tmp_path / "accept.log"
    m = Model(mcu_model, "--accept-log", log)
    try:
        m.states(0.2)
        t_sent = time.monotonic_ns()
        m.send(Disarm(), 77)
        os.write(m.master, bytes([1]) * 96 + b"\x00")  # the poison: no frame
        m.send(ClearFaults(0x1234), 77)  # the same seq again, ignored while DISARMED
        m.send(Arm(0x1234, 1), 78)  # a wrong boot: refused
        m.send(Disarm(), 78)  # the same seq after a refusal: taken
        m.states(0.2)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    got = [(r[1], r[2], r[3]) for r in rows]
    assert got[0] == ("77", "DISARM", "accepted")
    assert got[1] == ("77", "CLEAR_FAULTS", "handled")
    assert got[2][:2] == ("78", "ARM") and got[2][2].startswith("rejected:")
    assert got[3] == ("78", "DISARM", "accepted")
    assert len(rows) == 4
    for r in rows:
        int(r[0]), int(r[4])  # MCU time, prior mode
        assert int(r[5]) == -1  # no active command while DISARMED (round 2 P3)
        assert len(r) == 8 and int(r[6]) != 0 and int(r[7]) >= t_sent  # boot id, this host's monotonic ns (10.6)


def test_a_frame_no_branch_handles_is_logged_ignored(mcu_model, tmp_path):
    from forklift_core.mcu_link.messages import McuState, Mode, RejectReason

    log = tmp_path / "accept.log"
    m = Model(mcu_model, "--accept-log", log)
    try:
        m.states(0.1)
        st = McuState(1, 2, 0, 0, Mode.DISARMED, RejectReason.NONE, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, (0,) * 4,
                      (0,) * 4, (0,) * 4, 0, 0, StateFlag(0))
        m.send(st, 55)
        m.states(0.1)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    assert rows and rows[-1][1] == "55" and rows[-1][3] == "ignored"


def test_a_frame_cut_mid_way_at_a_state_cut_is_dropped_and_the_poison_resyncs(mcu_model, tmp_path):
    """Round 3 P2: a STATE half written just before the cut (the --short-write-at-ms injection) is not finished in
    the cut; after it the poison closes the head in the host's decoder and the first new STATE decodes; a DISARM sent
    in the cut is taken."""
    log = tmp_path / "accept.log"
    m = Model(mcu_model, "--short-write-at-ms", 280, "--state-silent-at-ms", 300, "--state-silent-ms", 300,
              "--accept-log", log)
    try:
        got, end = [], time.monotonic() + 5.0
        while (not got or got[-1][1].mcu_time_us < 250_000) and time.monotonic() < end:
            got += [(time.monotonic_ns(), s) for s in m.states(0.01)]
        time.sleep(0.15)
        m.send(Disarm(), 4321)
        mid = m.states(0.2)  # inside the cut
        after = m.states(0.4)
        sts = mid + after
        # nothing measured from the injection to the end of the cut is completed (the half STATE's rest dropped)
        assert not [s for s in sts if 280_000 <= s.mcu_time_us < 600_000]
        later = [s for s in sts if s.mcu_time_us >= 600_000]
        assert later and later[0].last_rx_seq == 4321
        assert m.dec.errors == 1  # the poison closed the half frame: one overflow, no spoiled STATE
        poison = bytes([1]) * (_ENCODED_MAX + 1) + b"\x00"  # longer than any encoded frame (v4: 116)
        p = m.raw.find(poison)
        assert p >= 0  # the poison went out
        tail = [r.message for r in LinkDecoder().feed(m.raw[p + len(poison):], 0) if isinstance(r.message, McuState)]
        assert tail and tail[0].mcu_time_us >= 600_000 and tail[0] is not None
        assert tail[0].mcu_time_us == later[0].mcu_time_us  # the first STATE after the cut follows the poison at once
    finally:
        m.close()
    rows = [r.split() for r in log.read_text().splitlines() if r.split()[1] == "4321"]
    assert rows and 300_000 <= int(rows[0][0]) < 600_000


def test_the_prior_expiry_is_none_after_an_estop_ended_the_armed_command(mcu_model, tmp_path):
    """Round 3-4 P3: the e-stop comes while the ARM's command is still live; the DISARM sent once ESTOP shows is handled
    before that command's own expiry, with prior mode ESTOP and no active expiry."""
    from forklift_core.mcu_link.messages import Mode

    log = tmp_path / "accept.log"
    m = Model(mcu_model, "--estop-at-ms", 250, "--accept-log", log)
    try:
        sts, end = [], time.monotonic() + 5.0
        while (not sts or sts[-1].mcu_time_us < 180_000) and time.monotonic() < end:
            sts += m.states(0.005)
        echo = sts[-1].mcu_time_us
        m.send(Arm(sts[-1].boot_id, echo), 10)
        seen, end = [], time.monotonic() + 2.0
        while not any(s.mode == Mode.ESTOP for s in seen) and time.monotonic() < end:
            seen += m.states(0.002)
        m.send(Disarm(), 11)
        m.states(0.1)
    finally:
        m.close()
    rows = [r.split() for r in log.read_text().splitlines()]
    arm = [r for r in rows if r[1] == "10"]
    dis = [r for r in rows if r[1] == "11"]
    assert arm and arm[0][3] == "accepted"
    assert dis and int(dis[0][4]) == int(Mode.ESTOP) and int(dis[0][5]) == -1
    assert int(dis[0][0]) < echo + 200_000  # before the ARM's own command would have run out


def test_the_accept_log_keeps_the_cores_read_budget(mcu_model, tmp_path):
    """Several frames of one tick are handled in that tick, as without the log (round 1 P2-1)."""
    sts = {}
    for name, extra in (("off", ()), ("on", ("--accept-log", tmp_path / "a.log"))):
        m = Model(mcu_model, *extra)
        try:
            for i in range(40):
                m.send(Disarm(), 100 + i)
            sts[name] = m.states(0.15)
        finally:
            m.close()
    assert sts["on"][0].last_rx_seq == sts["off"][0].last_rx_seq


def test_axis_log_has_one_row_per_mcu_tick(mcu_model, tmp_path):
    log = tmp_path / "axis.log"
    m = Model(mcu_model, "--axis-log", log)
    try:
        m.states(0.3)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    assert len(rows) > 150  # about 1 kHz over 0.3 s, a loaded host allowing
    t = [int(r[0]) for r in rows]
    assert t == sorted(t)
    for r in rows:
        assert len(r) == 9  # MCU us, wall gap ns, mode, lift, steering, wheel L, R, host monotonic ns, pushed
        int(r[1]), int(r[2]), float(r[3]), float(r[4]), float(r[5]), float(r[6]), int(r[7]), int(r[8])


@pytest.mark.parametrize("option", ["--accept-log", "--axis-log"])
def test_a_log_that_cannot_be_written_ends_the_model_with_exit_4(mcu_model, option):
    """6a-2b (design 10.8): exit 0 only when every log row was written and the log closed; /dev/full refuses them."""
    m = Model(mcu_model, option, "/dev/full")
    try:
        m.states(0.1)
        m.send(Disarm(), 5)  # a handled frame: one accept-log row
        m.states(0.1)
        m.proc.send_signal(signal.SIGTERM)
        assert m.proc.wait(timeout=5) == 4
    finally:
        m.close()


def test_a_written_log_ends_the_model_with_exit_0(mcu_model, tmp_path):
    m = Model(mcu_model, "--accept-log", tmp_path / "a.log", "--axis-log", tmp_path / "x.log")
    try:
        m.states(0.1)
        m.send(Disarm(), 5)
        m.states(0.1)
        m.proc.send_signal(signal.SIGTERM)
        assert m.proc.wait(timeout=5) == 0
    finally:
        m.close()


def test_sigusr1_pushes_the_plants_axes_once(mcu_model, tmp_path):
    """6a-2b (design 2 (가)): SIGUSR1 moves the plant's lift and steering by --axis-push-lift-m / -steer-rad once,
    as an outside push; nothing else changes."""
    log = tmp_path / "axis.log"
    m = Model(mcu_model, "--axis-log", log, "--axis-push-lift-m", "0.006", "--axis-push-steer-rad", "0.025")
    try:
        m.states(0.2)
        m.proc.send_signal(signal.SIGUSR1)
        m.states(0.2)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    lift = [float(r[3]) for r in rows]
    steer = [float(r[4]) for r in rows]
    jumps = [i for i in range(1, len(lift)) if lift[i] - lift[i - 1] > 0.005]
    assert len(jumps) == 1 and abs(steer[jumps[0]] - steer[jumps[0] - 1] - 0.025) < 0.002
    assert [i for i, r in enumerate(rows) if r[8] == "1"] == jumps  # the marked tick is the jump's


def test_steer_play_logs_the_wheel_behind_the_motor_by_the_fixed_half_plays(mcu_model, tmp_path):
    """Real play PR-2b: ``--steer-play UP:DOWN:W0`` -- the plant's wheel starts W0 off the motor and stays within
    [motor - UP, motor + DOWN]; the axis log carries it as a 10th field. A steering push of 0.1 rad takes up the play:
    the wheel then sits UP below the motor."""
    log = tmp_path / "axis.log"
    m = Model(mcu_model, "--steer-play", "0.04:0.03:0.01", "--axis-log", log, "--axis-push-steer-rad", "0.1")
    try:
        m.states(0.2)
        m.proc.send_signal(signal.SIGUSR1)
        m.states(0.2)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    assert rows and all(len(r) == 10 for r in rows)
    first = rows[0]
    assert float(first[9]) == pytest.approx(float(first[4]) + 0.01, abs=1e-6)
    pushed = [i for i, r in enumerate(rows) if r[8] == "1"]
    assert pushed, "no push tick"
    after = rows[pushed[0] + 1]
    assert float(after[9]) == pytest.approx(float(after[4]) - 0.04, abs=1e-6)


def test_a_steer_play_without_its_value_refuses_the_start(mcu_model):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--steer-play"], capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 2 and "--steer-play" in r.stderr


@pytest.mark.parametrize("bad", ["0.04", "-0.01:0.03", "0.04:0.03:0.05", "0.04:0.03:-0.05", "x:y", "0.04:0.03:bad",
                                 "0.04:0.03:0.0 ", "0.04:0.03x", "0.04:0.03:0:0"])
def test_a_bad_steer_play_refuses_the_start(mcu_model, bad):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--steer-play", bad], capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 2 and "--steer-play" in r.stderr


# drive-to-spot PR-A (docs/plans/2026-12-22-drive-to-spot.md 3): a loose steering link as two branches -- the wheel
# held within [U(motor), D(motor)], U the branch the motor reaches turning up, D turning down (a play operator)
LINK = "-0.2:-0.25,0:-0.03,0.2:0.1/-0.2:-0.1,0:-0.01,0.2:0.15"


def _interp(table, q):
    pts = [tuple(map(float, p.split(":"))) for p in table.split(",")]
    (q0, w0), (q1, w1) = (pts[0], pts[1]) if q < pts[1][0] else (pts[-2], pts[-1])
    for a, b in zip(pts, pts[1:], strict=False):
        if a[0] <= q <= b[0]:
            (q0, w0), (q1, w1) = a, b
    return w0 + (w1 - w0) * (q - q0) / (q1 - q0)


def test_steer_link_holds_the_wheel_between_its_two_branches(mcu_model, tmp_path):
    """The wheel starts on the down branch at the start motor, a push up puts it on the up branch, and the axis log
    carries it as the 10th field, as --steer-play's does (the mock day's truth world reads it)."""
    up, down = LINK.split("/")
    log = tmp_path / "axis.log"
    m = Model(mcu_model, "--steer-link", LINK, "--axis-log", log, "--axis-push-steer-rad", "0.1")
    try:
        m.states(0.2)
        m.proc.send_signal(signal.SIGUSR1)
        m.states(0.2)
    finally:
        m.close()
    rows = [line.split() for line in log.read_text().splitlines()]
    assert rows and all(len(r) == 10 for r in rows)
    first = rows[0]
    assert float(first[9]) == pytest.approx(_interp(down, float(first[4])), abs=1e-6)
    pushed = [i for i, r in enumerate(rows) if r[8] == "1"]
    assert pushed, "no push tick"
    after = rows[pushed[0] + 1]
    q = float(after[4])
    assert float(after[9]) == pytest.approx(min(max(float(first[9]), _interp(up, q)), _interp(down, q)), abs=1e-6)
    assert float(after[9]) == pytest.approx(_interp(up, q), abs=1e-6)  # 0.1 rad up from the start takes up the band


@pytest.mark.parametrize("bad", ["", "0:0", "0:0/", "0:0,0.1:0.1/0:0", "0.1:0,0:0/0:0,0.1:0.1",
                                 "0:0.1,0.1:0.2/0:0,0.1:0.1", "0:0,0.1:0.1/0:0,0.1:x", "0:0,0.1:0.1/0:0,0.1:0.1/0:0",
                                 "0:0,0.1:0.1/0:0.05,0.1:0.11", "-0.1:-0.1,-0.05:-0.05,0:-0.0001,0.0005:0.0006,0.001:0.0009,0.1:0.0999/-0.1:-0.1,0.1:0.1", "0:0,0.1:0.1,0.2:0.1/0:0.1,0.1:0.2,0.2:0.3"])
def test_a_bad_steer_link_refuses_the_start(mcu_model, bad):
    """Two tables of 2-8 points, each strictly increasing in the motor angle and the wheel, the up branch never above
    the down one over |q| <= 0.54 rad, the mechanism (crossing beyond the knots, Codex A P2-3)."""
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--steer-link", bad], capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 2 and "--steer-link" in r.stderr


def test_wheel_friction_refuses_bad_values(mcu_model):
    """--wheel-friction (what it holds: test_plant.c)."""
    for bad in ("0.06", "0:0.06", "0.06:1.0", "0.06:0.08:x", "0.06:0.08:0.07", "0.06:0.08:-0.01",
                "0.06:0.08:0.03:0", "0.06:0.08:0.03:1.5", "0.06:0.08:0.03:0.1:x"):
        got = subprocess.run([str(mcu_model), "--link", "/dev/null", "--wheel-friction", bad], capture_output=True,
                             text=True, timeout=5)
        assert got.returncode == 2 and "--wheel-friction" in got.stderr, bad


def test_steer_friction_starts_where_told_and_refuses_bad_values(mcu_model, tmp_path):
    """--steer-start-rad puts the motor there, --steer-friction is taken beside a link (what it holds: test_plant.c)."""
    log = tmp_path / "axis.log"
    m = Model(mcu_model, "--steer-link", LINK, "--steer-friction", "0.41:0.22:0.25", "--steer-start-rad", "-0.09",
              "--axis-log", log)
    try:
        m.states(0.2)
    finally:
        m.close()
    first = log.read_text().splitlines()[0].split()
    assert float(first[4]) == pytest.approx(-0.09, abs=1e-6)
    assert float(first[9]) == pytest.approx(_interp(LINK.split("/")[1], -0.09), abs=1e-6)  # on the down branch there
    for bad in (["--steer-friction", "0.4"], ["--steer-friction", "0.4:1.0"], ["--steer-friction", "0.4:0.2:x"],
                ["--steer-start-rad", "9"]):
        got = subprocess.run([str(mcu_model), "--link", "/dev/null", *bad], capture_output=True, text=True, timeout=5)
        assert got.returncode == 2 and bad[0] in got.stderr


def test_steer_link_and_steer_play_refuse_together(mcu_model):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--steer-link", LINK, "--steer-play", "0.04:0.03"],
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "--steer-link" in r.stderr


@pytest.mark.parametrize("bad", ["0.53", "0:0.66", "0.53:0", "x:y", "0.53:0.66:1", "0.53:0.66:0.01:2", "0.53:0.66:"])
def test_a_bad_steer_link_geometry_refuses_the_start(mcu_model, bad):
    """Codex plan r2 P1-4: with --steer-link the encoders roll on the wheel's path (the split is test_plant's
    steer_link_branches_and_rolling); its geometry is two lengths."""
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--steer-link", LINK, "--steer-link-geometry", bad],
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "--steer-link-geometry" in r.stderr


@pytest.mark.parametrize("args", [["--steer-link-geometry", "0.53:0.66"],
                                  ["--steer-link", LINK, "--steer-link", LINK],
                                  ["--steer-link", LINK, "--steer-link-geometry", "0.53:0.66",
                                   "--steer-link-geometry", "0.5:0.6"]])
def test_a_lone_geometry_or_a_repeated_link_option_refuses_the_start(mcu_model, args):
    """Codex A P2-2: never silently ignored or half-used."""
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", *args], capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "--steer-link" in r.stderr



@pytest.mark.parametrize("bad", ("0.04:0.02:0.04:0.06:8.0", "0.04:0.02:0.04:0.06:8.0:x", "-0.1:0.02:0.04:0.06:8.0:0.4",
                                 "0.04:0.02:0.04:1.2:8.0:0.4", "0.04:0.02:0.04:0.06:-1:0.4"))
def test_a_bad_wheel_load_refuses_the_start(mcu_model, bad):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--wheel-load", bad], capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "--wheel-load" in r.stderr


def test_the_two_models_of_the_drive_wheels_are_not_given_together(mcu_model):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", "--wheel-friction", "0.06:0.09",
                        "--wheel-load", "0.02:0.02:0:0:0:0"], capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "give one" in r.stderr


def test_the_wheels_turn_as_one_only_under_friction(mcu_model):
    for args in (("--wheel-together", "1"), ("--wheel-friction", "0.06:0.09", "--wheel-together", "2")):
        r = subprocess.run([str(mcu_model), "--link", "/dev/null", *args], capture_output=True, text=True, timeout=10)
        assert r.returncode == 2 and "--wheel-together" in r.stderr
    for args in (("--wheel-friction", "0.06:0.09", "--wheel-give", "0.5"), ("--wheel-friction", "0.06:0.09", "--wheel-together", "1", "--wheel-give", "0")):
        r = subprocess.run([str(mcu_model), "--link", "/dev/null", *args], capture_output=True, text=True, timeout=10)
        assert r.returncode == 2 and "--wheel-give" in r.stderr


def _board(name):
    """``name``'s value in the truck's board_config.c."""
    text = (REPO / "firmware/boards/weact_h743/src/board_config.c").read_text()
    return float(re.search(rf"c\.{name}(?:\[ch\])? = ([0-9.]+)f?;", text)[1])


@pytest.mark.parametrize("over", [-1.0, 1.0])
def test_a_drive_motors_current_faults_at_the_boards_limit(mcu_model, over):
    """At 5 A, half the truck's limit, a mock day ended on 2026-12-25 where the truck would have driven on."""
    m = Model(mcu_model, "--wheel-friction", "0.06:0.09:0.03:0.15", "--wheel-current-at-ms",
              f"L:0:{_board('overcurrent_a') + over}")
    try:
        s = m.states(0.4)[-1]
        m.send(Arm(s.boot_id, s.mcu_time_us, ARM_DEGRADE), 9)
        got = m.states(0.12)
        assert any(x.fault_flags & FaultFlag.OVERCURRENT_L for x in got) == (over > 0), got[-1]
    finally:
        m.close()


def test_sigusr2_holds_the_loaded_wheels_too(mcu_model, tmp_path):
    """SIGUSR2 stands the drive wheels whatever the duty, --wheel-load's as well, and the next one lets them go."""
    m = Model(mcu_model, "--wheel-load", "0.04:0.04:0:0:0:0")
    seq = [10]

    def drive(seconds):
        end, sts = time.monotonic() + seconds, []
        while time.monotonic() < end:
            sts += m.states(0.03)
            s = sts[-1]
            m.send(Drive(*((rate[0],) * 2), 0.0, 0.0, 150, True, s.arm_gen, s.boot_id, s.mcu_time_us), seq[0])
            seq[0] += 1
        return sts

    rate = [0.0]
    try:
        s = m.states(0.4)[-1]
        m.send(Arm(s.boot_id, s.mcu_time_us, ARM_DEGRADE), 9)
        drive(0.2)
        rate[0] = 1.0  # duty 0.1: held, 3.6 A, under the board's 10 A
        rolling = drive(0.5)
        assert rolling[-1].wheel_count_left - rolling[0].wheel_count_left > 300
        m.proc.send_signal(signal.SIGUSR2)
        held = drive(0.6)[5:]
        assert abs(held[-1].duty_e4[0]) > 900  # the duty is on
        assert {(x.wheel_count_left, x.wheel_count_right) for x in held} == {
            (held[0].wheel_count_left, held[0].wheel_count_right)}
        m.proc.send_signal(signal.SIGUSR2)
        again = drive(0.5)
        assert again[-1].wheel_count_left - again[0].wheel_count_left > 300
    finally:
        m.close()


@pytest.mark.parametrize("args", (("--wheel-wall", "0.06"), ("--wheel-load", "0.04:0.02:0:0:0:0", "--wheel-wall", "0"),
                                  ("--wheel-load", "0.04:0.02:0:0:0:0", "--wheel-wall", "x")))
def test_a_bad_wheel_wall_refuses_the_start(mcu_model, args):
    r = subprocess.run([str(mcu_model), "--link", "/dev/null", *args], capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "--wheel-wall" in r.stderr


def test_the_board_ends_with_the_killed_test_that_started_it(mcu_model):
    """2026-12-31: a HIL test cut off left its board running for 7 h 40 min; nothing of the test was left to end it."""
    master, slave = os.openpty()
    tty.setraw(slave)
    starter = subprocess.Popen([sys.executable, "-c", "import subprocess, sys, time; subprocess.Popen(sys.argv[1:]); time.sleep(60)",
                                str(mcu_model), "--link", os.ttyname(slave)])
    try:
        assert os.read(master, 1)  # the board speaks
        os.close(slave)
        starter.kill()
        starter.wait(5.0)
        end = time.monotonic() + 10.0
        with pytest.raises(OSError):  # EIO: nobody holds the other side any more
            while time.monotonic() < end:
                os.read(master, 4096)
    finally:
        starter.kill()
        os.close(master)
