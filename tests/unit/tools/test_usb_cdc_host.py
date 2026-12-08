"""The host's side of the USB CDC link (firmware board design 5, 'host side premises'; lead assignment after #458):
DTR is never lowered after the open, a 0x00 delimiter goes out before the first frame of every opening, ModemManager
is kept off the port by a udev rule, and the operator is told to cycle the main power when STATEs stop (no
automatic USB reset)."""

import os
import re
import sys
import termios
import tty
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import real_mcu_link as rml  # noqa: E402

from forklift_core.plant.mcu_host import HostConfig, McuLinkHost  # noqa: E402

CFG = HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=8)


def test_the_open_never_lowers_dtr_and_raises_it(monkeypatch):
    """cdc_acm raises DTR on open; the firmware drops every STATE while DTR is low. The adapter never sets the B0 speed
    (which hangs up) or clears DTR, and asks for DTR high in case it was left low."""
    calls = []
    monkeypatch.setattr(rml.os, "open", lambda *a, **k: 99)
    monkeypatch.setattr(rml.termios, "tcgetattr", lambda fd: [0, 0, termios.CS8, 0, termios.B115200,
                                                             termios.B115200, [0] * 32])
    monkeypatch.setattr(rml.termios, "tcsetattr", lambda fd, when, attrs: calls.append(("tcsetattr", list(attrs))))
    monkeypatch.setattr(rml.fcntl, "ioctl", lambda fd, req, arg=0: calls.append(("ioctl", req, arg)) or arg)
    for baud in (None, 460800):
        calls.clear()
        assert rml.open_raw("/dev/ttyACM9", baud) == 99
        attrs = next(c[1] for c in calls if c[0] == "tcsetattr")
        assert attrs[4] != termios.B0 and attrs[5] != termios.B0
        assert not any(c[0] == "ioctl" and c[1] == termios.TIOCMBIC for c in calls)
        sets = [c for c in calls if c[0] == "ioctl" and c[1] == termios.TIOCMBIS]
        assert sets and int.from_bytes(sets[0][2], sys.byteorder) & termios.TIOCM_DTR


def _pty():
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.set_blocking(slave, False)
    return master, slave


def _drain(fd):
    """Everything the pty holds: the delimiter and the frame are separate writes, and one read may return only the
    first (seen on ws1 under load)."""
    out = b""
    while True:
        try:
            chunk = os.read(fd, 256)
        except BlockingIOError:
            return out
        if not chunk:
            return out
        out += chunk


def test_the_poison_goes_right_before_the_first_frame_of_an_opening():
    """Real safety wiring design 8.1: 6a's poison drops whatever half frame the MCU holds; a listener writes nothing."""
    master, slave = _pty()
    try:
        link = rml.TtyLink(master)
        host = McuLinkHost(CFG)
        link.pump_writes(host, 1)
        assert _drain(slave) == b""  # nothing to send: not a byte, so the MCU counts no receive error
        host.request_disarm(1)
        link.pump_writes(host, 2)
        out = _drain(slave)
        assert out.startswith(rml.POISON) and len(out) > len(rml.POISON)  # the poison, then the DISARM frame
        host.request_disarm(3)
        link.pump_writes(host, 4)
        assert not _drain(slave).startswith(b"\x01" * 8)  # no second poison in this opening
    finally:
        os.close(master)
        os.close(slave)


def test_every_reopening_starts_with_the_poison():
    master, slave = _pty()
    try:
        opened = []

        def opener(path, baud):
            fd = os.dup(master)
            opened.append(fd)
            return fd

        link = rml.ReconnectingLink("/dev/fake", opener=opener)
        host = McuLinkHost(CFG)
        for k in range(2):
            link.receive(host, 10 + k)
            host.request_disarm(20 + k)
            link.transmit(host, 30 + k)
            out = _drain(slave)
            assert out.startswith(rml.POISON) and len(out) > len(rml.POISON)
            link.link.close()
            link.link = None  # as after a lost device
    finally:
        os.close(master)
        os.close(slave)


def test_a_poison_that_cannot_be_written_yet_holds_the_frame_back():
    """EAGAIN on the poison: the frame goes back to the host untouched, so a DISARM or an expiry can still drop it."""
    link = rml.TtyLink(123)
    host = McuLinkHost(CFG)
    host.request_disarm(1)
    writes = []

    def full(fd, data):
        writes.append(bytes(data))
        raise BlockingIOError

    orig = rml.os.write
    rml.os.write = full
    try:
        link.pump_writes(host, 2)
    finally:
        rml.os.write = orig
    assert writes == [rml.POISON] and link._cur is None and [o.kind for o in host._outbox] == ["DISARM"]


def test_a_poison_written_in_pieces_resumes_where_it_stopped():
    link = rml.TtyLink(123)
    host = McuLinkHost(CFG)
    host.request_disarm(1)
    writes = []

    def five(fd, data):
        writes.append(bytes(data[:5]))
        return len(writes[-1])

    orig = rml.os.write
    rml.os.write = five
    try:
        for k in range(40):
            link.pump_writes(host, 2 + k)
    finally:
        rml.os.write = orig
    out = b"".join(writes)
    assert out.startswith(rml.POISON) and len(out) > len(rml.POISON) and out.count(rml.POISON) == 1


def test_the_poison_is_6as():
    sys.path.insert(0, str(REPO / "tools"))
    import real_loop_transport

    assert rml.POISON == real_loop_transport.POISON


# --- the udev rule (deploy/udev) -----------------------------------------------------------------------------------

RULES = REPO / "deploy" / "udev" / "99-forklift-mcu.rules"


def test_the_udev_rule_matches_the_firmwares_usb_identity_and_keeps_modemmanager_off():
    text = RULES.read_text(encoding="utf-8")
    desc = (REPO / "firmware" / "boards" / "weact_h743" / "src" / "usb_descriptors.c").read_text(encoding="utf-8")
    vid = re.search(r"#define USB_VID 0x([0-9A-Fa-f]{4})u", desc).group(1).lower()
    pid = re.search(r"#define USB_PID 0x([0-9A-Fa-f]{4})u", desc).group(1).lower()
    rules = [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    assert rules
    for ln in rules:
        assert f'ATTRS{{idVendor}}=="{vid}"' in ln and f'ATTRS{{idProduct}}=="{pid}"' in ln
        assert 'ATTRS{product}=="forklift-mcu *"' in ln  # the build identity's prefix: never the ROM DFU or a NUCLEO
        assert 'ENV{ID_MM_DEVICE_IGNORE}="1"' in ln
    assert any('SUBSYSTEM=="tty"' in ln and 'SYMLINK+="forklift-mcu"' in ln for ln in rules)
    # D5 4.10 (lead 2026-11-15): autosuspend off for the board's USB device -- a suspend drops the MCU's TX ring
    assert any('ENV{DEVTYPE}=="usb_device"' in ln and 'ATTR{power/control}="on"' in ln for ln in rules)


def test_the_install_steps_are_written_for_the_user_to_run():
    readme = (REPO / "deploy" / "udev" / "README.md").read_text(encoding="utf-8")
    assert "sudo install -m 644 deploy/udev/99-forklift-mcu.rules /etc/udev/rules.d/" in readme
    assert "udevadm control --reload" in readme and "udevadm trigger" in readme
    assert "ID_MM_DEVICE_IGNORE" in readme and "/dev/forklift-mcu" in readme
    assert "## Undo" in readme and "sudo rm /etc/udev/rules.d/99-forklift-mcu.rules" in readme
    assert "power/control" in readme


@pytest.mark.parametrize("lowered", ["TIOCMBIC", "B0"])
def test_nothing_in_the_adapter_lowers_dtr(lowered):
    src = (REPO / "tools" / "real_mcu_link.py").read_text(encoding="utf-8")
    code = [ln.split("#")[0] for ln in src.splitlines()]
    assert not any(re.search(rf"\b{lowered}\b", ln) for ln in code)


class _Silent:
    """A device that never answers (a stalled USB stack seen from the host)."""

    tx_enabled = True

    def receive(self, host, now_ns):
        return host.tick(now_ns)

    def transmit(self, host, now_ns):
        while (f := host.next_frame(now_ns)) is not None:
            host.frame_written(f, now_ns)
        return []


def test_the_console_is_told_to_cycle_the_power_when_states_stop():
    import teleop_bridge as tb
    from forklift_core.live import real_teleop as rt

    b = tb.Bridge(_Silent())
    t0 = 1_000_000_000_000
    seen = []
    for k in range(0, 160):  # 3.2 s of cycles
        now = t0 + k * 20_000_000
        b.cycle(now)
        for _conn, msg in b.channels.take_out():
            if msg.get("t") == "state":
                seen.append((now - t0, msg.get("notes"), msg.get("guidance")))
    early = [n for t, n, _g in seen if t < 1.9e9]
    late = [n for t, n, _g in seen if t >= 2.0e9]
    # the start guidance is always there, below in its own small list (2026-12-07; user 2026-12-08: the top line is
    # for why it stopped); the hint is a note only after 2 s
    assert seen and all(g == [rt.START_GUIDANCE_TEXT] for _t, _n, g in seen)
    assert all(n is None for n in early) and late and all(n == [tb.NO_STATE_HINT] for n in late)
    assert "주 전원" in tb.NO_STATE_HINT


def test_a_disconnect_right_after_a_state_waits_two_seconds_before_the_hint():
    """Codex P3: the host forgets its receipt time on a disconnect; the bridge keeps the last one."""
    import teleop_bridge as tb
    from forklift_core.live import real_teleop as rt
    from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag, encode

    b = tb.Bridge(_Silent())
    t0 = 1_000_000_000_000
    for k in range(5):  # STATEs flow for 5 cycles
        now = t0 + k * 20_000_000
        st = McuState(1_000_000 + k * 20_000, 9, 0, 0, Mode.DISARMED, RejectReason.NONE, FaultFlag(0), 0, 0, 0.0, 0.0,
                      0.0, 0.0, (0,) * 4, (0,) * 4, (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY)
        b.host.on_bytes(encode(st, 1), now)
        b.cycle(now)
    last_rx = t0 + 4 * 20_000_000
    b.host.disconnected(last_rx + 20_000_000)
    assert b.notes(last_rx + 40_000_000) == [rt.START_GUIDANCE_TEXT]  # 40 ms after the last STATE: not yet
    assert b.notes(last_rx + 1_900_000_000) == [rt.START_GUIDANCE_TEXT]
    assert b.notes(last_rx + 2_000_000_000) == [tb.NO_STATE_HINT, rt.START_GUIDANCE_TEXT]
