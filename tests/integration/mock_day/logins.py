"""TEST ONLY: ssh logins taken out of the model-peer scan on the shared host (lead 2026-12-17). The scan refuses while
any process of this user that started after the model cannot be read; every ssh login leaves such an sshd for its whole
life and some minutes more, so the mock day waited on whoever looked at the queue. An sshd whose parent is root's own
sshd was forked by the login service: it inherits nothing of ours, so it cannot hold the model's pty. The same for the
``(sd-pam)`` helper of the user's systemd, which the first login after a quiet time starts (job 29599). Every other
process is scanned as before, and one that holds the pty (or cannot be read) still refuses. The truck's check is not
changed. Run as ``logins.py SCRIPT ARGS``: SCRIPT as __main__ with this in place."""

from __future__ import annotations

import os
import re
import runpy
import sys
from pathlib import Path

from forklift_core.live import model_peer

NAMES = ("sshd", "sshd-session")


def parent(pid) -> int:
    text = Path(f"/proc/{pid}/stat").read_text()
    return int(text[text.rindex(")") + 2:].split()[1])


def is_login(proc, pid, parent_of=parent) -> bool:
    """An unreadable doubt is no login: the scan judges it."""
    try:
        name = proc.comm(pid)
        if name == "(sd-pam)":  # the PAM helper of the user's service manager, which the system's own systemd started
            up = parent_of(pid)
            return proc.comm(up) == "systemd" and parent_of(up) == 1
        if name not in NAMES:
            return False
        up = parent_of(pid)
        return proc.uid(up) == 0 and proc.comm(up) in NAMES
    except (OSError, ValueError, IndexError):
        return False


def install() -> None:
    if getattr(model_peer.SystemProc, "mock_day_logins", False):
        return
    every = model_peer.SystemProc.pids
    model_peer.SystemProc.pids = lambda self: [p for p in every(self) if not is_login(self, p)]
    model_peer.SystemProc.mock_day_logins = True


def model_board_interval() -> None:
    """The bridge's encoder interval against the model board (tests/integration/model_board.py): this process only."""
    from forklift_core.live import real_teleop

    sys.path.append(str(Path(__file__).resolve().parents[1]))
    import model_board

    load = real_teleop.load_bridge_params
    real_teleop.load_bridge_params = lambda *a, **k: model_board.params(load(*a, **k))


def name_the_board(argv) -> None:
    """The bridge reads the board's name from USB, and a pty has none: the truck's own (truck_model_args.product)."""
    import fence
    import truck_model_args

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_mcu_link

    init, name = real_mcu_link.ReconnectingLink.__init__, truck_model_args.product()

    def named(self, *a, **k):
        k.setdefault("product_reader", lambda _fd: name)
        init(self, *a, **k)

    real_mcu_link.ReconnectingLink.__init__ = named
    fence.waive(argv[0], "the board's USB product string", f"a pty has none: {name}")


def model_port_refusal(argv) -> str | None:
    """A bridge started without the model's own port and its bench record would open the real board's."""
    at = argv.index("--device") + 1 if "--device" in argv else len(argv)
    device = argv[at] if at < len(argv) else ""
    if not re.fullmatch(r"/dev/pts/[0-9]+", device):
        return f"mock_day_not_a_pty:{device or 'none'}"
    return None if "--bench" in argv else "mock_day_no_bench_record"


if __name__ == "__main__":
    import fence

    refused = model_port_refusal(sys.argv[1:])
    if refused is not None:
        sys.exit(refused)
    install()
    fence.waive(sys.argv[1], "the model-peer scan of ssh logins", "a login's sshd and (sd-pam) cannot be read on the shared host; "
                "every other process of this user is still scanned")
    model_board_interval()
    fence.waive(sys.argv[1], "encoder_speed.dt_min_s 0.010 -> 0.008", "the model board runs on this host's clock: its STATEs are "
                "8.4-10.6 ms apart, the truck's 10.000")
    name_the_board(sys.argv[1:])
    if os.environ.get("MOCK_LIFT_PRESS") == "1":  # mock_demo.sbatch: the board whose lift is pressed by time (the truck's)
        sys.path.insert(0, os.path.dirname(os.path.abspath(sys.argv[1])))
        import teleop_bridge

        teleop_bridge.open_press_board = lambda product: True
        init = teleop_bridge.Bridge.__init__

        def bridge(self, *a, **k):  # a pty has no product string, so the bridge never sees one change and asks
            init(self, *a, **k)
            self.core.lift_open_board = True

        teleop_bridge.Bridge.__init__ = bridge
        fence.waive(sys.argv[1], "the board's product string", "the model has no USB product; the truck's allows the press")
        sys.argv = sys.argv[1:]
        sys.exit(teleop_bridge.main())
    script = os.path.abspath(sys.argv[1])
    sys.argv = sys.argv[1:]
    sys.path[0] = os.path.dirname(script)  # as python itself sets it
    runpy.run_path(script, run_name="__main__")
