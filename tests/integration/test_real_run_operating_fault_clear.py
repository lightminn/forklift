"""docs/plans/2026-12-25-clear-fault-operating.md: the firmware's own latch in an operating run. The emergency button pressed
and let go again: the board holds it until a person's press on the operating page, and the same run arms and drives anew."""

import contextlib
import json
import signal
import time

import pytest

pytest.importorskip("websockets")

from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_real_run_operating import (  # noqa: E402
    PALLET, OperatingConsole, Site, _bypass, _confirm_pallet, _confirm_start, _driving_accepted, _events, _explain,
    _moving_rows, operating)

PRESSED_MS, LET_GO_MS = 45_000, 51_000
AHEAD_M = 1.9


def test_the_emergency_button_let_go_is_cleared_on_the_operating_page(mcu_model, tmp_path):
    with operating(mcu_model, tmp_path, Site(tmp_path / "site"), duration_s=240,
                   model_args=("--estop-at-ms", str(PRESSED_MS), "--estop-release-ms", str(LET_GO_MS))) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            _driving_accepted(run, c)
            s = c.wait(lambda s: (s.get("why") or {}).get("clear"), 60)
            assert s["mode"] == "STOPPED" and s["why"]["faults"] == ["ESTOP_INPUT"] and s["mission"]["status"] != "running", s["why"]
            assert c.ask("fault_clear")["t"] == "ack"  # still pressed: the board refuses, and the page says so
            c.wait(lambda s: "ESTOP_ACTIVE" in (s.get("why") or {}).get("text", ""), 5)
            time.sleep((LET_GO_MS - PRESSED_MS) / 1000.0)
            assert c.status["why"]["clear"], c.status["why"]  # let go: the board holds it all the same
            pressed = time.monotonic_ns()
            assert c.ask("fault_clear")["t"] == "ack"
            c.wait(lambda s: not (s.get("why") or {}).get("clear"), 5)
            s = c.wait(lambda s: s.get("standing"), 10)
            print("STOOD", json.dumps({k: s.get(k) for k in ("mode", "permit", "mission", "field_recovery", "relocalize_generation")}))
            if isinstance(s.get("field_recovery"), int):  # it broke off with the forks in or near the pallet
                r = c.ask("recovery", recovery_id=s["field_recovery"], action="done")
                assert r["t"] == "ack", r
            t_end = time.monotonic() + 10
            while (r := c.ask("rearm"))["t"] != "ack":
                assert time.monotonic() < t_end, r
                time.sleep(0.3)
            assert not [w for w in _events(run.rows(), "frame_written") if w["kind"] in ("ARM", "DRIVE") and w["written_ns"] > pressed]
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s.get("standing"), 10)
            if isinstance(s.get("field_recovery"), int):  # its end asks for the truck's place anew
                c.wait(lambda s: isinstance(s.get("relocalize_generation"), int), 10)
                _confirm_start(c)
                c.wait(lambda s: s.get("relocalize_generation") is None, 10)
            for check in ("d5_pocket", "imu"):
                if check not in (c.status.get("bypassed") or []):
                    _bypass(c, check)
            # straight ahead of where the truck stands now (up to the first one's front), as far as that one was
            reg = c.ask("pallet_register", pallet_id="P-S10", pose=[PALLET[0] + AHEAD_M, PALLET[1], PALLET[2]])
            assert reg["t"] == "ack", reg
            r = _confirm_pallet(c, reg)
            assert r["t"] == "ack", (r, c.status)
            assert c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                         targets_revision=reg["targets_revision"])["t"] == "ack"
            t_end = time.monotonic() + 90
            while not [w for w in _moving_rows(run.rows()) if w["written_ns"] > pressed]:
                assert time.monotonic() < t_end, _explain(run)
                time.sleep(0.5)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        assert code == 0, _explain(run)
        print("CLEARS", [{k: e.get(k) for k in ("refused", "queued")} for e in _events(run.rows(), "fault_clear")])
