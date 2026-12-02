"""The bench image's pure rules (bench console plan A1a, mcu-link contract 8): the names, the BENCH_SET a run builds,
the defaults pinned to board_config.c, the image told by its exact suffix, and every bench image kept out of gates."""

import re
from pathlib import Path

import pytest

from forklift_core.mcu_link.messages import BENCH_BYPASS_KNOWN, BenchBypass
from forklift_core.plant import bench_limits as bl
from forklift_core.plant import judgement

REPO = Path(__file__).resolve().parents[3]
BOARD = (REPO / "firmware" / "boards" / "weact_h743" / "src" / "board_config.c").read_text()
DRIVE_H = (REPO / "firmware" / "core" / "include" / "fw" / "drive.h").read_text()
BENCH5 = "forklift-mcu commission OPEN v0-1-gabcdefabcdef rec=1f4207f4 lim=lr1 bench16"


def test_the_names_are_the_firmware_bits_and_nothing_stops_less():
    assert bl.BENCH_BYPASS_BITS == {"steer_range": int(BenchBypass.STEER_RANGE),
                                    "lift_range": int(BenchBypass.LIFT_RANGE),
                                    "kth_invalid": int(BenchBypass.KTH_INVALID),
                                    "progress_watch": int(BenchBypass.PROGRESS_WATCH),  # bench10
                                    "kth_zero": int(BenchBypass.KTH_ZERO),  # bench10
                                    "driver_fault": int(BenchBypass.DRIVER_FAULT),  # bench11
                                    "wheel_jump": int(BenchBypass.WHEEL_JUMP)}  # bench15
    assert sum(bl.BENCH_BYPASS_BITS.values()) == BENCH_BYPASS_KNOWN
    assert re.search(r"#define DRIVE_BENCH_STEER_RANGE \(1u << 0\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_LIFT_RANGE \(1u << 1\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_KTH_INVALID \(1u << 2\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_PROGRESS_WATCH \(1u << 3\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_KTH_ZERO \(1u << 4\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_DRIVER_FAULT \(1u << 5\)", DRIVE_H)
    assert re.search(r"#define DRIVE_BENCH_WHEEL_JUMP \(1u << 6\)", DRIVE_H)  # bench15
    assert bl.parse_bench_bypass("steer_range, steer_range") == ("steer_range",)
    for stopping in ("overcurrent", "current_sense", "estop", "expiry", "iwdg", "cycle_overrun", "driver"):
        with pytest.raises(bl.LimitRefused):
            bl.parse_bench_bypass(stopping)


def test_the_defaults_are_the_open_commissioning_builds():
    assert "c.commission_duty_max_e4[ch] = 1500;" in BOARD and "c.commission_time_ms[ch] = 2000;" in BOARD
    assert "commission_duty_max_e4[DRIVE_CH_R] = 10000;" in BOARD
    assert "commission_time_ms[DRIVE_CH_R] = 0x7FFFFFFFu / 1000u;" in BOARD
    assert bl.BENCH_DEFAULT_DUTY_E4 == (10000, 10000, 1500, 1500)
    assert bl.BENCH_DEFAULT_TIME_MS == (2147483, 2147483, 2000, 2000)


def test_a_bench_ask_builds_its_bench_set():
    a = bl.BenchAsk(2, ("steer_range",), 0.25, 30.0)
    assert a.bypass == int(BenchBypass.STEER_RANGE) and a.overrides()
    assert a.duty_max_e4() == (10000, 10000, 2500, 1500) and a.time_ms() == (2147483, 2147483, 30000, 2000)
    assert not bl.BenchAsk(2, (), None, None).overrides()
    assert bl.bench_refusal(bl.BenchAsk(0, ("steer_range",), None, None))
    assert bl.bench_refusal(bl.BenchAsk(2, ("lift_range",), None, None))
    assert bl.bench_refusal(bl.BenchAsk(2, (), 0.0, None)) and bl.bench_refusal(bl.BenchAsk(2, (), None, 3000.0))
    assert bl.bench_refusal(bl.BenchAsk(3, ("lift_range",), 0.3, 10.0)) is None


def test_the_bench_image_is_told_by_its_exact_suffix():
    assert bl.bench_image(BENCH5)
    for other in ("forklift-mcu commission OPEN v rec=1 lim=lr1",
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench4",
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench5",  # A1a's generation (plan 4.2 A1b-1)
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench6",  # A1b-1's generation (plan 4.3 A1b-2)
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench7",  # A1b-2's: no MT source (plan 4.5 A1c)
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench8",  # A1c's: no KTH-invalid bit (plan 4.6 A2)
                  "forklift-mcu commission OPEN diag-fw-bench-2 rec=1f4207f4 lim=lr1 bench3",
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench12",  # bench12's: the slow 1.2 V/us slew
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench13",  # bench13's: no drv_cfg (BENCH_SET 52 bytes)
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench14x",
                  "forklift-mcu commission OPEN v rec=1 lim=lr1 bench15",  # bench15's: BENCH_SET 53 bytes, no run limit
                  "forklift-mcu normal OPEN v rec=1 lim=lr1 bench16", None):
        assert not bl.bench_image(other), other
    assert bl.any_bench_image("forklift-mcu commission OPEN v rec=1 lim=lr1 bench4")


@pytest.mark.parametrize("product", [BENCH5, "forklift-mcu commission OPEN v rec=1 lim=lr1 bench4",
                                     "forklift-mcu commission OPEN v rec=1 lim=lr1 bench"])
def test_every_bench_image_stays_out_of_gates(product):
    """A run on any bench generation is no gate evidence, a run without any override included (plan A1a)."""
    assert judgement.diagnostic_image(product)


def test_other_images_keep_their_gate_reading():
    assert not judgement.diagnostic_image("forklift-mcu commission OPEN v rec=1 lim=lr1")
    assert not judgement.diagnostic_image("forklift-mcu commission OPEN v rec=1 lim=lr1 sa1")
    assert judgement.diagnostic_image("forklift-mcu commission OPEN diag-commission-unlimited-1 rec=1 lim=lr1")
    assert not judgement.diagnostic_image(None)


def test_the_models_product_line_is_read_under_a_deadline():
    """The model says its product on its first stdout line; an old model says nothing and keeps running, so the read
    has a deadline (bench console plan 4.5 A1c decision 2)."""
    import os
    import time

    r, w = os.pipe()
    try:
        os.write(w, b"product: forklift-mcu commission OPEN model rec=00000000 lim=lr1 bench16\n")
        got = bl.read_model_product(r, 0.5)
        assert got == "forklift-mcu commission OPEN model rec=00000000 lim=lr1 bench16" and bl.bench_image(got)
    finally:
        os.close(r)
        os.close(w)
    r, w = os.pipe()
    try:
        t0 = time.monotonic()
        assert bl.read_model_product(r, 0.3) is None  # silent and alive: the deadline ends it
        assert time.monotonic() - t0 < 1.0
        os.write(w, b"something else\n")
        assert bl.read_model_product(r, 0.3) is None  # not a product line
    finally:
        os.close(r)
        os.close(w)
    r, w = os.pipe()
    os.close(w)
    try:
        assert bl.read_model_product(r, 0.3) is None  # the model ended
    finally:
        os.close(r)


def test_a_reported_only_driver_fault_is_no_verdict_failure():
    from forklift_core.mcu_link.messages import FaultFlag
    from forklift_core.plant import bench_session as bs

    flags = FaultFlag.DRIVER_FAULT_M | FaultFlag.STEER_OUT_OF_RANGE
    assert bs.unexpected_faults(flags, 2, ("steer_range", "driver_fault")) == ()  # bench11: reported, not latched
    assert bs.unexpected_faults(flags, 2, ("steer_range",)) == ("DRIVER_FAULT_M",)  # kept on: counted
    assert bs.unexpected_faults(FaultFlag.DRIVER_FAULT_L, 2, ("driver_fault",)) == ("DRIVER_FAULT_L",)  # not this axis


def test_the_trapezoid_goes_up_holds_and_comes_down_and_never_sends_zero():
    # user 2026-11-30: duty 0.5 at once reset the Jetson -- up at 0.5 duty a second, held, down to the end
    assert bl.RAMP_RATE_PER_S == 0.5
    assert bl.ramp_time_s(0.5, 10.0) == 1.0 and bl.ramp_time_s(-0.2, 10.0) == 0.4
    assert bl.ramp_time_s(0.5, 1.05) == 0.5  # a short run: a triangle over what is sent (the run less 50 ms)
    assert bl.ramp_time_s(0.5, 10.0, asked=2.0) == 2.0 and bl.ramp_time_s(0.5, 10.0, asked=0.0) == 0.0
    assert bl.trapezoid_e4(5000, 0.0, 9.0, 1.0) == 1  # the first command is a non-zero one
    assert bl.trapezoid_e4(-5000, 0.0, 9.0, 1.0) == -1
    assert bl.trapezoid_e4(5000, 0.5, 9.0, 1.0) == 2500  # going up
    assert bl.trapezoid_e4(5000, 5.0, 5.0, 1.0) == 5000  # held
    assert bl.trapezoid_e4(5000, 9.5, 0.25, 1.0) == 1250  # coming down
    assert bl.trapezoid_e4(5000, 9.9, 0.0, 1.0) == 1  # its last command: never zero (the board's end makes it)
    assert bl.trapezoid_e4(5000, 0.0, 9.0, 0.0) == 5000  # off
    assert bl.trapezoid_e4(0, 0.5, 9.0, 1.0) == 0


def test_the_bench_defaults_turn_every_soft_check_off_and_limits_follow_the_run():
    # user 2026-11-30: the operator sets axis, mode, duty or cap, time and target -- the rest is automatic or off
    assert bl.auto_bench_bypass(2, 0) == ("steer_range", "progress_watch", "kth_zero", "driver_fault", "kth_invalid")
    assert bl.auto_bench_bypass(2, 1) == ("steer_range", "progress_watch", "kth_zero", "driver_fault")  # KTH-measured
    assert bl.auto_bench_bypass(3, 1) == ("lift_range", "progress_watch", "kth_zero", "driver_fault")
    assert bl.auto_bench_bypass(0, 2) == ("progress_watch", "driver_fault", "wheel_jump")  # bench15
    assert bl.auto_bench_bypass(2, 1, checks_on=("steer_range",)) == ("progress_watch", "kth_zero", "driver_fault")
    assert bl.auto_limits(0.25, 30.0) == (0.25, 31.0)
    assert bl.auto_limits(-0.12345, None) == (0.1235, None)
    assert bl.auto_limits(None, 1e9)[1] == bl.BENCH_TIME_MAX_MS / 1000.0
    assert bl.parse_checks_on("steer_range, enc_stuck") == ("steer_range", "enc_stuck")
    with pytest.raises(bl.LimitRefused):
        bl.parse_checks_on("overcurrent")
