"""tools/hwday/teleop_cycle_summary.py: the armed loop timing read back from a bridge record."""

import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("teleop_cycle_summary", ROOT / "tools/hwday/teleop_cycle_summary.py")
tcs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tcs)
MS = 1_000_000


def rows():
    yield json.dumps({"t": "header", "kernels": {"mode": "numba"}})
    t = 0
    for i, (gap, armed) in enumerate([(20, False), (90, False), (20, True), (45, True), (50, True), (20, True),
                                      (60, True), (20, False), (20, False), (45, True)]):
        t += gap * MS
        r = {"now_ns": t, "cycle_gap_ms": gap, "armed": armed, "cycle_start_ns": t}
        if i == 3:
            r["scan"] = {"install": {"n": 2, "arcs": [34, 34], "wall_ms": 41.5, "cpu_ms": 40.0, "dirs": [1, -1]}}
        yield json.dumps(r)
    yield json.dumps({"t": "tx_refused", "now_ns": t})
    yield "{broken"


def test_armed_cycles_only_and_the_1s_window_resets_on_disarm():
    out = tcs.summarize(rows())
    assert out["kernels"] == "numba"
    # the 90 ms gap before arming is not counted; the disarming cycle (20 ms, armed false) is
    assert out["armed_cycles"] == 7 and out["cycle_gap_ms_max"] == 60
    assert out["over_40ms"] == 4 and out["over_40ms_in_1s_max"] == 3  # 45, 50, 60 inside one armed second
    assert out["armed_cycle_interval_ms_max"] == 60.0  # not across the disarmed gap
    assert out["installs"] == 2 and out["install_arcs_max"] == 34 and out["install_cycle_wall_ms_max"] == 41.5
    assert out["broken_lines"] == 1


def test_the_cycle_a_stop_disarms_in_still_counts():
    # loop_slow records armed false on the cycle whose gap made the third slow one (Codex r1 P3)
    def recs():
        t = 0
        for gap, armed in [(20, True), (55, True), (50, True), (90, False), (20, False)]:
            t += gap * MS
            yield json.dumps({"now_ns": t, "cycle_gap_ms": gap, "armed": armed})
    out = tcs.summarize(recs())
    assert out["cycle_gap_ms_max"] == 90 and out["over_40ms_in_1s_max"] == 3


def test_the_install_bench_bundles_are_the_real_steering_tables_and_its_scene_publishes_a_layer():
    spec = importlib.util.spec_from_file_location("permit_install_bench", ROOT / "tools/hwday/permit_install_bench.py")
    pib = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pib)
    from forklift_core.safety.teleop_drive import TeleopLimits

    permit, veh = pib.build_permit()
    counts = {k: len(v) for k, v in pib.bundles(veh, TeleopLimits().curvature_margin_inv_m).items()}
    assert counts == {"straight": 3, "half": 18, "one_end": 34, "end_to_end": 65}
    assert permit.snapshot is not None
