"""tools/bench_tune_hold.py: the hold auto-tune's figures, ranking and stop rules (2026-11-30, bench14 2026-12-01)."""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_tune_hold as tu  # noqa: E402


def pair(t_ms, cum, target=1000):
    return {"t": "bench_pair", "mode": "ARMED", "target": target, "mcu_time_us": t_ms * 1000, "cumulative": cum}


def state(t_ms, duty, ma=500, status=0xC0, faults=()):
    return {"mode": "ARMED", "mcu_time_us": t_ms * 1000, "duty_e4": [0, 0, duty, 0], "current_ma": [0, 0, ma, 0],
            "driver_status": [0xC0, 0xC0, status, 0xC0], "fault_flags": list(faults)}


def test_settle_allows_the_margin_past_the_deadband():
    # +300 step to 1000: reaches 1000 at 1 s, then flickers 33-34 counts off (db 30 + margin 5) for 2 s
    rows = [pair(t, 700 + 3 * t // 10) for t in range(0, 1000, 10)]
    rows += [pair(1000 + t, 1000 + (34 if (t // 10) % 2 else -33)) for t in range(0, 2000, 10)]
    a = tu.analyse(rows, 30, +1)
    assert a["settle_s"] == 0.89 and a["overshoot"] == 34  # 967 at 0.89 s is already within 30 + 5
    rows[-1] = pair(2990, 1036)  # 36 off at the end: outside db + 5
    assert tu.analyse(rows, 30, +1)["settle_s"] is None


def test_overheat_is_marked_and_ranked_last_and_chatter_after_settling():
    hot = tu.analyse([pair(0, 1000), pair(1500, 1000), state(0, 500), state(10, 500, status=0xE2)], 30, +1)
    assert tu.overheat(hot) and hot["driver"] == [0xC0, 0xE2]
    calm = tu.analyse([pair(0, 1000), pair(1500, 1000), state(0, 500), state(10, -500), state(20, 500)], 30, +1)
    assert not tu.overheat(calm) and calm["dir_changes"] == 2
    cfg = {"kp": 0.5, "kd": 0.0, "min": 0.05, "db": 30}
    s_hot = tu.score([{**hot, "overheat": True}, {**calm, "overheat": False}], cfg)
    s_calm = tu.score([{**calm, "overheat": False}, {**calm, "overheat": False}], cfg)
    assert s_hot["overheat"] and not s_calm["overheat"]
    assert min([s_hot, s_calm], key=tu.rank) is s_calm


def test_all_channels_together_is_flagged():
    a = tu.analyse([pair(0, 1000), {"mode": "ARMED", "mcu_time_us": 0, "duty_e4": [0, 0, 1, 0],
                                    "current_ma": [1600, 1700, 1800, 1900], "driver_status": [0xC0] * 4}], 30, +1)
    assert a["all_ch_jump"]


def test_the_defaults_are_bench14s():
    assert tu.BASE == {"kp": 0.5, "kd": 0.0, "min": 0.05, "db": 30} and tu.MARGIN == 5
    assert [f for f, _ in tu.PLAN] == ["min", "db", "kd", "kp"]


def test_the_stop_rules_read_the_whole_result():
    ok = {"result": "ok", "stop": "time", "aborted": None, "cleanup_confirmed": True,
          "bench_result": {"confirmed": True, "stop_reason": "end_zero"}}
    assert tu.stop_cause(0, ok) is None
    assert tu.stop_cause(0, None) == "no_result"
    assert tu.stop_cause(2, {"result": "refused", "why": "device_locked"}).startswith("refused")
    assert tu.stop_cause(0, {**ok, "bench_result": {"confirmed": False}}) == "board_result_unconfirmed"
    assert tu.stop_cause(0, {**ok, "cleanup_confirmed": False}) == "cleanup_unconfirmed"
    assert tu.stop_cause(0, {**ok, "aborted": "mode_fault"}).startswith("fault")
    assert tu.stop_cause(0, {**ok, "bench_result": {"confirmed": True, "stop_reason": "fault"}}).startswith("fault")
    for latched in ("tsd_latched", "ocp_latched"):  # a latch the run asked for: only an overheat mark
        assert tu.stop_cause(0, {**ok, "bench_result": {"confirmed": True, "stop_reason": latched}}) is None


def test_a_latched_run_is_marked_and_the_sweep_stops_on_an_unconfirmed_one(tmp_path, monkeypatch):
    t = tu.Tuner(tmp_path, tmp_path, "python", cap=0.1, step=300, seconds=6.0, max_runs=30)
    monkeypatch.setattr(tu.time, "sleep", lambda s: None)
    ok = {"result": "ok", "stop": "time", "cleanup_confirmed": True,
          "bench_result": {"confirmed": True, "stop_reason": "end_zero"}}
    results = iter([ok, {**ok, "bench_result": {"confirmed": True, "stop_reason": "tsd_latched"}},
                    {**ok, "bench_result": {"confirmed": False}}])

    def fake_run(cfg, sign):
        d = tmp_path / f"r{len(t.runs)}"
        d.mkdir()
        (d / "run.jsonl").write_text("")
        return d.name, d, 0, next(results)

    monkeypatch.setattr(t, "run_one", fake_run)
    cfg = dict(tu.BASE)
    s = t.trial(cfg)
    assert s is not None and s["overheat"]  # the latched run marks the pair
    assert t.trial(dict(cfg, min=0.07)) is None and t.stop_reason.startswith("board_result_unconfirmed")
    assert len(t.runs) == 3  # no run after the unconfirmed one


def test_a_minimum_above_the_cap_is_never_tried(tmp_path, monkeypatch):
    t = tu.Tuner(tmp_path, tmp_path, "python", cap=0.05, step=300, seconds=6.0, max_runs=30)
    tried = []
    def fake_trial(cfg):
        tried.append(cfg["min"])
        return {**cfg, "settled_both": True, "worst_settle_s": 1.0, "overheat": False, "dir_changes": 0,
                "entries": 0, "overshoot": 0}

    monkeypatch.setattr(t, "trial", fake_trial)
    summary = t.sweep()
    assert 0.03 in tried and 0.05 in tried and max(tried) <= 0.05 and summary["best"] is not None
