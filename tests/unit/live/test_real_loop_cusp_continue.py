"""Real cusp continue (lead 2026-12-06, docs/plans/2026-12-03-real-full-pipeline.md): on the real truck a return_home
cusp whose heading misses the tracker's 0.05 rad but stays within ``real_cusp_release_rad`` (0.070 rad, 4 deg; the
cusp's 3 cm / 8 mm acceptance unchanged) is held at zero, judged again on the newest tracking once the stand is
measured, and released to the next leg with a ``cusp_off_tolerance`` warning marked ``continued`` -- the user's rule
(2026-12-05): an accuracy shortfall is a warning and a record, the scenario goes on. Beyond the bound, a stall, or
another phase: the mission ends as before."""

from real_loop_rig import CuspPath, Rig

from forklift_core.live import real_run
from forklift_core.mcu_link.messages import Drive

ON = {"real_cusp_release_rad": 0.070, "real_cusp_release_phases": ("return_home",)}


def test_the_real_core_options_hold_return_home_cusps_to_four_degrees():
    opts = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)
    assert opts["real_cusp_release_rad"] == 0.070 and opts["real_cusp_release_phases"] == ("return_home",)
    assert opts["cusp_heading_hold_phases"] == ()


def test_the_tracker_holds_a_return_home_cusp_miss_only_with_the_option():
    on, off = Rig(core_options=ON), Rig()
    assert on.core.tracker_config("return_home").cusp_heading_pending_rad == 0.070
    for name in ("approach", "transport", "extract", "withdraw"):
        assert on.core.tracker_config(name).cusp_heading_pending_rad is None
    for name in ("approach", "transport", "return_home"):
        assert off.core.tracker_config(name).cusp_heading_pending_rad is None


ENDED = ("done", "failed", "cancelled", "recovery_required")


def run_until(r, cond, limit=30000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason}")


def return_cusp(yaw_c, options=ON):
    """The return backs to a cusp at x -0.6 whose sample is yawed ``yaw_c`` (0.12 -> about 0.063 rad on arrival,
    held; 0.15 -> about 0.079, beyond the bound: the tracker fails), then drives 0.6 m forward to x 0 -- long enough
    to steer the released heading out before the goal's 0.03 rad."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=options)
    r.live_legs = {"return_home": lambda rear: CuspPath(float(rear[0]), -0.6, 0.0, -1, yaw_c=yaw_c)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def warnings(r):
    return [e for e in r.events if e.get("t") == "warning"]


def test_a_return_cusp_missed_within_four_degrees_is_released_after_a_measured_stand_and_the_mission_completes():
    r = return_cusp(0.12)
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    stop = r.core.hooks.cusp_monitor().stop
    assert stop["reason"] == "cusp_pending" and 0.05 < stop["yaw_error_rad"] <= 0.070
    k, t0 = len(r.transport.sent), r.loop._t(r.now)  # noqa: SLF001
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    t_rel = r.loop._t(r.now)  # noqa: SLF001
    assert 0.5 <= t_rel - t0 <= 2.0  # the settle after the measured stand, far short of the 5 s end
    held = [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]
    assert held and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in held)  # wheels 0 to the release
    rows = list(r.core.state["cusp_releases"])  # the core's state goes back to the baseline at the mission's end
    row = rows[0]
    assert row["decision"] == "released" and row["phase"] == "return_home" and row["leg"] == 0
    assert row["stop_yaw_error_rad"] == stop["yaw_error_rad"] and abs(row["decided_yaw_error_rad"]) <= 0.070
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    w = warnings(r)
    assert [x["kind"] for x in w] == ["cusp_off_tolerance"] and w[0]["continued"] is True
    assert w[0]["yaw_error_rad"] == row["decided_yaw_error_rad"]
    assert not any(rec.branch == "emergency" for rec in r.loop.records)
    entry = r.loop.session.results[-1]
    assert entry["cusp_releases"] == rows and not r.core.state.get("cusp_releases")


def test_a_return_cusp_missed_beyond_four_degrees_ends_as_before():
    r = return_cusp(0.15)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert not r.core.state.get("cusp_releases")
    assert [x.get("continued", False) for x in warnings(r)] == [False]


def test_without_the_option_a_return_cusp_miss_ends_as_before():
    r = return_cusp(0.12, options=None)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert not r.core.state.get("cusp_releases")


def test_a_held_cusp_that_drifts_past_the_bound_before_the_decision_is_refused_and_ends():
    """Codex round 1 P1: the decision reads this tick's tracking, not the stop's -- a held 0.063 rad that reads
    0.09 at the decision is refused (the tracker's failure latched), the 5 s stand runs on and the mission ends."""
    from dataclasses import replace

    r = return_cusp(0.12)
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    trk = r.core.trackers["return_home"]
    update = trk.update
    trk.update = lambda *a, **k: replace(update(*a, **k), yaw_error_rad=0.09)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    row = r.core.state["cusp_releases"][0]
    assert row["decision"] == "refused" and row["decided_yaw_error_rad"] == 0.09
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert [x.get("continued", False) for x in warnings(r)] == [False]


def test_a_position_over_three_centimetres_at_the_decision_is_refused():
    """Codex round 2: the tracker's overshoot branch accepts 3 cm along and 3 cm across separately; the release reads
    the straight-line 3 cm (2.8 cm along and 2.0 cm across, 3.4 cm in all, is refused)."""
    from dataclasses import replace

    r = return_cusp(0.12)
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    trk = r.core.trackers["return_home"]
    update = trk.update
    trk.update = lambda *a, **k: replace(update(*a, **k), position_error_m=0.034)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.core.state["cusp_releases"][0]["decision"] == "refused"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")


class TwoCuspPath(CuspPath):
    """Three gear legs on the x axis: ``x0`` -> ``a`` backwards, ``a`` -> ``b`` forwards, ``b`` -> ``x1`` backwards;
    the two cusp samples yawed ``yaw_a`` and ``yaw_b``."""

    def __init__(self, x0, a, b, x1, yaw_a, yaw_b):
        import numpy as np

        def seg(p, q):
            return np.linspace(p, q, max(int(abs(q - p) / 0.02) + 1, 2))
        s1, s2, s3 = seg(x0, a), seg(a, b)[1:], seg(b, x1)[1:]
        xs = np.concatenate((s1, s2, s3))
        self.poses = np.column_stack((xs, np.zeros(len(xs)), np.zeros(len(xs))))
        self.poses[len(s1) - 1, 2], self.poses[len(s1) + len(s2) - 1, 2] = yaw_a, yaw_b
        self.directions = np.concatenate((np.full(len(s1), -1), np.full(len(s2), 1), np.full(len(s3), -1)))
        self.curvatures_inv_m = np.zeros(len(xs))
        self.length_m = abs(a - x0) + abs(b - a) + abs(x1 - b)
        self.expanded_nodes, self.status, self.turnaround = 1, "success", None


def test_two_released_cusps_in_one_mission_each_warn():
    """Codex round 1 P3: the warning's key is the stop's own -- two cusps released in one return each leave their
    warning (not dropped as the same kind once per mission), and the mission completes."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.live_legs = {"return_home": lambda rear: TwoCuspPath(float(rear[0]), -0.6, 0.6, 0.0, 0.12, 0.13)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [(x["kind"], x.get("continued", False), x["leg"]) for x in warnings(r)] == [
        ("cusp_off_tolerance", True, 0), ("cusp_off_tolerance", True, 1)]
    assert [row["decision"] for row in r.loop.session.results[-1]["cusp_releases"]] == ["released", "released"]


def test_the_release_tick_itself_is_a_cusp_stop_wait():
    """Codex round 3 P2: the tick the core releases on stays a wait frame -- never the plain command branch with the
    old leg's tracking (its steering) before the new leg's installing wait."""
    r = return_cusp(0.12)
    rec = run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert (rec.branch, rec.reason) == ("wait", "cusp_stop")
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_ask_whose_stand_broke_before_the_core_took_it_is_withdrawn_and_measured_again():
    """Codex round 3 P2: the stand is checked again before the core takes the ask -- broken on that tick (a sample
    moved), the ask is withdrawn and the 0.5 s settle starts over on the next measured stand."""
    r = return_cusp(0.12)
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    t_ask = r.loop._t(r.now)  # noqa: SLF001
    still = r.loop._still  # noqa: SLF001
    broken = {"n": 1}

    def still_(now_ns):
        out = still(now_ns)
        if broken["n"]:
            broken["n"] -= 1
            r.loop.stand_since_ns = None  # this tick's samples broke the stand
        return out
    r.loop._still = still_  # noqa: SLF001
    r.tick()
    assert r.core.state.get("cusp_releases") is None and r.core.real_cusp_ready is None
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.loop._t(r.now) - t_ask >= 0.5  # noqa: SLF001 -- a fresh settle on the new stand
    assert r.core.state["cusp_releases"][0]["decision"] == "released"


def test_an_obstacle_stop_during_the_ask_withholds_the_release_until_it_clears():
    """Codex follow-up round 1 P2-1: a layer stop (here the watchdog's ``layer_overdue``) on the tick the core would
    take the ask -- the obstacle side's stand, not the cusp's: the ask is withdrawn and no release is decided while it
    holds; once it clears, the settle is measured again and the release goes on."""
    r = return_cusp(0.12)
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    layer = r.core.obstacle["layer"]
    layer.watchdog = lambda now: "layer_overdue"
    for _ in range(25):  # 0.5 s of a held layer stop
        r.tick()
        assert r.core.state.get("cusp_releases") is None, "released during an obstacle stop"
        assert getattr(r.core, "real_cusp_ready", None) is None
    t_clear = r.loop._t(r.now)  # noqa: SLF001 -- the obstacle stand's last tick
    layer.watchdog = lambda now: None
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.loop._t(r.now) - t_clear >= 0.5  # noqa: SLF001 -- the settle measured again after it
    assert r.core.state["cusp_releases"][0]["decision"] == "released"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_snapshot_installing_wait_during_the_ask_withholds_the_release_until_it_clears():
    """Codex follow-up round 2 P2: the readiness wait (``wait:snapshot_installing``) holds the truck as a layer stop
    does -- the ask is withdrawn, nothing is released while it holds, and the settle is measured again after it."""
    r = return_cusp(0.12)
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    ready = r.loop._ready  # noqa: SLF001
    held = {"on": True}
    r.loop._ready = lambda now_ns, what, **kw: ("wait:snapshot_installing" if held["on"] and what == "drive"  # noqa: SLF001
                                          else ready(now_ns, what, **kw))
    leg0 = int(r.core.trackers["return_home"].leg_index)
    for _ in range(25):
        r.tick()
        assert r.core.state.get("cusp_releases") is None, "released during a readiness wait"
        assert int(r.core.trackers["return_home"].leg_index) == leg0
    t_clear = r.loop._t(r.now)  # noqa: SLF001
    held["on"] = False
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.loop._t(r.now) - t_clear >= 0.5  # noqa: SLF001
    assert r.core.state["cusp_releases"][0]["decision"] == "released"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_wait_first_seen_at_the_send_withdraws_the_ask_made_on_that_tick():
    """Codex follow-up round 3 P2: the readiness wait appears only at the send, after the ask was made on the same
    tick -- the ask is withdrawn and the settle counts again from that tick, not released on the next one."""
    r = return_cusp(0.12)
    stand, ready = r.loop._cusp_stand, r.loop._ready  # noqa: SLF001
    inject = {"on": False, "done": False}

    def stand_(now_ns, t):
        out = stand(now_ns, t)
        if not inject["done"] and getattr(r.core, "real_cusp_ready", None) is not None:
            inject["on"] = inject["done"] = True  # the ask was made this tick: the send's readiness waits
        return out
    r.loop._cusp_stand = stand_  # noqa: SLF001
    r.loop._ready = lambda now_ns, what, **kw: ("wait:layer_overdue" if inject["on"] and what == "drive"  # noqa: SLF001
                                          else ready(now_ns, what, **kw))
    rec = run_until(r, lambda rec: inject["done"])
    assert rec.reason == "wait:layer_overdue"
    t_wait = r.loop._t(r.now)  # noqa: SLF001
    inject["on"] = False
    assert getattr(r.core, "real_cusp_ready", None) is None
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.loop._t(r.now) - t_wait >= 0.5  # noqa: SLF001
    assert r.core.state["cusp_releases"][0]["decision"] == "released"


def test_a_wait_first_seen_at_the_write_gate_withdraws_the_ask():
    """Codex follow-up round 4 P2: the wait appears only at the write's gate (after the send's decision; the zero hold
    still goes out) -- the open ask is withdrawn and the settle counts again from that tick."""
    r = return_cusp(0.12)
    stand, ready, wait_now = r.loop._cusp_stand, r.loop._ready, r.loop._wait_reason_now  # noqa: SLF001
    st = {"armed": False, "decided": False, "on": False}

    def stand_(now_ns, t):
        out = stand(now_ns, t)
        if not st["armed"] and getattr(r.core, "real_cusp_ready", None) is not None:
            st["armed"] = True  # the ask was made this tick
        return out

    def wait_now_(now_ns, out):
        why = wait_now(now_ns, out)
        if st["armed"] and not st["decided"]:
            st["decided"] = st["on"] = True  # from here (the write's gate) the readiness waits, this tick only
        return why
    r.loop._cusp_stand, r.loop._wait_reason_now = stand_, wait_now_  # noqa: SLF001
    r.loop._ready = lambda now_ns, what, **kw: ("wait:layer_overdue" if st["on"] and what == "drive"  # noqa: SLF001
                                          else ready(now_ns, what, **kw))
    run_until(r, lambda rec: st["decided"])
    t_wait = r.loop._t(r.now)  # noqa: SLF001
    st["on"] = False
    assert getattr(r.core, "real_cusp_ready", None) is None
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.loop._t(r.now) - t_wait >= 0.5  # noqa: SLF001
    assert r.core.state["cusp_releases"][0]["decision"] == "released"
