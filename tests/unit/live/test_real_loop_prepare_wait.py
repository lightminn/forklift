"""What a mission that stays in ``preparing`` waits on is in the console's status and the run's record (mock day
2026-12-17: 900 s of ``preparing`` with the permit OFF and no reason shown)."""

from real_loop_rig import Rig


def rig():
    r = Rig(frames=True, operator="confirm_all", reloc=True, real_layer=True)
    r.emitted, plain = [], r.loop._emit  # noqa: SLF001
    r.loop._emit = lambda row: (r.emitted.append(row), plain(row))[1]  # noqa: SLF001
    r.start()
    r.tick(30)
    return r


def wait(r):
    return r.loop.real_status(r.now)["prepare_wait"]


def test_a_preparation_without_its_planning_grid_says_so_after_five_seconds():
    r = rig()
    assert wait(r) is None  # no mission
    r.loop._planning_ready = lambda: False  # noqa: SLF001
    r.submit()
    r.tick(200)
    assert r.core.commands.status in ("accepted", "preparing") and wait(r) is None  # a plan's ordinary time
    r.tick(100)
    w = wait(r)
    assert w["on"] == "planning_grid" and w["dropped"] == 0 and 5.0 <= w["since_s"] < 7.0
    rows = [x for x in r.emitted if x["t"] == "prepare_wait"]
    assert len(rows) == 1 and rows[0]["on"] == "planning_grid" and rows[0]["mission_id"] == r.core.commands.mission_id
    r.tick(600)
    assert len([x for x in r.emitted if x["t"] == "prepare_wait"]) == 2  # one row every 10 s, not one a tick


def test_the_plans_dropped_by_a_new_correction_are_counted():
    r = rig()
    plain, drops = r.core.abandon_jobs, []
    r.core.abandon_jobs = lambda t: (drops.append(t), plain(t))[1]
    r.core.job_hold = lambda *a, **k: __import__("types").SimpleNamespace(hold=True)  # the plan never comes back
    r.submit()
    for i in range(300):
        r.slam.correction = (0.04 * (i // 50), 0.0, 0.0)  # past the stand's width
        r.tick()
    w = wait(r)
    assert drops and w["dropped"] == len(drops)


def test_a_running_mission_shows_no_preparation_wait():
    r = rig()
    r.submit()
    for _ in range(600):
        r.tick()
        if r.core.commands.status == "running":
            break
    assert r.core.commands.status == "running" and wait(r) is None


def test_the_wait_is_gone_in_the_tick_the_plan_is_taken():
    """Codex: the adoption publishes the status in its own tick, after a wait past 5 s."""
    r = rig()
    ready, r.loop._planning_ready = r.loop._planning_ready, lambda: False  # noqa: SLF001
    r.submit()
    r.tick(300)
    assert wait(r) is not None
    r.loop._planning_ready = ready  # noqa: SLF001
    plain, seen = r.loop.real_status, []
    r.loop.real_status = lambda n: (lambda s: (seen.append((r.core.commands.status, s["prepare_wait"])), s)[1])(plain(n))
    for _ in range(400):
        r.tick()
        seen.append((r.core.commands.status, wait(r)))
        if r.core.commands.status == "running":
            break
    assert r.core.commands.status == "running"
    assert all(w is None for status, w in seen if status == "running")
