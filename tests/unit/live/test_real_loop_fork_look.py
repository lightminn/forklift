"""The transport with the forks' height told by the camera on them (docs/plans/2026-12-30-fork-height-used.md): a lift faster or slower than
its table ends where it should, the pallet is put down on a platform with the blades hanging free, and without the camera it goes on by the
time as before. The forks' true height is the fake truck's own."""

from types import SimpleNamespace

import pytest

from forklift_core.live.fork_look import ForkLook
from forklift_core.perception.fork_height import ForksSeen, Settings
from test_real_loop_raised_drop import DROP_M, heights, onto, run, supported
from test_real_loop_timed_lift import rig as timed_rig, self_checked

DOWN_M = 0.3373


class Eye(ForkLook):
    """The camera of the fake truck: what a frame taken then shows, 60 ms later. ``says(height, on_m)``: a frame's reading."""

    def __init__(self, r, says):
        self.settings, self.on, self.r, self.says = Settings(DOWN_M, (0.0, -1.0, 0.0), 1.0, 0.2), True, r, says
        self._begun, self._out, self.reads = 0, None, 0

    def step(self, now_ns, *, since_ns=0, hurry=False, driving=False, on_m=0.0):
        row = None
        if self._out is not None and now_ns - self._out["at_ns"] >= 60_000_000:
            row, self._out = {**self._out, "took_ms": 60}, None
        if self._out is None and now_ns - self._begun >= (1e8 if hurry else 5e9 if driving else 1e9) and self.on:
            self._begun, got = now_ns, self.says(self.r.mcu.lift, on_m)
            self.reads += 1
            if got is not None:
                self._out = {"at_ns": now_ns, "lens_m": got.lens_m, "why": got.why, "on_m": on_m, "over_m": got.over_m, "step_m": got.step_m}
        return row


def sees(place=0.0, platform=None):
    """The floor ``place`` m higher than the rail's end has it; a ``platform`` whose top is in sight within 4 cm of the forks."""
    def says(high, on_m):
        near = platform is not None and on_m > 0.0 and abs(high - platform) < 0.04
        return ForksSeen(DOWN_M + high + place, "", high - platform if near else None, platform if near else None)
    return says


def lifted(monkeypatch, says, drop=0.0, **mcu):
    r = (self_checked if drop else timed_rig)(monkeypatch, **mcu)
    if drop:
        onto(r, drop)
    r.loop.fork_look = eye = None if says is None else Eye(r, says)
    return r, eye


@pytest.mark.parametrize("up", [1.3, 0.7])
@pytest.mark.parametrize("place", [0.0, 0.009, -0.009])
def test_a_lift_off_its_table_ends_at_the_goal_by_the_camera(monkeypatch, up, place):
    """The camera's floor is up to a centimetre off from place to place: what counts is how it changes while the truck stands."""
    carried = {}
    for says in (None, sees(place)):
        r, _ = lifted(monkeypatch, says, up=up)
        seen = run(r)
        assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
        carried[says is None] = [h for p, h, _ in seen if p == "transport"][-1]
        assert heights(seen, "settle", "return_home")[-1] < 0.005
    goal = r.core._carry_target_m()  # noqa: SLF001
    assert abs(carried[False] - goal) < 0.006 < 0.012 < abs(carried[True] - goal)


@pytest.mark.parametrize("up, down", [(1.0, 1.0), (1.2, 0.8), (0.85, 1.2)])
def test_onto_a_platform_the_forks_stop_over_it_and_leave_from_there(monkeypatch, up, down):
    r, _ = lifted(monkeypatch, sees(0.005, DROP_M), DROP_M, up=up, down=down)
    pressed = []
    r.mcu.least = 0.0
    seen = run(r, lambda r: (supported()(r), pressed.append(r.mcu.lift <= DROP_M and r.core.ms.phase == "lower")))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert not any(pressed)  # never stood on it
    out = heights(seen, "withdraw")
    assert all(DROP_M + 0.001 <= h <= DROP_M + 0.0115 for h in out), (min(out), max(out))
    assert [(e["kind"], e["how"]) for e in r.told][1] == ("settled", "camera"), r.told
    assert heights(seen, "return_home")[-1] < 0.005


@pytest.mark.parametrize("says", [lambda high, on_m: None, lambda high, on_m: ForksSeen(None, "no_floor"),
                                  lambda high, on_m: ForksSeen(DOWN_M + high)], ids=["no frame", "no floor", "the floor alone"])
def test_a_camera_that_does_not_tell_leaves_it_to_the_time_and_the_current(monkeypatch, says):
    r, _ = lifted(monkeypatch, says, DROP_M)
    seen = run(r, supported())
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert min(heights(seen, "withdraw")) >= DROP_M - 1e-6 and heights(seen, "return_home")[-1] < 0.005


def test_a_camera_gone_wrong_for_good_ends_no_run(monkeypatch):
    """Its floor 6 cm off from half of the raise on: three short drives at the most, and on."""
    r, eye = lifted(monkeypatch, None)
    r.loop.fork_look = eye = Eye(r, lambda high, on_m: ForksSeen(DOWN_M + high + (0.06 if high > 0.04 else 0.0)))
    seen = run(r)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and eye.reads > 5
    assert heights(seen, "return_home")[-1] < 0.005


def test_the_view_says_where_the_height_is_from(monkeypatch):
    r, eye = lifted(monkeypatch, sees())
    for _ in range(400):
        r.tick()
    view = r.loop.lift_view()
    assert view["source"] == "camera" and view["height_m"] == pytest.approx(0.0, abs=0.001) and view["camera_age_s"] <= 1.5
    eye.on = False
    for _ in range(400):
        r.tick()
    assert r.loop.lift_view()["source"] == "time"
