"""The runner's start relocalization phase (sim/isaac/reloc_phase.py, docs/plans/2026-10-29-start-relocalization.md
1.2 steps 3-10) on a fake engine: settle and physical validity, stationary scans, the matcher on a worker thread
under one session deadline, rescans, the estimate file and the wait for the supervisor's bridge_go."""

import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim" / "isaac"))
sys.path.insert(0, str(ROOT / "tests" / "unit" / "localization"))

import reloc_phase as P  # noqa: E402
import scan_capture as C  # noqa: E402
import test_global_match as TG  # noqa: E402

from forklift_core.localization import global_match as G  # noqa: E402
from forklift_core.localization import start_reloc as R  # noqa: E402


class FakeTruck:
    """A truck standing at ``base`` in ``grid``; its LiDAR (0.12 m behind base) reads the grid."""

    def __init__(self, grid, base, drift=(0.0, 0.0)):
        self.grid, self.base, self.drift, self.steps = grid, base, drift, 0

    def step(self):
        self.steps += 1

    def pose(self):
        x, y, yaw = self.base
        return np.array([x + self.drift[0], y + self.drift[1], 0.1]), C.quat_from_yaw(yaw)

    def cast(self, pos, q):
        yaw = C.yaw_roll_pitch(q)[0]
        laser = (pos[0] - 0.12 * math.cos(yaw), pos[1] - 0.12 * math.sin(yaw), yaw)
        ranges, _, _ = TG._scan(self.grid, laser, beams=360)
        return np.asarray(ranges, float), np.ones(len(ranges), bool)


def _inputs(tmp_path, grid, truck, target, **kw):
    engine = C.Engine(teleport=None, step=truck.step, pose=truck.pose, cast=truck.cast,
                      draw_noise=lambda rng, d: np.zeros(len(d)), ranges_from_hits=lambda d, h: d,
                      range_min_m=0.2, range_max_m=12.0, settle_z_m=0.1, laser_xyz_m=(-0.12, 0.0, 1.05))
    cfg = G.MatchConfig(yaw_step_rad=math.radians(2.0))
    defaults = dict(engine=engine, target=target, grid=grid, index=G.MapIndex(grid, cfg), match_cfg=cfg,
                    reloc_cfg=R.RelocConfig(e_min=0.8, r_max=0.9, r_struct=0.8), angle_min_rad=0.0,
                    angle_increment_rad=2 * math.pi / 360, epoch_dir=tmp_path, settle_steps=3,
                    bridge_go_timeout_s=5.0, pace_s=0.0)
    defaults.update(kw)
    return P.RelocInputs(**defaults)


_WRITERS = []  # (thread, stop) of the running test's _go_later


@pytest.fixture(autouse=True)
def _writers_end_with_their_test():
    yield
    while _WRITERS:
        thread, stop = _WRITERS.pop()
        stop.set()
        thread.join(10.0)
        assert not thread.is_alive()


def _go_later(tmp_path, delay=0.2, wait_s=120.0):
    """The bridge's side: its go, delay after the phase wrote the pose. wait_s only bounds a phase that never writes one
    (the wait holds the whole search: 10 s was too short on a slow or loaded host); past it the thread fails the test."""
    stop = threading.Event()

    def write():
        end = time.monotonic() + wait_s
        while R.read_reloc_pose(tmp_path) is None:
            if stop.wait(0.02):
                return  # the test is over: it expected no pose, or has already failed
            assert time.monotonic() < end, f"the phase wrote no reloc pose within {wait_s} s"
        time.sleep(delay)
        R.write_bridge_go(tmp_path, {"map_start_pose": R.read_reloc_pose(tmp_path)["base"]})

    thread = threading.Thread(target=write, daemon=True)
    _WRITERS.append((thread, stop))
    thread.start()


def test_a_confirmable_start_writes_its_estimate_and_waits_for_the_bridge(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    truck = FakeTruck(grid, base)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, truck, base))
    assert out["status"] == "chosen" and out["bridge_go"]["map_start_pose"] == out["estimate"]
    assert math.hypot(out["estimate"][0] - base[0], out["estimate"][1] - base[1]) <= 0.10
    saved = R.read_reloc_pose(tmp_path)
    assert saved["source"] == "matcher" and saved["base"] == out["estimate"]
    assert out["attempts"][0]["reason"] == "confirmed" and out["truth"] == pytest.approx(base, abs=1e-9)
    assert truck.steps >= 3 + 4 * 12  # the settle and the scans a LiDAR period apart


def test_a_truck_that_did_not_settle_at_its_target_is_invalid_before_any_matching(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base, drift=(0.05, 0.0)), base))
    assert out["status"] == "invalid" and out["reason"] == "not_at_target" and out["attempts"] == []
    assert R.read_reloc_pose(tmp_path) is None


class _MovingTruck(FakeTruck):
    """At its target for the first scan set, then 3 cm off: it moved after the session's input check."""

    def __init__(self, grid, base, moved_after_scans: int):
        super().__init__(grid, base)
        self.poses, self.moved_after = 0, moved_after_scans

    def pose(self):
        self.poses += 1
        if self.poses > self.moved_after:
            self.drift = (0.03, 0.0)
        return super().pose()


def test_a_truck_that_moves_after_the_first_check_is_a_valid_failure_not_invalid(tmp_path):
    # Codex B-P2d freeze review P2: plan 4.0 fixes the invalid class before any matching; a later rescan that finds
    # the truck moved is a failure of a valid session (in the denominator), never a late "invalid"
    grid = TG._grid(6.0, 4.0, [])  # symmetric: the first attempt does not confirm, so the phase rescans
    base = (2.0, 1.4, 0.0)
    truck = _MovingTruck(grid, base, moved_after_scans=C.SCANS + 1)  # the whole first scan set at the target
    out = P.run(_inputs(tmp_path, grid, truck, base,
                        match_cfg=G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000)))
    assert len(out["attempts"]) == 1 and out["status"] == "unsteady" and out["reason"] == "not_at_target"
    assert P.failure_reason(out) == "reloc_unsteady: not_at_target after 1 attempt(s)"


def test_an_ambiguous_unattended_start_needs_the_operator_after_its_rescans(tmp_path):
    grid = TG._grid(6.0, 4.0, [])  # a symmetric room: the turned twin always competes
    base = (2.0, 1.4, 0.0)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base,
                        match_cfg=G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000)))
    assert out["status"] in ("needs_operator", "failed") and len(out["attempts"]) == 3
    assert all(a["reason"] != "confirmed" for a in out["attempts"]) and R.read_reloc_pose(tmp_path) is None


def test_no_bridge_go_in_time_is_a_bridge_timeout(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, bridge_go_timeout_s=0.3))
    assert out["status"] == "bridge_timeout" and R.read_reloc_pose(tmp_path) is not None


def test_a_cancel_ends_the_phase_without_an_estimate(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    cancel = threading.Event()
    cancel.set()
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, cancel=cancel))
    assert out["status"] == "cancelled" and R.read_reloc_pose(tmp_path) is None


def test_the_epoch_record_names_every_attempt(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base))
    record = R.read_reloc_pose(tmp_path)["record"]
    assert record["attempts"][0]["reason"] == "confirmed" and "wall_s" in record["attempts"][0]
    assert json.dumps(out)  # the result is what the runner records: plain JSON


def test_each_attempt_records_every_candidate_of_the_matcher(tmp_path):
    # plan 7 F1 (B-P2d record): whether the truth is among the matcher's candidates, not only among the shown
    grid = TG._grid(*SYMMETRIC)
    base = (2.0, 1.4, 0.0)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base,
                        match_cfg=G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000)))
    for a in out["attempts"]:
        assert len(a["candidates"]) >= 2 and all(set(c) == {"base", "score", "endpoint_fraction"}
                                                 for c in a["candidates"])
    assert json.dumps(out)


def test_each_attempt_records_the_stage_time_from_the_first_scan(tmp_path):
    # Codex B-P2d tooling review P2: the shared deadline's time axis, not each attempt's own wall
    grid = TG._grid(*SYMMETRIC)
    base = (2.0, 1.4, 0.0)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base,
                        match_cfg=G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000)))
    stages = [a["stage_s"] for a in out["attempts"]]
    assert len(stages) == 3 and stages == sorted(stages) and stages[-1] >= sum(a["wall_s"] for a in out["attempts"])


def test_a_confirmation_the_session_deadline_refused_says_so(tmp_path):
    # Codex B-P2d tooling review P2: the matcher's "confirmed" that record() refused as late is no confirmation
    clock = {"t": 0.0}

    def script(console, stage):
        if stage == "matched":
            # the matcher returned a confirmation in time; the session deadline passes before record() reads it
            clock["t"] = 31.0

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script),
                        unattended=True, clock=lambda: clock["t"]))
    assert out["attempts"][0]["reason"] == "deadline" and out["status"] != "chosen"


def test_each_attempt_draws_its_own_noise(tmp_path):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 1.4, 0.0)
    asked = []
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base,
                        match_cfg=G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000),
                        noise_for=lambda a, s: asked.append((a, s))))
    assert len(out["attempts"]) == 3
    assert asked == [(a, s) for a in range(3) for s in range(C.SCANS)]  # a static rescan: new noise, same place


@pytest.mark.parametrize("out, reason", [
    ({"status": "chosen"}, None),
    ({"status": "invalid", "reason": "moved"}, "reloc_invalid_input: moved"),
    ({"status": "needs_operator", "shown": [1, 2]}, "reloc_needs_operator: 2 candidates, no operator (unattended)"),
    ({"status": "failed"}, "reloc_failed: no candidate an operator could pick"),
    ({"status": "bridge_timeout"}, "reloc_bridge_timeout: no bridge_go within the wait"),
    ({"status": "cancelled"}, "reloc_cancelled"),
    ({"status": "operator_timeout"}, "reloc_operator_timeout: no pick or retry within the operator's time"),
])
def test_every_ending_but_chosen_is_a_session_failure_reason(out, reason):
    assert P.failure_reason(out) == reason


class FakeConsole:
    """The early console's part the phase sees (B-P2c): ``service(stage)`` at every step and wait; a script acts on the
    relocalizer at a stage (the operator's pick or retry, a STOP's interrupt, a session end)."""

    def __init__(self, script=None):
        self.reloc, self.calls, self.stages, self.notes, self.state_override = None, 0, [], {}, None
        self.script = script or (lambda console, stage: None)

    def attach(self, relocalizer):
        self.reloc = relocalizer

    def note(self, **fields):
        self.notes.update(fields)

    def localizing(self):
        self.state_override = "localizing"

    def gate(self, stage):
        pass

    def service(self, stage):
        self.calls += 1
        self.stages.append(stage)
        self.script(self, stage)


SYMMETRIC = (6.0, 4.0, [])  # the turned twin always competes: never confirmed


def _symmetric(tmp_path, console, **kw):
    grid = TG._grid(*SYMMETRIC)
    base = (2.0, 1.4, 0.0)
    return _inputs(tmp_path, grid, FakeTruck(grid, base), base,
                   **{"console": console, "unattended": False,
                      "match_cfg": G.MatchConfig(yaw_step_rad=math.radians(2.0), max_nodes=5_000_000), **kw})


def test_attended_the_phase_waits_for_the_operators_pick(tmp_path):
    def pick_when_shown(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick":
            assert r.pick(r.generation, 0) == (True, "")

    _go_later(tmp_path)
    out = P.run(_symmetric(tmp_path, FakeConsole(pick_when_shown)))
    assert out["status"] == "chosen" and R.read_reloc_pose(tmp_path)["source"] == "operator"
    assert len(out["attempts"]) == 3 and out["bridge_go"] is not None


def test_a_stop_while_the_matcher_runs_drops_its_result_and_waits_for_a_retry(tmp_path):
    seen = {"stopped": False, "retried": False}

    def script(console, stage):
        r = console.reloc
        if stage == "matching" and not seen["stopped"]:
            seen["stopped"] = r.interrupt()
        elif r.state == "stopped" and stage == "stopped" and not seen["retried"]:
            seen["retried"] = r.retry(r.generation)[0]

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False))
    assert seen == {"stopped": True, "retried": True} and out["status"] == "chosen"
    assert [a["reason"] for a in out["attempts"]] == ["interrupted", "confirmed"]  # the first result never counted


def test_a_stop_between_the_matchers_return_and_the_estimate_drops_a_confirmed_result(tmp_path):
    # Codex B-P2c design P1/P2: the phase takes the STOPs queued meanwhile before it records the result
    state = {"n": 0}

    def script(console, stage):
        if stage == "matched" and state["n"] == 0:
            state["n"] = 1
            console.reloc.interrupt()

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False,
                        operator_deadline_at=time.monotonic() + 3.0))
    assert out["attempts"][0]["reason"] == "interrupted" and R.read_reloc_pose(tmp_path) is None
    assert out["status"] == "operator_timeout"  # nobody retried: the operator budget ended it


def test_a_stop_and_a_quick_retry_never_count_the_old_workers_result(tmp_path):
    # Codex B-P2c impl review P2: the old worker's result belongs to its generation, not to the retry's attempt
    seen = {"n": 0}

    def script(console, stage):
        r = console.reloc
        if stage == "matching" and seen["n"] == 0:
            seen["n"] = 1
            assert r.interrupt()
            assert r.retry(r.generation) == (True, "")  # both before the old worker returned

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False))
    assert out["status"] == "chosen"
    assert [a["reason"] for a in out["attempts"]] == ["interrupted", "confirmed"]


def test_a_stop_and_a_quick_retry_during_the_scans_drop_those_scans(tmp_path):
    # Codex B-P2c impl review round 2 P2: the scans belong to the generation they were taken for
    seen = {"n": 0}

    def script(console, stage):
        r = console.reloc
        if stage == "scan" and seen["n"] == 0 and r.state == "relocalizing":
            seen["n"] = 1
            assert r.interrupt() and r.retry(r.generation) == (True, "")

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False))
    assert out["status"] == "chosen" and [a["reason"] for a in out["attempts"]] == ["confirmed"]


def test_the_matcher_cannot_confirm_after_the_operators_time(tmp_path):
    # Codex B-P2c impl review round 2 P2: the whole budget bounds the matcher's own choice too
    clock = {"t": 0.0}

    def script(console, stage):
        if stage == "matching":
            clock["t"] = 25.0  # the matcher returns past the operator's deadline, inside its own 30 s one

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False,
                        clock=lambda: clock["t"], operator_deadline_at=20.0))
    assert out["status"] == "operator_timeout" and R.read_reloc_pose(tmp_path) is None


def test_a_pick_after_the_operators_time_is_refused_and_nothing_is_committed(tmp_path):
    # Codex B-P2c impl review P2: the operator's deadline holds for the pick itself
    clock = {"t": 0.0}
    tried = {}

    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and "pick" not in tried:
            clock["t"] = 41.0  # the operator answers a second after the deadline
            tried["pick"] = r.pick(r.generation, 0)

    out = P.run(_symmetric(tmp_path, FakeConsole(script), clock=lambda: clock["t"], operator_deadline_at=40.0,
                           pace_s=0.0))
    assert tried["pick"] == (False, "reloc_operator_timeout")
    assert out["status"] == "operator_timeout" and R.read_reloc_pose(tmp_path) is None


def test_the_stop_gate_runs_before_every_physics_step(tmp_path):
    # Codex B-P2c impl review P2: a STOP queued before a step is taken before that step
    order = []

    class GatedConsole(FakeConsole):
        def gate(self, stage):
            order.append("gate")

        def service(self, stage):
            order.append("service")

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    truck = FakeTruck(grid, base)
    real_step = truck.step
    truck.step = lambda: (order.append("step"), real_step())
    _go_later(tmp_path)
    P.run(_inputs(tmp_path, grid, truck, base, console=GatedConsole(), unattended=False))
    steps = [i for i, x in enumerate(order) if x == "step"]
    assert steps and all(order[i - 1] == "gate" for i in steps)


def test_the_operator_budget_ends_a_wait_nobody_answers(tmp_path):
    out = P.run(_symmetric(tmp_path, FakeConsole(), operator_deadline_at=time.monotonic() + 0.5))
    assert out["status"] == "operator_timeout" and R.read_reloc_pose(tmp_path) is None
    assert P.failure_reason(out) == "reloc_operator_timeout: no pick or retry within the operator's time"


def test_unattended_with_a_console_still_ends_at_the_request(tmp_path):
    out = P.run(_symmetric(tmp_path, FakeConsole(), unattended=True))
    assert out["status"] == "needs_operator"


def test_the_operators_session_end_leaves_the_phase_and_cancels_the_matcher(tmp_path):
    class End(Exception):
        pass

    def script(console, stage):
        if stage == "matching":
            raise End()

    inputs = _symmetric(tmp_path, FakeConsole(script))
    with pytest.raises(End):
        P.run(inputs)
    assert inputs.cancel.is_set() and R.read_reloc_pose(tmp_path) is None


def test_a_retry_never_reuses_a_noise_key(tmp_path):
    keys = []
    retried = {"n": 0}

    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and retried["n"] == 0:
            retried["n"] = 1
            r.retry(r.generation)
        elif r.state == "awaiting_pick" and retried["n"] == 1:
            r.pick(r.generation, 0)

    _go_later(tmp_path)
    out = P.run(_symmetric(tmp_path, FakeConsole(script), noise_for=lambda k, s: keys.append((k, s))))
    assert out["status"] == "chosen" and len(out["attempts"]) == 6
    assert len(keys) == len(set(keys)) == 6 * C.SCANS


def test_the_console_is_serviced_at_every_step_and_says_localizing_after_the_estimate(tmp_path):
    console = FakeConsole()
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    truck = FakeTruck(grid, base)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, truck, base, console=console, unattended=False))
    assert out["status"] == "chosen" and console.calls >= truck.steps and console.state_override == "localizing"
    assert console.notes["last_reason"] == "confirmed"


def test_the_frozen_settings_are_b_p1bs():
    cfg, reloc, record = P.frozen_settings(ROOT)
    assert cfg.max_work == 2_700_000_000 and cfg == G.MatchConfig(max_work=2_700_000_000)
    assert (reloc.e_min, reloc.r_max, reloc.r_struct) == (0.8, 0.95, 0.8)
    assert reloc.attempts == 3 and reloc.deadline_s == 30.0
    assert set(record) == {"match_config", "dev_choice"} and all(len(v["sha256"]) == 64 for v in record.values())


# --- F1: the operator's placed pose (docs/plans/2026-10-31-operator-placed-start.md 1.2-1.3) ------------------------------
def _place_then(action):
    """A script: place once near the truth when the candidates are shown, then ``action`` on the preview."""
    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick" and r.places == 0:
            assert r.place(r.generation, (2.2, 1.5, 0.15)) == (True, "")
        elif r.state == "place_preview" and stage == "place_preview":
            action(r)
    return script


def test_a_placed_pose_previews_and_its_confirmation_is_the_estimate(tmp_path):
    _go_later(tmp_path)
    console = FakeConsole(_place_then(lambda r: r.confirm_place(r.generation, r.preview_id)))
    out = P.run(_symmetric(tmp_path, console))
    assert out["status"] == "chosen" and R.read_reloc_pose(tmp_path)["source"] == "operator_placed"
    [place] = out["places"]
    assert place["reason"] == "confirmed" and place["click"] == [2.2, 1.5, 0.15] and "stage_s" in place
    est = out["estimate"]
    assert math.hypot(est[0] - 2.0, est[1] - 1.4) <= 0.10 and abs(est[2]) <= 0.05
    assert console.notes["preview_points"]  # the overlay drawn for the operator
    # the look-alike places the global search showed (the lead's screen aid): a count, or None without candidates
    assert console.notes["preview_twins"] is None or console.notes["preview_twins"] >= 0
    assert "preview_twins" in console.notes


def test_a_refused_placement_goes_back_to_the_candidates(tmp_path):
    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick":
            if r.places == 0:
                assert r.place(r.generation, (5.6, 3.6, 0.0)) == (True, "")  # the window holds no fit
            else:
                assert r.pick(r.generation, 0) == (True, "")

    _go_later(tmp_path)
    out = P.run(_symmetric(tmp_path, FakeConsole(script)))
    assert out["status"] == "chosen" and out["places"][0]["reason"] != "confirmed"
    assert R.read_reloc_pose(tmp_path)["source"] == "operator"


def test_a_stop_while_placing_drops_the_match(tmp_path):
    box = {}

    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick" and r.places == 0:
            r.place(r.generation, (2.2, 1.5, 0.15))
        elif r.state == "placing" and stage == "placing":
            assert r.interrupt()
        elif r.state == "stopped" and stage == "stopped":
            box["inputs"].operator_deadline_at = time.monotonic()  # nobody retries: the operator's time ends

    box["inputs"] = _symmetric(tmp_path, FakeConsole(script), operator_deadline_at=time.monotonic() + 600.0)
    out = P.run(box["inputs"])
    assert out["status"] == "operator_timeout" and out["places"][0]["reason"] == "interrupted"


def test_the_placement_settings_come_from_their_frozen_file_or_are_marked_provisional(tmp_path):
    from forklift_core.localization import local_match as LM

    cfg, record = P.place_settings(tmp_path)
    assert cfg == LM.PlaceConfig() and record == {"file": None, "provisional": True}
    f = tmp_path / P.PLACE_CONFIG
    f.parent.mkdir(parents=True)
    f.write_text('{"r_amb": 0.86, "radius_m": 2.0, "yaw_rad": 0.6, "edge_m": 0.3, "edge_rad": 0.1, "deadline_s": 10.0}')
    cfg, record = P.place_settings(tmp_path)
    assert cfg.r_amb == 0.86 and record["file"] == P.PLACE_CONFIG and len(record["sha256"]) == 64


def test_the_placements_deadline_runs_from_the_scans_start(tmp_path):
    # Codex F1 implementation review P2 5: scans that take the whole T_LOC leave no time for the match
    clock = {"t": time.monotonic()}

    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick" and r.places == 0:
            r.place(r.generation, (2.2, 1.5, 0.15))
        elif r.state == "placing" and stage == "scan":
            clock["t"] += 1.0  # every scan step a second: the scans alone pass the 10 s
        elif r.state in ("awaiting_pick", "reloc_failed") and r.places == 1 and stage in ("awaiting_pick",
                                                                                           "reloc_failed"):
            box["inputs"].operator_deadline_at = clock["t"] - 1.0  # done: end the wait (the clock stands now)

    box = {}
    box["inputs"] = _symmetric(tmp_path, FakeConsole(script), clock=lambda: clock["t"],
                               operator_deadline_at=clock["t"] + 1e6)
    out = P.run(box["inputs"])
    assert out["places"][0]["reason"] == "timeout" and out["status"] != "chosen"


def test_the_phase_gives_the_relocalizer_the_maps_extent(tmp_path):
    seen = {}

    def script(console, stage):
        seen.setdefault("bounds", console.reloc.place_bounds)

    P.run(_symmetric(tmp_path, FakeConsole(script), unattended=True))  # ends at the operator request
    assert seen["bounds"] == pytest.approx((0.0, 0.0, 6.0, 4.0))


def test_a_preview_is_never_made_after_t_loc_even_when_the_console_takes_the_time(tmp_path):
    # Codex F1 re-review P2 3: the deadline checked right before the result applies, after the console's service
    clock = {"t": time.monotonic()}

    def script(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick" and r.places == 0:
            r.place(r.generation, (2.2, 1.5, 0.15))
        elif r.state == "placing" and stage == "placed":
            clock["t"] += 11.0  # the console's service after the match takes past T_LOC
        elif r.state in ("awaiting_pick", "reloc_failed") and r.places == 1 and stage in ("awaiting_pick",
                                                                                           "reloc_failed"):
            box["inputs"].operator_deadline_at = clock["t"] - 1.0

    box = {}
    box["inputs"] = _symmetric(tmp_path, FakeConsole(script), clock=lambda: clock["t"],
                               operator_deadline_at=clock["t"] + 1e6)
    out = P.run(box["inputs"])
    assert out["places"][0]["reason"] == "timeout" and out["status"] != "chosen"


# --- the unconfirmed position check's inputs (docs/plans/2026-11-02-unconfirmed-runner.md 3.2) ---
def test_a_matcher_start_hands_on_its_search_groups_pool_and_last_scan_set(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    sink = {}
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, sink=sink))
    assert out["status"] == "chosen"
    assert out["pose_pool"] == [c["base"] for c in out["attempts"][0]["candidates"]]
    assert sink["gen_points"].shape[1] == 2 and len(sink["gen_points"]) > 30
    assert out["pose_gen_points"]["attempt"] == 0 and len(out["pose_gen_points"]["sha256"]) == 64
    assert json.dumps(out)


def test_an_operator_pick_hands_on_every_attempt_of_its_search_group(tmp_path):
    def pick_when_shown(console, stage):
        r = console.reloc
        if r.state == "awaiting_pick" and stage == "awaiting_pick":
            assert r.pick(r.generation, 0) == (True, "")

    _go_later(tmp_path)
    sink = {}
    out = P.run(_symmetric(tmp_path, FakeConsole(pick_when_shown), sink=sink))
    assert out["status"] == "chosen" and len(out["attempts"]) == 3
    assert out["pose_pool"] == [c["base"] for a in out["attempts"] for c in a["candidates"]]
    assert out["pose_gen_points"]["attempt"] == 2 and "gen_points" in sink


def test_a_retry_starts_a_new_search_group(tmp_path):
    # Codex piece 2 draft 5 P3: the generation number is not the search group; an interrupted attempt and anything
    # before a retry are not the chosen start's
    seen = {"n": 0}

    def script(console, stage):
        r = console.reloc
        if stage == "matching" and seen["n"] == 0:
            seen["n"] = 1
            assert r.interrupt()
            assert r.retry(r.generation) == (True, "")

    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, console=FakeConsole(script), unattended=False,
                        sink={}))
    assert [a["reason"] for a in out["attempts"]] == ["interrupted", "confirmed"]
    assert out["attempts"][0]["search"] != out["attempts"][1]["search"] == out["pose_search"]
    assert out["pose_pool"] == [c["base"] for c in out["attempts"][1]["candidates"]]
    assert out["pose_gen_points"]["attempt"] == 1


def test_a_placed_start_hands_on_its_search_groups_attempts(tmp_path):
    _go_later(tmp_path)
    console = FakeConsole(_place_then(lambda r: r.confirm_place(r.generation, r.preview_id)))
    out = P.run(_symmetric(tmp_path, console, sink={}))
    assert out["status"] == "chosen" and out["pose_pool"] and out["pose_gen_points"]["attempt"] == 2


def test_without_the_check_the_record_is_as_before(tmp_path):
    # Codex 2b P2-5: --start-relocalize with --pose-check off records exactly what it did
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base))
    assert not {"pose_search", "pose_pool", "pose_gen_points"} & set(out)
    assert all("search" not in a for a in out["attempts"])


# --- piece 2d: the wrong-estimate injection (docs/plans/2026-11-06-unconfirmed-validation.md 1.2) ---
@pytest.mark.parametrize("kind,want", [("shift x+1", (8.42, 1.7, 0.6)), ("shift y-2", (2.42, -10.3, 0.6)),
                                       ("turn x-1", (-3.58, 1.7, 0.6 - math.pi)), ("turn", (2.42, 1.7, 0.6 - math.pi))])
def test_an_injected_estimate_is_the_twin_hypothesis_in_the_map(kind, want):
    # Codex draft 2 P2-3: the map frame, never b o k (at 45 degrees (6, 0, 0) would be (4.24, 4.24))
    got = P.injected((2.42, 1.7, 0.6), kind)
    assert got[:2] == pytest.approx(want[:2]) and math.cos(got[2] - want[2]) == pytest.approx(1.0)


def test_a_slide_moves_the_estimate_0_35_m_along_the_map_axis_nearest_its_heading():
    assert P.injected((1.0, 2.0, 0.3), "slide") == pytest.approx((1.35, 2.0, 0.3))
    assert P.injected((1.0, 2.0, -1.4), "slide") == pytest.approx((1.0, 1.65, -1.4))
    assert P.injected((1.0, 2.0, math.pi), "slide") == pytest.approx((0.65, 2.0, math.pi))
    assert "slide" in P.INJECT_KINDS and "shift x+3" in P.INJECT_KINDS and "turn" in P.INJECT_KINDS
    with pytest.raises(ValueError):
        P.injected((0.0, 0.0, 0.0), "shift x+4")


def test_an_injection_moves_the_written_estimate_and_records_what_it_replaced(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base, inject="shift x+1"))
    assert out["status"] == "chosen"
    h = P.injected(tuple(out["inject"]["b"]), "shift x+1")
    assert out["estimate"] == pytest.approx(h) and R.read_reloc_pose(tmp_path)["base"] == pytest.approx(h)
    assert out["inject"]["kind"] == "shift x+1" and out["inject"]["h"] == pytest.approx(h)
    assert math.hypot(out["inject"]["b"][0] - base[0], out["inject"]["b"][1] - base[1]) <= 0.10
    assert json.dumps(out)


def test_no_injection_records_nothing(tmp_path):
    grid = TG._grid(*TG.ROOM)
    base = (2.42, 1.7, 0.6)
    _go_later(tmp_path)
    out = P.run(_inputs(tmp_path, grid, FakeTruck(grid, base), base))
    assert "inject" not in out


# --- the observation move (docs/plans/2026-11-16-reloc-observe-move.md) ------------------------------------------

class DrivenTruck(FakeTruck):
    """A FakeTruck that rolls straight along its heading at the speed ``drive(v)`` set, 120 steps a second."""

    def __init__(self, grid, base):
        super().__init__(grid, base)
        self.v, self.commands = 0.0, []

    def drive(self, v):
        self.v = float(v)
        self.commands.append(self.v)

    def step(self):
        super().step()
        x, y, yaw = self.base
        d = self.v / 120.0
        self.base = (x + d * math.cos(yaw), y + d * math.sin(yaw), yaw)


def _fake_matcher(monkeypatch, truck, confirm_when):
    """G.relocalize replaced: confirmed (top = the truck's own laser pose) iff ``confirm_when(truck.base)``; the
    points it was given are kept."""
    seen = []

    def relocalize(grid, points, cfg, **kw):
        seen.append(np.array(points, copy=True))
        x, y, yaw = truck.base
        laser = (x - 0.12 * math.cos(yaw), y - 0.12 * math.sin(yaw), yaw)
        cand = G.Candidate(pose=laser, score=1.0, endpoint_fraction=1.0)
        ok = confirm_when(truck.base)
        return G.GlobalMatch("ok", (cand,), 1), G.Decision(ok, "confirmed" if ok else "competitor", 0.9)

    monkeypatch.setattr(P.G, "relocalize", relocalize)
    return seen


BODY = (0.45, 0.35, 0.20)  # front, rear (from base) and half width (m) for the tests


def _move_inputs(tmp_path, grid, truck, base, **kw):
    return _inputs(tmp_path, grid, truck, base, move_m=0.3, drive=truck.drive, body=BODY, **kw)


def test_without_the_move_an_ambiguous_start_ends_as_today(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: False)
    out = P.run(_inputs(tmp_path, grid, truck, base))
    assert out["status"] in ("needs_operator", "failed") and len(out["attempts"]) == 3
    assert truck.commands == [] and "moves" not in out and out.get("static_outcome") is None


def test_a_static_failure_moves_forward_and_confirms_there(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: b[0] > base[0] + 0.2)
    _go_later(tmp_path)
    out = P.run(_move_inputs(tmp_path, grid, truck, base))
    assert out["status"] == "chosen" and out["static_outcome"] in ("needs_operator", "failed")
    assert [a["phase"] for a in out["attempts"]] == ["static"] * 3 + ["move+"]
    assert [m["dir"] for m in out["moves"]] == [1] and not out["moves"][0]["blocked"]
    assert out["moves"][0]["travelled_m"] == pytest.approx(0.3, abs=0.02)
    assert truck.v == 0.0 and math.hypot(out["estimate"][0] - truck.base[0], out["estimate"][1] - truck.base[1]) < 1e-6
    assert out["truth"] == pytest.approx(list(truck.base), abs=1e-6)  # the place the candidates were made


def test_a_failure_forward_goes_back_past_the_start_with_two_attempts_a_place(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: b[0] < base[0] - 0.2)
    _go_later(tmp_path)
    out = P.run(_move_inputs(tmp_path, grid, truck, base))
    assert out["status"] == "chosen"
    assert [a["phase"] for a in out["attempts"]] == ["static"] * 3 + ["move+"] * 2 + ["move-"]
    assert [m["dir"] for m in out["moves"]] == [1, -1]
    assert out["moves"][1]["travelled_m"] == pytest.approx(0.6, abs=0.03)
    assert truck.base[0] == pytest.approx(base[0] - 0.3, abs=0.03)


def test_nowhere_confirmed_ends_after_both_places(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: False)
    out = P.run(_move_inputs(tmp_path, grid, truck, base))
    assert out["status"] in ("needs_operator", "failed") and len(out["attempts"]) == 3 + 2 + 2
    assert [m["dir"] for m in out["moves"]] == [1, -1] and R.read_reloc_pose(tmp_path) is None


def test_a_box_ahead_blocks_the_forward_move_only(tmp_path, monkeypatch):
    base = (2.0, 2.0, 0.0)
    grid = TG._grid(6.0, 4.0, [(2.7, 1.6, 3.0, 2.4)])  # 0.25 m ahead of the 0.45 m front: inside 0.3 + 0.15
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: b[0] < base[0] - 0.2)
    _go_later(tmp_path)
    out = P.run(_move_inputs(tmp_path, grid, truck, base))
    assert out["status"] == "chosen"
    assert out["moves"][0] == pytest.approx({**out["moves"][0], "dir": 1, "blocked": True, "travelled_m": 0.0})
    assert out["moves"][1]["dir"] == -1 and not out["moves"][1]["blocked"]
    assert out["moves"][1]["travelled_m"] == pytest.approx(0.3, abs=0.02)  # from the start, not from +D
    assert [a["phase"] for a in out["attempts"]] == ["static"] * 3 + ["move-"]


def test_both_ways_blocked_never_moves(tmp_path, monkeypatch):
    base = (2.0, 2.0, 0.0)
    grid = TG._grid(6.0, 4.0, [(2.7, 1.6, 3.0, 2.4), (1.0, 1.6, 1.4, 2.4)])
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: True if b != base else False)
    out = P.run(_move_inputs(tmp_path, grid, truck, base))
    assert out["status"] in ("needs_operator", "failed") and all(m["blocked"] for m in out["moves"])
    assert truck.commands == [] and len(out["attempts"]) == 3


def test_a_corridor_without_valid_beams_counts_as_blocked():
    angles = (0.0, 2 * math.pi / 360)
    free = np.full(360, np.inf)
    assert not P.corridor_blocked(free, angles, (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)
    holed = free.copy()
    holed[355:] = np.nan
    holed[:5] = np.nan  # no beam ahead
    assert P.corridor_blocked(holed, angles, (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)
    assert not P.corridor_blocked(holed, angles, (-0.12, 0.0), BODY, -1, 0.3, 0.2, 12.0)
    fan = np.full(181, np.inf)  # a front half fan, -90..+90 deg: the rear is not measured
    fan_angles = (-math.pi / 2, math.pi / 180)
    assert not P.corridor_blocked(fan, fan_angles, (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)
    assert P.corridor_blocked(fan, fan_angles, (-0.12, 0.0), BODY, -1, 0.3, 0.2, 12.0)
    assert P.corridor_blocked(free, (0.0, 0.0), (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)
    assert P.corridor_blocked(np.array([]), angles, (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)
    close = free.copy()
    close[0] = -np.inf
    assert P.corridor_blocked(close, angles, (-0.12, 0.0), BODY, 1, 0.3, 0.2, 12.0)


def test_a_stop_during_the_move_stops_the_wheels_and_ends_the_session(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: True if b[0] > base[0] + 0.25 else False)
    holder = {}

    class Console:
        def attach(self, r):
            holder["r"] = r

        def note(self, **kw):
            pass

        def gate(self, stage):
            if stage == "move" and truck.base[0] > base[0] + 0.1 and holder["r"].state != "stopped":
                holder["r"].interrupt()

        def service(self, stage):
            pass

    out = P.run(_move_inputs(tmp_path, grid, truck, base, console=Console(), unattended=True))
    assert out["status"] == "needs_operator" and truck.v == 0.0
    assert out["moves"][0]["stopped"] and len(out["moves"]) == 1
    assert truck.base[0] < base[0] + 0.2 and R.read_reloc_pose(tmp_path) is None


def test_the_rebased_target_never_changes_what_the_matcher_reads(tmp_path, monkeypatch):
    """The stillness check's target follows the truck after the move; the matcher's points are the scans only."""
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    runs = []
    for target_shift in (0.0, 0.004):
        truck = DrivenTruck(grid, base)
        seen = _fake_matcher(monkeypatch, truck, lambda b: False)
        tgt = (base[0] + target_shift, base[1], base[2])
        P.run(_move_inputs(tmp_path / f"t{target_shift}", grid, truck, tgt))
        runs.append(seen)
    assert len(runs[0]) == len(runs[1]) == 7
    assert all(np.array_equal(a, b) for a, b in zip(runs[0], runs[1], strict=True))


def test_a_stop_while_settling_after_the_move_ends_the_session_with_the_wheels_at_zero(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: b[0] > base[0] + 0.25)
    holder = {"moves": 0}

    class Console:
        def attach(self, r):
            holder["r"] = r

        def note(self, **kw):
            pass

        def gate(self, stage):
            if stage == "move":
                holder["moves"] += 1
                if truck.v == 0.0 and holder["moves"] > 365 and holder["r"].state != "stopped":
                    holder["r"].interrupt()  # after the 360 drive steps: in the settle

        def service(self, stage):
            pass

    out = P.run(_move_inputs(tmp_path, grid, truck, base, console=Console()))
    assert out["status"] == "needs_operator" and truck.v == 0.0 and out["moves"][0]["stopped"]
    assert out["moves"][0]["travelled_m"] == pytest.approx(0.3, abs=0.02) and len(out["moves"]) == 1
    assert [a.get("phase") for a in out["attempts"]] == ["static"] * 3 and R.read_reloc_pose(tmp_path) is None


def test_an_exception_while_moving_leaves_the_wheels_at_zero(tmp_path, monkeypatch):
    grid = TG._grid(6.0, 4.0, [])
    base = (2.0, 2.0, 0.0)
    truck = DrivenTruck(grid, base)
    _fake_matcher(monkeypatch, truck, lambda b: False)

    class Console:
        def attach(self, r):
            pass

        def note(self, **kw):
            pass

        def gate(self, stage):
            if stage == "move" and truck.v != 0.0:
                raise RuntimeError("the operator ended the session")

        def service(self, stage):
            pass

    with pytest.raises(RuntimeError):
        P.run(_move_inputs(tmp_path, grid, truck, base, console=Console()))
    assert truck.v == 0.0
