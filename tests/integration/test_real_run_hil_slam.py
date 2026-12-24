"""PR 7 7c-1b-2b (docs/design/2026-11-25-real-sources-pr7.md 6.1, 9 'pty HIL'): the HIL run through its command line
with the real SLAM source on a protocol-following fake bridge (``--hil-slam-bridge``) -- the fake bridge server ->
``RealSlamSource`` -> ``_SlamGuard`` -> ``RealLoop`` path on the MCU model behind the runner's pty. S10-A to the lift
on the session start's instance; a declaration whose seed the bridge holds for seconds, a STOP while it runs (the
attempt ends, the seed runs to its end state and completes nothing, a second declaration is refused until then),
the declared run capped at 0.06 m/s; a bridge fault ends the run as a source fault. The scope is the wiring and the
contract on the wall clock: the fake bridge does no matching.

CPU: the runner, the MCU model, the layer worker and the fake bridge share the job's CPUs on the wall clock; on 2 CPUs
the layer misses its deadlines (layer_latency_exceeded) or the start check lapses (ws1 job 21486, 2026-11-26). Run this
file with 4 CPUs or more -- forklift-ws1-pytest gives a partial run naming a test_real_run_hil* file 4 CPUs. A failing
assertion says why from the run's record (``explained``)."""

from __future__ import annotations

import hashlib
import math
import signal
import time
from pathlib import Path

import pytest
import yaml

pytest.importorskip("websockets")

from fake_slam_bridge import FakeBridge  # noqa: E402
import rt_evidence  # noqa: E402
from test_real_run_hil import Console, Runner, complete, end_of, events, explained, mcu_model  # noqa: E402,F401

CUT = "M:9000:400"  # the steering angle is unreadable for 0.4 s: the odometry breaks, a relocalization generation


# bundle 5a: the synthetic HIL's hello carries the layer file's LiDAR mount in base_link (the dls08_measured rear axle
# is 0.34 m behind base_link); the fake bridge compares it as the real one does, so every run here checks the four
# parts (Codex plan r4-r5). Worked out here from the file's numbers, not with the code under test.
_LIDAR = next(s for s in yaml.safe_load((Path(__file__).resolve().parents[2] / "config/real/obstacle_layer_real.yaml")
                                        .read_text(encoding="utf-8"))["sensors"] if s["name"] == "lidar")
HIL_LASER = (_LIDAR["xyz"][0] - 0.34, _LIDAR["xyz"][1], _LIDAR["xyz"][2], math.radians(_LIDAR["yaw_deg"]))


def _bridge(tmp_path, **kw):
    kw.setdefault("laser", HIL_LASER)
    b = FakeBridge(tmp_path / "slam.sock", **kw)
    b.start()
    return b


# The rig's layer: a watchdog stop held this long ends the mission (layer_latency_exceeded; shipped 1.0 s). The runner,
# the MCU model, the layer worker and the fake bridge share the job's CPUs on the wall clock, and a loaded full run
# starved the worker past 1 s (lead 2026-12-06); the layer's latency is not what this file checks. The budget B and the
# watchdog's stops are unchanged.
RIG_OVERDUE_END_S = 5.0


def _rig_budget_path(tmp_path):
    return tmp_path.parent / f"{tmp_path.name}_obstacle_layer_rig.yaml"  # beside the run folder, not in it


def _rig_budget(tmp_path):
    from test_real_run_hil import REPO

    text = (REPO / "config/real/obstacle_layer.yaml").read_text()
    old = "overdue_end:\n  seconds: 10.0\n"
    assert text.count(old) == 1, "the shipped overdue_end moved: re-read the rig's widening"
    path = _rig_budget_path(tmp_path)
    path.write_text(text.replace(old, f"overdue_end:\n  seconds: {RIG_OVERDUE_END_S}\n"))
    return path


def _runner(model, tmp_path, bridge, duration_s, model_args=(), config=None):
    extra = [f"--hil-slam-bridge={bridge.path}", f"--budget={_rig_budget(tmp_path)}"] \
        + ([f"--config={config}"] if config is not None else [])
    return Runner(model, tmp_path, duration_s=duration_s, model_args=model_args, extra_args=extra)


FAR_PALLET = [3.6, 0.0, 0.0]


def _far_config(tmp_path):
    """The HIL file with the pallet 1 m further (Codex 7c-1b-2b round 2): the approach then has about 1.9 m of
    straight run before the depth-frame wait at 1.0 m, where the d5_pocket bypass is not needed -- so a mission moves
    with no bypass and the declaration's cap can be told from the bypass's."""
    from test_real_run_hil import HIL_YAML

    text = HIL_YAML.read_text()
    assert "check_pallet_pose: [2.6, 0.0, 0.0]" in text
    out = tmp_path / "s10a_hil_far.yaml"
    out.write_text(text.replace("check_pallet_pose: [2.6, 0.0, 0.0]", f"check_pallet_pose: {FAR_PALLET}"))
    return out


def _confirm_start(c, timeout=15.0):
    """PR 7 design 6.1, 6 (7c-2c): the session starts by relocalizing -- the operator confirms the start generation on
    the bridge's first instance (asked again while the instance is not ready or the evidence not yet fresh)."""
    end = time.monotonic() + timeout
    while True:
        gen = c.status.get("relocalize_generation")
        if gen is None:
            return None
        r = c.ask("relocalize_confirm", generation=gen)
        if r["t"] == "ack":
            # (this attempt's: a status from before the answer still says "idle")
            s = c.wait(lambda s: (s.get("relocalize") or {}).get("attempt") == r["attempt"]
                       and s["relocalize"].get("state") not in ("waiting", None), 15)
            if s["relocalize"]["state"] == "confirmed":
                return s["relocalize"]
        if time.monotonic() > end:
            raise AssertionError(f"the start generation was not confirmed: {r} {c.status.get('relocalize')}")
        time.sleep(0.3)


def _operator_start(c, timeout=15.0):
    """The start check: the SLAM evidence of the current epoch may still be on its way (the session start's seven
    scans, a seed's start check) -- asked again while the answer is slam_stale. The session's start generation is
    confirmed first (7c-2c)."""
    _confirm_start(c, timeout)
    end = time.monotonic() + timeout
    while True:
        r = c.ask("operator_start")
        if r["t"] == "ack" or r.get("reason") != "slam_stale" or time.monotonic() > end:
            return r
        time.sleep(0.3)


def _mission(c, run):
    r = c.ask("check_bypass", check="d5_pocket", on=True)
    assert r["t"] == "ack", r
    c.wait(lambda s: "d5_pocket" in s["bypassed"], 5)
    r = c.ask("pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])
    assert r["t"] == "ack", r
    time.sleep(0.8)  # stands
    r = _operator_start(c)
    assert r["t"] == "ack", r
    r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
              targets_revision=r.get("targets_revision", c.status["targets_revision"]))
    assert r["t"] == "ack", r
    s = c.wait(lambda s: s["operator_request"] is not None or s["permit"]["state"] == "LATCHED", 120)
    op = s["operator_request"]
    assert op is not None, s
    r = c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
              verdict=rt_evidence.looked_at(run.out / "axis.log", op))
    assert r["t"] == "ack", r
    c.wait(lambda s: s["permit"]["state"] == "LATCHED", 120)


def _lease(c):
    c.wait(lambda s: s["permit"]["state"] == "OFF" and s.get("standing"), 15)
    lease = c.ask("lease_request")
    assert lease["t"] == "ack", lease
    c.lease = lease["lease_id"]


def test_s10_a_runs_to_the_lift_on_the_real_slam_source(mcu_model, tmp_path):
    bridge = _bridge(tmp_path)
    run = _runner(mcu_model, tmp_path, bridge, 150)
    with explained(run):
        c = Console(run.port)
        try:
            _lease(c)
            _mission(c, run)
        finally:
            code = _finish(run, c, bridge)
        rows = run.rows()
        end = complete(rows, code)
        assert [e["reason"] for e in end["results"]] == ["s10_lifted"], end
        assert end["closing"] == "confirmed" and bridge.error is None
        [head] = events(rows, "head")  # the rig's budget is the one the run read (Codex flaky-tests round 1 P2)
        assert head["hashes"]["budget"] == hashlib.sha256(_rig_budget_path(tmp_path).read_bytes()).hexdigest()
        kinds = [g[1] for g in bridge.got]
        assert kinds[0] == "Hello" and kinds.count("RealScan") > 7 and "Seed" not in kinds
        assert ("ready", 1) in [(k, i) for _, k, i in bridge.sent]
        assert bridge.digest is not None  # the hello carried the nominal mount and the bridge compared it
        assert "slam_late" not in end["slam_counts"] or end["slam_counts"]["slam_late"] < kinds.count("RealScan")


def test_the_session_starts_by_relocalizing_and_nothing_is_submitted_before_the_confirmation(mcu_model, tmp_path):
    """7c-2c (design 6.1, 6; Codex 7c-2b design P2): the real-source session opens its start generation; with the
    bridge's first instance ready and its processed replies fresh, the start check and a submit are still refused
    until the operator confirms; then they go through."""
    bridge = _bridge(tmp_path)
    run = _runner(mcu_model, tmp_path, bridge, 60)
    with explained(run):
        c = Console(run.port)
        try:
            _lease(c)
            s = c.wait(lambda s: s.get("relocalize_generation") is not None, 10)
            assert s["relocalize_generation"] is not None
            _until(lambda: _sent(bridge, "ready", 1), 15, "the first instance ready")
            _until(lambda: bridge._ready_scans >= 3, 15, "processed replies of the ready instance")
            r = c.ask("pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])
            assert r["t"] == "ack", r
            time.sleep(0.8)
            # with the ready instance's processed replies coming, the start check is refused for the open generation
            # (Codex 7c-2c rounds 1-2 P3); the confirmation below closes only on a processed reply the loop took after
            # its request (its reference), so it shows the replies were taken
            r = c.ask("operator_start")
            assert r["t"] == "reject" and r["reason"] == "relocalize_required", r
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=c.status["targets_revision"])
            assert r["t"] == "reject" and r["reason"] == "relocalize_required", r
            conf = _confirm_start(c)
            assert conf is not None and conf["state"] == "confirmed"
            assert c.status["relocalize_generation"] is None
            r = _operator_start(c)
            assert r["t"] == "ack", r
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=r.get("targets_revision", c.status["targets_revision"]))
            assert r["t"] == "ack", r  # the submit goes through once the start is confirmed
        finally:
            _finish(run, c, bridge)


def _sent(bridge, kind, ident):
    return any(k == kind and i == ident for _, k, i in bridge.sent)


def _until(cond, timeout, what):
    end = time.monotonic() + timeout
    while not cond():
        if time.monotonic() > end:
            raise AssertionError(f"not reached: {what}")
        time.sleep(0.05)


def _written_moving(rows):
    """The moving DRIVEs written whole (their queued speed by seq), without a start's own 0.09 m/s at most: the lead lets
    it over the supervised cap (2026-12-22), and it says nothing of the mission's own speed."""
    drives = [q for q in events(rows, "frame_queued") if q["purpose"] == "drive"]
    assert all(abs(q["speed_mps"]) <= 0.09 + 1e-9 for q in drives if q.get("wheel_start"))
    speed = {q["seq"]: None if q.get("wheel_start") else q["speed_mps"] for q in drives}
    return [speed[w["seq"]] for w in events(rows, "frame_written")
            if w["kind"] == "DRIVE" and speed.get(w["seq"]) not in (None, 0.0)]


def _approach(c, seconds):
    """A mission with no bypass on the far pallet, driven for ``seconds`` once its plan is there (8 to 25 s, by the host's
    load): the approach's straight run is judged."""
    r = c.ask("pallet_register", pallet_id="P-S10", pose=FAR_PALLET)
    assert r["t"] == "ack", r
    time.sleep(0.8)
    r = _operator_start(c)
    assert r["t"] == "ack", r
    r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
              targets_revision=r.get("targets_revision", c.status["targets_revision"]))
    assert r["t"] == "ack", r
    c.wait(lambda s: s["permit"]["state"] == "DRIVING", 60)
    time.sleep(seconds)


def _rearm(c, timeout=5.0):
    """The rearm after the STOP: the console's status may still carry the control generation from before the STOP
    (stale_control) -- asked again with the next status."""
    end = time.monotonic() + timeout
    while True:
        r = c.ask("rearm")
        if r["t"] == "ack" or r.get("reason") != "stale_control" or time.monotonic() > end:
            return r
        time.sleep(0.2)


def _finish(run, c, bridge):
    c.close()
    bridge.closing()
    code = run.finish(signal.SIGTERM)
    bridge.stop()
    return code


def test_an_undeclared_approach_on_the_real_source_drives_past_the_declared_cap(mcu_model, tmp_path):
    """The comparison for the declared run below: no declaration and no bypass -- the approach goes above 0.06."""
    bridge = _bridge(tmp_path)
    run = _runner(mcu_model, tmp_path, bridge, 90, config=_far_config(tmp_path))
    with explained(run):
        c = Console(run.port)
        try:
            _lease(c)
            _approach(c, 6.0)
        finally:
            code = _finish(run, c, bridge)
        rows = run.rows()
        end = complete(rows, code)
        assert end["reason"] == "signal" and end["closing"] == "confirmed" and bridge.error is None, end.get("reason")
        moving = _written_moving(rows)
        assert moving and max(abs(v) for v in moving) > 0.06 + 1e-9, moving[:5]


def test_declarations_on_the_real_source_through_a_lease_loss_and_a_stop(mcu_model, tmp_path):
    """A generation opened by an unreadable steering angle. The bridge holds the scan in flight's reply across the first
    declaration's acceptance (released once the console shows the seed's mark): the stopped instance's reply comes
    after the seed -- dropped, never evidence.
    Declaration 1: its seed held 1.5 s, the lease released while the bridge reports seeding -- the attempt ends, the
    seed runs to ready (held by the bridge until the refusal is seen) and completes nothing. Declaration 2: a STOP while its seed runs -- refused; after the rearm a
    third declaration is refused seed_in_progress (the bridge holds that seed's end state until it is seen), the
    seed's ready then completes nothing. Declaration 3 completes on its own seed; the approach after it, with no
    bypass, writes every moving DRIVE within 0.06 m/s (above it without the declaration: the test before)."""
    bridge = _bridge(tmp_path, seed_delay_s=1.5, hold_end=(2, 3))
    run = _runner(mcu_model, tmp_path, bridge, 200, model_args=("--kth-invalid-at-ms", CUT),
                  config=_far_config(tmp_path))
    with explained(run):
        c = Console(run.port)
        try:
            _lease(c)
            # the session's start generation confirmed first (7c-2c); the generation under test is the one the cut
            # opens after it (Codex 7c-2c round 1 P2)
            start_gen = c.status["relocalize_generation"]
            assert start_gen is not None
            _confirm_start(c)
            s = c.wait(lambda s: s.get("relocalize_generation") not in (None, start_gen) and s.get("standing"), 40)
            gen = s["relocalize_generation"]
            # 1: a reply of the session start's instance held across the seed's acceptance; the lease released while
            # the seed runs
            bridge.hold_replies()
            _until(lambda: bridge.held_replies, 5, "a reply held")
            r = c.ask("relocalize_declare", generation=gen)
            assert r["t"] == "ack", r
            a1 = r["attempt"]  # the session's attempt numbers run on from the start's confirmation (Codex 7c-2c r2 P2)
            c.wait(lambda s: "relocalize" in s["bypassed"], 5)  # the seed accepted (the declaration's mark)
            bridge.release_replies()
            _until(lambda: _sent(bridge, "seeding", 2), 10, "seed 2 seeding")
            r = c.ask("lease_release")
            assert r["t"] == "ack", r
            c.lease = None
            s = c.wait(lambda s: s["relocalize"]["attempt"] == a1 and s["relocalize"]["state"] == "refused", 10)
            assert s["relocalize"]["reason"] == "relocalize_voided:lease", s["relocalize"]
            bridge.release(2)  # its end state only after the lease's refusal is seen (Codex time-PR round 1 P2-2)
            _until(lambda: _sent(bridge, "ready", 2), 15, "seed 2 ready")
            time.sleep(0.5)
            assert c.status["relocalize_generation"] == gen and c.status["relocalize"]["state"] == "refused"
            _lease(c)
            # 2: a STOP while the seed runs; its end state held until the second declaration has been refused
            r = c.ask("relocalize_declare", generation=gen)
            assert r["t"] == "ack", r
            a2 = r["attempt"]
            _until(lambda: _sent(bridge, "seeding", 3), 10, "seed 3 seeding")
            r = c.ask("stop")
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["relocalize"]["attempt"] == a2 and s["relocalize"]["state"] == "refused", 10)
            assert s["relocalize"]["reason"] in ("relocalize_moved", "relocalize_voided:control"), s["relocalize"]
            c.wait(lambda s: s.get("standing"), 10)
            r = _rearm(c)
            assert r["t"] == "ack", r
            c.wait(lambda s: s.get("mode") == "PAUSED" and s.get("standing"), 10)
            r = c.ask("relocalize_declare", generation=gen)
            assert r["t"] == "reject" and r["reason"] == "seed_in_progress", r  # one seed at a time
            bridge.release(3)
            _until(lambda: _sent(bridge, "ready", 3), 15, "seed 3 ready")
            time.sleep(0.5)
            assert c.status["relocalize_generation"] == gen and c.status["relocalize"]["state"] == "refused"
            # 3: completes on its own seed
            r = c.ask("relocalize_declare", generation=gen)
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["relocalize"]["attempt"] == r["attempt"] and s["relocalize"]["state"] != "waiting", 30)
            assert s["relocalize"]["state"] == "declared", s["relocalize"]
            assert s["relocalize_generation"] is None and "relocalize" in s["bypassed"] and s["manual_only"] is None
            assert "d5_pocket" not in s["bypassed"] and "slam" not in s["bypassed"]
            _approach(c, 6.0)
        finally:
            code = _finish(run, c, bridge)
        rows = run.rows()
        end = complete(rows, code)
        assert end["reason"] == "signal" and end["closing"] == "confirmed", end.get("reason")
        assert bridge.error is None
        seeds = [g for g in bridge.got if g[1] == "Seed"]
        assert [g[2] for g in seeds] == [2, 3, 4] and not any(g[1] == "Cancel" for g in bridge.got)
        moving = _written_moving(rows)
        assert moving and max(abs(v) for v in moving) <= 0.06 + 1e-9  # the declaration's own cap (no bypass)
        assert end["slam_counts"].get("slam_old_instance_reply", 0) >= 1, end["slam_counts"]  # old replies dropped
        assert end["slam_counts"].get("slam_end_after_cancel", 0) == 0, end["slam_counts"]


def test_a_bridge_fault_ends_the_run_as_a_source_fault(mcu_model, tmp_path):
    bridge = _bridge(tmp_path, fault_after=20)
    run = _runner(mcu_model, tmp_path, bridge, 60)
    with explained(run):
        c = Console(run.port)
        try:
            _lease(c)
            end_wait = time.monotonic() + 30
            while not any(k == "fault" for _, k, _i in bridge.sent) and time.monotonic() < end_wait:
                time.sleep(0.1)
            time.sleep(1.0)
        finally:
            c.close()
            bridge.closing()
            code = run.finish(signal.SIGTERM, timeout=60)
            bridge.stop()
        rows = run.rows()
        end = end_of(rows)
        assert "slam" in str(end.get("reason")) and "fault" in str(end.get("reason")), end.get("reason")
        assert code != 0 and end["closing"] == "confirmed", (code, end.get("closing"))


@pytest.mark.parametrize("axis", [0, 2])  # x only, z only: a bridge launched with another mount (Codex plan r4 P2)
def test_a_bridge_with_another_laser_mount_refuses_the_hil_run(mcu_model, tmp_path, axis):
    laser = list(HIL_LASER)
    laser[axis] += 0.10
    bridge = _bridge(tmp_path, laser=tuple(laser))
    run = _runner(mcu_model, tmp_path, bridge, 60)
    with explained(run):
        c = Console(run.port)
        try:
            end_wait = time.monotonic() + 30
            while not any(k == "fault" for _, k, _i in bridge.sent) and time.monotonic() < end_wait:
                time.sleep(0.1)
            time.sleep(1.0)
        finally:
            c.close()
            bridge.closing()
            code = run.finish(signal.SIGTERM, timeout=60)
            bridge.stop()
        assert any(k == "fault" for _, k, _i in bridge.sent) and bridge.digest is None
        end = end_of(run.rows())
        assert "slam" in str(end.get("reason")) and "laser_mismatch" in str(end.get("reason")), end.get("reason")
        assert code != 0
