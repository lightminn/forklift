"""The autonomous survey's real shell replayed on the MCU model (plan 2026-10-27 A-v6 PR-4b, the lead's "HIL 재생"): the
real teleop bridge (the firmware core as the MCU model over a pty, the scan permit on scans cast in a small room with
two blocks, the console media and the websocket server, its CLI's own loop) recording a survey with
``--survey-explore``; the page (its own process, explore_handoff_page.py) holds the lease, presses [조사 시작] and the
three marks at the start T and gives the lease up ([자동 탐사]); the explorer client (tools/live_console_probe.py
--explore-handoff, its own process with the field sheet's arguments) attached before the start takes it, explores the
zone and comes back to the start T, then hands the lease back. What it proves: the handover, the start T, the odometry
pose and scans the bridge gives, the legs driven through the real permit and arbiter -- not a real motor's stopping
(the model's plant is synthetic) nor the explorer's coverage (tests/unit/survey). A run the harness's wall clock
spoiled (a cycle 40 ms late before the MCU's command timeout, or loop_slow) is retried once, the retry written to the
run's evidence file (rt_evidence)."""

from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from collections import Counter
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tools"))
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build
from test_teleop_bridge import LIDAR, CastFeed, bscan_t, cli_loop, run, tb  # noqa: E402,F401,F811 -- the end-to-end harness, its fixture

from test_goto_drive_hil import STEER_START_RAD, STIFF, Truth, _touched  # noqa: E402

import explorer_child  # noqa: E402
import rt_evidence  # noqa: E402 -- a spoiled attempt's line in the run's evidence file

# the field template's zone and room (config/real/site/line_site_record_explore.template.yaml, field sheet 4b: 9 x 6 m
# cleared), in the site frame -- the start T's rear axle the origin, its heading +x -- with the probe tests' two blocks
# (tests/unit/tools/test_probe_explore_scenario.py HANDOFF_ROOM): a smaller room leaves no turn at the planner's
# curvature (0.29 1/m)
ZONE = (-1.0, 7.0, -2.5, 2.5)
ROOM = (-1.5, 7.5, -3.0, 3.0)
BLOCKS = [(5.6, 6.0, 1.0, 3.0), (1.5, 2.5, -3.0, -1.9)]
T = 0.2  # wall thickness
PLAY = os.environ.get("EXPLORE_PLAY", "after")  # after | before | rigid


class TruthCast(CastFeed):
    def __init__(self, boxes, truth):
        super().__init__(boxes)
        self.truth = truth

    def where(self):
        return self.truth.now()


def _room():
    x0, x1, y0, y1 = ROOM
    walls = [(x0 - T, x1 + T, y1, y1 + T), (x0 - T, x1 + T, y0 - T, y0), (x1, x1 + T, y0, y1), (x0 - T, x0, y0, y1)]
    return walls + BLOCKS


def _attempt(run, base: Path, *, started_by_bridge: bool = False, path_m: float = 30.0,
             time_s: float = 600.0, more=(), trouble=None) -> dict:  # noqa: F811
    """One run of the scenario in ``base``: the bridge, its server and media in this process, the explorer and the
    page in their own (``started_by_bridge``: the explorer as ``--start-explorer`` starts it, tools/explorer_child.py,
    the bridge's cycle hearing its steps; ``trouble(now_ns, bridge, explorer)`` before each cycle); returns what the judgement reads (the reports, the bridge's records, the MCU's stop, the
    cycle timing)."""
    import teleop_media

    from console.live.server import LiveServer, MediaStore
    from forklift_core.live import real_teleop as rt
    from forklift_core.live.site_record import load_site_record
    from forklift_core.live.survey_record import SurveyRecorder
    from forklift_core.mcu_link.messages import FaultFlag, Mode

    base.mkdir(parents=True)
    # the world is the model's own plant (its axis log), not the bridge's odometry: an odometry off the wheels' turn sees
    # the walls where the truck is (Codex explore-steer-link r1 P2-4)
    truth = Truth(base / "axis.log", 0.66)
    feed = TruthCast(_room(), truth)
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps, by_hand=True)
    feed.permit = permit
    site = base / "site_record.yaml"
    site.write_text((REPO / "config" / "real" / "site" / "line_site_record_explore.template.yaml").read_text()
                    .replace("site: FILL", "site: hil").replace('date: "FILL"', 'date: "2026-12-12"'))
    from forklift_core.plant import steer_link

    head = {"tool": "teleop_bridge.py", **({"steer_link": steer_link.load(use="loose").spec()} if PLAY == "after" else {})}
    survey = SurveyRecorder.open(base, "hil", site_record=site, header=head,
                                 state_row=tb.state_row)
    # the arbiter routes the survey requests from its construction; the marks by the hand-driven survey's rule, as the CLI
    # the truck of 2026-12-22: the steering link's play and a motor held by its friction, the bridge reading the table as
    # the CLI's --survey-explore does (PLAY=before: the drive as it was, for the comparison)
    # (rigid: no play, given so that the axis log has the wheel's own angle, which Truth reads)
    loose = ["--steer-play", "0:0"] if PLAY == "rigid" else [
        "--steer-link", steer_link.load(use="loose").model_arg(), "--steer-friction",
                                          STIFF, "--steer-start-rad", f"{STEER_START_RAD:.6f}"]
    r = run(*loose, "--axis-log", str(base / "axis.log"), scan_permit=permit, survey=survey, survey_advisory=True)
    if PLAY == "after":
        assert tb.goto_permit_link(None, permit, r.b.vehicle, r.b.core, explore=True)
    r.b.survey_explore = True  # as the CLI's --survey-explore: the zone of the record the survey copied
    r.b.survey_zone = [float(v) for v in load_site_record(survey.folder / "site_record.yaml").zone]
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    media.start(period_s=0.02)
    server = LiveServer(r.b.channels, store, tb.welcome(r.b.epoch, scan=True))
    port = server.start()
    stop, mcu_stops, timing, rules = threading.Event(), [], [], set()
    report_path, page_path = base / "explore_report.json", base / "page_report.json"
    # the field sheet's command (4b) with a shorter handover wait, wall-time budget and path (30 m, the truck's is 80:
    # 40 m of this room took over 500 s): its own process, as on the truck -- in this process its planning held the GIL
    # past a DRIVE's life (73 ms gap, COMMAND_TIMEOUT, 2026-12-12)
    probe_cmd = [sys.executable, str(REPO / "tools" / "live_console_probe.py"), "--port", str(port), "--report",
                 str(report_path), "--scenario", "explore", "--explore-handoff", "--explore-inset-per-m", "0.05",
                 "--explore-inset-max-m", "0.6", "--explore-path-m", f"{path_m:g}", "--explore-handoff-wait-s", "180",
                 "--explore-time-s", f"{time_s:g}", "--explore-worth", "0", *more]
    cycle = r.b.cycle

    def recorded(now_ns):
        # each cycle's record and its own length kept, and the MCU model's fault flags if it goes STOPPING
        if trouble is not None:
            trouble(now_ns, r.b, explorer)
        t0 = time.monotonic_ns()
        before = r.b.arbiter.lease is not None and r.b.arbiter.lease_handoff == "explore"
        rec = cycle(now_ns)
        timing.append((now_ns, time.monotonic_ns() - t0))
        after = r.b.arbiter.lease is not None and r.b.arbiter.lease_handoff == "explore"
        if before == after:  # a lease taken or given up inside this cycle is the next one's
            rules.add((after, r.b.explore_unseen_shown, permit.explorer, permit.place_any_motion,
                       r.b.core.survey_advisory))
        st = r.b.host.state
        if st is not None and st.mode == Mode.STOPPING and not mcu_stops:
            mcu_stops.append({"faults": [f.name for f in FaultFlag if int(st.fault_flags) & int(f)],
                              "gap_ms": rec.get("cycle_gap_ms"), "last": {k: rec.get(k) for k in
                              ("speed", "steer", "drive", "stop", "scan", "delay_s")}})
        if "mcu_fault" in (rec.get("stop"), rec.get("disarm")) and st is not None:  # which one: the report says only that
            print("MCU_FAULT", json.dumps({"faults": [f.name for f in FaultFlag if int(st.fault_flags) & int(f)],
                                           "mode": st.mode.name, "state": st, "was": [{k: x.get(k) for k in
                                           ("speed", "steer", "drive", "stop", "mcu_mode")} for x in r.recs[-25:]]},
                                          default=str), flush=True)
        r.recs.append(rec)
        return rec

    def loop():
        # the CLI's own loop (tb.run: every cycle a period after the previous one's start, no catching up), not a
        # copy of it (Codex PR-4b r2 P2-7), with the operating loop_slow stop the shared harness turns off (r3 P2:
        # three 45 ms gaps in a second while armed stop the truck, and here they fail the run as they would on it);
        # every console speaks through the websocket server
        r.b.core.loop_slow_count = rt.LOOP_SLOW_COUNT
        r.b.cycle = recorded
        cli_loop(r.b, stop.is_set)  # the CLI's loop with its collector setting, as main runs it

    explorer = None
    cycler, page, out, page_out = threading.Thread(target=loop, daemon=True), None, b"", b""
    child = None
    try:
        threading.Thread(target=truth.run, daemon=True).start()
        cycler.start()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(REPO / "src"), os.environ.get("PYTHONPATH", "")]))
        if started_by_bridge:
            child = explorer_child.ExplorerChild(probe_cmd, report=report_path)
            with pytest.MonkeyPatch.context() as mp:
                mp.setenv("PYTHONPATH", env["PYTHONPATH"])  # the child takes this process's environment
                child.start()
            explorer, r.b.explorer = child.proc, child
            end = time.monotonic() + 60.0
            while child.state == "starting" and time.monotonic() < end:
                time.sleep(0.05)
            assert child.state == "attached", child.view()
        else:
            explorer = subprocess.Popen(probe_cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            time.sleep(4.0)  # the explorer attached and sees the survey ready
        # the page once the rate is verified (the explorer's ARM needs it), its own process as the browser is
        end = time.monotonic() + 120.0
        while r.b.core.rate.verdict != "verified" and time.monotonic() < end:
            time.sleep(0.2)
        page = subprocess.Popen([sys.executable, str(REPO / "tests" / "integration" / "explore_handoff_page.py"),
                                 str(port), str(page_path)], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            out = explorer.communicate(timeout=time_s + 60.0)[0] or b""  # (the bridge's child writes to this terminal)
        except subprocess.TimeoutExpired:
            explorer.kill()
            out = explorer.communicate()[0] or b""
            raise AssertionError((f"the explorer did not end within {time_s + 60:.0f} s", out[-2000:])) from None
        page_out, _ = page.communicate(timeout=30.0)
        time.sleep(0.2)  # a few cycles: the bridge hears the explorer's end
    finally:
        for proc in (explorer, page):
            if proc is not None and proc.poll() is None:
                proc.kill()
                proc.wait()
        stop.set()
        if cycler.is_alive():
            cycler.join(timeout=5.0)
        server.stop()
        media.stop()
        survey.close(time.monotonic_ns())
        truth.stop.set()
    assert explorer.returncode == 0 and report_path.is_file(), (explorer.returncode, out[-3000:])
    assert page.returncode == 0 and page_path.is_file(), (page.returncode, page_out[-3000:])
    gaps = [((b - a) / 1e6, d / 1e6) for (a, _), (b, d) in zip(timing[:-1], timing[1:], strict=True)]
    worst = sorted(gaps, reverse=True)[:5]
    return {"r": r, "explorer": None if child is None else child.view(), "permit": permit, "rules": rules,
            "report": json.loads(report_path.read_text()),
            "page": json.loads(page_path.read_text()), "mcu_stops": mcu_stops, "truth": truth.now(),
            "truth_path": truth.track(),
            "touched": _touched(truth.track(), _room() + bscan_t.WALLS), "record": survey.folder / "survey.jsonl",
            "timing": {"cycles": len(timing), "over_40ms": sum(1 for g, _ in gaps if g > 40.0),
                       "worst_gap_and_cycle_ms": [(round(g, 1), round(d, 1)) for g, d in worst],
                       "longest_cycle_ms": round(max((d for _, d in timing), default=0) / 1e6, 1)}}


def _stalled(a: dict) -> bool:
    """The run was spoiled by this harness's wall clock, not by what it tests: the model MCU stopped on the command
    timeout right after a cycle came 40 ms or more late, or the bridge's own loop_slow stop fired. On the truck both
    stop it too -- that is the loop's own contract, tested elsewhere (real_teleop's loop_slow tests)."""
    s = a["mcu_stops"]
    late = bool(s) and s[0]["faults"] == ["COMMAND_TIMEOUT"] and (s[0]["gap_ms"] or 0.0) >= 40.0
    return late or any("loop_slow" in (rec.get("stop"), rec.get("pause")) for rec in a["r"].recs)


@pytest.mark.slow
def test_a_long_survey_starts_tens_of_times_on_one_arming(run, tmp_path):  # noqa: F811
    """Stood to look every 0.3 m: a start late in the survey goes as the first one. With what the wheels gave back at each
    stop summed over the arming, the fifth start back before a wall stood for good (2026-12-25)."""
    for k in range(2):
        a = _attempt(run, tmp_path / f"attempt{k}", started_by_bridge=True, path_m=60.0, time_s=1500.0,
                     more=("--explore-look-every-m", "0.3", "--explore-return-look-every-m", "0.3"))
        if not _stalled(a):
            break
        rt_evidence.retry("explore_handoff_stall", final=k == 1, mcu_stop=a["mcu_stops"][:1], timing=a["timing"])
    rep, recs = a["report"]["explore"], a["r"].recs
    starts, was = {1: 0, -1: 0}, 0.0
    for x in recs:
        v = (x.get("applied") or {}).get("speed_mps") or 0.0
        if v and not was:
            starts[1 if v > 0 else -1] += 1
        was = v
    armed = len({x["arm_gen"] for x in recs if x.get("armed")})
    print("LONG", json.dumps({"end": rep["end"], "starts": starts, "armings": armed, "legs": len(rep["legs"]),
                              "driven_m": round(sum(g["progress_m"] for g in rep["legs"]), 1),
                              "stalled": sum(g.get("outcome") == "stalled" for g in rep["legs"])}), flush=True)
    assert rep["end"] in ("complete", "partial") and not a["touched"], (rep["end"], a["touched"], rep["legs"][-2:])
    assert sum(starts.values()) > 30, starts


@pytest.mark.parametrize("started_by_bridge", [False, True], ids=["terminal", "bridge"])
def test_the_explorer_takes_the_handover_explores_and_gives_the_truck_back(run, tmp_path, started_by_bridge):  # noqa: F811
    # one retry when the wall clock spoiled the run (a stall the scheduler overshot, as the other realtime harnesses
    # retry; written to the run's evidence file); any other failure fails at once
    for k in range(2):
        a = _attempt(run, tmp_path / f"attempt{k}", started_by_bridge=started_by_bridge)
        if not _stalled(a):
            break
        rt_evidence.retry("explore_handoff_stall", final=k == 1, mcu_stop=a["mcu_stops"][:1], timing=a["timing"])
    r, permit, report, page_report, mcu_stops = a["r"], a["permit"], a["report"], a["page"], a["mcu_stops"]
    answers = {k: (page_report.get(k) or {}).get("t") for k in ("start", "M1", "M2", "M3", "release")}
    explore_ = report.get("explore") or {}
    if os.environ.get("EXPLORE_PLAY_OUT"):  # one line for the before / after comparison
        # a block row starts or changes a block: its length to the next cycle that drove
        held, since = Counter(), None
        for x in r.recs:
            if since is not None and ((x.get("applied") or {}).get("speed_mps") or 0.0) != 0.0:
                held[since[1]] += (x["now_ns"] - since[0]) / 1e9
                since = None
            if since is None and x.get("permit_block"):
                b = x["permit_block"]
                since = (x["now_ns"], f"{b.get('blocked')}:{b.get('direction')}")
        with open(os.environ["EXPLORE_PLAY_OUT"], "a") as f:
            f.write(json.dumps({"play": PLAY, "end": explore_.get("end"), "cycles": len(r.recs), "truth_end": a["truth"],
                                "touched": a["touched"], "odom_end": permit.pose, "held_s": dict(held),
                                "blocks": sum(1 for x in r.recs if x.get("permit_block")),
                                "session_s": (r.recs[-1]["now_ns"] - r.recs[0]["now_ns"]) / 1e9,
                                "legs": [(g["kind"], g.get("end"), g.get("outcome")) for g in explore_.get("legs", [])],
                                "warnings": sorted({w["warning"] for w in explore_.get("warnings", [])}),
                                "mcu_stops": mcu_stops}, default=str) + "\n")
    assert set(answers.values()) == {"ack"}, (answers, {k: page_report.get(k) for k in answers},
                                              explore_.get("end"), (page_report.get("events") or [])[-8:])
    rep = report["explore"]
    stops = [(x["now_ns"], x.get("stop"), x.get("disarm")) for x in r.recs if x.get("stop") or x.get("disarm")]
    arb = [e for e in r.b.arbiter.events if e.get("event") in ("disarm", "stop", "mode", "latch_released", "arm")]
    assert rep["end"] in ("complete", "partial"), (rep["end"], mcu_stops, a["timing"], rep["legs"][-2:], stops[:6],
                                                  arb[-8:],
                                                  [x.get("permit_block") for x in r.recs if x.get("permit_block")][-3:])
    # the field sheet's command, so the real default: the standing-look match (lead decision 2026-12-13)
    assert rep["handoff"] and rep["pose_frame"] == "match" and rep["start_t"]["restarts"] is not None
    assert rep["lidar_mount"] == [LIDAR.mount[0], LIDAR.mount[1], LIDAR.mount[3]]
    if PLAY == "after":  # what the wheels behind the link surely reach, the bridge's table
        assert rep["planner_curvature_inv_m"] < tb.planner_curvature(r.b.vehicle) and rep["steer_table"]["label"]
    else:
        assert rep["planner_curvature_inv_m"] == pytest.approx(tb.planner_curvature(r.b.vehicle))
    gotos = [leg for leg in rep["legs"] if leg["kind"] == "goto"]
    assert gotos and rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived", (
        rep["end"], rep.get("summary"), rep.get("events", [])[-10:], rep.get("handover_site"))
    assert rep["paused"]["t"] == "ack" and rep["lease_release"]["t"] == "ack"
    if started_by_bridge:  # the hub's 자동 탐사: what the survey card is told
        assert (a["explorer"].pop("left", None) or []) == rep["left"]
        assert (a["explorer"].pop("ended_by") == "all_seen") == (rep["end"] == "complete")
        assert a["explorer"] == {"state": "ended", "end": rep["end"], "code": 0, "handed_back": True,
                                 "holds_start": False, "late": False, "waits": None}
    x, y, _ = a["truth"]  # the start T is the plant's origin
    assert math.hypot(x, y) <= 0.4, (a["truth"], permit.pose)
    assert a["touched"] is None, a["touched"]
    if PLAY == "after":  # the map build turns the record's odometry on the table the bridge drove with
        from forklift_core.live.survey_build import odom_params, read_track
        from forklift_core.live.survey_scans import iter_rows

        track = read_track(iter_rows(a["record"]), vehicle=r.b.vehicle, params=odom_params(r.b.vehicle))
        yaw = math.remainder(track.entries[-1][2][2] - track.entries[0][2][2], 2 * math.pi)
        assert abs(math.remainder(yaw - permit.pose[2], 2 * math.pi)) <= 0.03, (yaw, permit.pose)
    assert r.b.arbiter.lease is None  # handed back: the operator takes it to end the survey
    assert r.nonzero()  # the wheels were driven (DRIVEs to the model)
    # the permit asked on what the LiDAR saw alone while the explorer drove, and only then (lead 2026-12-22)
    assert a["rules"] == {(True, True, True, False, False), (False, False, False, True, True)}


def test_the_explorer_silent_and_the_board_unheard_on_the_way_and_the_survey_goes_on_home(run, tmp_path):  # noqa: F811
    """User 2026-12-24, keep-going audit item 6: each of these ended the whole survey where the truck stood. The
    explorer's process stands still past its lease (1.5 s, then 12 s: past the 10 s its lease is kept for it), and the
    board is unheard, which breaks the odometry (0.5 s, then 14 s). Nobody presses anything."""
    troubles = [("silent", 0.4, 1.5), ("unheard", 0.4, 0.5), ("silent", 0.4, 12.0), ("unheard", 0.4, 14.0)]
    told, was = [], {"way": 0.0}

    def trouble(now_ns, bridge, explorer):
        core, now = bridge.core, now_ns / 1e9
        h = core.host
        if told and "end" not in told[-1]:
            if now - told[-1]["from"] >= told[-1]["s"]:
                told[-1]["end"] = now
                if told[-1]["what"] == "silent":
                    explorer.send_signal(signal.SIGCONT)
                else:
                    h.next_frame, h.on_bytes = was["next"], was["read"]
            return
        a = bridge.arbiter
        if len(told) == len(troubles) or a.lease is None or a.lease_handoff != "explore" or not a.armed:
            return
        if core.reading is None or not core.reading.speed.valid:
            return
        was["way"] += abs(core.reading.speed.signed_mps) * 0.02
        what, way, s = troubles[len(told)]
        if was["way"] < way or abs(core.reading.speed.signed_mps) < 0.05:
            return
        was["way"] = 0.0
        told.append({"what": what, "s": s, "from": now})
        if what == "silent":
            explorer.send_signal(signal.SIGSTOP)
        else:
            was.update(next=h.next_frame, read=h.on_bytes)
            h.next_frame, h.on_bytes = (lambda _now: None), (lambda _data, _now: [])

    a = _attempt(run, tmp_path / "attempt", path_m=12.0, trouble=trouble)
    rep, recs, path = a["report"]["explore"], a["r"].recs, a["truth_path"]
    line = {"told": told, "end": rep["end"], "leases": rep.get("leases"), "truth": a["truth"],
            "legs": [(g["kind"], g["end"], g.get("outcome")) for g in rep["legs"]],
            "warnings": Counter(w["warning"] for w in rep["warnings"]), "position": rep.get("position"),
            "stops": [x["stop"] for x in recs if x.get("stop")]}
    print(json.dumps(line, default=str))
    for i, x in enumerate(recs):  # what led to a stop
        if x.get("stop"):
            keep = ("mode", "armed", "arm_gen", "stop", "pause", "policy", "speed_invalid", "mcu_stopping", "disarm", "dt_ms",
                    "phase", "st", "drive", "sent", "resumed")
            for y in recs[max(0, i - 25):i + 2]:
                print("BEFORE", json.dumps({k: y.get(k) for k in keep if y.get(k) is not None}, default=str)[:400])
            break
    assert len(told) == len(troubles) and all("end" in x for x in told) and not line["stops"], line
    for x in told:  # each: the truck stood soon after it began and until it was over, then drove, nobody pressing
        after = [(t, q[:2]) for t, q in path if t >= x["from"]]
        still = next((t, q) for i, (t, q) in enumerate(after)
                     if all(math.dist(q, b) <= 0.002 for s, b in after[i:] if s <= t + 0.3))
        x["stood_after_s"] = round(still[0] - x["from"], 2)
        assert x["stood_after_s"] <= 2.5, (x, line)  # the lease's or the board's own time-out, and the braking
        until = max(x["end"], still[0] + 0.3)
        assert all(math.dist(still[1], q) <= 0.01 for t, q in after if still[0] <= t <= until), (x, line)
        went = next((t for t, q in after if t > until and math.dist(still[1], q) > 0.05), None)
        assert went is not None and went - x["end"] < 90.0, (x, line)
        x["drove_after_s"] = round(went - x["end"], 2)
    print(json.dumps(told))
    assert rep["end"] in ("complete", "partial") and rep["legs"][-1]["end"] == "arrived" and rep["leases"] >= 3, line
    assert math.hypot(*a["truth"][:2]) <= 0.4 and a["touched"] is None, line


def test_a_stop_on_the_way_then_handed_over_again_and_the_survey_goes_on_home(run, tmp_path):  # noqa: F811
    """STOP while the explorer drives; a page takes the lease, rearms and gives it up with handoff "explore" ([이어 가기]):
    the same survey goes on and comes home. Nothing drives in between, whatever the wait."""
    told = {}

    def trouble(now_ns, bridge, explorer):
        a, now, core = bridge.arbiter, now_ns / 1e9, bridge.core

        def says(kind, **fields):
            reply = a.handle("page2", {"t": kind, "request_id": f"{kind}-{now_ns}", "session_epoch": a.session_epoch, "control_gen": a.control_gen,
                                       "request_token": 990001, "request_seq": len(told.setdefault("said", [])) + 1,
                                       "lease_id": told.get("lease"), **fields}, now)
            told["said"].append((kind, reply))
            return reply

        if "stop" not in told:
            if (a.lease is not None and a.lease_handoff == "explore" and core.reading is not None and core.reading.speed.valid
                    and abs(core.reading.speed.signed_mps) > 0.1):
                a.connect("page2", now, token=990001)
                a.stop(now, "operator")
                told["stop"] = now
        elif "over" not in told and now - told["stop"] > 6.0:
            if "lease" not in told:
                told["lease"] = says("lease_request").get("lease_id")
            elif a.mode == "STOPPED":
                says("rearm")
            elif says("lease_release", handoff="explore")["t"] == "ack":
                told["over"] = now

    a = _attempt(run, tmp_path / "attempt", path_m=12.0, trouble=trouble)
    rep, path = a["report"]["explore"], a["truth_path"]
    line = {"told": told, "end": rep["end"], "truth": a["truth"], "legs": [(g["kind"], g["end"]) for g in rep["legs"]]}
    print(json.dumps(line, default=str))
    assert "over" in told and rep["end"] in ("complete", "partial") and rep["leases"] == 2, line
    assert rep["legs"][-1]["end"] == "arrived" and math.hypot(*a["truth"][:2]) <= 0.4 and a["touched"] is None, line
    still = [q for t, q in path if told["stop"] + 2.5 <= t <= told["over"]]
    assert still and all(math.dist(still[0][:2], q[:2]) <= 0.01 for q in still), line
