"""The autonomous survey's real shell replayed on the MCU model (plan 2026-10-27 A-v6 PR-4b, the lead's "HIL 재생"): the
real teleop bridge (the firmware core as the MCU model over a pty, the scan permit on scans cast in a small room with
two blocks, the console media and the websocket server, its CLI's own loop) recording a survey with
``--survey-explore``; the page holds the lease, presses [조사 시작] and the three marks at the start T and gives the
lease up ([자동 탐사]); the explorer client (tools/live_console_probe.py --explore-handoff, its own process with the
field sheet's arguments) attached before the start takes it, explores the zone and comes back to the start T, then
hands the lease back. What it proves: the handover, the start T, the odometry pose and scans the bridge gives, the
legs driven through the real permit and arbiter -- not a real motor's stopping (the model's plant is synthetic) nor
the explorer's coverage (tests/unit/survey)."""

from __future__ import annotations

import asyncio
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tools"))
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build
from test_teleop_bridge import CastFeed, bscan_t, run, tb  # noqa: E402,F401,F811 -- the end-to-end harness, its fixture

# the field template's zone and room (config/real/site/line_site_record_explore.template.yaml, field sheet 4b: 9 x 6 m
# cleared), in the site frame -- the start T's rear axle the origin, its heading +x -- with the probe tests' two blocks
# (tests/unit/tools/test_probe_explore_scenario.py HANDOFF_ROOM): a smaller room leaves no turn at the planner's
# curvature (0.29 1/m)
ZONE = (-1.0, 7.0, -2.5, 2.5)
ROOM = (-1.5, 7.5, -3.0, 3.0)
BLOCKS = [(5.6, 6.0, 1.0, 3.0), (1.5, 2.5, -3.0, -1.9)]
T = 0.2  # wall thickness


def _room():
    x0, x1, y0, y1 = ROOM
    walls = [(x0 - T, x1 + T, y1, y1 + T), (x0 - T, x1 + T, y0 - T, y0), (x1, x1 + T, y0, y1), (x0 - T, x0, y0, y1)]
    return walls + BLOCKS


def test_the_explorer_takes_the_handover_explores_and_gives_the_truck_back(run, tmp_path):  # noqa: F811
    import live_console_probe as lcp
    import teleop_media

    from console.live.server import LiveServer, MediaStore
    from forklift_core.live import real_teleop as rt
    from forklift_core.live.site_record import load_site_record
    from forklift_core.live.survey_record import SurveyRecorder
    from forklift_core.mcu_link.messages import FaultFlag, Mode

    feed = CastFeed(_room())
    permit = bscan_t.bs.ScanPermit(feed, mount=bscan_t.MOUNT, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps)
    feed.permit = permit
    site = tmp_path / "site_record.yaml"
    site.write_text((REPO / "config" / "real" / "site" / "line_site_record_explore.template.yaml").read_text()
                    .replace("site: FILL", "site: hil").replace('date: "FILL"', 'date: "2026-12-12"'))
    survey = SurveyRecorder.open(tmp_path, "hil", site_record=site, header={"tool": "teleop_bridge.py"},
                                 state_row=tb.state_row)
    r = run(scan_permit=permit, survey=survey)  # the arbiter routes the survey requests from its construction
    r.b.survey_explore = True  # as the CLI's --survey-explore: the zone of the record the survey copied
    r.b.survey_zone = [float(v) for v in load_site_record(survey.folder / "site_record.yaml").zone]
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    media.start(period_s=0.02)
    server = LiveServer(r.b.channels, store, tb.welcome(r.b.epoch, scan=True))
    port = server.start()
    stop, page_report, mcu_stops = threading.Event(), {}, []
    report_path = tmp_path / "explore_report.json"
    # the field sheet's command (4b) with a shorter handover wait and wall-time budget: its own process, as on the
    # truck -- in this process its planning held the GIL past a DRIVE's life (73 ms gap, COMMAND_TIMEOUT, 2026-12-12)
    probe_cmd = [sys.executable, str(REPO / "tools" / "live_console_probe.py"), "--port", None, "--report",
                 str(report_path), "--scenario", "explore", "--explore-handoff", "--explore-inset-per-m", "0.05",
                 "--explore-inset-max-m", "0.6", "--explore-path-m", "30", "--explore-handoff-wait-s", "180",
                 "--explore-time-s", "600"]

    cycle = r.b.cycle

    def recorded(now_ns):
        # each cycle's record kept, and the MCU model's fault flags if it goes STOPPING (the evidence a failure needs)
        rec = cycle(now_ns)
        st = r.b.host.state
        if st is not None and st.mode == Mode.STOPPING and not mcu_stops:
            mcu_stops.append({"faults": [f.name for f in FaultFlag if int(st.fault_flags) & int(f)],
                              "gap_ms": rec.get("cycle_gap_ms"), "last": {k: rec.get(k) for k in
                              ("speed", "steer", "drive", "stop", "scan", "delay_s")}})
        r.recs.append(rec)
        return rec

    def loop():
        # the CLI's own loop (tb.run: every cycle a period after the previous one's start, no catching up), not a
        # copy of it (Codex PR-4b r2 P2-7), with the operating loop_slow stop the shared harness turns off (r3 P2:
        # three 45 ms gaps in a second while armed stop the truck, and here they fail the run as they would on it);
        # every console speaks through the websocket server
        r.b.core.loop_slow_count = rt.LOOP_SLOW_COUNT
        r.b.cycle = recorded
        tb.run(r.b, duration_s=None, stop=stop.is_set)

    async def page_script():
        # the operator's page: the lease, [조사 시작] once the rate is verified (an ARM needs it), the three marks at
        # the start T (the handover pose is the start T here), then [자동 탐사] -- and it stays connected
        pg = lcp.Probe(port, page_report)
        pg.client_id = "page"  # its own console client, as the operator's browser is (the explorer is "probe")
        await pg.open()
        try:
            await page_steps(pg)
        finally:
            # its connection closed before the loop ends (-W error: an unclosed socket fails the test, ws1 job 28274)
            for task in (pg._reader, getattr(pg, "_echoer", None)):
                if task is not None:
                    task.cancel()
            await pg.ws.close()

    async def page_steps(pg):
        await pg.until(lambda s: True, 10, label="first_state")
        lease = await pg.request("lease_request")
        pg.lease_id = lease["lease_id"]
        while r.b.core.rate.verdict != "verified" and not stop.is_set():
            await asyncio.sleep(0.2)
        await asyncio.sleep(1.0)
        page_report["start"] = await pg.request("survey_start")
        await asyncio.sleep(3.0)  # the start's stand (the explorer's start T: 2 s of it)
        for mark in ("M1", "M2", "M3"):
            page_report[mark] = await pg.request("survey_mark", mark=mark)
            await asyncio.sleep(0.5)
        await asyncio.sleep(2.0)
        page_report["release"] = await pg.request("lease_release", handoff="explore")  # [자동 탐사]
        pg.lease_id = None
        while not stop.is_set():
            await asyncio.sleep(0.2)

    cycler, explorer = threading.Thread(target=loop, daemon=True), None
    page = threading.Thread(target=lambda: asyncio.run(page_script()), daemon=True)
    try:
        cycler.start()
        probe_cmd[probe_cmd.index(None)] = str(port)
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(REPO / "src"), os.environ.get("PYTHONPATH", "")]))
        explorer = subprocess.Popen(probe_cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        time.sleep(4.0)  # the explorer attached and sees the survey ready
        page.start()
        try:
            out, _ = explorer.communicate(timeout=480.0)
        except subprocess.TimeoutExpired:
            explorer.kill()
            out, _ = explorer.communicate()
            raise AssertionError(("the explorer did not end within 480 s", page_report, out[-2000:])) from None
        assert explorer.returncode == 0 and report_path.is_file(), (explorer.returncode, out[-3000:])
    finally:
        if explorer is not None and explorer.poll() is None:
            explorer.kill()
            explorer.wait()
        stop.set()
        for th in (cycler, page):
            if th.is_alive():
                th.join(timeout=5.0)
        server.stop()
        media.stop()
        survey.close(time.monotonic_ns())
    report = json.loads(report_path.read_text())
    answers = {k: (page_report.get(k) or {}).get("t") for k in ("start", "M1", "M2", "M3", "release")}
    explore_ = report.get("explore") or {}
    assert set(answers.values()) == {"ack"}, (answers, {k: page_report.get(k) for k in answers},
                                              explore_.get("end"), (page_report.get("events") or [])[-8:])
    rep = report["explore"]
    stops = [(x["now_ns"], x.get("stop"), x.get("disarm")) for x in r.recs if x.get("stop") or x.get("disarm")]
    arb = [e for e in r.b.arbiter.events if e.get("event") in ("disarm", "stop", "mode", "latch_released", "arm")]
    assert rep["end"] in ("complete", "partial"), (rep["end"], mcu_stops, rep["legs"][-2:], stops[:6], arb[-8:],
                                                  [x.get("permit_block") for x in r.recs if x.get("permit_block")][-3:])
    assert rep["handoff"] and rep["pose_frame"] == "odom" and rep["start_t"]["restarts"] is not None
    assert rep["lidar_mount"] == [bscan_t.MOUNT[0], bscan_t.MOUNT[1], bscan_t.MOUNT[3]]
    assert rep["planner_curvature_inv_m"] == pytest.approx(tb.planner_curvature(r.b.vehicle))
    gotos = [leg for leg in rep["legs"] if leg["kind"] == "goto"]
    assert gotos and rep["legs"][-1]["kind"] == "return" and rep["legs"][-1]["end"] == "arrived", (
        rep["end"], rep.get("summary"), rep.get("events", [])[-10:], rep.get("handover_site"))
    assert rep["paused"]["t"] == "ack" and rep["lease_release"]["t"] == "ack"
    x, y, _ = permit.pose
    home = rep["start_t"]["pose"]
    assert ((x - home[0]) ** 2 + (y - home[1]) ** 2) ** 0.5 <= 0.4
    assert r.b.arbiter.lease is None  # handed back: the operator takes it to end the survey
    assert r.nonzero()  # the wheels were driven (DRIVEs to the model)
