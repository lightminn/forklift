"""The operator's steps up to a finished B and the record's helpers, shared by the C relook's operating HIL files (one
case a file, so they run side by side): the operating run (``tools/real_autonomy.run_real``) with ``--c-relook on`` on
the MCU model, the real loop, planner, gates and board protocol; only the camera's readings are made up
(tests/integration/fake_recognition.py)."""

from __future__ import annotations

import contextlib
import json
import math
import os
import signal
import time
from pathlib import Path

import rt_evidence
import yaml
from test_pallet_put_hil import DOWN, HELD_A, UP
import truck_errors  # noqa: E402
import truck_scene  # noqa: E402
from test_real_run_operating import (LIFT_COUNTED, LIFT_STALL_PROOF, PRODUCT, OperatingConsole, _approved_inside_free,
                                     _board_lift_identity, _bypass, _closed_record, _confirm_start, _events, _explain, _lease,
                                     _motion_bytes, operating)
from test_real_run_operating_imu import MOUNT, fake, owner_argv, owner_site

from forklift_core.live.real_loop import GO_NO_WAY, GO_WAITS_FOR
from forklift_core.live.real_run import kind_insert_m
from forklift_core.live.site_placements import write_placements
from forklift_core.plant import steer_link
from forklift_core.plant.lift_timed import load_lift_timed

LINK = steer_link.DEFAULT_PATH
# the two drive duties apart as they start, median / 90 %: the truck 0.005 / 0.021 (2026-12-28), the model without give
# 0.055 / 0.139 (its PIs wound up against each other), with 0.3 0.015 / 0.030, with 1.0 0.008 / 0.018
WHEEL_GIVE = "1.0"

# base_link: 0.374 m behind the fork tips (tape and drives, 2026-12-23), where the run itself puts it: depth.yaml's nominal
# 0.619 with its taped row. The bench had set the nominal to this, and the taped row then took the 4.3 cm off twice
LENS_BASE_X = 0.576
DEPTH, WIDTH = 0.30, 0.42  # the bundled pallet's 42 face
INSERT_M = kind_insert_m("bundled")  # how deep the forks go into it (config/real/pallet_kinds.yaml)
B_LENS_M = 1.75  # recognition_bundled.yaml b_observe_distance_m
# the lens-to-face distance the fake camera is sure of the pallet within: the truck's own frames of 2026-12-23, as the
# operating run reads them since 2026-12-25, are counted at 0.73 m (8 of 12) and nearer, and are not at 0.83 m (2 of 11)
SURE_M = 0.74
# the truck's lift: no encoder that reads, a board with the open-loop press, the motor wired the other way, the speeds of
# config/real/lift_timed.yaml, and the slack that file counts wound off at the floor before the forks leave it (without
# it every raise from the floor went 2 cm past what was asked, 2026-12-25)
FLOOR_MS = round(1000 * load_lift_timed(Path(__file__).resolve().parents[2] / "config/real/lift_timed.yaml").floor_delay_s)
TRUCK_LIFT = ("--kth-invalid-at-ms", "H:0", "--lift-wired-reverse", "1", "--lift-open",
              f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:{FLOOR_MS}")
PID, DEST = "P-S10", "D-S10"


def pallet_centre(yaw_deg=0.0):
    """The pallet straight ahead of the start, its face's centre ``B_LENS_M`` in front of the lens, turned ``yaw_deg``."""
    from forklift_core.live import real_run as rr
    from test_real_run_operating import REAL, chassis_model_path

    off = rr.chassis_reference(chassis_model_path(REAL / "vehicle.yaml").parent / "forklift.urdf")[1]
    yaw = math.radians(yaw_deg)
    return [round(off + LENS_BASE_X + B_LENS_M + DEPTH / 2 * math.cos(yaw), 4), round(DEPTH / 2 * math.sin(yaw), 4),
            round(yaw, 6)]


class Relook:
    def __init__(self, run, c, tmp_path, picked=None):
        self.run, self.c, self.reads_log, self.picked = run, c, tmp_path / "reads.jsonl", picked

    def reads(self, stage="C"):
        rows = [json.loads(x) for x in self.reads_log.read_text().splitlines()] if self.reads_log.exists() else []
        return [r for r in rows if r["stage"] == stage]

    def asked(self, kind, timeout=20.0, again=("not_still", "slam_stale", "still_changed", "recognition_busy"), **kw):
        """The console's request, made again while the stand settles. A lease that ran out meanwhile (1 s without the
        page's renewal, on a loaded host) is taken again, as the operator would -- the truck standing only."""
        end = time.monotonic() + timeout
        while True:
            r = self.c.ask(kind, **kw)
            if r.get("reason") == "no_lease" and self.c.status.get("standing") and time.monotonic() < end:
                got = self.c.ask("lease_request")
                print("LEASE_AGAIN", kind, got.get("t"), got.get("reason"))
                if got["t"] == "ack":
                    self.c.lease = got["lease_id"]
                time.sleep(0.2)
                continue
            passing = r.get("reason") in again or str(r.get("reason")).startswith(GO_WAITS_FOR)  # as the page and the loop
            if r["t"] == "ack" or not passing or time.monotonic() > end:
                assert r["t"] == "ack", (kind, r, self.c.status.get("recognition"))
                return r
            time.sleep(0.2)

    def observed(self, stage, timeout=30.0, of=None):
        """The answer of the look at ``stage``; ``of``: of that very look, an earlier one's being shown until then."""
        s = self.c.wait(lambda s: ((s.get("recognition") or {}).get("observe") or {}).get("stage") == stage
                        and of in (None, s["recognition"]["observe"]["observe_id"])
                        and s["recognition"]["observe"]["status"] not in ("observing", "computing"), timeout)
        return s["recognition"]

    def b_driven(self, stops=None):
        """B recognised, registered, confirmed with the relook it shows, submitted and driven to its end. ``stops``: how that
        mission may end short of the stand; the operator then looks and presses once more, as this start by hand asks (one press
        goes on by itself: ``one_press``), and it gets there. Arrived at the first press there is nothing to press again."""
        c = self.c
        _lease(c)
        _confirm_start(c)
        _bypass(c, "d5_pocket")
        if self.picked is not None:
            self.asked("place", item="pallet", id=PID, pose=self.picked)
        if stops is not None:
            got, reg = self.b_pressed(may_fail=True)
            print("FIRST_PRESS", [r["reason"] for r in got] or "arrived")
            if not got:
                return reg
            assert [r["reason"] for r in got] == [stops], got
            time.sleep(1.0)
            again = self.asked("rearm")
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == again["control_gen"], 5)
            return self.b_pressed(near=True)
        return self.b_pressed()

    def b_pressed(self, may_fail=False, near=False):
        """One start by hand of ``b_driven``: what it registered; ``may_fail``: with the ends of the missions that failed first.
        ``near``: from where a mission ended, nearer than B reads for sure: the page offers that read too (``distance``)."""
        c = self.c
        before = len(self.rows("mission_result"))
        got = self.observed("B", of=self.asked("recognize", stage="B", pallet_id=PID)["observe_id"])
        cand = got["candidates"][0]
        assert got["observe"]["status"] == "candidate" or (
            near and got["observe"]["status"] == "low_confidence" and cand["flags"] == ["distance"] and cand["registrable"]), got
        reg = self.asked("pallet_register", pallet_id=PID, candidate_id=cand["candidate_id"])
        # the status that shows this very registration: the map's own of the pallet was in force until now
        s = c.wait(lambda s: (s.get("b_confirm") or {}).get("key") and isinstance(s.get("still_serial"), int)
                   and s["b_confirm"].get("register_serial") == reg["register_serial"], 20)
        assert s["b_confirm"].get("relook") is True, s["b_confirm"]  # the option on: the relook is part of the start
        self.asked("operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"], still_serial=s["still_serial"], b_key=s["b_confirm"]["key"],
                   relook=True)
        self.asked("mission_submit", pallet_id=PID, destination_id=DEST, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"])
        got = self.until(lambda: self.rows("b_handoff") or self.rows("mission_result")[before:], 240)
        if got[0].get("reason") == "b_plan_changed":  # the way leaves the area drawn: the operator confirms the way itself
            time.sleep(0.5)
            if c.status["permit"]["state"] == "LATCHED":  # a slow host may have stopped it meanwhile (nothing moves yet)
                again = self.asked("rearm")
                c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == again["control_gen"], 5)
            s = c.wait(lambda s: s.get("b_preview") is not None and (s.get("b_confirm") or {}).get("key"), 20)
            self.asked("operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                       register_serial=reg["register_serial"], still_serial=s["still_serial"],
                       b_key=s["b_confirm"]["key"], b_preview=s["b_preview"]["hash"], relook=True)
            self.asked("mission_submit", pallet_id=PID, destination_id=DEST, targets_revision=reg["targets_revision"],
                       register_serial=reg["register_serial"])
            # (a way to a turned pallet is 9-10 m with seven gear changes in this room; its end leaves the truck stopped.
            # Waited for on the console's status: reading the growing record keeps the operator's signals waiting)
            c.wait(lambda s: s["permit"]["state"] == "LATCHED", 540)
        # (a B that arrived hands over once the board has answered its DISARM, a tick or more after its result)
        def failed():
            return [r for r in self.rows("mission_result")[before:]
                    if r.get("reason") not in ("b_plan_changed", "approach_only_done")]

        self.until(lambda: self.rows("b_handoff") or failed(), 30, step=2.0)
        if may_fail:
            return failed(), reg
        assert self.rows("b_handoff"), self.rows("mission_result")
        return reg

    def c_submitted(self, relooks=False):
        """C looked for at B's stand (``relooks``: read from where the truck then goes by itself), registered, confirmed and
        submitted."""
        c = self.c
        time.sleep(2.0)
        again = self.asked("rearm")  # B's end left the truck stopped
        c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == again["control_gen"], 5)
        self.look()
        if relooks:
            end = self.ended()
            assert end["state"] == "read", self.relook_rows()
            time.sleep(1.0)
            if c.status["permit"]["state"] == "LATCHED":  # its own move ended as B's did
                again = self.asked("rearm")
                c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == again["control_gen"], 5)
        (cand,) = [x for x in self.observed("C")["candidates"] if x["stage"] == "C"]
        assert cand["registrable"], cand
        reg = self.asked("pallet_register", pallet_id=PID, candidate_id=cand["candidate_id"])
        s = c.wait(lambda s: isinstance(s.get("still_serial"), int), 20)
        self.asked("operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"], still_serial=s["still_serial"])
        self.asked("mission_submit", pallet_id=PID, destination_id=DEST, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"])

    def carried(self, timeout):
        """The whole transport of the C mission just submitted, each question answered as the operator would once the truck
        shows it: the mission's result."""
        seen, end = set(), time.monotonic() + timeout
        while time.monotonic() < end:
            assert self.run.proc.poll() is None, self.rows("mission_result")
            op = self.c.status["operator_request"]
            if op is not None and op["serial"] not in seen:
                seen.add(op["serial"])
                self.c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
                           verdict=rt_evidence.looked_at(self.run.axis_log, op))
            if self.c.status["permit"]["state"] == "LATCHED" and self.c.status["mission"]["status"] == "idle":
                break
            time.sleep(0.05)
        return self.until(lambda: [r for r in self.rows("mission_result") if r.get("c_mission")], 30)[-1]

    def c_lifted(self, relooks=False):
        """C submitted (``c_submitted``), driven in and lifted, nobody asked: the mission's result (the operating stop at the
        lift, ``s10_lifted``)."""
        c = self.c
        self.c_submitted(relooks)
        # (the record is not read here: long enough by now to keep the console's own signals waiting)
        s = c.wait(lambda s: s["operator_request"] is not None or s["permit"]["state"] == "LATCHED", 150)
        assert s["operator_request"] is None and [q["kind"] for q in s["self_checks"]] == ["lifted"], \
            (s["operator_request"], self.rows("mission_result")[1:], s["permit"])
        self.really(s["self_checks"][-1])
        return self.until(lambda: [r for r in self.rows("mission_result") if r.get("c_mission")], 30)[-1]

    def really(self, told):
        """What the vehicle answered itself is so on the model: the forks' true height, never the run's own count."""
        assert told["how"] == "again" or rt_evidence.looked_at(self.run.axis_log, told) == "confirm", told

    def one_press(self, timeout, *, called=False, drop=None, went_on=(), person_s=None, again=False):
        """docs/plans/2026-12-25-one-press-camera.md: the pallet put on the map where the operator thinks it stands, one start
        (its confirmation and its submit), and nothing asked of anybody on the way: the job's result and the seconds from the
        press to it. Whatever sends the person to the pallet ends it here: a failure, or (``called``) what is waited for.
        ``went_on``: ends the loop goes on from by itself. ``person_s``: the person is there and, called, looks again after so
        many seconds instead (``called_for``: what for, each time). ``again``: the next job of the same run, its lease held on."""
        self.called_for = []
        c, ended = self.c, 0
        judged = {(q["mission_id"], q["serial"]) for q in (c.status or {}).get("self_checks") or ()} if again else set()
        if again:
            ended = len(self.results())
        else:
            _lease(c)
            _confirm_start(c)
        if drop is not None:  # where it is put down, instead of the site's own
            self.asked("place", item="drop", id=DEST, pose=drop, surface_m=0.0)
        put = self.asked("place", item="pallet", id=PID, pose=self.picked)
        # the status that shows this very place, its registration in force: what the page's button waits for
        s = c.wait(lambda s: (s.get("placement") or {}).get("rev") == put["placement_rev"]
                   and (s.get("b_confirm") or {}).get("key") and isinstance(s.get("still_serial"), int)
                   and ((s.get("recognition") or {}).get("registration") or {}).get("valid") is True
                   and s["b_confirm"].get("register_serial") == s["register_serial"], 30)
        assert s["b_confirm"].get("goes_on") is True and not s["placement"]["start_bypass"], (s["b_confirm"], s["placement"])
        reg = {"targets_revision": s["targets_revision"], "register_serial": s["register_serial"]}
        t0 = time.monotonic()
        if s["permit"].get("start_rearms"):  # the last job's own end holds the truck: the page's press lets it go first
            gen = self.asked("rearm")["control_gen"]
            s = c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == gen and isinstance(s.get("still_serial"), int), 10)
        self.asked("operator_start", pallet_id=PID, still_serial=s["still_serial"], b_key=s["b_confirm"]["key"], relook=True,
                   goes_on=True, **reg)
        self.asked("mission_submit", pallet_id=PID, destination_id=DEST, **reg)
        read_at = 0.0
        while time.monotonic() - t0 < timeout:
            assert self.run.proc.poll() is None, _explain(self.run)
            st = self.c.status
            self.back_again(st)
            assert st["operator_request"] is None, (st["operator_request"], st["self_checks"])
            for told in st["self_checks"]:
                if (told["mission_id"], told["serial"]) not in judged:  # the last job's were judged while they were so
                    self.really(told)
                    judged.add((told["mission_id"], told["serial"]))
            if called and (st.get("c_relook") or {}).get("state") == "person":
                return st["c_relook"], time.monotonic() - t0
            if person_s is not None and (st.get("c_relook") or {}).get("state") == "person":
                self.called_for.append(st["c_relook"].get("why"))
                time.sleep(person_s)
                if c.status["permit"]["state"] == "LATCHED":
                    self.asked("rearm")
                    c.wait(lambda s: s["permit"]["state"] == "OFF", 10)
                self.asked("recognize", stage="C", pallet_id=PID, goes_on=True)  # the page's
                c.wait(lambda s: (s.get("c_relook") or {}).get("state") != "person", 60)
                continue
            assert (st.get("c_relook") or {}).get("state") != "person", (st["c_relook"], self.relook_rows())
            # the record grows long: read only where the truck stands with nothing running
            if st["permit"]["state"] == "LATCHED" and st["mission"]["status"] == "idle" and time.monotonic() - read_at > 5.0:
                read_at = time.monotonic()
                got = [r for r in self.results()[ended:] if r.get("reason") not in ("b_plan_changed", "approach_only_done", *went_on)
                       and not ("blade_way_blocked" in went_on and GO_NO_WAY.match(str(r.get("reason"))))]  # both are gone on from alike
                if got:
                    return got[-1], time.monotonic() - t0
            time.sleep(0.05)
        raise AssertionError((self.rows("mission_result"), self.relook_rows()))

    def back_again(self, st) -> None:
        """The run waits for this page, its lease run out over an open connection: taken again, as the page does by itself
        (protocol.js). Not while a test holds the page away (``lease`` None)."""
        w = st.get("operator_wait")
        if w and w["left_s"] is not None and w["client_id"] == self.c.client_id and self.c.lease is not None \
                and time.monotonic() - getattr(self, "_asked_back", 0.0) > 1.0:
            self._asked_back = time.monotonic()
            got = self.c.ask("lease_request")
            print("LEASE_BACK", w.get("reason"), got.get("t"), got.get("reason"))
            if got["t"] == "ack":
                self.c.lease = got["lease_id"]

    def rows(self, t):
        return _events(self.run.rows(), t)

    def results(self):
        """The ``mission_result`` rows so far, only what was written since the last look read: the whole record, 50 MB after six
        minutes, held this process for over a second, and with it the mock LiDAR's thread -- which the run then took for a
        break of the scans' connection (six aisles of 2026-12-29: at every such look, 5 s apart)."""
        at, held = getattr(self, "_results", (0, []))
        with open(self.run.out / "run.jsonl", "rb") as f:
            f.seek(at)
            for line in f:
                if not line.endswith(b"\n"):
                    break
                at += len(line)
                if b'"mission_result"' in line[:40]:
                    held.append(json.loads(line))
        self._results = (at, held)
        return held

    def relook_rows(self):
        return self.rows("c_relook")

    def until(self, cond, timeout, step=0.2):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            got = cond()
            if got:
                return got
            assert self.run.proc.poll() is None, _explain(self.run)
            time.sleep(step)
        raise AssertionError((self.c.status.get("permit"), self.c.status.get("mission"), self.c.status.get("c_relook"),
                              self.c.status.get("last_refusal"), self.relook_rows()[-3:]))

    def drives_after(self, ns):
        """The moving DRIVEs the board's link took after ``ns`` (first bytes written)."""
        rows = self.run.rows()
        speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
        return [w for w in _events(rows, "frame_written")
                if w["kind"] == "DRIVE" and w["written_ns"] > ns and speed.get(w["seq"]) not in (None, 0.0)]

    def look(self):
        """The console's own C at the B stand."""
        self.asked("recognize", stage="C", pallet_id=PID)

    def ended(self, timeout=120):
        """The relook's end: read, or the person's."""
        return self.until(lambda: next((r for r in self.relook_rows() if r["state"] in ("read", "person")), None), timeout)


def looks_of(off):
    """``truck["looks"]`` by FK_LOOKS: the camera's picture drawn with the truck's errors and read (nothing said, or "drawn"), "old": the pallet always
    read, put off by as much as the truck's reads were ("whole" in ``off``: as the whole pallet's fit)."""
    said = os.environ.get("FK_LOOKS") or "drawn"
    return False if off & {"looks", "all"} else said if said != "old" else "whole" if "whole" in off else True


def _erring(truck, pallet):
    """``reads`` under ``truck``: the pallet as it stands from where the truck really is, and the looks' own errors."""
    if truck is None:
        return {}
    yaw = (truck.get("slam") or {}).get("lidar_yaw_deg", 0.0)
    return {"pallet": list(truck_errors.true_from_start(yaw, tuple(pallet))), "truth_seed": truck["seed"], "pushed": truck.get("pushed"), "pallet_file": truck.get("pallet_file"),
            "wheels_err": bool((truck.get("slam") or {}).get("wheels", truck.get("slam") is not None)),
            **({"looks_seed": truck["seed"], "whole": truck["looks"] == "whole"} if truck.get("looks") else {}),
            **({"drawn": True, "looks_seed": truck["seed"]} if truck.get("looks") == "drawn" else {})}


@contextlib.contextmanager
def relooking(mcu_model, tmp_path, *, b_err_deg=0.0, b_off_m=(0.0, 0.0), c_sure_m=9.0, c_far_frames=0, c_says=(), no_depth=False, deck=False, thing_looks=0, foot_looks=0, foot_turned_deg=0.0, straight=False, duration_s=300,
              linked=False, link=None, yaw_deg=0.0, whole=False, lift="truck", placed=None, wheels="", pallet=None, bounds=None,
              beam_err_s=None, imu=None, gyro=None, truck=None, narrow=False, remembered=(), wall=None, **run_kw):
    """``c_sure_m`` ... ``c_says``: fake_recognition.py's. ``linked``: the truck's loose steering on the model, and the run steering through its measured table. ``yaw_deg``:
    how the pallet stands to the truck's start; turned, it is picked by hand on the map as if it stood square, and the way
    starts where the truck stands (a taped one's starts at the stand drawn for it). ``link``: the model's table (``model_arg``) instead of the one the
    run steers by. ``whole``: the whole transport, on a site
    of its own state. ``lift``: ``truck``, by drive time as the truck's (config/real/lift_timed.yaml); ``encoder`` for a
    comparison only -- a whole transport then has its inside-free clearing approved, which the truck cannot have. ``placed``:
    where the operator puts the pallet on the map, (forward m, left m, turned deg) off where it stands (``Relook.one_press``).
    ``wheels``: the drive wheels' dry friction (--wheel-friction), the two turning as one: the stiffer to start, the further
    over the speed asked they go once they turn. ``pallet``: its centre (x, y, yaw) from the truck's start instead.
    ``bounds``: the site's (x_min, x_max, y_min, y_max) instead. ``beam_err_s``: the bound on a scan's times (the rig's
    0.002 s; the truck's lidar.yaml says 0.013). ``imu``: the truck's own IMU stand and watch limits, each sample shaking by
    these standard deviations (m/s^2); None: the rig's wider limits.
    ``gyro``: (its bias, the turn the wheels do not tell while they roll), rad/s; None: one that says 0 on and on.
    ``narrow``: the narrow aisle's planner, as chosen on the page.
    ``wall``: (the wheels' friction under load --wheel-load, the duty more a block takes --wheel-wall), instead of ``wheels``: SIGUSR2 to the model
    puts the block there. The motors' currents are told with it.
    ``remembered``: where earlier runs' file says pallets were put down, (x, y, yaw) each; none of them is there.
    ``truck``: tests/integration/truck_errors.py's, {"seed", "slam": how ``Slam`` answers or None for none, "looks": whether the
    reads err as the truck's ("whole": as the whole pallet's fit does; "drawn": the camera's picture is drawn with the truck's errors and read), "scene": truck_scene.World's room, boxes and people, "pushed": (after so many looks, m along the
    pallet, m aside, degrees) it is moved, "pallet_file": where the test writes its place [x, y, yaw] once it was carried}; ``pallet`` is then its place on the map from the start the run is told."""
    assert lift in ("truck", "encoder"), lift
    counted = whole and lift == "encoder"
    pallet, square = (pallet_centre(yaw_deg), pallet_centre()) if pallet is None else (list(pallet), list(pallet))
    approved = _approved_inside_free(_board_lift_identity(mcu_model)) if counted else None

    def also(cfg):
        if beam_err_s is not None:
            lidar = yaml.safe_load((cfg / "lidar.yaml").read_text())
            lidar["timing"]["first_beam_err_s"] = float(beam_err_s)
            (cfg / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
        if approved is not None:  # bound to the file as it is now
            approved(cfg)

    site = owner_site(tmp_path / "site", pallet=square, pallet_size=(DEPTH, WIDTH), pallet_kind="bundled", bounds=bounds, also=also, as_shipped=imu is not None,
                      **({"product": f"{PRODUCT} ol=1"} if lift == "truck" else {}),
                      **({"drawn": truck_scene.stands(**truck["scene"])} if (truck or {}).get("scene") else {}))
    reads = {"pallet": [pallet[0], pallet[1], pallet[2] + math.radians(b_err_deg)], "depth_m": DEPTH,
             "b_err_deg": b_err_deg, "b_off_m": list(b_off_m), "c_sure_m": c_sure_m, "c_far_frames": c_far_frames, "c_says": list(c_says),
             **(_erring(truck, pallet)), "no_depth": no_depth, "deck": deck, "straight": straight, "thing_looks": thing_looks, "foot_looks": foot_looks, "foot_turned_deg": foot_turned_deg, "log": str(tmp_path / "reads.jsonl"), "seen_now": str(tmp_path / "seen_now.json")}
    if remembered:
        write_placements(site.bundle_root, site.map_id, {"put_down": [{"id": f"P-S10-{k}", "pose": list(p)} for k, p in enumerate(remembered, 2)]})
    if whole:
        _closed_record(tmp_path / "state")
        run_kw["recovery_state"] = tmp_path / "state"
    with operating(mcu_model, tmp_path, site, duration_s=duration_s,
                   extra_argv=(*owner_argv(site), "--c-relook", "on", *(("--steer-link", str(LINK)) if linked else ()),
                               *(("--full-transport",) if whole else ()), *(("--narrow-aisle", "on") if narrow else ())),
                   model_args=(*(("--steer-link", link or steer_link.load(LINK, use="loose").model_arg()) if linked else ()),
                               *(("--wheel-load", wall[0], "--wheel-together", "1", "--wheel-wall", wall[1]) if wall else ()),
                               *(("--wheel-friction", wheels, "--wheel-together", "1", "--wheel-give", WHEEL_GIVE) if wheels else ()),
                               *(TRUCK_LIFT if lift == "truck" else (*LIFT_COUNTED, *LIFT_STALL_PROOF) if counted else ())),
                   fake_owner=fake(tmp_path, reads=reads, mount_record=MOUNT[1], **({} if imu is None else {"shake": list(imu)}),
                                   **({} if gyro is None else {"gyro_bias": gyro[0], "gyro_unseen": gyro[1]}),
                                   **({"gyro_seed": truck["seed"]} if gyro is not None and _erring(truck, pallet).get("wheels_err") else {})),
                   **run_kw) as run:
        if truck is not None and truck.get("slam") is not None:
            run.bridge.place = truck_errors.Slam(run.axis_log, truck["seed"], **truck["slam"])
        if truck is not None and truck.get("scene") is not None:
            wheels = truck.get("slam") is not None and truck["slam"].get("wheels", True)
            run.scan.world = truck_scene.World(truck_errors.Truth(run.axis_log, truck["seed"] if wheels else None), seed=truck["seed"], told=tmp_path / "seen_now.json", **truck["scene"])
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            picked = square if yaw_deg else None
            if placed is not None:
                picked = [pallet[0] + placed[0], pallet[1] + placed[1], pallet[2] + math.radians(placed[2])]
            yield Relook(run, c, tmp_path, picked=picked)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)


__all__ = ["B_LENS_M", "DEPTH", "INSERT_M", "Relook", "relooking", "_motion_bytes"]
