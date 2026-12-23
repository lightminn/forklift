"""The operator's steps up to a finished B and the record's helpers, shared by the C relook's operating HIL files (one
case a file, so they run side by side): the operating run (``tools/real_autonomy.run_real``) with ``--c-relook on`` on
the MCU model, the real loop, planner, gates and board protocol; only the camera's readings are made up
(tests/integration/fake_recognition.py)."""

from __future__ import annotations

import contextlib
import json
import math
import signal
import time

from test_real_run_operating import (OperatingConsole, _bypass, _confirm_start, _events, _explain, _lease,
                                     _motion_bytes, operating)
from test_real_run_operating_imu import MOUNT, fake, owner_argv, owner_site

from forklift_core.plant import steer_link

LINK = steer_link.DEFAULT_PATH

LENS_BASE_X = 0.619  # depth.yaml's nominal mount, the one an unmeasured site recognises with
DEPTH, WIDTH = 0.30, 0.42  # the bundled pallet's 42 face
B_LENS_M = 1.75  # recognition_bundled.yaml b_observe_distance_m
PID, DEST = "P-S10", "D-S10"


def pallet_centre():
    """The pallet straight ahead of the start, its face ``B_LENS_M`` in front of the lens."""
    from forklift_core.live import real_run as rr
    from test_real_run_operating import REAL, chassis_model_path

    off = rr.chassis_reference(chassis_model_path(REAL / "vehicle.yaml").parent / "forklift.urdf")[1]
    return [round(off + LENS_BASE_X + B_LENS_M + DEPTH / 2, 4), 0.0, 0.0]


class Relook:
    def __init__(self, run, c, tmp_path):
        self.run, self.c, self.reads_log = run, c, tmp_path / "reads.jsonl"

    def reads(self, stage="C"):
        rows = [json.loads(x) for x in self.reads_log.read_text().splitlines()] if self.reads_log.exists() else []
        return [r for r in rows if r["stage"] == stage]

    def asked(self, kind, timeout=20.0, again=("not_still", "slam_stale", "still_changed", "recognition_busy"), **kw):
        """The console's request, made again while the stand settles."""
        end = time.monotonic() + timeout
        while True:
            r = self.c.ask(kind, **kw)
            if r["t"] == "ack" or r.get("reason") not in again or time.monotonic() > end:
                assert r["t"] == "ack", (kind, r, self.c.status.get("recognition"))
                return r
            time.sleep(0.2)

    def observed(self, stage, timeout=30.0):
        s = self.c.wait(lambda s: ((s.get("recognition") or {}).get("observe") or {}).get("stage") == stage
                        and s["recognition"]["observe"]["status"] not in ("observing", "computing"), timeout)
        return s["recognition"]

    def b_driven(self):
        """B recognised, registered, confirmed with the relook it shows, submitted and driven to its end."""
        c = self.c
        _lease(c)
        _confirm_start(c)
        _bypass(c, "d5_pocket")
        self.asked("recognize", stage="B", pallet_id=PID)
        got = self.observed("B")
        assert got["observe"]["status"] == "candidate", got
        reg = self.asked("pallet_register", pallet_id=PID, candidate_id=got["candidates"][0]["candidate_id"])
        s = c.wait(lambda s: (s.get("b_confirm") or {}).get("key") and isinstance(s.get("still_serial"), int), 20)
        assert s["b_confirm"].get("relook") is True, s["b_confirm"]  # the option on: the relook is part of the start
        self.asked("operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"], still_serial=s["still_serial"], b_key=s["b_confirm"]["key"],
                   relook=True)
        self.asked("mission_submit", pallet_id=PID, destination_id=DEST, targets_revision=reg["targets_revision"],
                   register_serial=reg["register_serial"])
        self.until(lambda: self.rows("b_handoff"), 90)
        return reg

    def rows(self, t):
        return _events(self.run.rows(), t)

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


@contextlib.contextmanager
def relooking(mcu_model, tmp_path, *, b_err_deg=0.0, c_read_min_m=0.0, duration_s=300, linked=False, **run_kw):
    """``linked``: the truck's loose steering on the model, and the run steering through its measured table."""
    pallet = pallet_centre()
    site = owner_site(tmp_path / "site", pallet=pallet, pallet_size=(DEPTH, WIDTH))
    reads = {"pallet": [pallet[0], pallet[1], pallet[2] + math.radians(b_err_deg)], "depth_m": DEPTH,
             "b_err_deg": b_err_deg, "c_read_min_m": c_read_min_m, "log": str(tmp_path / "reads.jsonl")}
    with operating(mcu_model, tmp_path, site, duration_s=duration_s,
                   extra_argv=(*owner_argv(site), "--c-relook", "on", *(("--steer-link", str(LINK)) if linked else ())),
                   model_args=("--steer-link", steer_link.load(LINK, use="loose").model_arg()) if linked else (),
                   fake_owner=fake(tmp_path, reads=reads, mount_record=MOUNT[1]), **run_kw) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            yield Relook(run, c, tmp_path)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)


__all__ = ["B_LENS_M", "DEPTH", "Relook", "relooking", "_motion_bytes"]
