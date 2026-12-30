"""A pallet from the floor onto a 10 cm stand and home, then that pallet back to the floor and home, in one operating
run (docs/plans/2026-12-17-raised-drop.md 4, 6). Judged on the model board's own fork height: at the stand's height
from the put-down until the forks are out, on the floor before the way home. ``truck``: the lift as the truck's, by drive
time with no encoder, and the stand holding the forks up while their tips are over it (``--lift-platform``). The LiDAR of this run sees neither the
pallet nor the stand. CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import contextlib
import math
import signal
import sys
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_evidence  # noqa: E402
from relook_hil import FLOOR_MS, TRUCK_LIFT  # noqa: E402
from test_pallet_put_hil import DOWN, HELD_A, UP  # noqa: E402
from forklift_core.live.site_platforms import put as put_platform  # noqa: E402
from test_goto_drive_hil import Truth  # noqa: E402
from test_real_run_hil import axis_rows, mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating import (  # noqa: E402
    FULL_S, LIFT_COUNTED, LIFT_STALL_PROOF, PALLET, PRODUCT, OperatingConsole, Site, _approved_inside_free, _board_lift_identity,
    _closed_record, _events, _explain, _ready_to_submit, operating, self_answers)
from test_real_run_operating_next_pallet import carry  # noqa: E402

DROP_M = 0.10
SUPPORT = (0.6, 0.4)  # depth and width (m)
TIP_M = 1.29  # the fork tips from the rear axle
# the stand straight ahead of the pallet: no cusp on the way to either pick (ws1 job 30116: the second pick's approach to
# the S10-A's drop at (4.0, -1.5, -90 deg) stopped on a cusp off tolerance), and no turn over the stand, which the body
# cannot pass (raised drop 5)
STAND = [4.6, 0.0, 0.0]
# as the new page puts the bundled pallet (console/web/js/platforms.js settle): its face 1-7 cm in from the near edge
DRAWN_SIZE, BUNDLED, FACE_IN_M = (0.6, 0.6), (0.295, 0.455), {"truck_drawn": 0.04, "truck_drawn_deep": 0.07, "truck_high": 0.04}


def carries(rec) -> None:
    """C11: the lift held with its encoder read beside the tape, higher than this job's carry."""
    rec["items"]["lift"]["hold"].append({"raised_cm": 24.0, "sag_cm_after_60s": 0.2, "state_lift_m": 0.24})


def true_heights(rows, axis) -> list:
    """Per mission, the forks' true height above their start in every stage (each tick's board row)."""
    out, i, floor = [{}], 0, axis[0][3]
    for r in rows:
        if r.get("t") == "mission_result":
            out.append({})
        elif r.get("t") == "tick" and r.get("phase"):
            while i + 1 < len(axis) and axis[i + 1][7] <= r["ns"]:
                i += 1
            out[-1].setdefault(r["phase"], []).append(axis[i][3] - floor)
    return out


def hold_up(truth, there: Path, stop, at=STAND, size=SUPPORT) -> None:
    """The stand under the forks while their tips are over it, by the model's own wheels."""
    while not stop.is_set():
        x, y, yaw = truth.now()
        dx, dy, c, s_ = x + TIP_M * math.cos(yaw) - at[0], y + TIP_M * math.sin(yaw) - at[1], math.cos(at[2]), math.sin(at[2])
        over = abs(dx * c + dy * s_) <= size[0] / 2 and abs(dy * c - dx * s_) <= size[1] / 2
        if over != there.exists():
            there.touch() if over else there.unlink()
        time.sleep(0.01)


HIGH_M, TOP_M = 0.20, 0.252  # over what the count alone is sure to clear; config/real/lift_timed.yaml top_m


@pytest.mark.parametrize("lift", ["encoder", "truck", "truck_drawn", "truck_drawn_deep", "truck_high"])
def test_a_pallet_goes_onto_a_stand_and_back_to_the_floor(mcu_model, tmp_path, lift):
    """``truck_drawn``: the stand drawn on the map and the drop's height alone sent, as the new page does."""
    onto_the_stand_and_back(mcu_model, tmp_path, lift)


def onto_the_stand_and_back(mcu_model, tmp_path, lift, *, speed=1.0, camera=None):
    """``speed``: the lift so much faster than its table; ``camera``: "on" or "off", the forks' height by the camera on them (fake_fork_camera.py).
    What the forks did, in m over the floor: {the pallet's way up, its way down: {stage: (least, most)}}."""
    timed, drawn, there, stop = lift != "encoder", lift in FACE_IN_M, tmp_path / "under_the_forks", threading.Event()
    at = STAND if not drawn else [STAND[0] - DRAWN_SIZE[0] / 2 + FACE_IN_M[lift] + BUNDLED[0] / 2, 0.0, 0.0]
    drop_m = HIGH_M if lift == "truck_high" else DROP_M  # ``truck_high``: the forks stand at their very top on the way there
    back = lift != "truck_high"  # picked off one so high the pallet would be raised 4 cm: the operating run does not
    # the truck's own layer file where the lift is the truck's: its clean_scan. The mapping goes by a lift's count, which that one has not: never on,
    # it left the floor behind the truck unseen and a return stood 15 times for 32 s (the truck's four of 2026-12-28 and 29: 15 s in all)
    site = Site(tmp_path / "site", cfg_over=None if timed else _approved_inside_free(_board_lift_identity(mcu_model)), record_over=carries,
                **({"product": f"{PRODUCT} ol=1"} if timed else {}),
                **({"pallet_size": BUNDLED, "pallet_kind": "bundled"} if drawn else {}))
    if drawn:
        put_platform(site.bundle_root, site.map_id, {"id": "a", "pose": STAND, "surface_m": drop_m, "depth_m": DRAWN_SIZE[0], "width_m": DRAWN_SIZE[1]})
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=2 * FULL_S, extra_argv=("--full-transport",),
                   recovery_state=state,
                   # (no play: the axis log then has the wheel's angle, which Truth reads)
                   fork_camera=None if camera is None else {"pallet": PALLET, "pallet_size": BUNDLED, "stand": STAND, "size": DRAWN_SIZE, "stand_m": drop_m,
                                                            "off": camera == "off"},
                   model_args=(*TRUCK_LIFT[:-1], f"{UP * speed:.6f}:{DOWN * speed:.6f}:0:{HELD_A}:{FLOOR_MS}", "--lift-platform", f"{drop_m}:{there}", "--lift-top", str(TOP_M), "--steer-play", "0:0:0") if timed
                   else (*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        if timed:
            truth = Truth(run.axis_log, 0.66)
            for what in ((truth.run, ()), (hold_up, (truth, there, stop, *((STAND, DRAWN_SIZE) if drawn else ())))):
                threading.Thread(target=what[0], args=what[1], daemon=True).start()
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        answered, seen = [], set()
        try:
            reg = _ready_to_submit(c)
            r = c.ask("place", item="drop", id="D-S10", pose=at, surface_m=drop_m, **({} if drawn else {"support_m": list(SUPPORT)}))
            assert r["t"] == "ack", r
            carry(run, c, {**reg, "targets_revision": r["targets_revision"]}, 1, answered, seen)
            time.sleep(2.0)
            r = c.ask("rearm")
            assert r["t"] == "ack", r
            c.wait(lambda s: s["permit"]["state"] == "OFF" and s["control_gen"] == r["control_gen"], 5)
            (put,) = c.status["placement"]["put_down"]
            assert put["surface_m"] == drop_m, put
            assert drawn or [s["surface_m"] for s in c.status["placement"]["stands"]] == [drop_m], c.status["placement"]["stands"]
            if back:
                assert c.ask("place", item="drop", id="D-S10", pose=PALLET, surface_m=0.0)["t"] == "ack"
                r = c.ask("pallet_register", pallet_id="P-S10", pose=put["pose"])  # its height: the stand's, not asked for
                assert r["t"] == "ack", r
                carry(run, c, r, 1, answered, seen)  # the same pallet: one is down
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
            run.model.terminate()  # its axis log flushed and closed: the close's kill would cut the last line (ws1 30118)
            assert run.model.wait(10) == 0, "the model's axis log was not written whole"
        finally:
            stop.set()
            if timed:
                truth.stop.set()
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)
            said = (_events(run.rows(), "end") or [{"reason": "no end row"}])[-1]
            whole = [r["reason"] for r in said.get("results") or []] == ["complete"] * (1 + back)
            rt_evidence.run_end("operating_raised_drop", {**said, "reason": "mission_done"} if whole else said,
                                run.rows(), run.out)
    end = _events(run.rows(), "end")[-1]
    assert [e["reason"] for e in end["results"]] == ["complete"] * (1 + back), end["results"]
    assert not answered and [k for k, _ in self_answers(run.rows())] == ["lifted", "settled", "withdrawn"] * (1 + back), answered
    assert code == 0, end
    up, down = true_heights(run.rows(), axis_rows(run.axis_log))[:2]  # (one mission alone: ``down`` empty)
    span = {k: {p: (round(min(v), 4), round(max(v), 4)) for p, v in h.items()} for k, h in (("up", up), ("down", down))}
    print(span)
    if camera is not None:
        return span, up, down
    assert min(up["transport"]) > (TOP_M - 0.002 if lift == "truck_high" else drop_m + 0.05) and min(up["lower"]) > drop_m - 0.01, span
    if timed:  # off the stand, the pallet not lifted
        assert all(0.005 < h - drop_m < 0.0125 for h in up["withdraw"]), span
    else:
        assert all(abs(h - drop_m) < 0.01 for h in up["withdraw"]), span  # held there until the forks are out
    assert abs(up["settle"][0] - drop_m) < 0.0125 and up["settle"][-1] < 0.012, span
    assert max(up["return_home"]) < 0.012, span
    if not back:
        return
    assert max(down["return_home"]) < 0.012, span
    assert all(abs(h - drop_m) < 0.01 for h in down["insert"]) and min(down["transport"]) > drop_m + 0.05, span
    assert max(down["withdraw"]) < 0.012, span


# the board of 2026-12-29 as it lay to the pallet beside it (map: the middle of its front edge (2.36, 0.12) at 11 deg, the pallet's face (2.41, -0.84)
# at -4.4 deg), that pallet at PALLET here: 0.80 m wide, 0.94 m deep, 3 cm high, its far end not seen and drawn as deep as it is wide
BOARD_YAW = math.radians(15.4)
BOARD_FRONT, BOARD_M, BOARD_DRAWN_M = (2.329, 0.953), 0.03, 0.80


def on_board(m):
    """``m`` in from the middle of the board's front edge."""
    return [BOARD_FRONT[0] + m * math.cos(BOARD_YAW), BOARD_FRONT[1] + m * math.sin(BOARD_YAW), BOARD_YAW]


@pytest.mark.parametrize("unseen", [["back"], []], ids=["far_end_unseen", "as_measured"])
def test_the_truck_days_board_with_its_far_end_unseen_is_put_on(mcu_model, tmp_path, unseen):
    """One mission from the floor beside it onto the board and home: the ways keep off what may go on behind it, which takes neither the way
    before it nor the place on it. ``as_measured``: beside it, for the ways and the time."""
    there, stop, answered, seen = tmp_path / "under_the_forks", threading.Event(), [], set()
    site = Site(tmp_path / "site", record_over=carries, product=f"{PRODUCT} ol=1",
                pallet_size=BUNDLED, pallet_kind="bundled", bounds=[-3.0, 6.0, -3.0, 3.0])  # it turns behind its start: 1 m there stopped it
    put_platform(site.bundle_root, site.map_id, {"id": "board", "pose": on_board(BOARD_DRAWN_M / 2), "surface_m": BOARD_M, "depth_m": BOARD_DRAWN_M,
                                                 "width_m": 0.80, **({"unseen": unseen} if unseen else {})})
    state = tmp_path / "state"
    _closed_record(state)
    with operating(mcu_model, tmp_path, site, duration_s=FULL_S, extra_argv=("--full-transport",), recovery_state=state,
                   model_args=(*TRUCK_LIFT[:-1], f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:{FLOOR_MS}", "--lift-platform", f"{BOARD_M}:{there}",
                               "--lift-top", str(TOP_M), "--steer-play", "0:0:0")) as run:
        truth = Truth(run.axis_log, 0.66)
        for what in ((truth.run, ()), (hold_up, (truth, there, stop, on_board(0.47), (0.94, 0.80)))):
            threading.Thread(target=what[0], args=what[1], daemon=True).start()
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        way, began = [], time.monotonic()
        try:
            reg = _ready_to_submit(c)
            r = c.ask("place", item="drop", id="D-S10", pose=on_board(0.05 + BUNDLED[0] / 2), surface_m=BOARD_M)
            assert r["t"] == "ack", r
            watch = threading.Thread(target=lambda: [(way.append(truth.now()), time.sleep(0.1)) for _ in iter(stop.is_set, True)], daemon=True)
            watch.start()
            carry(run, c, {**reg, "targets_revision": r["targets_revision"]}, 1, answered, seen)
            took = time.monotonic() - began
            warned = [w for w in c.status["warnings"] if w["kind"] in ("other_pallet_close", "platform_unseen_side")]
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        finally:
            stop.set()
            truth.stop.set()
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)
    end = _events(run.rows(), "end")[-1]
    deepest = max((x - BOARD_FRONT[0]) * math.cos(BOARD_YAW) + (y - BOARD_FRONT[1]) * math.sin(BOARD_YAW) for x, y, _ in way)
    drove = sum(math.dist(a[:2], b[:2]) for a, b in zip(way, way[1:], strict=False))
    print("BOARD", {"unseen": unseen, "s": round(took, 1), "drove_m": round(drove, 2), "axle_deepest_m": round(deepest, 2), "warned": warned,
                    "results": end["results"]}, flush=True)
    assert [e["reason"] for e in end["results"]] == ["complete"] and code == 0, end
    assert not answered, answered
