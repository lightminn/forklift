"""B to its stand, C read there and C's own mission in to the lift on the operating run, with the measured steering table
(plan docs/plans/2026-12-23-c-start-from-stand.md): C's plan starts from where C is read, the pallet square to the truck's
start or turned."""

import json
import math
import signal
import threading
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, SURE_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


@pytest.mark.parametrize(("yaw_deg", "near"), [(0.0, False), (25.0, False), (0.0, True)])
def test_c_goes_in_and_lifts_from_where_it_is_read(mcu_model, tmp_path, yaw_deg, near):
    """``near``: the camera is sure inside ``SURE_M`` only, so C is read from nearer than B's stand
    (docs/plans/2026-12-23-c-near-read.md)."""
    camera = {"c_sure_m": SURE_M, "c_far_frames": 3} if near else {}
    with relooking(mcu_model, tmp_path, linked=True, yaw_deg=yaw_deg, duration_s=900 if yaw_deg else 300,
                   **camera) as r:
        r.b_driven()
        end = r.c_lifted(relooks=near)
        print("END", json.dumps(end))
        assert end["reason"] == "s10_lifted", end
        ticks = r.rows("tick")
        lift = next(t for t in ticks if t.get("phase") == "lift")
        x, y, yaw = pallet_centre(yaw_deg)
        rx, ry, ryaw = lift["rear"]
        aside = -math.sin(yaw) * (rx - x) + math.cos(yaw) * (ry - y)
        turned = math.remainder(ryaw - yaw, math.tau)
        c = r.rows("c_mission")[-1]["c"]
        print("STRAIGHT_IN", json.dumps(end["c_mission"].get("straight_in")))
        if near:  # in line with the pallet where it was read: straight in from there, nothing driven back
            assert end["c_mission"]["straight_in"]["why"] is None, end["c_mission"]["straight_in"]
            since = r.rows("c_mission")[-1]["ns"]  # C's own mission adopted
            back = [q for q in r.rows("frame_queued") if q.get("purpose") == "drive" and (q.get("speed_mps") or 0.0) < 0.0
                    and q["decided_ns"] >= since]
            assert not back, back[:3]
        tips = math.cos(yaw) * (rx - x) + math.sin(yaw) * (ry - y) + DEPTH / 2
        starts = [t["core_t"] for t in ticks if t.get("phase") == "approach"]
        print("LIFT", json.dumps({"yaw_deg": yaw_deg, "near": near, "aside_mm": 1000 * aside, "turned_deg": math.degrees(turned),
                                  "rear_past_face_m": tips, "start_s": starts[0], "lift_begun_s": lift["core_t"],
                                  "ended_s": end["ended_s"], "gap": c["gap"]}))
        # the blades' room beside the legs is 45 mm less what the turn takes over the deck's depth
        assert abs(aside + math.sin(turned) * 1.29) < 0.02 and abs(turned) < math.radians(2.0)
        assert not [t for t in ticks if any(w in str(t.get("reason")) for w in ("b_sweep_bound", "insert_yaw_bound",
                                                                               "insert_fit_bound", "c_region"))]
        writes = end["c_mission"]["insert_writes"]
        assert writes["last"]["envelope"]["kappa_basis"] == "steer_bound", writes  # through the measured table


def _held_at_the_start(r, held_s):
    """The drive wheels stand for ``held_s`` as the insertion begins, then turn: the board's own control has pushed harder
    meanwhile and they start faster than asked, as the truck's do."""
    over = threading.Event()

    def hold():
        while not over.is_set():
            if ((r.c.status or {}).get("mission") or {}).get("phase") == "insert":
                r.run.model.send_signal(signal.SIGUSR2)
                time.sleep(held_s)
                r.run.model.send_signal(signal.SIGUSR2)
                return
            time.sleep(0.01)

    threading.Thread(target=hold, daemon=True).start()
    return over


@pytest.mark.parametrize(("held_s", "peak"), [(0.12, (0.070, 0.088)), (0.24, (0.085, 0.108))], ids=["mock", "truck"])
def test_c_goes_in_though_the_start_goes_faster_than_asked(mcu_model, tmp_path, held_s, peak):
    """0.06 m/s asked, and at the insertion's start up to 0.077 (the slowed mock day of 2026-12-25) or 0.093 (the truck's
    drives of 2026-12-22 to 24: up to 0.033 over), the truck 9 mm beside the pallet's middle line: the stop from that
    speed no longer fitted and the mission ended (``insert_yaw_bound``) with the tips 24 cm before the pallet."""
    with relooking(mcu_model, tmp_path, linked=True, duration_s=300, b_off_m=(0.0, 0.009)) as r:
        over = _held_at_the_start(r, held_s)
        try:
            r.b_driven()
            end = r.c_lifted()
        finally:
            over.set()
            at = [(t["core_t"], t["odom"][0]) for t in r.rows("tick") if t.get("phase") == "insert"]
            v = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(at, at[5:])][:100]
            ends = [q["reason"] for q in r.rows("mission_result")]
            print("START", json.dumps({"held_s": held_s, "peak_mps": round(max(v, default=0.0), 3), "ends": ends}))
        assert end["reason"] == "s10_lifted", end
        assert peak[0] <= max(v) <= peak[1]
        writes = end["c_mission"]["insert_writes"]
        print("OVER", json.dumps({"at": writes["last"]["fit"]["offset_at_face_m"], **(writes.get("over_speed") or {})}))
        assert (writes.get("over_speed") or {}).get("held", 0) == 0, writes


@pytest.mark.parametrize("deck", [False, True], ids=["as-read", "steered"])
def test_from_beside_the_way_the_forks_go_to_the_middle_where_the_camera_steers(mcu_model, tmp_path, deck):
    """B read the pallet 15 mm to the left and the truck stands that far beside its way: C goes straight in from there, the forks
    that far beside its middle, or, the camera steering (hwday_looks/insert_steer), in its middle."""
    with relooking(mcu_model, tmp_path, linked=True, duration_s=300, b_off_m=(0.0, 0.015), deck=deck) as r:
        r.b_driven()
        end = r.c_lifted()
        assert end["reason"] == "s10_lifted", end
        x, y, yaw = pallet_centre()
        rx, ry, ryaw = next(t for t in r.rows("tick") if t.get("phase") == "lift")["odom"]
        tips = -math.sin(yaw) * (rx - x) + math.cos(yaw) * (ry - y) + 1.29 * math.sin(ryaw - yaw)
        print("TIPS", json.dumps({"deck": deck, "aside_mm": 1000 * tips, "reads": len(r.rows("deck_track"))}))
        assert abs(tips) < 0.007 if deck else 0.008 < tips < 0.022
        assert bool(r.rows("deck_track")) is deck
