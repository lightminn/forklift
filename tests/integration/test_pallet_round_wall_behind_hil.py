"""The way home from a pallet put down with a wall behind the truck. In mixed round 54 (2027-01-01) the search had none from where the truck
backed out to, and it backed 0.30 m three times with 0.84 m behind it: into the wall. Here as it was, and with the wall moved up to it."""
import pytest
import test_pallet_round_hil as rounds
from test_goto_drive_hil import STALL, bscan_t, mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import ROOM

CASE = ((2.592, 0.465, 10.8), (0.045, -0.004, -2.8), 0.0198, STALL, "wall behind")
DROP = (3.898, 1.733, -168.2)
REAR_M = 5.76  # x of the truck's rear, out of the pallet put down there
BLOCKS = ((-2.575, -1.679, 1.051, 1.783), (5.990, 6.707, 0.492, 0.926))
(_, _, TOP, _), (*_, LOW), (RIGHT, *_), (_, LEFT, *_) = bscan_t.WALLS


@pytest.mark.slow
@pytest.mark.parametrize("seed", [54, 1, 2])
@pytest.mark.parametrize("gap_m", [0.3, 0.5, 0.8])
def test_the_way_home_with_a_wall_behind_the_truck_touches_nothing(run, tmp_path, monkeypatch, gap_m, seed):  # noqa: F811
    monkeypatch.setitem(rounds.DROPS, CASE[4], DROP)
    wall = [] if gap_m == 0.8 else [(REAR_M + gap_m, RIGHT, 1.0, TOP)]  # the room's own is 0.84 m off
    a, cam, ev = rounds.round_(run, tmp_path, CASE, room=[*ROOM, *BLOCKS], kept_blocks=wall, seed=seed, zone=[LEFT - 0.6, RIGHT + 0.6, LOW - 0.6, TOP + 0.6])
    if gap_m < 0.4:  # 5 cm on and 15 cm off the wall, and the pallet 0.5 m before the tips: no way out of there at all. A person is called, and soon
        assert ev["touched"] is None and a["page"]["code"] == 1 and "갈 길이 없음" in a["page"]["out"], ev
        assert ev["done"][-1] == "down" and sum(t[1] for t in ev["tries"] if t[0] == "home") < 150, ev["tries"]
        return
    rounds.judge(a, cam, ev)
