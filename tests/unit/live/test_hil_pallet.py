"""Transport plan PR-c1 C5: the synthetic HIL's moving pallet (docs/plans/2026-12-03-real-full-pipeline.md PR-c rows)
-- carried with the forks from the extract until the lowering ends, then left where it was put down; by default the
carried and placed pallet give no returns (PR-a 11's stand-in: the pallet out of the scan plane), ``returns`` True makes
them reflect (the loaded self-reflection case)."""

import math

import pytest

from forklift_core.live.real_run import HilPallet

BOX = (2.0, 0.0, 0.6, 0.4, 0.0)  # x, y, half length, half width, yaw


def test_the_pallet_stands_at_its_pose_before_the_extract():
    p = HilPallet(BOX)
    assert p.boxes("approach", (0.0, 0.0, 0.0)) == [BOX]
    assert p.boxes("insert", (1.0, 0.0, 0.0)) == [BOX]


def test_the_carried_pallet_gives_no_returns_by_default():
    p = HilPallet(BOX)
    assert p.boxes("extract", (1.0, 0.0, 0.0)) == []
    assert p.boxes("transport", (3.0, 1.0, 0.5)) == []
    assert p.boxes("return_home", (3.0, 1.0, 0.5)) == []


def test_a_reflecting_pallet_moves_with_the_truck_and_stays_where_it_was_put_down():
    p = HilPallet(BOX, returns=True)
    assert p.boxes("extract", (1.0, 0.0, 0.0)) == [BOX]  # picked at its pose: 1 m ahead of the rear axle
    (x, y, hl, hw, yaw), = p.boxes("transport", (3.0, 1.0, math.pi / 2))
    assert (x, y, yaw) == pytest.approx((3.0, 2.0, math.pi / 2))  # still 1 m ahead, turned with the truck
    assert (hl, hw) == (0.6, 0.4)
    p.boxes("lower", (5.0, 1.0, 0.0))
    assert p.boxes("withdraw", (4.0, 1.0, 0.0)) == [pytest.approx((6.0, 1.0, 0.6, 0.4, 0.0))]  # put down at lower's end
    assert p.boxes("return_home", (0.0, 0.0, 0.0)) == [pytest.approx((6.0, 1.0, 0.6, 0.4, 0.0))]


def test_the_pallet_is_put_down_at_the_settled_confirmation_not_when_the_lower_ends():
    """Codex PR-c1 impl rounds 2-4 P2: the core keeps the place the pallet was put down at the ``settled`` answer and may
    stay in the lower until check (2) answers. The revolutions come every 100 ms, the answer on a control tick between
    them: the scan before it at 5.00, the answering tick at 5.02, the next scan at 5.04 -- the pallet stands where the
    answering tick put it (6.02), not at either scan's pose."""
    p = HilPallet(BOX, returns=True)
    p.boxes("extract", (1.0, 0.0, 0.0))
    p.boxes("lower", (5.0, 1.0, 0.0))  # the scan before the answer
    p.note("lower", (5.0, 1.0, 0.0), False)
    p.note("lower", (5.02, 1.0, 0.0), True)  # the tick whose control took the answer
    p.note("lower", (5.04, 1.0, 0.0), True)
    assert p.boxes("lower", (5.04, 1.0, 0.0)) == [pytest.approx((6.02, 1.0, 0.6, 0.4, 0.0))]
    assert p.boxes("lower", (4.9, 1.0, 0.0)) == [pytest.approx((6.02, 1.0, 0.6, 0.4, 0.0))]
    assert p.boxes("withdraw", (4.0, 1.0, 0.0)) == [pytest.approx((6.02, 1.0, 0.6, 0.4, 0.0))]


def test_a_settled_answer_outside_the_lower_or_before_the_pick_moves_nothing():
    p = HilPallet(BOX, returns=True)
    p.note("lower", (5.0, 1.0, 0.0), True)  # not carried yet
    assert p.boxes("approach", (0.0, 0.0, 0.0)) == [BOX]
    p.boxes("extract", (1.0, 0.0, 0.0))
    p.note("transport", (3.0, 0.0, 0.0), True)  # carried, not lowering
    assert p.boxes("transport", (3.0, 0.0, 0.0)) == [pytest.approx((4.0, 0.0, 0.6, 0.4, 0.0))]


def test_placed_returns_reflect_only_once_put_down():
    """Hardware-day item 7's HIL scene: the carried pallet stays out of the scan, the put-down one reflects."""
    p = HilPallet(BOX, placed_returns=True)
    assert p.boxes("extract", (1.0, 0.0, 0.0)) == []
    assert p.boxes("transport", (2.0, 0.0, 0.0)) == []
    placed = p.boxes("withdraw", (2.5, 0.0, 0.0))
    assert len(placed) == 1 and placed[0][0] == pytest.approx(3.0)
    assert p.boxes("return_home", (0.0, 0.0, 0.0)) == placed


def test_the_scene_keys_are_read_and_refused_when_malformed(tmp_path):
    from forklift_core.live.real_run import AssemblyRefused, read_hil_after_placed

    f = tmp_path / "s.yaml"
    f.write_text("hil:\n  obstacles: []\n  placed_pallet_returns: true\n  after_placed_obstacles:\n    - [4.0, 0.3, 0.4, 0.1]\n")
    assert read_hil_after_placed(f) == (True, [(4.0, 0.3, 0.4, 0.1, 0.0)])
    f.write_text("hil:\n  obstacles: []\n")
    assert read_hil_after_placed(f) == (False, [])
    f.write_text("hil:\n  placed_pallet_returns: 'yes'\n")
    with pytest.raises(AssemblyRefused):
        read_hil_after_placed(f)
