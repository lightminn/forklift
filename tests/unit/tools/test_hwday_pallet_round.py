"""tools/hwday/pallet_round.py: the stages in order, what is done kept, gone on with where it stood."""

import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
import pallet_round as pr  # noqa: E402

START = ["start", "--pallet", "5.4", "0.3", "20", "--drop", "2", "-1", "-90"]


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(pr.time, "sleep", lambda s: None)
    monkeypatch.setattr(pr, "console_there", lambda port: True)
    did, codes = [], []

    def run(cmd):
        did.append([x for x in cmd if not x.startswith(("--port", "--repo", "--looks", "--runs-dir", "--log-dir"))])
        return codes.pop(0) if codes else 0

    def call(*argv):
        did.clear()
        return pr.main([*argv, "--looks", str(tmp_path)], run)

    return call, did, codes, tmp_path


def short(did):
    return [" ".join(x) for x in did]


def test_the_whole_round_in_one_go(rig):
    call, did, _, _ = rig
    assert call(*START) == 0
    assert short(did) == ["pallet_go.py go --pallet 5.400 0.300 20.000 --then 2.000 -1.000 -90.000 --until there", "pallet_go.py align --go-on --until in", "pallet_go.py lift --lift-cm 10",
                          "pallet_put.py put --at 2.000 -1.000 -90.000 --until there --lift-cm 10", "pallet_put.py down --lift-cm 10"]
    assert call("next") == 0 and did == []


def test_the_scripts_take_the_arguments_they_are_given():
    from tools.hwday import pallet_put

    r = {"pallet": [1.0, 2.0, 3.0], "drop": [-1.0, -2.0, -3.0], "lift_cm": 6.0}
    for stage in ("carry", "down"):
        pallet_put.parsed(pr.command(stage, r, {})[1:])
    pallet_put.parsed(pr.command("down", r, {"down": True})[1:])
    assert pallet_put.parsed(pr.command("down", r, {"height_m": 0.031})[1:]).lift_cm == pytest.approx(3.1)


def test_paused_it_ends_after_every_stage_and_goes_on_with_the_next(rig):
    call, did, _, _ = rig
    stood = []
    assert call(*START, "--pause") == 0
    stood += short(did)
    for _ in range(7):
        assert call("next") == 0 and len(did) == 1
        stood += short(did)
    assert [x.split("--until ")[-1] for x in stood[:4]] == ["there", "far", "near", "in"] and stood[-2:] == ["pallet_put.py down --lift-cm 10 --until down", "pallet_put.py out"]
    assert call("next") == 0 and did == []


def test_it_goes_on_with_the_stage_it_stood_at(rig):
    call, did, codes, at = rig
    codes[:] = [0, 1]
    assert call(*START) == 1 and json.loads((at / "round.json").read_text())["done"] == ["goto"]
    assert call("next", "--drop", "3", "0", "0") == 0
    assert short(did)[0] == "pallet_go.py align --go-on --until in" and "--at 3.000 0.000 0.000" in short(did)[2]


def test_only_an_end_of_the_legs_own_is_begun_again_five_times_at_most(rig):
    call, did, codes, _ = rig
    codes[:] = [0, 3, 3, 0]
    assert call(*START) == 0 and [x.split()[1] for x in short(did)] == ["go", "align", "align", "align", "lift", "put", "down"]
    codes[:] = [3] * 6
    assert call(*START) == 3 and len(did) == 6
    codes[:] = [130]
    assert call("next") == 130 and len(did) == 1


def test_a_lowering_broken_off_goes_on_from_its_height_and_forks_on_the_floor_only_come_out(rig):
    call, did, codes, at = rig
    codes[:] = [0, 0, 0, 0, 1]
    call(*START)
    (at / "on_forks.json").write_text(json.dumps({"height_m": 0.031, "down": False}))
    codes[:] = [1]
    assert call("next") == 1 and short(did) == ["pallet_put.py down --lift-cm 3.1"]
    (at / "on_forks.json").write_text(json.dumps({"height_m": 0.0, "down": True}))
    assert call("next") == 0 and short(did) == ["pallet_put.py out"]


def test_paused_the_forks_come_out_only_after_somebody_has_looked(rig, capsys):
    call, did, codes, at = rig
    call(*START, "--pause")
    call("next", "--from", "down")
    assert short(did) == ["pallet_put.py down --lift-cm 10 --until down"] and "네 귀퉁이" in capsys.readouterr().out
    assert call("next", "--no-pause") == 0 and short(did) == ["pallet_put.py out"]  # still to be done
    call(*START, "--pause")
    codes[:] = [1]
    assert call("next", "--from", "down") == 1  # the program ended, the forks on the floor all the same
    (at / "on_forks.json").write_text(json.dumps({"height_m": 0.0, "down": True}))
    assert call("next") == 0 and did == [] and "네 귀퉁이" in capsys.readouterr().out
    assert call("next") == 0 and short(did) == ["pallet_put.py out"]


def test_a_round_paused_from_the_middle_on_does_not_go_back_to_the_looks(rig):
    """The pallet up at the drop place: ``--pause`` for the lowering, not the align's looks once more."""
    call, did, codes, _ = rig
    codes[:] = [0, 0, 0, 0, 1]
    assert call(*START) == 1
    assert call("next", "--pause") == 0 and short(did) == ["pallet_put.py down --lift-cm 10 --until down"]


@pytest.mark.parametrize("noted, want", [({"height_m": 0.05, "down": False}, ["pallet_put.py down --lift-cm 5.0", "pallet_put.py out"]),
                                         ({"down": True}, ["pallet_put.py out"])])
def test_from_out_the_forks_are_on_the_floor_first(rig, noted, want):
    call, did, _, at = rig
    call(*START)
    (at / "on_forks.json").write_text(json.dumps(noted))
    call("next", "--from", "out")
    assert short(did) == want


def test_a_put_down_that_was_done_is_not_done_again(rig):
    """Ended between the forks' last centimetre out and the round's own note of it."""
    call, did, codes, at = rig
    codes[:] = [0, 0, 0, 0, 1]
    call(*START)
    (at / "on_forks.json").write_text(json.dumps({"pose": None, "down": True, "out": True}))
    assert call("next") == 0 and did == [] and json.loads((at / "round.json").read_text())["done"][-1] == "down"


def test_a_pallet_straight_ahead_is_kept_where_it_was_on_the_map(rig):
    call, did, codes, at = rig
    codes[:] = [1]
    assert call("start", "--ahead", "3", "--drop", "2", "-1", "-90") == 1
    assert short(did) == ["pallet_go.py go --ahead 3 --then 2.000 -1.000 -90.000 --until there"]
    (at / "pallet.json").write_text(json.dumps({"pallet": [4.0, 1.0, 90.0]}))  # and both scripts were killed on the way
    assert call("next", "--pause") == 0
    assert "--pallet 4.000 1.000 90.000" in short(did)[0]
    for wrong in (("start", "--drop", "1", "2", "3"), ("start", "--ahead", "3", "--pallet", "1", "2", "3", "--drop", "1", "2", "3"), ("next", "--ahead", "3")):
        with pytest.raises(SystemExit):
            call(*wrong)


def test_from_a_stage_somebody_names(rig):
    call, did, _, _ = rig
    call(*START)
    assert call("next", "--from", "carry") == 0 and len(did) == 2
    with pytest.raises(SystemExit):
        call("start", "--pallet", "1", "2", "3")


def test_no_console_moves_nothing_and_says_what_to_do(rig, monkeypatch, capsys):
    call, did, _, at = rig
    monkeypatch.setattr(pr, "console_there", lambda port: False)
    assert call(*START) == 1 and did == [] and "앞뒤로 조금 굴린 뒤" in capsys.readouterr().out
    monkeypatch.setattr(pr, "console_there", lambda port: True)
    assert call("next") == 0 and len(did) == 5


def test_home_comes_last_and_only_when_it_is_asked_for(rig):
    call, did, _, looks = rig
    assert call(*START, "--home", "0", "0", "0") == 0
    assert short(did)[-1] == "go_home.py --at 0.000 0.000 0.000" and len(did) == 6
    assert call(*START) == 0 and len(did) == 5
    assert call("next", "--home", "1", "0", "90") == 0  # a round that ended, sent home afterwards
    assert short(did) == ["go_home.py --at 1.000 0.000 90.000"]


def test_a_way_out_done_before_it_was_written_still_goes_home(rig):
    call, did, codes, looks = rig
    codes += [0, 0, 0, 0, 1]
    assert call(*START, "--home", "0", "0", "0") == 1
    (looks / "on_forks.json").write_text(json.dumps({"down": True, "out": True}))
    assert call("next") == 0 and short(did) == ["go_home.py --at 0.000 0.000 0.000"]


def test_home_goes_round_the_pallet_where_it_was_set_down(tmp_path):
    from tools.hwday import go_home

    a = go_home.parsed(["--at", "0", "0", "0", "--looks", str(tmp_path)])
    assert a.avoid is None and go_home.avoid(a) == []
    (tmp_path / "placed.json").write_text(json.dumps({"face": [5.4, 1.8, 45.0]}))
    a = go_home.parsed(["--at", "0", "0", "0", "--looks", str(tmp_path)])
    a.setup = go_home.pl.setup(REPO)
    (x, y, w, depth, width), = go_home.avoid(a)
    assert (x, y) == (pytest.approx(5.4 + depth / 2 * 0.70711, abs=1e-4), pytest.approx(1.8 + depth / 2 * 0.70711, abs=1e-4))
    assert w == pytest.approx(0.7854, abs=1e-4) and 0.25 < depth < 0.35 < width < 0.5
    assert go_home.parsed(["--at", "0", "0", "0", "--looks", str(tmp_path), "--no-pallet"]).avoid is None
