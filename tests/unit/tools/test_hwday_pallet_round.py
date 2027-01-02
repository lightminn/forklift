"""tools/hwday/pallet_round.py: the stages in order, what is done kept, gone on with where it stood."""

import json
import sys
import threading
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
import pallet_round as pr  # noqa: E402

counted = []  # of each stage's call: told that somebody has been warned already
START = ["start", "--pallet", "5.4", "0.3", "20", "--drop", "2", "-1", "-90", "--no-home"]
WITH_HOME = START[:-1]


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(pr.time, "sleep", lambda s: None)
    monkeypatch.setattr(pr, "console_there", lambda port: True)
    did, codes = [], []
    counted.clear()

    def run(cmd):
        if cmd[1] == "go" and not (tmp_path / "home.json").exists():  # pallet_go.py's, before it moves
            (tmp_path / "home.json").write_text(json.dumps({"pose": [0.5, -0.25, 0.1]}))
        did.append([x for x in cmd if not x.startswith(("--port", "--repo", "--looks", "--runs-dir", "--log-dir", "--counted"))])
        counted.append("--counted" in cmd)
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


def test_a_round_without_a_pause_counts_down_once_before_its_first_stage(rig, capsys):
    """2026-12-23: 3-2-1 before each of the five stages took 15 s of a round."""
    call, did, codes, _ = rig
    codes[:] = [0, 3, 0, 1]
    assert call(*START) == 1 and counted == [True] * 4
    assert capsys.readouterr().out.count("3 ...") == 1
    counted.clear()
    assert call("next") == 0 and capsys.readouterr().out.count("3 ...") == 1 and all(counted)  # somebody went to look in between
    counted.clear()
    assert call(*START, "--pause") == 0 and counted == [False] and "3 ..." not in capsys.readouterr().out  # its stage counts itself


def test_the_count_is_over_before_the_first_stage_runs(rig, monkeypatch):
    _, did, _, at = rig
    order = []
    monkeypatch.setattr(pr, "count", lambda: order.append("count"))
    pr.main([*START, "--looks", str(at)], lambda cmd: order.append(cmd[1]) or 0)
    assert order == ["count", "go", "align", "lift", "put", "down"]


def test_ctrl_c_in_the_count_drives_nothing(rig, monkeypatch):
    call, did, _, _ = rig

    def cut(s):
        raise KeyboardInterrupt

    monkeypatch.setattr(pr.time, "sleep", cut)
    assert call(*START) == 130 and did == []


def test_it_ends_where_it_began_or_where_it_is_told(rig):
    call, did, _, at = rig
    (at / "home.json").write_text(json.dumps({"pose": [9.0, 9.0, 0.0]}))  # another round's
    assert call(*WITH_HOME) == 0
    assert short(did)[-1] == "pallet_put.py home --at 0.500 -0.250 5.730 --pallet 2.000 -1.000 -90.000"
    assert call(*WITH_HOME, "--home", "-3", "1", "180") == 0 and "--at -3.000 1.000 180.000" in short(did)[-1]
    assert call(*START) == 0 and short(did)[-1] == "pallet_put.py down --lift-cm 10"
    assert call("next", "--home", "1", "2", "3") == 0 and short(did) == ["pallet_put.py home --at 1.000 2.000 3.000 --pallet 2.000 -1.000 -90.000"]


def test_a_way_home_begun_again_goes_on_from_where_it_backed_to(rig):
    call, did, codes, _ = rig
    codes[:] = [0, 0, 0, 0, 0, 3, 3]
    assert call(*WITH_HOME) == 0 and [x.split()[1] for x in short(did)][-3:] == ["home"] * 3


def test_no_place_to_go_back_to_is_said(rig, capsys):
    call, did, codes, at = rig
    codes[:] = [0, 0, 0, 0, 0, 1]
    call(*WITH_HOME)
    (at / "home.json").unlink()
    r = json.loads((at / "round.json").read_text())
    (at / "round.json").write_text(json.dumps({**r, "home": None}))
    assert call("next", "--from", "home") == 1 and did == [] and "--home X Y YAW" in capsys.readouterr().out


def test_the_scripts_take_the_arguments_they_are_given():
    from tools.hwday import pallet_put

    r = {"pallet": [1.0, 2.0, 3.0], "drop": [-1.0, -2.0, -3.0], "lift_cm": 6.0}
    for stage in ("carry", "down"):
        pallet_put.parsed(pr.command(stage, r, {})[1:])
    pallet_put.parsed(pr.command("down", r, {"down": True})[1:])
    assert pallet_put.parsed(pr.command("down", r, {"height_m": 0.031})[1:]).lift_cm == pytest.approx(3.1)
    assert pallet_put.parsed(pr.command("home", {**r, "home": [-5.0, -0.5, 180.0]}, {})[1:]).at == [-5.0, -0.5, 180.0]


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


def test_an_unread_pallet_is_gone_to_over_the_map_once_more(rig, capsys):
    call, did, codes, at = rig
    codes[:] = [0, 5]
    assert call(*START) == 0
    assert [x.split()[1] for x in short(did)] == ["go", "align", "go", "align", "lift", "put", "down"]
    assert did[0] == did[2] and capsys.readouterr().out.count("--- 못 읽어서 앞자리로 다시 가서 봅니다") == 1
    assert json.loads((at / "round.json").read_text())["done"][:2] == ["goto", "in"]
    codes[:] = [0, 5, 0, 5]  # unread there too: a person
    assert call(*START) == 5 and len(did) == 4
    assert call("next") == 0 and [x.split()[1] for x in short(did)] == ["align", "lift", "put", "down"]
    codes[:] = [0, 0, 1]  # the lift broken off, the pallet perhaps on the forks: never over the map from there
    assert call(*START) == 1
    codes[:] = [5]
    assert call("next", "--from", "in") == 5 and len(did) == 1
    codes[:] = [0, 5, 1]  # no way there: that is what the round stands at
    assert call(*START) == 1 and len(did) == 3 and json.loads((at / "round.json").read_text())["done"] == []


def test_one_on_a_platform_is_gone_to_once_more_with_the_forks_let_down_first(rig):
    """The lowering is a stage of its own: cut, or the round begun again, it is done before anything drives with the forks where they were."""
    _, _, _, at = rig
    did, codes = [], [0, 5, 4, 1]

    def run(cmd):
        did.append(cmd[1])
        code = codes.pop(0) if codes else 0
        if code == 5:  # pallet_go.off_platform's
            (at / "on_forks.json").write_text(json.dumps({"at": 0, "up": True}))
        elif cmd[1] == "all" and code == 0:  # pallet_ready.py's
            (at / "on_forks.json").unlink()
        return code

    assert pr.main([*START, "--looks", str(at)], run) == 1 and did == ["go", "align", "all", "all"]
    assert json.loads((at / "round.json").read_text())["done"] == []
    did.clear()
    assert pr.main(["next", "--looks", str(at)], run) == 0 and [x for x in did if x != "wheels"][:3] == ["all", "go", "align"]


@pytest.mark.parametrize("codes, goes, end", [
    ([0, 5], [0, 1], 0), ([0, 5, 0, 5], [0, 1, 0], 0), ([0, 5, 0, 5, 0, 5], [0, 1, 0], 5), ([0, 5, 0, 1], [0, 1], 1)])
def test_one_marked_on_the_floor_by_a_platform_and_not_read_is_looked_for_on_it(rig, codes, goes, end):
    """The pallet marked up to 30 cm before where it stands (mock 2027-01-01): forks on the floor, the camera never had it. On the floor once
    more where it is not on the platform either."""
    _, _, _, at = rig
    did, codes = [], list(codes)

    def run(cmd):
        did.append(cmd)
        if cmd[1] == "go":
            on = "--beside-on" in cmd
            (at / "pallet.json").write_text(json.dumps({"on_m": 0.05 if on else 0.0, "beside_on": not on}))
            return codes.pop(0) if codes else 0
        return codes.pop(0) if cmd[1] == "align" and codes else 0

    assert pr.main([*START, "--looks", str(at)], run) == end
    assert [int("--beside-on" in x) for x in did if x[1] == "go"] == goes
    assert [int(x[1] == "raise") for x in did if x[1] in ("raise", "align")][:3] == [0, 1, 0]  # raised for the second look


def own_clock(monkeypatch, now):
    """The time as the test tells it, for its own thread: ``time`` is the whole process's, and a thread another test left
    sleeping would push it on (2027-01-01: 300 s read as 320)."""
    me, real, slept = threading.get_ident(), time.monotonic, time.sleep
    mine = lambda: threading.get_ident() == me  # noqa: E731
    monkeypatch.setattr(pr.time, "monotonic", lambda: now[0] if mine() else real())
    monkeypatch.setattr(pr.time, "sleep", lambda s: now.__setitem__(0, now[0] + s) if mine() else slept(s))


def test_a_stage_a_passing_trouble_ended_is_begun_again_for_five_minutes(rig, monkeypatch, capsys):
    """A state that did not come, an arming that failed: by the time since the first of them, not by how many."""
    call, did, codes, tmp = rig
    now = [1000.0]
    own_clock(monkeypatch, now)
    codes[:] = [4] * 40 + [0]
    assert call(*START) == 0 and [x.split()[1] for x in short(did)] == ["go"] * 41 + ["align", "lift", "put", "down"]
    out = capsys.readouterr().out
    assert "다시 합니다" in out and [t["code"] for t in json.loads((tmp / "round.json").read_text())["tries"]][:41] == [4] * 40 + [0]
    codes[:] = [4] * 9999
    began = now[0]
    assert call(*START) == 4 and pr.PASSING_S <= now[0] - began < pr.PASSING_S + 10 and "5분" in capsys.readouterr().out
    codes[:] = [4, 3, 3, 4, 3, 3, 3, 4, 0]  # its own ends are counted as before, whatever passed in between
    assert call(*START) == 0 and len(did) == 9 + 4


@pytest.mark.parametrize("codes, for_s, moves, code", [
    ([0] + [4] * 8, 80.0, 0.05, 0), ([0] + [4] * 8, 100.0, 0.001, 4),  # by what the tools keep of where it is, however long a try took
    ([4] * 5, 200.0, 0.0, 0), ([4] * 8, 60.0, 0.0, 4)])  # the drive over the map keeps nothing: by how long it went on
def test_a_stage_that_gets_on_between_troubles_is_not_given_up_and_one_that_stands_is(rig, monkeypatch, codes, for_s, moves, code):
    looks, now, x = rig[3], [1000.0], [0.0]
    own_clock(monkeypatch, now)

    def child(cmd):
        now[0], x[0] = now[0] + for_s, x[0] + moves
        (looks / "where.json").write_text(json.dumps({"pose": [x[0], 0.0, 0.0]}))
        return codes.pop(0) if codes else 0

    assert pr.main([*START, "--looks", str(looks)], child) == code


def test_a_console_gone_in_the_middle_of_a_round_is_waited_for(rig, monkeypatch):
    call, did, codes, _ = rig
    answers = [True, False, True, True, True, True, True]
    waits = []
    monkeypatch.setattr(pr, "console_there", lambda port, *wait: waits.append(wait) or answers.pop(0))
    codes[:] = [4, 0]
    assert call(*START) == 0 and waits[1:3] == [(), (pr.PASSING_S,)]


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


def test_the_buttons_round_readies_itself_and_checks_the_wheels_again_when_gone_on_with(rig):
    call, did, codes, at = rig
    (at / "on_forks.json").write_text(json.dumps({"pose": [0.0, 0.0, 0.0]}))
    codes[:] = [0, 0, 0, 0, 1]
    assert call(*WITH_HOME, "--ready") == 1 and (at / "on_forks.json").exists()  # pallet_ready.py's to judge
    assert [x[:2] for x in did] == [["pallet_ready.py", "all"], ["pallet_go.py", "go"], ["pallet_go.py", "align"], ["pallet_go.py", "lift"], ["pallet_put.py", "put"]]
    codes[:] = [3, 0]
    assert call("next") == 0
    assert [x[:2] for x in did] == [["pallet_ready.py", "wheels"], ["pallet_ready.py", "wheels"], ["pallet_put.py", "put"], ["pallet_put.py", "down"], ["pallet_put.py", "home"]]
    assert json.loads((at / "round.json").read_text())["done"] == ["ready", "goto", "in", "lift", "carry", "down", "home"]
    codes[:] = [0, 4, 0, 3, 3, 0, 1]  # a drive that a passing trouble ended: the console may be another one, so the wheels first
    assert call(*WITH_HOME, "--ready") == 1
    assert [x[1] for x in did] == ["all", "go", "wheels", "go", "go", "go", "align"]
    codes[:] = [0] + [3] * 99
    assert call(*WITH_HOME, "--ready") == 3 and len(did) == 1 + 6
    codes[:] = [0] + [4, 0] * 400  # wheels in order in between: still the same trouble, five minutes of it
    clock = iter(range(0, 100000, 7))
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(pr.time, "monotonic", lambda: float(next(clock)))
        assert call(*WITH_HOME, "--ready") == 4 and 20 < len(did) < 90
    codes[:] = [1]
    assert call(*WITH_HOME) == 1 and short(did)[0].startswith("pallet_go.py go") and call("next") == 0 and short(did)[0].startswith("pallet_go.py go")


def test_a_pallet_on_a_platform_has_the_forks_raised_to_it_and_is_brought_down_beside_it(rig):
    """What the drive to it found on the map (pallet.json) puts the two stages in, and its height goes to each that needs it."""
    call, did, codes, looks = rig
    (looks / "pallet.json").unlink(missing_ok=True)
    was = pr.child

    def run(cmd):
        if cmd[1] == "go":
            (looks / "home.json").write_text(json.dumps({"pose": [0.5, -0.25, 0.1]}))
            (looks / "pallet.json").write_text(json.dumps({"pallet": [5.4, 0.3, 20.0], "on_m": 0.12, "off_m": 0.41}))
        if cmd[1] == "raise":  # as the camera measured it
            (looks / "pallet.json").write_text(json.dumps({"pallet": [5.4, 0.3, 20.0], "on_m": 0.124, "off_m": 0.41}))
        if cmd[1] == "align" and not codes:  # and as it was read on the way in
            (looks / "pallet.json").write_text(json.dumps({"pallet": [5.4, 0.3, 20.0], "on_m": 0.118, "off_m": 0.63}))
        did.append(cmd[:next(i for i, x in enumerate(cmd) if x.startswith("--port"))])
        return codes.pop(0) if codes else 0

    codes += [0, 0, 1]
    assert pr.main([*START, "--looks", str(looks)], run) == 1
    assert short(did)[1:] == ["pallet_go.py raise --on-cm 12.0", "pallet_go.py align --go-on --until in --on-cm 12.4"]
    did.clear()
    assert pr.main(["next", "--looks", str(looks)], run) == 0
    assert short(did)[:3] == ["pallet_go.py align --go-on --until in --on-cm 12.4", "pallet_go.py lift --lift-cm 10 --on-cm 11.8",
                              "pallet_go.py clear --lift-cm 10 --on-cm 11.8 --off-cm 63.0"]
    assert did[3][:2] == ["pallet_put.py", "put"] and pr.child is was
    assert json.loads((looks / "round.json").read_text())["done"] == ["goto", "raise", "in", "lift", "clear", "carry", "down"]


def test_an_aisle_is_told_to_every_stage_that_drives_and_kept_with_the_round(rig):
    call, did, codes, _ = rig
    codes[:] = [0, 1]
    call(*WITH_HOME, "--aisle", "1.98", "--ready")
    assert did[0] == ["pallet_ready.py", "all"] and did[1][-1] == "--aisle=1.98"
    assert call("next") == 0 and all(x[0] == "pallet_ready.py" or x[-1] == "--aisle=1.98" for x in did) and len(did) > 3
    assert call(*WITH_HOME) == 0 and not [x for x in did if "--aisle" in " ".join(x)]


def test_the_walls_of_each_end_are_told_to_its_own_stages(rig):
    call, did, _, _ = rig
    assert call(*WITH_HOME, "--beside", "0.43", "0.92") == 0
    for x in did:
        assert " ".join(x).endswith("--near-walls --beside 0.43 0.92" if x[0] == "pallet_go.py" else "--near-walls"), x
    assert call(*WITH_HOME, "--drop-beside", "0.43", "0.92") == 0
    for x in did:
        assert " ".join(x).endswith("--near-walls --beside 0.43 0.92" if x[0] == "pallet_put.py" else "--near-walls"), x


def test_the_other_pallets_are_told_to_every_stage_and_kept_for_going_on(rig):
    call, did, codes, _ = rig
    codes[:] = [0] * 3 + [1]
    call(*WITH_HOME, "--other=3.4,1,0", "--other=-1.25,-0.5,-90")
    call("next")
    assert len(did) == 3 and all(x[0] == "pallet_ready.py" or " ".join(x).endswith("--other=3.4,1,0 --other=-1.25,-0.5,-90") for x in did)
    for bad in ("1,2", "1,2,x", "1,2,nan"):
        with pytest.raises(SystemExit):
            call(*WITH_HOME, f"--other={bad}")


@pytest.mark.parametrize("walls", ["--aisle=1.98", "--near-walls --beside 0.43 0.92", "--other=3.4,1,0 --other=-1.25,-0.5,-90"])
@pytest.mark.parametrize("stage", ["pallet_go.py go --pallet 1 2 90", "pallet_go.py align", "pallet_put.py put --at 1 2 90", "pallet_put.py down",
                                   "pallet_put.py home --at 0 0 0"])
def test_the_stages_own_programs_take_the_walls_as_far_as_the_console(tmp_path, stage, walls):
    """HIL 2026-12-27: pallet_put.py ended on a name of its parser before it asked the console anything."""
    import socket
    import subprocess

    with socket.socket() as s:  # held, not listened at: nobody answers
        s.bind(("127.0.0.1", 0))
        script, *more = stage.split()
        got = subprocess.run([sys.executable, str(REPO / "tools" / "hwday" / script), *more, *walls.split(), "--dry-run", "--port",
                              str(s.getsockname()[1]), "--looks", str(tmp_path / "looks"), "--log-dir", str(tmp_path / "logs")],
                             capture_output=True, text=True, timeout=60)
    assert "ConnectionRefusedError" in got.stdout and "Traceback" not in got.stderr, got.stdout + got.stderr


def test_a_drop_moved_in_the_trailer_has_the_walls_where_they_stood(rig):
    call, did, codes, _ = rig
    codes[:] = [0] * 4 + [1]
    call("start", "--pallet", "1", "2", "20", "--drop", "6", "0.245", "0", "--drop-beside", "0.48", "0.97")
    call("next", "--drop", "6", "0.145", "0")
    assert did and all(" ".join(x).endswith("--beside 0.58 0.87") for x in did if x[0] == "pallet_put.py")
    assert pr.besides([0.48, 0.97], [0, 0, 90], [0.1, 0, 90]) == [0.58, 0.87]  # to the truck's right
    assert pr.besides(None, [0, 0, 0], [1, 0, 0]) is None and pr.besides([0.48, 0.97], [0, 0, 0], None) == [0.48, 0.97]


def test_a_reading_that_hangs_is_no_way_driven():
    """Codex 2026-12-30: a wait for the camera's answer longer than a drive begins the five minutes of tries anew each time."""
    import pallet_go

    assert pallet_go.ASK_S + 10.0 < pr.WENT_S
