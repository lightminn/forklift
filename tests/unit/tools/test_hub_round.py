"""The hub's pallet round (tools/hub_round.py): what the page is told of pallet_round.py's output, the child's life, the camera."""

import asyncio
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tools" / "hwday")]
import console_hub as ch  # noqa: E402
import hub_round as hr  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_put  # noqa: E402
import pallet_round as pr  # noqa: E402
import steer_lift_run as sl  # noqa: E402

A, B = [2.72, 1.34, 20.0], [9.32, -1.12, -27.3]


def fed(capsys, *do):
    """A ``Said`` that has read what ``do`` print."""
    said = hr.Said()
    for f in do:
        f()
        for line in capsys.readouterr().out.splitlines():
            said.line(line)
    return said


def ended(why):
    return lambda: sl.say(f"중단: {why}", big=True)


FLOOR = tuple(x for x in hr.STAGES if x not in ("raise", "clear"))  # of a pallet standing on the floor


def test_the_steps_are_the_rounds_own():
    r = {"pause": False, "ready": True, "done": []}
    assert tuple(pr.stages(r)) == FLOOR and tuple(pr.stages({**r, "on_m": 0.1})) == hr.STAGES


def test_a_thing_in_the_forks_way_is_told_with_how_long_it_is_waited_for(capsys):
    def told(s, aside=False):
        go = SimpleNamespace(since=pg.time.monotonic() - s, waits=False, went_aside=not aside, c=SimpleNamespace(put=lambda *a, **k: None), pa=SimpleNamespace(BACK_M=0.3, ROOM_M=0.03), back_beside=lambda m: m, loop=SimpleNamespace(drives=0), shape=SimpleNamespace(tip=lambda p: 0.28), pose=None)
        return lambda: pg.Go.wait_on(go, pg.IN_WAY["opening_blocked"])

    for s in (3, 25):
        said = fed(capsys, told(s))
        assert said.wait == "포크 구멍이 막혀 보입니다 — 치우거나 비키면 스스로 이어 갑니다" and said.waited == s and hr.code_of(said.wait) == "way_blocked"
    said = fed(capsys, told(3), told(11, aside=True))
    assert said.wait is said.waited is None and said.doing == {"code": "step_back"}


def test_a_wait_shows_until_the_next_word_and_an_end_stays(capsys):
    async def waited():
        class C:
            state = {"mode": "PAUSED", "control_gen": 1, "lease": {"holder": "phone"}}

            def check(self):
                if said.wait is None:
                    read()
                else:
                    C.state = {**C.state, "lease": None}

        await pg.free(C())

    said = hr.Said()

    def read():
        for line in capsys.readouterr().out.splitlines():
            said.line(line)
        seen.append(said.wait)

    seen = []
    said.line("=== goto: 팔레트 앞까지 이동 ===")
    asyncio.run(waited())
    assert said.stage == "goto" and seen[1:] == ["조종권을 phone 가 쥐고 있음 — 콘솔 화면에서 조종권을 반납하면 바로 이어 갑니다"]
    assert hr.code_of(said.wait) == "lease"
    said.line("[17:46:01.074] 조종권 받음. 무장합니다")
    assert said.wait is None and said.why is None
    ended("바퀴 전류 6.5 A 가 0.3 s 넘게 이어짐 — 무언가에 닿은 것 같습니다")()
    read()
    assert said.why.startswith("바퀴 전류 6.5 A") and hr.code_of(said.why) == "wheels_stand"
    said.line("[17:46:37.742] 정리: disarm ack, lease_release ack")
    assert said.why is not None


@pytest.mark.parametrize("why, shown, code, again", [
    ("STOP 상태 — 콘솔에서 정지를 풀고 다시 실행", "STOP 상태 — 화면에서 정지를 풀고 [이어 가기]", "stop", None),
    ("STOP 상태 — 콘솔에서 정지를 풀거나 --rearm 을 붙여 다시 실행", "STOP 상태 — 화면에서 정지를 풀고 [이어 가기]", "stop", None),
    ("놓을 자리에 실은 차가 갈 길이 없음 — 아직 아무것도 안 움직였습니다. 다른 자리로: pallet_round.py next --drop X Y YAW",
     "놓을 자리에 실은 차가 갈 길이 없음 — 아직 아무것도 안 움직였습니다. 내릴 자리를 다시 찍고 [이어 가기]", "drop_unreachable", None),
    ("팔레트 앞에 설 자리가 없어 옮겨진 자리에서는 못 맞춤: 앞면까지 1.01 m, 옆 -1.20 m, +0°",
     "팔레트 앞에 설 자리가 없어 옮겨진 자리에서는 못 맞춤: 앞면까지 1.01 m, 옆 -1.20 m, +0°", "front_taken", None),
    ("지도에 그린 플랫폼에 막혀 팔레트로 갈 길이 없음", "지도에 그린 플랫폼에 막혀 팔레트로 갈 길이 없음", "platform", None),
    ("들다가 끊겼는데 얼마나 올라갔는지 기록이 없음 — 화면에서 팔레트가 다시 놓일 때까지 포크를 내린 뒤 pallet_round.py next --from in",
     "들다가 끊겼는데 얼마나 올라갔는지 기록이 없음 — 화면에서 팔레트가 다시 놓일 때까지 포크를 내린 뒤 [이어 가기]", "by_hand", "in"),
    ("내리다가 끊겼는데 얼마나 내려왔는지 기록이 없음 — 화면에서 포크를 옮길 높이로 맞춘 뒤 이어 가기: pallet_round.py next --from carry",
     "내리다가 끊겼는데 얼마나 내려왔는지 기록이 없음 — 화면에서 포크를 옮길 높이로 맞춘 뒤 [이어 가기]", "by_hand", "carry"),
    ("팔레트가 플랫폼 밖으로 10 cm 나갑니다. 그대로 내릴까요? 내리려면 이어 가기: pallet_round.py next",
     "팔레트가 플랫폼 밖으로 10 cm 나갑니다. 그대로 내릴까요? 내리려면 [이어 가기]", "put_outside", None),
    ("손으로 그린 플랫폼이 카메라에 안 보임 — 그린 자리에 내리면 팔레트가 떨어질 수 있습니다. 카메라로 다시 재거나, 그린 자리에 그대로 내리려면 이어 가기: pallet_round.py next",
     "손으로 그린 플랫폼이 카메라에 안 보임 — 그린 자리에 내리면 팔레트가 떨어질 수 있습니다. 카메라로 다시 재거나, 그린 자리에 그대로 내리려면 [이어 가기]", "platform_unsure", None),
    ("플랫폼 면 21 cm 는 포크가 들 수 있는 높이(22 cm)에 너무 가까워 못 집음", "플랫폼 면 21 cm 는 포크가 들 수 있는 높이(22 cm)에 너무 가까워 못 집음", "too_high", None),
    ("바닥보다 약 3 cm 위에서 걸린 것 같음 — 밑에 무엇이 있는지, 팔레트가 바로 놓였는지 보세요. 포크와 팔레트를 보고, 다 내려와 있으면 pallet_put.py out 으로 빼고, "
     "아직 떠 있으면 pallet_put.py down --lift-cm <지금 높이> 로 다시 내리세요",
     "바닥보다 약 3 cm 위에서 걸린 것 같음 — 밑에 무엇이 있는지, 팔레트가 바로 놓였는지 보세요. 포크와 팔레트를 보고 [이어 가기]", "lift", None),
    ("카메라 프로세스가 안 떠 있음 — pallet_cam.py 를 먼저 켜세요", "카메라 프로세스가 안 떠 있음", "camera", None)])
def test_an_end_is_told_in_the_pages_words(capsys, why, shown, code, again):
    said = fed(capsys, ended(why))
    assert (said.why, hr.code_of(said.why), said.again_from) == (shown, code, again)


def test_no_end_of_the_scripts_leaves_a_command_on_the_page():
    """Every sentence the hardware-day scripts can end with."""
    import re
    for name in ("pallet_go", "pallet_put", "pallet_ready", "drive_run", "steer_lift_run", "insert_run"):
        text = (REPO / "tools" / "hwday" / f"{name}.py").read_text()
        for why in re.findall(r"(?:End|Passing|Again|NoWay|NoLook)\(f?\"([^\"]*)\"", text):
            assert ".py" not in hr.plain(why) and "--" not in hr.plain(why), (name, why)


FAKE = '''
import json, os, signal, sys, time
from pathlib import Path
from types import SimpleNamespace
a = sys.argv[1:]
looks = Path(a[a.index("--looks") + 1])
path = looks / "round.json"
def say(x): print(x, flush=True)
def leave(*_):
    say("[17:00:00.000] 정리: disarm ack, lease_release ack"); sys.exit(130)
signal.signal(signal.SIGTERM, leave)
r = json.loads(path.read_text()) if a[0] == "next" else {"at": time.time(), "pallet": [2.72, 1.34, 20.0], "drop": [9.32, -1.12, -27.3], "home": None, "no_home": False, "done": [], "tries": [],
 "lift_cm": 10.0, "map": a[a.index("--map") + 1] if "--map" in a else None}
(looks / "args").write_text(json.dumps(a))
how = (looks / "how").read_text().split()
for x in ("ready", "goto", "in", "lift", "carry", "down", "home"):
    if x in r["done"]: continue
    say(f"=== {x}: 이름 ===")
    if x == "ready": say("   [17:00:00.000] 맞추러 갑니다 (3/8)")
    if x == "goto": (looks / "home.json").write_text(json.dumps({"pose": [-0.07, 0.39, 0.356]}))
    if how[0] == x and a[0] == "start":
        if how[1] == "hang":
            time.sleep(60)
        say("   [17:00:00.000] 중단: 팔레트를 읽지 못함 (x)"); sys.exit(1)
    if x == "carry": say("   [17:00:00.000] 놓을 자리에 도착, 지도로 0.028 m 어긋남. 팔레트 앞면은 지도 9.36 -1.10 -25°")
    time.sleep(0.03)
    r["done"].append(x); path.write_text(json.dumps(r))
say("한 바퀴 끝 (1 s)")
'''
CAM = '''
import signal, sys, time
from pathlib import Path
from types import SimpleNamespace
out = Path(sys.argv[sys.argv.index("--out") + 1])
(out / "cam_runs").open("a").write("x")
if (out / "cam_dies").exists():
    (out / "cam_dies").unlink(); print("장치가 없음", flush=True); sys.exit(1)
def leave(*_): (out / "cam_left").write_text("x"); sys.exit(0)
signal.signal(signal.SIGTERM, leave)
import json
sees = lambda: json.loads((out / "sees.json").read_text()) if (out / "sees.json").exists() else None
(out / "ask.json").unlink(missing_ok=True)
while True:
    (out / "live.jpg").write_text("x"); time.sleep(0.05)
    if (out / "ask.json").exists() and not (out / "deaf").exists():
        q = json.loads((out / "ask.json").read_text()); (out / "ask.json").unlink()
        (out / "answer.tmp").write_text(json.dumps({"id": q["id"], "platform": sees(), "lacks": None if sees() else ["right"], "asked": q})); (out / "answer.tmp").replace(out / "answer.json")
'''


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(hr, "CAM_AGAIN_S", 0.1)
    looks = tmp_path / "looks"
    looks.mkdir()
    for name, text in (("fake.py", FAKE), ("cam.py", CAM)):
        (tmp_path / name).write_text(text)
    (looks / "how").write_text("none none")
    cfg = hr.RoundConfig(8765, looks, tmp_path / "logs", tmp_path / "runs", [sys.executable, str(tmp_path / "fake.py")], [sys.executable, str(tmp_path / "cam.py")])
    return cfg, looks


async def until(cond, s=10.0):
    end = time.monotonic() + s
    while not cond():
        assert time.monotonic() < end, "timed out"
        await asyncio.sleep(0.01)


def test_a_round_from_the_button_to_its_end(rig):
    cfg, looks = rig

    async def go():
        seen = []
        r = hr.Round(cfg, lambda: seen.append(r.status()), lambda x: None)
        assert r.status()["state"] == "idle" and r.status()["can"] == {"start": True, "next": False, "stop": False}
        assert await r.start(A, [1.0, None, 0.0]) == (False, "round_places_missing")
        assert await r.start(A, B, lift_cm=40) == (False, "round_lift_cm")
        assert await r.start(A, B) == (True, None) and await r.start(A, B) == (False, "round_running")
        await until(lambda: any(x["doing"] for x in seen))  # as it was told: it stands for 0.03 s, and a look every so often may miss it
        st = next(x for x in seen if x["doing"])
        assert (st["doing"], st["doing_n"], st["doing_of"], st["stage"]) == ("line_up", 3, 8, "ready") and 0.0 <= st["stage_s"] < 5.0
        assert st["stage_at"] == pytest.approx(time.time(), abs=5.0) and st["begun_again"] == 0
        await until(lambda: not r.running)
        assert list(dict.fromkeys(x["stage"] for x in seen if x["state"] == "running" and x["stage"])) == list(FLOOR)
        assert {x["stage"]: x["step"] for x in seen if x["step"]} == {n: k + 1 for k, n in enumerate(FLOOR)}
        st = r.status()
        assert (st["doing"], st["doing_n"], st["stage_at"], st["stage_s"]) == (None,) * 4
        assert st["state"] == "done" and st["why"] is None and st["can"] == {"start": True, "next": False, "stop": False}
        assert st["home"] == pytest.approx([-0.07, 0.39, 20.4], abs=0.01) and st["pallet"] == A and st["drop"] == B
        assert st["placed"] == [9.36, -1.10, -25.0] and hr.Round(cfg, lambda: None, lambda x: None).status()["placed"] is None  # not known to a hub started since
        await until(lambda: (looks / "cam_left").exists() and r.cam is None)  # ours ends with the round
        await r.close()
        json.dumps(st)

    asyncio.run(go())
    args = json.loads((looks / "args").read_text())
    assert args[:10] == ["start", "--ready", "--pallet", "2.720", "1.340", "20.000", "--drop", "9.320", "-1.120", "-27.300"]
    assert args[args.index("--port") + 1] == "8765" and list(cfg.logs.glob("*_round_*.out"))


def test_one_that_stops_says_why_and_goes_on_after_the_hub_was_started_again_too(rig):
    cfg, looks = rig
    (looks / "how").write_text("carry fail")

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        await r.start(A, B)
        await until(lambda: not r.running)
        st = r.status()
        assert (st["state"], st["stage"], st["step"], st["carrying"], st["why_code"]) == ("stopped", "carry", 5, True, "pallet_unread")
        assert st["can"] == {"start": True, "next": True, "stop": False} and r.cam is not None  # looked at, then gone on with
        for noted, lowered in (('{"height_m": 0.04, "down": false}', False), ('{"height_m": 0.0, "down": true}', True), ("[]", False)):
            (looks / "on_forks.json").write_text(noted)
            assert r.status()["lowered"] is lowered
        (looks / "on_forks.json").unlink()
        await r.close()
        again = hr.Round(cfg, lambda: None, lambda x: None)
        st = again.status()
        assert (st["state"], st["stage"], st["step"], st["can"]["next"]) == ("stopped", "carry", 5, True)
        assert await again.next([9.0, -1.0, 0.0]) == (True, None)
        await until(lambda: not again.running)
        assert again.status()["state"] == "done"
        await again.close()

    asyncio.run(go())
    assert json.loads((looks / "args").read_text())[:5] == ["next", "--drop", "9.000", "-1.000", "0.000"]


def test_a_round_on_another_map_is_not_offered_and_a_new_one_begins(rig):
    cfg, looks = rig
    now = ["m1"]
    cfg.map_id = lambda: now[0]
    (looks / "how").write_text("carry fail")

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        await r.start(A, B)
        await until(lambda: not r.running)
        for one in (r, hr.Round(cfg, lambda: None, lambda x: None)):  # the hub started again since, too
            now[0] = "m2"
            st = one.status()
            assert st["state"] == "idle" and st["can"] == {"start": True, "next": False, "stop": False} and st["carrying"]
            assert (st["stage"], st["step"], st["why"], st["why_code"], st["pallet"], st["drop"], st["home"], st["done"]) == (None,) * 7 + ([],)
            assert await one.next() == (False, "round_other_map")
            now[0] = "m1"
            assert one.status()["can"]["next"]
            now[0] = None  # no map reads just now: no reason to take the round away
            assert one.status()["can"]["next"] and one.status()["stage"] == "carry"
        now[0] = "m2"
        assert r.status()["state"] == "idle"
        now[0] = None  # not read as the round begins: the map read last is the one kept with it
        (looks / "how").write_text("none none")
        assert await r.start(B, A) == (True, None)
        await until(lambda: not r.running)
        assert r.status()["state"] == "done" and r.kept()["map"] == "m2"
        await r.close()

    asyncio.run(go())


def test_the_round_keeps_the_map_it_was_begun_on(tmp_path):
    args = ["start", "--pallet", "1", "2", "3", "--drop", "4", "5", "6", "--looks", str(tmp_path), "--no-pause"]
    for more, want in ((["--map", "abc"], "abc"), ([], None)):
        assert pr.main([*args, *more], run=lambda cmd: 1) == 1
        assert json.loads((tmp_path / "round.json").read_text())["map"] == want


def test_what_it_is_at_is_told_with_its_number(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(hr.time, "time", lambda: clock[0])
    said = hr.Said()
    for line, want in (("=== goto: 팔레트 앞까지 이동 ===", None), ("2 ...", {"code": "countdown", "n": 2, "of": 3}),
                       ("[20:42:10.132] 모드 PAUSED · 무장 False", {"code": "countdown", "n": 2, "of": 3}),
                       ("   [20:42:10.446] 갈 곳: 렌즈가 앞면 앞 1.0 m, 뒷바퀴 축이 지도 (5.55, -1.52) 22°. 길을 찾습니다", {"code": "plan"}),
                       ("[20:42:12.287]   이동: looking (남은 거리 None)", {"code": "find_place"}),
                       ("[20:42:12.490]   이동: driving (남은 거리 5.59)", {"code": "drive"}), ("=== in: 포크 넣기 ===", None),
                       ("   [20:42:57.910] 서서 봅니다", {"code": "look"}), ("[20:42:57.962]   tips 56.4 cm, rough → shift 0.21", {"code": "step_nearer"}),
                       ("[20:42:57.962]   tips 26.4 cm, rough → shift -0.3", {"code": "step_back"}),
                       ("   [20:43:39.946] 맞추러 갑니다 (2/8)", {"code": "line_up", "n": 2, "of": 8}),
                       ("[20:43:42.255]   선 채로 +2.6° → +20.5°: 섬 +19.9°", {"code": "line_up", "n": 2, "of": 8}),
                       ("[20:44:20.047]   tips 24.8 cm, sure → in -0.275", {"code": "go_in"})):
        clock[0] += 1.0
        said.line(line)
        assert said.doing == want, line
    assert (said.stage_at, said.begun) == (107.0, 0)
    for line in ("--- 잠깐 이상으로 끝난 in 를 선 자리에서 다시 합니다 (3 s 째)", "=== wheels: 바퀴 확인 ===", "=== in: 포크 넣기 ==="):
        clock[0] += 1.0
        said.line(line)
    assert (said.stage, said.stage_at, said.begun, said.doing) == ("in", 107.0, 1, None)
    said = hr.Said()  # gone on with: the wheels first, then the stage with a time of its own
    said.line("=== wheels: 바퀴 확인 ===")
    assert said.stage_at == clock[0]
    clock[0] += 9.0
    said.line("=== carry: 옮기기 ===")
    assert (said.stage_at, said.begun) == (clock[0], 0)


def test_going_back_to_look_is_told_until_it_is_there():
    said, was = hr.Said(), []
    for line in ("=== goto: 팔레트 앞까지 이동 ===", "=== in: 포크 넣기 ===", "[20:44:20.047] 중단: 팔레트를 읽지 못함 (not read 5 times on end)",
                 "--- 못 읽어서 앞자리로 다시 가서 봅니다", "=== wheels: 바퀴 확인 ===", "=== goto: 팔레트 앞까지 이동 ===", "=== in: 포크 넣기 ==="):
        said.line(line)
        was.append(said.going_back)
    assert was == [False] * 3 + [True] * 3 + [False]


def test_how_far_the_pallet_stood_from_its_mark_is_told_while_it_goes_in():
    said = hr.Said()
    said.line("=== in: 포크 넣기 ===")
    assert said.line("   [20:44:20.047] 찍은 자리와 찾은 자리: 12 cm 멀리 · 왼쪽 8 cm") and said.found.startswith("12 cm 멀리")
    said.line("=== lift: 들기 ===")
    assert said.found is None


def test_the_place_of_the_pallet_is_read_in_the_scripts_own_words():
    said = hr.Said()
    said.line("   [17:00:00.000] 놓을 자리에 도착, 지도로 0.03 m 어긋남. " + pallet_put.place(SimpleNamespace(placed=[-1.234, 0.5, -90.4], placed_by="arrived")))
    assert said.placed == [-1.23, 0.5, -90.0]


def test_the_stage_to_go_on_from_outlives_the_hub(rig):
    """pallet_go.py's own word: in again, not up again."""
    cfg, looks = rig
    (looks / "how").write_text("lift fail")
    fake = Path(cfg.round_cmd[1])
    fake.write_text(fake.read_text().replace("팔레트를 읽지 못함 (x)", "포크가 지금 얼마나 들어가 있는지 모름(보드 기록이 없음) — 빼고 다시 넣기: pallet_round.py next --from in"))

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        await r.start(A, B)
        await until(lambda: not r.running)
        why = r.status()["why"]
        await r.close()
        again = hr.Round(cfg, lambda: None, lambda x: None)
        assert again.status()["why"] == why == "포크가 지금 얼마나 들어가 있는지 모름(보드 기록이 없음) — [이어 가기]를 누르면 다시 넣습니다"
        await again.next(home=[1.0, 2.0, 3.0])
        await until(lambda: not again.running)
        args = json.loads((looks / "args").read_text())
        assert args[:7] == ["next", "--home", "1.000", "2.000", "3.000", "--from", "in"]
        assert again.status()["why"] is None and await again.next([1.0, 2.0]) == (False, "round_places_missing")
        await again.close()

    asyncio.run(go())


def test_a_stop_asked_while_the_round_is_still_being_started_ends_it(rig):
    cfg, looks = rig
    (looks / "how").write_text("ready hang")

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        begun = asyncio.create_task(r.start(A, B))
        await asyncio.sleep(0)
        assert r.running and r.proc is None and await r.start(A, B) == (False, "round_running")
        assert await r.stop() == (True, None) and not r.running and await begun == (True, None)
        await r.close()

    asyncio.run(go())


def test_a_round_ended_by_the_person_goes_its_own_way_out(rig):
    cfg, looks = rig
    (looks / "how").write_text("in hang")

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        await r.start(A, B)
        await until(lambda: r.said.stage == "in")
        t0 = time.monotonic()
        assert await r.stop() == (True, None) and time.monotonic() - t0 < 5.0
        assert "정리" in r.tail[-1] and r.status()["why_code"] == "ended_by_person" and r.status()["can"]["next"]
        assert await r.stop() == (False, "round_none")
        await r.close()

    asyncio.run(go())


def test_a_camera_that_runs_already_is_left_alone_and_one_that_dies_is_opened_again(rig):
    cfg, looks = rig
    (looks / "how").write_text("in hang")

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        (looks / "live.jpg").write_text("x")  # somebody's, new enough all through this round
        await r.start(A, B)
        await until(lambda: r.said.stage == "in")
        assert r.cam is None and not (looks / "cam_runs").exists()
        os.utime(looks / "live.jpg", (1.0, 1.0))  # it went away: ours takes over, and is opened again after it failed once
        (looks / "cam_dies").write_text("x")
        await until(lambda: r.cam_why == "장치가 없음")
        await until(lambda: r.cam_why is None and r.cam is not None)
        assert len((looks / "cam_runs").read_text()) == 2
        await r.close()

    asyncio.run(go())


BOARD = {"front": [1.9, 0.05, 0.02], "width_m": 0.8, "surface_m": 0.03, "edges": ["front", "left", "right"], "misfit": 0.05, "parts": [[2.37, 0.06, 0.02, 0.94, 0.8]]}


def test_a_platform_is_measured_with_a_camera_opened_for_it_that_stays_a_while(rig, monkeypatch):
    cfg, looks = rig
    monkeypatch.setattr(hr, "MEASURE_S", 3.0)

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        seen = []
        r.changed = lambda: seen.append(r.status()["measuring"])
        assert await r.measure() == (False, "platform_not_seen:right", None)
        assert seen[0] == {"looks": 0, "lacks": []} and seen[2] == {"looks": 2, "lacks": ["right"]} and seen[-1] is None  # on to the end of its time
        late = asyncio.create_task(r.measure())  # seen by a later look than the first
        await until(lambda: (r.status()["measuring"] or {}).get("looks", 0) >= 2)
        (looks / "sees.json").write_text(json.dumps(BOARD))
        assert await late == (True, None, BOARD)
        (looks / "sees.json").write_text(json.dumps(BOARD))
        two = await asyncio.gather(r.measure(), r.measure())
        assert two == [(True, None, BOARD), (False, "measuring", None)]
        asked = json.loads((looks / "answer.json").read_text())["asked"]
        assert asked["platform"] == 0.0 and asked["n"] == hr.MEASURE_N and (looks / "cam_runs").read_text() == "x"  # one camera for both
        (looks / "deaf").write_text("")
        assert await r.measure() == (False, "camera_no_answer", None)
        assert not (looks / "ask.json").exists()  # not left for the round that comes to wait for
        (looks / "deaf").unlink()
        (looks / "how").write_text("in hang")  # a round takes the same camera over
        await r.start(A, B)
        assert await r.measure() == (False, "round_running", None) and (looks / "cam_runs").read_text() == "x"
        await r.stop()
        assert r.cam is not None
        await r.camera_off()  # a switch to the operating run, which opens it itself
        assert r.cam is None and (looks / "cam_left").exists() and not (looks / "live.jpg").exists()
        assert (await r.measure())[0]  # and once more
        await r.close()

    asyncio.run(go())


def test_a_camera_that_does_not_open_is_said(rig, monkeypatch):
    cfg, looks = rig
    monkeypatch.setattr(hr, "MEASURE_S", 1.0)
    cfg.cam_cmd = [sys.executable, "-c", "print('장치가 없음'); raise SystemExit(1)"]

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        assert await r.measure() == (False, "camera_not_open:장치가 없음", None)
        await r.close()

    asyncio.run(go())


def test_the_next_pallet_is_taken_right_after_the_last_with_a_camera_of_its_own(rig):
    cfg, looks = rig
    (looks / "how").write_text("home hang")

    async def go():
        r, seen = hr.Round(cfg, lambda: None, lambda x: None), []
        for _ in range(2):
            assert await r.start(A, B) == (True, None)
            await until(lambda: r.said.stage == "home" and r.cam is not None and r.cam.pid not in seen and (looks / "live.jpg").exists())
            seen.append(r.cam.pid)
            r.proc.terminate()
            await until(lambda: not r.running)
            r._cam_until = 0.0  # as after a round that is done
            await until(lambda: r.cam is None)  # it is being closed: the next round begins right then
        await r.close()
        assert not (looks / "live.jpg").exists()

    asyncio.run(go())


def test_the_hub_takes_a_round_only_on_the_drive_map_and_ends_it_before_a_switch(rig, tmp_path):
    cfg, looks = rig
    (looks / "how").write_text("in hang")

    async def go():
        hub = ch.Hub({"teleop": ["true"], "bench": ["true"]}, device=str(tmp_path / "none"), child_port=1, web_root=None, origins=frozenset(), rounds=cfg, start_limit_s=0.1,
                     restart_delay_s=60.0)
        assert await hub.round_start({"pallet": A, "drop": B}) == (False, "round_not_drive_mode")
        assert await hub.platform_measure() == (False, "round_not_drive_mode", None)
        hub.mode, hub.variant = "teleop", {"kind": "drive"}
        assert await hub.round_start({"pallet": A, "drop": B}) == (True, None)
        await until(lambda: hub.status()["round"]["stage"] == "in")
        json.dumps(hub.status())
        await hub.switch("off")
        assert not hub.round.running and "정리" in hub.round.tail[-1]
        await hub.shutdown()
        assert ch.Hub({}, device="x", child_port=1, web_root=None, origins=frozenset()).status()["round"] is None

    asyncio.run(go())


def test_the_pages_picture_is_the_cameras_newest_and_none_while_it_draws_none(rig, monkeypatch):
    cfg, looks = rig
    r, live, t = hr.Round(cfg, lambda: None, lambda x: None), looks / "live.jpg", [100.0]
    monkeypatch.setattr(hr.time, "monotonic", lambda: t[0])
    assert r.picture() is None
    live.write_bytes(b"one")
    assert r.picture() is None  # it may have stood there for long
    live.write_bytes(b"two")
    assert r.picture() == (b"two", 0.0)
    t[0] += 1.0
    assert r.picture() == (b"two", 1.0)
    t[0] += 1.0
    os.utime(live)  # the camera rests while the truck drives over the map: only the file's time goes on
    assert r.picture() is None
    live.write_bytes(b"three")
    assert r.picture() == (b"three", 0.0)
    live.write_bytes(b"four")
    t[0] += 30.0  # nobody looked: when the new one was drawn is not known
    assert r.picture() is None
    live.write_bytes(b"five")
    assert r.picture() == (b"five", 0.0)
    live.write_bytes(b"six")
    os.utime(live, (1.0, 1.0))  # its process is gone
    assert r.picture() is None


def test_the_hub_hands_the_picture_on_with_its_age(rig, tmp_path):
    from websockets.datastructures import Headers
    from websockets.http11 import Request

    cfg, looks = rig

    async def go():
        hub = ch.Hub({}, device=str(tmp_path / "none"), child_port=1, web_root=None, origins=frozenset(), rounds=cfg)
        ask = lambda h: h.process_request(None, Request("/hub/round.jpg?1", Headers()))  # noqa: E731
        assert (await ask(hub)).status_code == 204
        for data in (b"one", b"two"):
            (looks / "live.jpg").write_bytes(data)
            got = await ask(hub)
        assert (got.status_code, got.body, got.headers["Content-Type"]) == (200, b"two", "image/jpeg") and 0.0 <= float(got.headers["Picture-Age"]) < 1.5
        assert (await ask(ch.Hub({}, device="x", child_port=1, web_root=None, origins=frozenset()))).status_code == 204  # no rounds here

    asyncio.run(go())


def test_what_moves_the_pallets_is_the_round_until_changed_and_stays_while_one_goes_on(rig, tmp_path):
    from types import SimpleNamespace

    cfg, looks = rig
    (looks / "how").write_text("in hang")

    def hub(*modes):
        return ch.Hub({m: ["true"] for m in modes}, device=str(tmp_path / "none"), child_port=1, web_root=None, origins=frozenset(), rounds=cfg)

    async def go():
        h = hub("teleop", "operating")
        assert h.status()["move_by"] == "round"
        assert await hub("teleop").set_move_by("operating") == (False, "move_by_unknown")  # this truck has no operating mode
        assert await h.set_move_by("operating") == (True, None) and h.status()["move_by"] == "operating"
        h.mode, h.child = "operating", SimpleNamespace(mode="operating", pid=1, port=1, since=0.0, listening=True, stopping=False, stuck=None)
        assert await h.set_move_by("round", "me") == (True, None) and await h.set_move_by("operating", "me") == (True, None)  # it only stands
        h.lease_holder, h.lease_ids = "me", {"me": "L1"}
        assert await h.set_move_by("round", "other") == (False, "move_by_busy") and h.move_by == "operating"
        assert await h.set_move_by("round", "me") == (False, "move_by_busy")  # its id alone, read off the status
        assert await h.set_move_by("round", "me", "L1") == (True, None)
        h.lease_holder = None
        h.mode, h.child, h.variant = "teleop", None, {"kind": "drive"}
        assert await h.round_start({"pallet": A, "drop": B}) == (True, None)
        assert await h.set_move_by("operating") == (False, "move_by_busy")
        await h.round_stop()

    asyncio.run(go())


def test_the_walls_round_the_places_reach_the_round_as_it_takes_them(rig, monkeypatch):
    cfg, looks = rig
    (looks / "how").write_text("carry fail")
    assert (hr.AISLE_M, hr.BESIDE_M, pr.BESIDE_M) == (pg.AISLE_M, pg.BESIDE_M, pg.BESIDE_M)
    page = (REPO / "console/web/js/placekind.js").read_text()
    assert f"AISLE_M = [{hr.AISLE_M[0]}, {hr.AISLE_M[1]}]" in page and f"BESIDE_M = [{hr.BESIDE_M[0]}, {hr.BESIDE_M[1]}]" in page

    def taken(**walls):
        a = pr.parsed(["start", "--pallet", "1", "2", "3", "--drop", "4", "5", "6", *hr.walls_of(*(walls.get(k) for k in ("aisle", "beside", "drop_beside")))])
        return a.aisle, a.beside, a.drop_beside
    assert taken() == (None, None, None) and taken(aisle=1.98) == (1.98, None, None)
    assert taken(beside=[0.48, 0.97]) == (None, [0.48, 0.97], None) and taken(drop_beside=[0.48, 3]) == (None, None, [0.48, 3.0])
    for bad in ({"aisle": 1.2}, {"aisle": "2"}, {"aisle": True}, {"beside": [0.48]}, {"beside": [0.1, 1]}, {"drop_beside": [0.5, float("nan")]}):
        assert hr.walls_of(*(bad.get(k) for k in ("aisle", "beside", "drop_beside"))) is None, bad

    async def go():
        r = hr.Round(cfg, lambda: None, lambda x: None)
        assert await r.start(A, B, aisle=9) == (False, "round_walls")
        assert await r.start(A, B, beside=[0.48, 0.97]) == (True, None)
        await until(lambda: not r.running)
        await r.close()

    asyncio.run(go())
    args = json.loads((looks / "args").read_text())
    assert args[args.index("--beside"):][:3] == ["--beside", "0.48", "0.97"] and "--drop-beside" not in args


SCAN = '''
import signal, sys, time
def say(x): print(x, flush=True)
def leave(*_): say("[00:00:01.000] 중단: Ctrl+C 또는 종료 신호"); sys.exit(130)
signal.signal(signal.SIGTERM, leave)
say("ARGS " + " ".join(sys.argv[1:]))
say('PLATFORM {"off": [[1, 2, 0, 1.2, 1.2]], "surface_m": 0.05, "seen": []}')
say("[00:00:01.000] 플랫폼을 봅니다")
say("[00:00:01.000] 중단: 콘솔 연결이 끊김"); say("--- 잠깐 끊김: 콘솔이 돌아오면 이어서 잽니다")
time.sleep(0.1)
say("--- 이어서 잽니다")
say('PLATFORM {"off": [[1, 2, 0, 1.3, 0.8]], "surface_m": 0.03, "seen": [[1, 2, 0, 0.9, 0.8, ["back"]]]}')
if "9.000" in sys.argv: time.sleep(60)
say("[00:00:02.000] 다 쟀습니다"); sys.exit(0)
'''


def test_a_platform_is_gone_round_and_measured_and_the_last_rounds_words_stay(rig):
    cfg, looks = rig
    (cfg.looks.parent / "scan.py").write_text(SCAN)
    cfg.scan_cmd = [sys.executable, str(cfg.looks.parent / "scan.py")]

    async def go():
        r, kept, cuts = hr.Round(cfg, lambda: cuts.append(r.scan["cut"]), lambda *_: None), [], []

        async def keep(said, last, ended=True):
            kept.append((said and said["surface_m"], bool(said and said["seen"]), last, ended))
            return None if last and lost else True
        lost = False
        r.said.why = "그 전의 까닭"
        assert await r.scan_start([3.0, 4.0], keep) == (True, None)
        assert r.running and r.status()["state"] == "idle" and r.status()["scan"]["running"] and not r.status()["can"]["start"]
        assert await r.scan_start([3.0, 4.0], keep) == (False, "round_running")
        await until(lambda: not r.running)
        assert kept == [(0.05, False, False, True), (0.03, True, False, True), (0.03, True, True, True)]
        assert [q for q, was in zip(cuts, [None, *cuts], strict=False) if q != was] == [False, True, False]  # told as it waits
        assert r.status()["scan"] == {"running": False, "ok": True, "why": None, "looks": 1, "unseen": ["back"], "drawn": True, "cut": False, "at": [3.0, 4.0]}
        assert r.said.why == "그 전의 까닭" and not (looks / "hub_round.json").exists()
        kept.clear()
        assert await r.scan_start([9.0, 4.0], keep) == (True, None)
        await until(lambda: len(kept) == 2)
        assert await r.stop() == (True, None)
        assert kept[-1] == (0.03, True, True, False) and r.status()["scan"]["why"] == "그만두었습니다" and not r.status()["scan"]["ok"]
        assert await r.scan_start([float("nan"), 0.0], keep) == (False, "round_places_missing")
        lost = True  # the map could not be written
        assert await r.scan_start([3.0, 4.0], keep) == (True, None)
        await until(lambda: not r.running)
        assert (r.status()["scan"]["ok"], r.status()["scan"]["drawn"], r.status()["scan"]["why"]) == (False, False, "지도에 저장하지 못했습니다")
        lift = {"stages": ["ready", "goto", "lift"], "done": ["ready", "goto"], "tries": [{"stage": "lift", "code": 130}]}
        r.kept = lambda: lift  # broken off half way up: the pallet hangs on the forks
        for noted, there in (({"pose": [0, 0, 0]}, True), ({"pose": [0, 0, 0], "down": True}, False), ({}, False)):
            (looks / "on_forks.json").write_text(json.dumps(noted))
            assert r.lifting() is there
        (looks / "on_forks.json").write_text('{"pose": [0, 0, 0]}')
        assert await r.scan_start([3.0, 4.0], keep) == (False, "round_carrying")
        (looks / "on_forks.json").unlink()
        await r.close()
    asyncio.run(go())
