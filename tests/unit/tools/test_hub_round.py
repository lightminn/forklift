"""The hub's pallet round (tools/hub_round.py): what the page is told of pallet_round.py's output, the child's life, the camera."""

import asyncio
import json
import os
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tools" / "hwday")]
import console_hub as ch  # noqa: E402
import hub_round as hr  # noqa: E402
import pallet_go as pg  # noqa: E402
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


def test_the_steps_are_the_rounds_own():
    r = {"pause": False, "ready": True, "done": []}
    assert tuple(pr.stages(r)) == hr.STAGES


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
    ("들다가 끊겼는데 얼마나 올라갔는지 기록이 없음 — 화면에서 포크를 바닥까지 내린 뒤 pallet_round.py next --from in",
     "들다가 끊겼는데 얼마나 올라갔는지 기록이 없음 — 화면에서 포크를 바닥까지 내린 뒤 [이어 가기]", "lift", "in"),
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
a = sys.argv[1:]
looks = Path(a[a.index("--looks") + 1])
path = looks / "round.json"
def say(x): print(x, flush=True)
def leave(*_):
    say("[17:00:00.000] 정리: disarm ack, lease_release ack"); sys.exit(130)
signal.signal(signal.SIGTERM, leave)
r = json.loads(path.read_text()) if a[0] == "next" else {"at": time.time(), "pallet": [2.72, 1.34, 20.0], "drop": [9.32, -1.12, -27.3], "home": None, "no_home": False, "done": [], "tries": [], "lift_cm": 10.0}
(looks / "args").write_text(json.dumps(a))
how = (looks / "how").read_text().split()
for x in ("ready", "goto", "in", "lift", "carry", "down", "home"):
    if x in r["done"]: continue
    say(f"=== {x}: 이름 ===")
    if x == "goto": (looks / "home.json").write_text(json.dumps({"pose": [-0.07, 0.39, 0.356]}))
    if how[0] == x and a[0] == "start":
        if how[1] == "hang":
            time.sleep(60)
        say("   [17:00:00.000] 중단: 팔레트를 읽지 못함 (x)"); sys.exit(1)
    time.sleep(0.03)
    r["done"].append(x); path.write_text(json.dumps(r))
say("한 바퀴 끝 (1 s)")
'''
CAM = '''
import signal, sys, time
from pathlib import Path
out = Path(sys.argv[sys.argv.index("--out") + 1])
(out / "cam_runs").open("a").write("x")
if (out / "cam_dies").exists():
    (out / "cam_dies").unlink(); print("장치가 없음", flush=True); sys.exit(1)
def leave(*_): (out / "cam_left").write_text("x"); sys.exit(0)
signal.signal(signal.SIGTERM, leave)
while True: (out / "live.jpg").write_text("x"); time.sleep(0.05)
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
        await until(lambda: not r.running)
        assert [x["stage"] for x in seen if x["state"] == "running" and x["stage"]] == list(hr.STAGES)
        assert {x["stage"]: x["step"] for x in seen if x["step"]} == {n: k + 1 for k, n in enumerate(hr.STAGES)}
        st = r.status()
        assert st["state"] == "done" and st["why"] is None and st["can"] == {"start": True, "next": False, "stop": False}
        assert st["home"] == pytest.approx([-0.07, 0.39, 20.4], abs=0.01) and st["pallet"] == A and st["drop"] == B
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
        hub.mode, hub.variant = "teleop", {"kind": "drive"}
        assert await hub.round_start({"pallet": A, "drop": B}) == (True, None)
        await until(lambda: hub.status()["round"]["stage"] == "in")
        json.dumps(hub.status())
        await hub.switch("off")
        assert not hub.round.running and "정리" in hub.round.tail[-1]
        await hub.shutdown()
        assert ch.Hub({}, device="x", child_port=1, web_root=None, origins=frozenset()).status()["round"] is None

    asyncio.run(go())
