"""tools/hwday/pallet_far_record.sh with stand-ins for the camera, the legs and the ruler: its order, and that every refusal
ends it before the next leg."""

import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOL = '''import json, os, signal, sys, time
from pathlib import Path
me, args, d = Path(__file__).name, sys.argv[1:], Path(os.environ["FAKE"])
looks = Path(os.environ["LOOKS"])
said = " ".join(x for i, x in enumerate(args) if not {x, args[i-1] if i else ""} & {"--repo", "--looks", "--out", "--port"})
def log(what):
    with open(d / "calls", "a") as f: f.write(what + "\\n")
if me == "pallet_cam.py" and "--ask" in args:
    n = len([x for x in (d / "calls").read_text().split("\\n") if x == "ask"]) if (d / "calls").exists() else 0
    log("ask")
    how = os.environ.get("ASKS", "ok ok ok").split()[n]
    (looks / "latest.json").write_text(json.dumps({"n": n}))
    print("읽은 프레임 8/8" + ("" if how == "blind" else " · 포크 끝→앞면 25.0 cm"))
    print("들어가도 됩니다" if how == "ok" else "이대로면 포크가 포켓 벽에 닿음")
    sys.exit(how != "ok")
if me == "pallet_cam.py":
    if "--max-s" in args:
        log("record"); print(f"프레임 {os.environ.get('FRAMES', '210')} 저장"); sys.exit(0)
    log("cam on")
    def stop(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    (looks / "live.jpg").write_text("x")
    try:
        while True: time.sleep(0.05)
    except KeyboardInterrupt:
        log("cam off"); print("프레임 99 저장"); sys.exit(0)
if "--dry-run" in args:
    p = Path(args[args.index("--log-dir") + 1]) / f"{time.monotonic_ns()}.jsonl"
    n = int((d / "gen").read_text()) if (d / "gen").exists() else 1
    p.write_text(json.dumps({"e": "state", "mode": "STOPPED" if (d / "stopped").exists() else "PAUSED", "armed": False, "control_gen": n}) + "\\n")
    print(f"[12:00:00.000] 기록 {p}")
    sys.exit(0)
log(said)
if os.environ.get("SLOW") == said:
    time.sleep(1.0); print("도는 중", flush=True); time.sleep(0.3); log("given back")
fail = os.environ.get("FAIL") == said
print("   [12:00:00.000] " + ("중단: mode STOPPED" if fail else "간 거리 +12.0 cm"))
print("[12:00:00.000] 정리: disarm ack, lease_release " + ("reject" if os.environ.get("KEPT") == said else "ack"))
g = int((d / "gen").read_text()) if (d / "gen").exists() else 1
(d / "gen").write_text(str(g + 3 + (os.environ.get("CLEARED") == said)))  # the lease and PAUSED, the lease given back
(d / "leg.jsonl").write_text(json.dumps({"e": "reply", "msg": {"t": "ack", "of": "mode_request", "control_gen": g + 2}}) + "\\n")
print(f"[12:00:00.000] 기록 {d / 'leg.jsonl'}")
sys.exit(fail)
'''


@pytest.fixture
def run(tmp_path):
    here = tmp_path / "repo" / "tools" / "hwday"
    here.mkdir(parents=True)
    shutil.copy(REPO / "tools/hwday/pallet_far_record.sh", here)
    for name in ("pallet_cam.py", "insert_run.py", "drive_run.py"):
        (here / name).write_text(TOOL)
    looks = tmp_path / "looks"
    looks.mkdir()
    (looks / "teach.json").write_text("{}")

    def go(what="go", ruler=True, at_ruler=None, **env):
        said = [None]

        def person():  # writes the ruler's two numbers once it is asked for
            end = time.monotonic() + 20
            while ruler and time.monotonic() < end and said[0] is None:
                log = looks / "far_record.log"
                if log.exists() and "자로 재세요" in log.read_text():
                    for name, text in (at_ruler or {}).items():
                        (tmp_path / name).write_text(text)
                    (looks / "ruler").write_text(ruler if isinstance(ruler, str) else "120 98\n")
                    return
                time.sleep(0.05)

        t = threading.Thread(target=person)
        t.start()
        p = subprocess.run(["bash", str(here / "pallet_far_record.sh"), what], capture_output=True, text=True, timeout=60,
                           env=dict(os.environ, HOME=str(tmp_path), FAKE=str(tmp_path), LOOKS=str(looks), PY=sys.executable, RULER_S="3", FREE_GB="0", **env))
        said[0] = p
        t.join()
        calls = (tmp_path / "calls").read_text().split("\n")[:-1] if (tmp_path / "calls").exists() else []
        return p.returncode, calls, p.stdout + p.stderr

    go.looks, go.script, go.tmp = looks, here / "pallet_far_record.sh", tmp_path
    return go


def test_the_whole_order(run):
    code, calls, text = run()
    assert code == 0, text
    assert calls == ["cam on", "ask", "near", "ask", "deep", "cam off", "out", "cam on", "ask", "cam off",
                     "back 0.5", "record", "back 0.3", "record", "back 0.2", "record"]
    assert "자: 120 98 mm" in text and "약 1.5 m" in text
    assert [json.loads(p.read_text()) for p in run.looks.glob("far_record_*.json")]


@pytest.mark.parametrize("env,last", [
    (dict(ASKS="no"), "ask"),
    (dict(ASKS="ok no"), "ask"),
    (dict(FAIL="near"), "near"),
    (dict(FAIL="deep"), "deep"),
    (dict(FAIL="out"), "out"),
    (dict(ASKS="ok ok blind"), "ask"),
    (dict(FAIL="back 0.3"), "back 0.3"),
    (dict(KEPT="deep"), "deep"),
    (dict(CLEARED="deep"), "deep"),  # stopped and cleared right after it gave the lease back
    (dict(FRAMES="12"), "record"),
])
def test_a_refusal_or_a_stop_ends_it_there(run, env, last):
    code, calls, text = run(**env)
    assert code == 1, text
    assert [c for c in calls if not c.startswith("cam")][-1] == last, calls
    assert calls.count("cam on") == calls.count("cam off")  # no camera left running


def test_a_narrow_gap_does_not_keep_it_from_backing_away(run):
    code, calls, text = run(ASKS="ok ok no")
    assert code == 0 and calls[-1] == "record", text


def test_without_the_ruler_it_never_backs_out(run):
    code, calls, _ = run(ruler=False)
    assert code == 1 and "out" not in calls


def test_an_old_ruler_does_not_start_it(run):
    (run.looks / "ruler").write_text("1 2\n")
    code, calls, _ = run(ruler=False)
    assert code == 1 and "out" not in calls


@pytest.mark.parametrize("said", [{"stopped": ""}, {"gen": "99"}], ids=["stopped", "stopped and cleared"])
def test_a_stop_at_the_ruler_ends_it_cleared_or_not(run, said):
    code, calls, text = run(at_ruler=said)
    assert code == 1 and "out" not in calls and "STOP" in text


@pytest.mark.parametrize("said", ["아직\n", "아직\n120 98\n", "120 98\n1 2\n", "120\n"])
def test_only_two_numbers_let_it_out(run, said):
    code, calls, _ = run(ruler=said)
    assert code == 1 and "out" not in calls


def test_an_old_ruler_that_stays_stops_it_before_the_first_leg(run):
    (run.looks / "ruler").write_text("1 2\n")
    fake = run.tmp / "bin"
    fake.mkdir()
    (fake / "mv").write_text("#!/bin/sh\nexit 1\n")
    (fake / "mv").chmod(0o755)
    code, calls, _ = run(PATH=f"{fake}:{os.environ['PATH']}")
    assert code == 1 and "near" not in calls


def test_check_moves_nothing(run):
    code, calls, text = run("check")
    assert code == 0 and calls == ["cam on", "ask", "cam off"], text


def test_without_the_taught_correction_it_does_not_start(run):
    (run.looks / "teach.json").unlink()
    code, calls, text = run()
    assert code == 1 and calls == [] and "teach.json" in text


def test_a_dropped_ssh_ends_the_leg_properly_and_drives_no_other(run):
    env = dict(os.environ, HOME=str(run.tmp), FAKE=str(run.tmp), LOOKS=str(run.looks), PY=sys.executable, FREE_GB="0", SLOW="near")
    p = subprocess.Popen(["bash", str(run.script), "go"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    end = time.monotonic() + 20
    while "near" not in ((run.tmp / "calls").read_text() if (run.tmp / "calls").exists() else "") and time.monotonic() < end:
        time.sleep(0.02)
    p.stdout.close()  # the far end is gone, no signal comes
    assert p.wait(20) != 0
    assert (run.tmp / "calls").read_text().split() == ["cam", "on", "ask", "near", "given", "back", "cam", "off"]
