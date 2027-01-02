#!/usr/bin/env python3
"""Hardware day: the assignment's whole round, one command: over the map to the pallet, look, align, forks in, up, over the
map to the drop place, down, straight back out, and back to where the round began. It runs pallet_go.py and pallet_put.py a stage at a time and keeps what is
done in LOOKS/round.json, so that whatever ended it, ``next`` goes on with the stage it stood at.

  pallet_round.py start --pallet X Y YAW --drop X Y YAW [--lift-cm 10] [--pause] [--home X Y YAW | --no-home] [--ready]
                            the pallet's and the drop place's front face on the map (m) and the way the forks point (deg);
                            --home: the rear axle's place to end at (without: where the truck stood at the start)
                            --ready: first the forks to the floor and the wheels rolled once (pallet_ready.py), as the console's button does
  pallet_round.py next      go on (one stage with --pause, else to the end)
  pallet_round.py next --from STAGE     from that stage instead (somebody has looked)
  pallet_round.py next --drop X Y YAW   another drop place, from here on; --home the same
  pallet_round.py show      what is done

Stages: (ready) goto far near in lift carry down out home. --pause ends after each one, and the two looks ``far`` and ``near`` and the way
back ``out`` stand alone (each counts 3-2-1; without --pause there is one count, before the first stage); without it they are part of ``in`` and of ``down``. ``goto`` first asks the map
whether the loaded truck can stand at the drop place and back out of it; it says so before anything moves. ``down`` lowers and backs out; with the forks already on the floor it only backs out.
The console in goto mode and pallet_cam.py have to run. A person is
waited for up to 2 min for the lease and the truck's place, 3 min for a STOP on a drive over the map; both say what to do. A stage that ended without a STOP, a current or a lost place is
begun again from where the truck stands: five times for one of the leg's own, for 5 min for a trouble that passes by itself (a
state that did not come, an arming that failed, a wheel's encoder in doubt). A pallet that is not read is gone to over the
map once more, once in a call, and looked at from there; one on a platform with the forks let down first (``ready``) and raised again there. The next stage's program is started ahead of its turn
(ahead.py); with a file LOOKS/as_before every stage starts its own and waits 1 s after arming, as on 2026-12-24. Exit 0: done as far as asked, 130: Ctrl+C, else: told in the last lines."""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
STAGES = ("ready", "goto", "raise", "far", "near", "in", "lift", "clear", "carry", "down", "out", "home")
HIGH = ("raise", "clear")  # only for a pallet on a platform drawn on the map
LOOKED_AT = ("far", "near")  # stages of their own only with --pause
OVER_MAP = ("goto", "carry", "home")  # need wheels that have counted since the console began
AGAIN, AGAIN_CODE = 5, 3  # drive_run.Again
PASSING_S, PASSING_CODE = 300.0, 4  # steer_lift_run.Passing: begun again for so long since the first of them in a stage
UNREAD_CODE = 5  # pallet_go.Unread: gone to over the map once more, once in a call
WENT_S = 90.0  # a drive over the map that ran for so long went on again, over what an arming waits at most (80 s): a trouble after it is a new one
WENT = 0.02  # m, or s of the lift: so much on by what the tools keep, likewise
BESIDE_M = (0.38, 3.0)  # pallet_go.py's
SAID = {"ready": "포크를 바닥까지 내리고 바퀴 확인", "wheels": "바퀴 확인", "goto": "팔레트 앞까지 이동", "raise": "포크를 플랫폼 높이로 올리기", "clear": "플랫폼에서 물러나 내리기", "far": "먼 보기", "near": "맞춰서 앞 13 cm 까지", "in": "포크 넣기", "lift": "들기",
        "carry": "싣고 놓을 자리로", "down": "내리고 빼기", "out": "포크 빼기", "home": "출발 자리로 복귀"}
LOWER = "바닥까지 내리기(빼기는 다음 단계)"  # down with --pause
LOOK = {"ready": "포크가 바닥에 있는지", "goto": "차가 팔레트를 보고 섰는지", "raise": "포크가 플랫폼 면보다 조금 위인지", "clear": "팔레트가 플랫폼 밖에 있고 낮게 내려왔는지", "far": "읽은 거리와 각도가 실제와 맞는지", "near": "포크가 구멍과 나란한지, 옆 틈",
        "in": "포크가 구멍 안에 있는지, 팔레트가 밀리지 않았는지", "lift": "팔레트가 바닥에서 떴는지, 기울지 않았는지",
        "carry": "내려놓을 바닥이 비었는지", "down": "팔레트가 바로 놓였는지", "out": "팔레트가 딸려 오지 않았는지", "home": "차가 제자리인지"}
LOWERED = "팔레트 네 귀퉁이가 다 바닥에 닿았는지, 포크가 바닥까지 내려왔는지. 떠 있으면 빼지 않는다"


def command(stage, r, on_forks):
    """The script and its arguments for ``stage`` of the round ``r``."""
    go, put, high = "pallet_go.py", "pallet_put.py", f"{r['lift_cm']:g}"
    on = ["--on-cm", f"{r['on_m'] * 100:.1f}"] if r.get("on_m") else []
    if stage in ("ready", "wheels"):
        return ["pallet_ready.py", "all" if stage == "ready" else stage]
    if stage == "goto":
        where = ["--pallet", *(f"{v:.3f}" for v in r["pallet"])] if r["pallet"] else ["--ahead", f"{r['ahead']:g}"]
        return [go, "go", *where, "--then", *(f"{v:.3f}" for v in r["drop"]), "--until", "there", *(["--beside-on"] if r.get("beside_on") else [])]
    if stage in ("far", "near", "in"):
        return [go, "align", "--go-on", "--until", stage, *on]
    if stage in ("lift", *HIGH):
        return [go, stage, *([] if stage == "raise" else ["--lift-cm", high]), *on, *(["--off-cm", f"{r.get('off_m', 0.0) * 100:.1f}"] if stage == "clear" else [])]
    if stage == "carry":
        return [put, "put", "--at", *(f"{v:.3f}" for v in r["drop"]), "--until", "there", "--lift-cm", high]
    if stage == "home":
        return [put, "home", "--at", *(f"{v:.3f}" for v in r["home"]), "--pallet", *(f"{v:.3f}" for v in r["drop"])]
    if stage == "out" or on_forks.get("down"):
        return [put, "out"]
    left = on_forks.get("height_m")  # of a lowering that was broken off
    return [put, "down", "--lift-cm", high if left is None else f"{max(2.0, min(26.0, left * 100)):.1f}", *(["--until", "down"] if r.get("pause") else [])]


def stages(r):
    alone = r["pause"]
    return [x for x in STAGES if (alone or x not in LOOKED_AT and (x != "out" or r.get("lowered"))) and not (x == "home" and r.get("no_home"))
            and (x != "ready" or r.get("ready")) and (x not in HIGH or r.get("on_m"))]


def left_of(r):
    """What is still to do: after the farthest stage done, whichever were stages of their own then."""
    far = max((STAGES.index(x) for x in r["done"]), default=-1)
    return [x for x in stages(r) if STAGES.index(x) > far]


def read(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def keep(path, r):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(r, ensure_ascii=False, indent=1))
    os.replace(tmp, path)


def show(r):
    done = [x for x in stages(r) if x in r["done"]]
    left = left_of(r)
    print(f"팔레트 {r['pallet'] or '포크 끝 앞 %g m' % r['ahead']} → 놓을 곳 {r['drop']}, {r['lift_cm']:g} cm 들기" + (", 단계마다 멈춤" if r["pause"] else ""))
    print(f"  끝난 단계: {' '.join(done) or '-'} · 다음: {left[0] + ' (' + SAID[left[0]] + ')' if left else '없음(다 끝남)'}")
    for t in r["tries"][-8:]:
        print(f"  {t['stage']:6s} {t['s']:6.0f} s  {'됨' if t['code'] == 0 else '안 됨(' + str(t['code']) + ')'}")


def walls(r, script):
    """What a stage's own script is told of the walls round the pallet and round its place."""
    mine = r.get("beside" if script == "pallet_go.py" else "drop_beside")
    return ([f"--aisle={r['aisle']:g}"] if r.get("aisle") else []) + (["--near-walls"] if r.get("beside") or r.get("drop_beside") else []) \
        + (["--beside", *(f"{v:g}" for v in mine)] if mine else []) + [f"--other={x:g},{y:g},{w:g}" for x, y, w in r.get("others") or ()]


def spot(v):
    """X,Y,DEG of the command line."""
    got = [float(x) for x in v.split(",")]
    if len(got) != 3 or not all(map(math.isfinite, got)):
        raise ValueError(v)
    return got


def besides(was, before, now):
    """``--drop-beside`` of a place moved on the map: the walls stand where they stood."""
    if not was or not now:
        return was
    left = (now[1] - before[1]) * math.cos(math.radians(before[2])) - (now[0] - before[0]) * math.sin(math.radians(before[2]))
    return [round(min(BESIDE_M[1], max(BESIDE_M[0], v)), 3) for v in (was[0] - left, was[1] + left)]


def child(cmd, start=None, meanwhile=None):
    """The stage's script as a child of this one; Ctrl+C and a kill go on to it, and its own way out is waited for."""
    p = (start or fresh)(cmd)
    was = {x: signal.signal(x, lambda n, _: p.send_signal(n) if p.poll() is None else None) for x in (signal.SIGTERM, signal.SIGHUP)}
    was[signal.SIGINT] = signal.signal(signal.SIGINT, lambda *_: None if sys.stdin.isatty() else p.send_signal(signal.SIGINT))
    try:
        if meanwhile is not None:
            meanwhile()
        return p.wait()
    finally:
        for x, how in was.items():
            signal.signal(x, how)


def its_env():
    return {**os.environ, "HWDAY_ME": f"hwday-round-{os.getpid()}"}


def fresh(cmd):
    return subprocess.Popen([sys.executable, str(HERE / cmd[0]), *cmd[1:]], env=its_env())


class Ahead:
    """The stages' programs, each started while the one before it begins (ahead.py) and told what to run when it is its turn. One that
    is not there any more is started then, as without this."""

    def __init__(self, repo):
        self.repo, self.p, self.tell = str(repo), None, None
        self.next()

    def next(self):
        self.p = self.tell = None
        try:
            fd, self.tell = os.pipe()
        except OSError:
            return  # the stage's own program is started when it is its turn
        try:
            self.p = subprocess.Popen([sys.executable, str(HERE / "ahead.py"), str(fd), self.repo], env=its_env(), pass_fds=(fd,))
        except OSError:
            self.p = None
        finally:
            os.close(fd)

    def start(self, cmd):
        p, line = self.p, json.dumps([str(HERE / cmd[0]), *cmd[1:]]) + "\n"
        try:
            told = p is not None and p.poll() is None and os.write(self.tell, line.encode()) == len(line.encode())
        except OSError:
            told = False
        if not told:
            self.close()
            p = fresh(cmd)
        else:
            os.close(self.tell)
            self.p = self.tell = None
        return p

    def __call__(self, cmd):
        return child(cmd, self.start, self.next)  # the next one now: the truck stands while this one takes the lease and arms

    def close(self):
        """The one that waits ends: its pipe is closed."""
        if self.tell is not None:
            os.close(self.tell)
        p, self.p, self.tell = self.p, None, None
        if p is not None:
            try:
                p.wait(3.0)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()


def console_there(port, wait_s=20.0):
    """The console answers on its port; one that is being started again gets ``wait_s``."""
    end = time.monotonic() + wait_s
    while True:
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=2.0).close()
            return True
        except urllib.error.HTTPError:
            return True  # it answers
        except OSError:
            if time.monotonic() > end:
                return False
            time.sleep(0.5)


def count():
    """Once for all the stages of this call: somebody stands by before the truck first moves."""
    for n in (3, 2, 1):
        print(f"{n} ...", flush=True)
        time.sleep(1.0)


def stands(looks):
    """Where the truck and the forks are by what the tools keep: numbers, to see whether a try that was cut went on at all."""
    w, f = read(looks / "where.json"), read(looks / "on_forks.json")
    return [v for p in (w.get("pose"), f.get("pose"), (f.get("clear") or {}).get("pose"), (f.get("short") or {}).get("pose"),
                        [f.get("left_s"), f.get("height_m")]) for v in [*(p or ()), None, None][:2]]


def went(was, now):
    return any(v is not None and (u is None or abs(v - u) >= WENT) for u, v in zip(was, now, strict=True))


def go_on(path, r, a, run=child):
    warned, at_stage, tried = False, None, False
    # to the place before a pallet that was not read: once (by a platform once more), and not where a lift was begun -- the pallet may hang on the forks
    went_back = any(t["stage"] == "lift" for t in r["tries"])
    rolled = False  # the wheels seen to count since the console was last heard to go on without a break
    passed = [f"--{k}={getattr(a, k.replace('-', '_'))}" for k in ("port", "repo", "looks", "runs-dir", "log-dir")]
    while left := left_of(r):
        stage = left[0]
        if stage != at_stage:  # the wheels looked at in between begin nothing anew
            at_stage, tries, troubled = stage, 0, None  # troubled: when the first trouble that passes by itself ended it
        was = read(a.looks / "on_forks.json")
        if stage in ("down", "out") and was.get("out"):  # done, and ended before it was written here
            r["done"] += [x for x in left if x != "home"]
            keep(path, r)
            if r["pause"]:
                break
            continue
        if stage == "home" and not r.get("home"):
            at = read(a.looks / "home.json").get("pose")
            if at is None:
                print("\n출발 자리 기록이 없음 — 돌아갈 자리를 주고 이어 가기: pallet_round.py next --home X Y YAW", flush=True)
                return 1
            r["home"] = [at[0], at[1], math.degrees(at[2])]
        if stage == "down" and r["pause"]:
            r["lowered"] = True  # the way back is a stage of its own from here on, --no-pause or not
            if was.get("down"):  # on the floor already
                r["done"].append(stage)
                keep(path, r)
                break
        (a.looks / "out_pushes.json").unlink(missing_ok=True)  # pallet_go.pushed_out: a new call, somebody has looked
        if r.get("ready") and stage in OVER_MAP and not rolled:  # gone on with: the console may have been started again since
            stage = "wheels"
        while True:
            r["pallet"] = r["pallet"] or read(a.looks / "pallet.json").get("pallet")  # --ahead: where the drive to it found it on the map
            cmd = [*command(stage, r, read(a.looks / "on_forks.json")), *passed]
            print(f"\n=== {stage}: {LOWER if stage == 'down' and r['pause'] else SAID[stage]} ===", flush=True)
            if cmd[0] != "pallet_ready.py":
                cmd += walls(r, cmd[0])
            there = console_there(a.port)
            if not there and tried:
                print(f"--- 콘솔이 안 보임 — 다시 켜지면 이어 갑니다 ({PASSING_S / 60:.0f}분까지 기다립니다)", flush=True)
                there = console_there(a.port, PASSING_S)
            if not there:
                roll = "화면에서 조종권을 받아 앞뒤로 조금 굴린 뒤 반납하고, '위치 잡힘'이 나오면 " if stage in ("goto", "carry") else "차는 움직이지 말고 "
                print(f"콘솔에 연결이 안 됨 — 콘솔을 이동 모드로 켜고, {roll}이어 가기: pallet_round.py next", flush=True)
                return 1
            if not r["pause"]:
                if not warned:
                    count()
                    warned = True
                cmd.append("--counted")
            t0, begun, at = time.time(), time.monotonic(), stands(a.looks)
            code, tried = run(cmd), True
            rolled = code != PASSING_CODE and (rolled or code == 0 and stage in ("ready", "wheels"))
            r["tries"].append({"stage": stage, "at": t0, "s": round(time.time() - t0, 1), "code": code})
            keep(path, r)
            if code == PASSING_CODE:
                far = went(at, stands(a.looks)) or stage in OVER_MAP and time.monotonic() - begun > WENT_S
                troubled = time.monotonic() if troubled is None or far else troubled
                if (gone := time.monotonic() - troubled) + 1.0 >= PASSING_S:
                    print(f"--- {stage}: {PASSING_S / 60:.0f}분 동안 다시 해도 같은 곳에서 끝납니다", flush=True)
                    break
                print(f"--- 잠깐 이상으로 끝난 {stage} 를 선 자리에서 다시 합니다 ({gone:.0f} s 째)", flush=True)
            elif code == UNREAD_CODE and not went_back and r["pallet"]:
                break
            elif code != AGAIN_CODE or tries >= AGAIN:
                break
            else:
                tries += 1
                print(f"--- {stage} 를 선 자리에서 다시 합니다 ({tries}/{AGAIN})", flush=True)
            time.sleep(1.0)
            if r.get("ready") and stage in OVER_MAP and code == PASSING_CODE:
                stage = "wheels"  # the console may have been started again under it: then on with the stage from the top
        if code == UNREAD_CODE and not went_back and r["pallet"]:
            # marked on the floor by a platform it may stand on that: looked for there, and if it is not there either, on the floor once more
            r["beside_on"] = not r.get("beside_on") and bool(read(a.looks / "pallet.json").get("beside_on"))
            went_back = not r["beside_on"]
            r["done"] = [x for x in r["done"] if STAGES.index(x) < STAGES.index("goto")]
            if read(a.looks / "on_forks.json").get("up"):  # before a platform: the forks to the floor first
                r["ready"], r["done"] = True, []
            keep(path, r)
            print("--- 바닥에서 못 읽어서, 바로 옆 플랫폼 위에 있는지 앞자리로 다시 가서 봅니다" if r["beside_on"] else "--- 못 읽어서 앞자리로 다시 가서 봅니다", flush=True)
            continue
        if code != 0:
            print(f"\n{stage} 에서 섰습니다. 보고 나서 이어 가기: pallet_round.py next", flush=True)
            return code
        if stage == "wheels":
            continue
        r["done"].append(stage)
        if stage in ("goto", "raise", "in"):  # as drawn, then as the camera measured it
            at = read(a.looks / "pallet.json")
            r["on_m"], r["off_m"] = at.get("on_m") or 0.0, at.get("off_m") or 0.0
        keep(path, r)
        if r["pause"]:
            break
    left = left_of(r)
    if left:
        print(f"\n{r['done'][-1]} 끝. 볼 것: {LOWERED if r['done'][-1] == 'down' else LOOK[r['done'][-1]]}. 이어 가기: pallet_round.py next ({SAID[left[0]]})", flush=True)
    else:
        print(f"\n한 바퀴 끝 ({sum(t['s'] for t in r['tries']):.0f} s): "
              + " · ".join(f"{t['stage']} {t['s']:.0f}" for t in r["tries"]), flush=True)
    return 0


def parsed(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("start", "next", "show"))
    ap.add_argument("--pallet", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    ap.add_argument("--ahead", type=float, metavar="M", help="start: instead, the face this far straight ahead of the fork tips (m)")
    ap.add_argument("--drop", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    ap.add_argument("--home", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="where the rear axle ends (m, deg); none: where it began")
    ap.add_argument("--no-home", action="store_true", help="end before the pallet put down")
    ap.add_argument("--ready", action="store_true", help="start: first the forks to the floor and the wheels rolled once")
    ap.add_argument("--lift-cm", type=float, default=10.0)
    ap.add_argument("--aisle", type=float, metavar="M", help="a narrow aisle: so far (m) from the pallet's face to what stands opposite. The truck "
                    "stands nearer the pallet, keeps nearer the walls and turns on the spot")
    ap.add_argument("--beside", nargs=2, type=float, metavar=("LEFT", "RIGHT"), help="walls beside the pallet, as in a trailer: so far (m) from "
                    "its middle line, seen going in")
    ap.add_argument("--drop-beside", nargs=2, type=float, metavar=("LEFT", "RIGHT"), help="the same beside where it is put")
    ap.add_argument("--other", dest="others", type=spot, action="append", metavar="X,Y,DEG", help="start: another pallet on the floor, its face "
                    "as --pallet's: gone round. Once for each")
    ap.add_argument("--map", metavar="ID", help="start: the map the places are on, kept with them (the console's hub)")
    ap.add_argument("--pause", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--from", dest="stage", choices=STAGES)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(HERE.parents[1]))
    ap.add_argument("--looks", type=Path, default=Path.home() / "hwday_looks")
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args(argv)
    if a.kind == "start" and ((a.pallet is None) == (a.ahead is None) or a.drop is None):
        ap.error("start takes --pallet X Y YAW or --ahead M, and --drop X Y YAW")
    if a.kind != "start" and (a.pallet is not None or a.ahead is not None) or a.kind != "next" and a.stage:
        ap.error("--pallet goes with start, --from with next")
    if not all(map(math.isfinite, [*(a.pallet or ()), *(a.drop or ()), *(a.home or ()), a.ahead or 0.0])) or not 2.0 <= a.lift_cm <= 22.0:
        ap.error("finite places and --lift-cm 2 to 22")
    return a


def main(argv=None, run=None):
    a = parsed(argv)
    a.looks.mkdir(parents=True, exist_ok=True)
    path = a.looks / "round.json"
    if a.kind == "start":
        for old in ("on_forks.json", "where.json", "pallet.json", "home.json"):
            if old != "on_forks.json" or not a.ready:  # pallet_ready.py asks it whether the raised forks carry a pallet
                (a.looks / old).unlink(missing_ok=True)
        r = {"at": time.time(), "pallet": a.pallet, "ahead": a.ahead, "drop": a.drop, "lift_cm": a.lift_cm, "pause": bool(a.pause), "home": a.home,
             "no_home": a.no_home, "ready": a.ready, "map": a.map, "aisle": a.aisle, "beside": a.beside, "drop_beside": a.drop_beside, "others": a.others or [], "done": [], "tries": []}
    else:
        r = read(path)
        if not r:
            print("시작한 바퀴가 없음 — pallet_round.py start 부터")
            return 2
        r["pause"] = r["pause"] if a.pause is None else a.pause
        r["drop_beside"] = a.drop_beside or besides(r.get("drop_beside"), r["drop"], a.drop)
        r["drop"] = a.drop or r["drop"]
        r["home"] = a.home or r.get("home")
        r["no_home"] = a.no_home or bool(r.get("no_home")) and a.home is None
        if a.stage == "out":
            r["lowered"] = True
            if not read(a.looks / "on_forks.json").get("down"):
                a.stage = "down"  # nothing says the forks are on the floor: that first
        if a.stage:
            r["done"] = list(STAGES[:STAGES.index(a.stage)])
    if a.kind == "show":
        show(r)
        return 0
    keep(path, r)
    show(r)
    if as_before := bool(os.environ.get("HWDAY_AS_BEFORE")) or (a.looks / "as_before").exists():
        os.environ["HWDAY_AS_BEFORE"] = "1"  # steer_lift_run.Client.arm's 1 s too
        print("단계마다 프로그램을 새로 띄웁니다(as_before)", flush=True)
    ahead = Ahead(a.repo) if run is None and not as_before and not r["pause"] and left_of(r) else None
    try:
        return go_on(path, r, a, run or ahead or child)
    except KeyboardInterrupt:  # between the stages: a stage of its own takes it itself
        print("\n중단: Ctrl+C", flush=True)
        return 130
    finally:
        if ahead is not None:
            ahead.close()


if __name__ == "__main__":
    sys.exit(main())
