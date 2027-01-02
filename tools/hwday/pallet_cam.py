#!/usr/bin/env python3
"""Hardware day: one process keeps the D435i, writes every raw frame (depth + colour) to the disk and shows the live
picture; the pallet is read only when asked, while the truck stands (pallet_look.py's reader and judgement, the
operating C's). Moved in from the 2026-12-21 truck day (plan docs/plans/2026-12-21-recognition-start-over-refusal.md 4.1).

  pallet_cam.py                       record + http://127.0.0.1:8781 (Ctrl+C ends it; --max-s 3600 at most)
  pallet_cam.py --save-fps 3          the same, 3 frames a second to the disk (4.6 MB/s, not 23) and every one of a look's
  While LOOKS/rest.json is fresh (pallet_go.py's drive over the map keeps it so) the camera stays open and nothing is saved,
  drawn or copied: the bridge's cycles were 44-50 ms with it on, standing (2026-12-22).
  While LOOKS/track.json is fresh (pallet_go.py's way in keeps it so) the pallet's deck is read TRACK_FPS times a second into
  LOOKS/tracked.json (``Track``), and each frame read is kept on the disk: the depth of every way in.
  pallet_cam.py --ask                 look now: the running process reads 8 new frames, LOOKS/latest.json as before
  pallet_cam.py --ask --teach "LG RG LT RT"   the same, set to the tape
Exit of --ask: 0 = "들어가도 됩니다", 1 = not. LOOKS is ~/hwday_looks; the recording goes to
~/hwday_video/<time>/{z16.bin,rgb.bin,frames.jsonl,device.json} (people may be in its colour: it stays off the repo)."""
import os

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):  # before numpy: each reading worker one thread, else a look takes four times as long
    os.environ[_k] = "1"
import argparse
import contextlib
import json
import math
import multiprocessing
import queue
import signal
import sys
import threading
import time
from concurrent.futures import Future, ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from pathlib import Path

import numpy as np
import own_cores
import pallet_look as pl

HERE = Path(__file__).resolve().parent
W, H, FPS, LOOK_N = 640, 480, 15, 8
ASK_S = 120.0  # an answer at most
REST_S = 3.0  # rest.json older than this: whoever drove is gone, the camera works again
TRACK_FPS, TRACK_S = 5.0, 2.0  # the deck's reads a second on the way in (a read each 2 cm at 0.10 m/s); track.json older than this: over
REOPENS = 3  # at the start: a camera that is not there is told
AWAY_S, STEADY_S = 30.0, 10.0  # once it ran it is opened again for as long as this runs, so far apart at most; from 2 s after so long of frames


def resting(out):
    try:
        return time.time() - (out / "rest.json").stat().st_mtime < REST_S
    except OSError:
        return False


def on_depth(z16, rgb, dev):
    """The colour picture on the depth image's grid (zeros where it does not reach or the depth is missing)."""
    i, c, e = dev["intrinsics"], dev["color_intrinsics"], dev["depth_to_color"]
    vv, uu = np.nonzero(z16)
    z = z16[vv, uu].astype(np.float32) * dev["depth_scale_m"]
    p = np.stack([(uu - i["ppx"]) / i["fx"] * z, (vv - i["ppy"]) / i["fy"] * z, z])
    r = np.asarray(e["rotation"], np.float32).reshape(3, 3).T  # librealsense keeps it by columns
    q = r @ p.astype(np.float32) + np.asarray(e["translation_m"], np.float32)[:, None]
    u = np.rint(q[0] / q[2] * c["fx"] + c["ppx"]).astype(int)
    v = np.rint(q[1] / q[2] * c["fy"] + c["ppy"]).astype(int)
    ok = (u >= 0) & (u < rgb.shape[1]) & (v >= 0) & (v < rgb.shape[0])
    out = np.zeros((*z16.shape, 3), np.uint8)
    out[vv[ok], uu[ok]] = np.maximum(rgb[v[ok], u[ok]], 1)
    return out


def put(path, text):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def ask(a):
    beat = a.out / "live.jpg"
    if not beat.exists() or time.time() - beat.stat().st_mtime > 3.0:
        print("카메라 프로세스가 안 떠 있음 — pallet_cam.py 를 먼저 켜세요")
        return 1
    was = pl.wheel_counts()
    time.sleep(0.5)
    if pl.wheel_counts() != was:
        print("차가 움직이는 중 — 선 뒤에 다시")
        return 1
    me = f"{os.getpid()}-{time.time()}"
    put(a.out / "ask.json", json.dumps({"id": me, "teach": a.teach}))
    end = time.monotonic() + ASK_S
    while time.monotonic() < end:
        time.sleep(0.2)
        try:
            g = json.loads((a.out / "answer.json").read_text())
        except (OSError, ValueError):
            continue
        if g.get("id") == me:
            print("\n".join(g["lines"]))
            return 0 if g["ok"] else 1
    print(f"{ASK_S:.0f} s 안에 답이 없음")
    return 1


def write_all(q, rec, stats):
    """The disk's own thread: nothing waits for it but the queue; flushed each second so that no large flush comes."""
    with open(rec / "z16.bin", "wb", buffering=0) as fz, open(rec / "rgb.bin", "wb", buffering=0) as fc, \
            open(rec / "frames.jsonl", "w", buffering=1) as fj:
        done, last = 0, time.monotonic()
        while (got := q.get()) is not None:
            row, z, rgb = got
            fz.write(z)
            fc.write(rgb)
            fj.write(json.dumps(row) + "\n")
            done += 1
            if time.monotonic() - last > 1.0:
                for f in (fz, fc):
                    os.fdatasync(f.fileno())
                    os.posix_fadvise(f.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
                last = time.monotonic()
        stats["written"] = done


def show_all(state, dev, out):
    """The live picture, four times a second."""
    from PIL import Image
    while not state["end"]:
        t0, got = time.monotonic(), state["new"]
        if state.get("rest"):
            if (out / "live.jpg").exists():
                os.utime(out / "live.jpg")  # it runs: pallet_go.py looks at the picture's age
            time.sleep(0.75)
        elif got is not None:
            z, rgb = got
            im = Image.fromarray(pl.seen(z, dev["depth_scale_m"], on_depth(z, rgb, dev)))
            im.save(out / "live.tmp.jpg", quality=80)
            os.replace(out / "live.tmp.jpg", out / "live.jpg")
        time.sleep(max(0.05, 0.25 - (time.monotonic() - t0)))


PAGE = """<!doctype html><meta charset=utf-8><title>팔레트 인식</title><body style="background:#111;color:#eee;font:22px sans-serif;margin:16px">
<div style="display:flex;gap:16px"><div style="flex:1">지금<br><img id=l style="width:100%"></div><div style="flex:1">마지막 판정<br><img id=i style="width:100%"></div></div>
<pre id=t style="font:inherit;white-space:pre-wrap"></pre><script>let at=0;
setInterval(()=>{const n=new Image();n.onload=()=>{document.getElementById('l').src=n.src};n.src='live.jpg?'+Date.now()},300);
setInterval(async()=>{try{const g=await(await fetch('latest.json?'+Date.now())).json();const t=document.getElementById('t');
t.textContent=(g.ok?'✅ ':'⛔ ')+g.lines.join('\\n')+'\\n'+Math.round(Date.now()/1000-g.at)+' 초 전';t.style.color=g.ok?'#6f6':'#fc6';
if(g.at!=at){at=g.at;for(const w of [600,2000])setTimeout(()=>{document.getElementById('i').src='latest.png?'+at+'-'+w},w)}}catch(e){}},700)</script>"""


def lens_of(dev):
    return tuple(float(dev["intrinsics"][x]) for x in ("fx", "fy", "ppx", "ppy"))


def ready(repo):
    """A reading process as it starts: what it reads by and its modules loaded, so that the first look does not wait for them."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    pl._ready(repo)
    pl.one((repo, np.zeros((H, W), np.uint16), 0.001, (388.8, 388.8, W / 2, H / 2), True))


class Readers:
    """The reading processes, new ones once one of them died: the look it was in is lost, not every later one."""

    def __init__(self, repo, begin=ready):
        self.how = {} if begin is None else {"initializer": begin, "initargs": (repo,)}
        self.pool = ProcessPoolExecutor(pl.WORKERS, **self.how)
        list(self.pool.map(math.sqrt, range(pl.WORKERS)))  # before the camera's threads

    def submit(self, *task):
        try:
            return self.pool.submit(*task)
        except BrokenProcessPool:
            print("읽는 프로세스가 죽어 새로 띄웁니다", flush=True)
            self.close()
            self.pool = ProcessPoolExecutor(pl.WORKERS, mp_context=multiprocessing.get_context("spawn"), **self.how)  # the threads run now
            return self.pool.submit(*task)

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)


def row_of(job):
    """A frame's reading; one that failed says so in its row."""
    try:
        return job.result()
    except Exception as exc:  # noqa: BLE001 -- the look goes by the others
        return {"why": f"{type(exc).__name__}: {exc}", "failed": True}


def alone(a, asked):
    """Where the pallet is taken to stand as the camera stands, for a look from near enough to read it by itself; None: not asked so."""
    face, kept = asked.get("expect"), a.out / "teach.json"
    if face is None:
        return None
    move = tuple(json.loads(kept.read_text())["move"]) if kept.exists() else (0.0, 0.0, 0.0)
    return pl.unmoved(move, face) if pl.lens_to(face, move, a.setup) <= pl.ABOUT_FROM_M else None


def reading(a, asked, z, dev, pool):
    """One frame's reading begun; that it could not be is the look's answer, not the recording's end."""
    try:
        return pool.submit(pl.one, (str(a.repo), z, dev["depth_scale_m"], lens_of(dev), bool(asked.get("far")), float(asked.get("on_m") or 0.0), alone(a, asked)))
    except RuntimeError as exc:  # a reading process died (BrokenProcessPool)
        job = Future()
        job.set_exception(exc)
        return job


class Track:
    """The pallet's deck read while the forks go in, one frame at a time on a reading process: LOOKS/tracked.json holds the last
    read. Nothing waits for it and nothing is driven by it; what fails here is a read missing."""

    def __init__(self, a):
        self.a, self.id, self.follow, self.pose, self.job, self.begun = a, None, None, None, None, -math.inf

    def asked(self):
        """What the way in asks for now; None: nothing."""
        try:
            path = self.a.out / "track.json"
            if time.time() - path.stat().st_mtime > TRACK_S:
                return None
            return json.loads(path.read_text())
        except (OSError, ValueError):
            return None

    def frame(self, z, dev, now_s, wall, pool):
        """Whether this frame is read (and so kept)."""
        try:
            return self._frame(z, dev, now_s, wall, pool)
        except Exception as exc:  # noqa: BLE001 -- the recording goes on
            print(f"넣는 동안 읽기 실패: {type(exc).__name__}: {exc}", flush=True)
            self.job = None
            return False

    def _frame(self, z, dev, now_s, wall, pool):
        if self.job is not None and self.job[0].done():
            job, at, was, of = self.job
            self.job = None
            read, pose = job.result()
            if of == self.id:  # of this way in
                self.pose = pose if read.face is not None or self.pose is not None else None  # the floor of a frame that read
                row = self.follow.took(at, read)
                put(self.a.out / "tracked.json", json.dumps({"id": self.id, **row, "wall": was, "took_ms": round((now_s - at) * 1e3),
                                                             "reads": self.follow.reads, "missed": self.follow.missed}))
        if now_s - self.begun < 0.9 / TRACK_FPS:
            return False
        want = self.asked()
        if want is None:
            self.id = None
            return False
        if want["id"] != self.id:
            from forklift_core.perception.deck_tracking import DeckFollow

            kept = self.a.out / "teach.json"
            move = tuple(json.loads(kept.read_text())["move"]) if kept.exists() else (0.0, 0.0, 0.0)
            self.id, self.pose = want["id"], None
            self.follow = DeckFollow(self.a.setup["tip_x"], move=move, deck=pl.deck_of(self.a.setup))
        if self.job is not None:
            return False
        self.begun = now_s
        face = self.follow.expected(now_s, want["face"])
        self.job = pool.submit(pl.deck, (str(self.a.repo), z, dev["depth_scale_m"], lens_of(dev), face, want.get("on_m") or 0.0, self.pose)), now_s, wall, self.id
        return True


class Forks:
    """The forks' height for the console, by a frame a second (LOOKS/fork_height.json): it has no camera while this program runs."""

    def __init__(self, a):
        from forklift_core.perception.fork_height import load_settings

        self.a, self.job, self.begun, self.settings = a, None, -math.inf, load_settings()
        self.every_s = 1.0 / rate if (rate := self.settings.reads_per_s) > 0.0 else math.inf

    def frame(self, z, dev, now_s, wall, pool):
        from forklift_core.perception.fork_height import note

        try:
            if self.job is not None and self.job[0].done():
                (job, at), self.job = self.job, None
                high = job.result()
                note(self.a.out, at, None if high is None else high + self.settings.lens_down_m)
            if self.job is None and now_s - self.begun >= self.every_s:
                self.begun = now_s
                self.job = pool.submit(pl.fork, (str(self.a.repo), z, dev["depth_scale_m"], lens_of(dev))), wall
        except Exception as exc:  # noqa: BLE001 -- the recording goes on
            print(f"포크 높이 읽기 실패: {type(exc).__name__}: {exc}", flush=True)
            self.job = None


def about(a, asked, frames, dev, pool, move, g):
    """Neither read found the pallet from afar: looked for once more about where it is taken to stand (``pallet_look.about``)."""
    face, on_m = asked.get("expect"), float(asked.get("on_m") or 0.0)
    if g.get("face") or g["rough"] or face is None or pl.lens_to(face, move, a.setup) <= pl.ABOUT_FROM_M:
        return
    t0 = time.monotonic()
    try:
        rows = pool.submit(pl.about, (str(a.repo), [z for z, _ in frames], dev["depth_scale_m"], lens_of(dev), pl.unmoved(move, face), on_m)).result()
        g["rough"] = pl.rough(rows, move, a.setup)
        if g["rough"]:
            g["rough"]["about"] = True
    except Exception as exc:  # noqa: BLE001 -- as if it had not been asked
        print(f"찍은 자리 둘레 읽기 실패: {type(exc).__name__}: {exc}", flush=True)
    g["about_s"] = round(time.monotonic() - t0, 2)


def judge_asked(a, asked, frames, begun, counts, dev, pool, jobs=None):
    """pallet_look.py's look() on ``frames`` [(z16, rgb raw)]: latest.json / latest.png / teach.json as it writes them, the
    answer before the picture. ``jobs``: the frames' readings already begun (``reading``)."""
    me, scale, t0, kept = asked["id"], dev["depth_scale_m"], time.monotonic(), a.out / "teach.json"
    draw = None
    try:
        k = lens_of(dev)
        rows = [row_of(j) for j in jobs or [reading(a, asked, z, dev, pool) for z, _ in frames]]
        failed = [r["why"] for r in rows if r.get("failed")]
        if 2 * len(failed) > len(rows):
            raise RuntimeError(f"{len(rows)} 장 중 {len(failed)} 장을 못 읽음: {failed[0]}")
        head = []
        if asked["teach"]:
            try:
                move = pl.taught(rows, asked["teach"], a.setup)
            except SystemExit as exc:
                raise ValueError(str(exc)) from None
            head = [f"맞춤 보정: 앞뒤 {move[0]*1000:+.0f} mm, 좌우 {move[1]*1000:+.0f} mm, 각 {math.degrees(move[2]):+.2f}°"]
            put(kept, json.dumps({"move": move, "taped": asked["teach"], "at": time.time()}))
        move = tuple(json.loads(kept.read_text())["move"]) if kept.exists() else (0.0, 0.0, 0.0)
        g = pl.judge(rows, move, a.setup, kind=True)
        if asked.get("far"):  # pallet_go.py's looks: the rough place too
            g["rough"] = pl.rough(rows, move, a.setup, asked.get("expect"))
            about(a, asked, frames, dev, pool, move, g)
        good = [r for r in rows if "rot" in r]
        if asked.get("on_m"):  # raised to a platform: how high over it is pallet_go.py's to put right
            g.update(on_m=asked["on_m"], over_m=pl.over(rows), step_m=pl.step(rows), forks_up=None)
        g.update({"from": begun}, id=me, live=True, counts=counts, at=time.time(), lines=pl.lines(g),
                 took_s=round(time.monotonic() - t0, 1),
                 camera=[{x: round(r[x], 3) for x in ("height_m", "pitch_deg", "roll_deg", "valid")} for r in good[:1]])
        put(a.out / "latest.json", json.dumps(g, ensure_ascii=False, indent=1))
        draw = k, good[-1] if good else None, g, move
        say = {"id": me, "ok": g["ok"], "lines": [*head, *g["lines"], f"  카메라 {g['camera']} · 계산 {g['took_s']} s"]}
    except Exception as exc:  # noqa: BLE001 -- told to who asked; the recording goes on
        say = {"id": me, "ok": False, "lines": [f"보기 실패: {type(exc).__name__}: {exc}"]}
    put(a.out / "answer.json", json.dumps(say, ensure_ascii=False))
    print("\n".join(say["lines"]), flush=True)
    if draw is not None:  # nobody drives by it
        try:
            z, rgb = frames[-1]
            pl.picture(a.out / "latest.png", pl.seen(z, scale, on_depth(z, rgb, dev)), *draw, a.setup)
        except Exception as exc:  # noqa: BLE001
            print(f"그림 못 그림: {type(exc).__name__}: {exc}", flush=True)


PLATFORM_S = 10.0  # one that takes longer is given up: the next question waits for it


def platform_asked(a, asked, frames, dev, pool):
    """pallet_put.py's question before a platform, and the hub's for the map (hub_round.py, 0: not drawn yet): where it is, in answer.json."""
    me, t0, kept, got, why = asked["id"], time.monotonic(), a.out / "teach.json", None, None
    try:
        move = tuple(json.loads(kept.read_text())["move"]) if kept.exists() else (0.0, 0.0, 0.0)
        task = (str(a.repo), [z for z, _ in frames], dev["depth_scale_m"], lens_of(dev), float(asked["platform"]) or None, move)
        if asked.get("cells"):
            got = pool.submit(pl.platform_cells, (*task, asked.get("near"))).result(PLATFORM_S)
        else:
            got, why = pool.submit(pl.platform_told, task).result(PLATFORM_S)
        line = "판이 안 보임" if got is None else "판을 봄" if asked.get("cells") else "판 앞 모서리: 뒷바퀴 축에서 {:.2f} m, 옆으로 {:+.2f} m".format(*got["front"])
    except Exception as exc:  # noqa: BLE001 -- told to who asked; the recording goes on
        line = f"판 보기 실패: {type(exc).__name__}: {exc}"
    say = {"id": me, "ok": got is not None, "platform": got, "lacks": why, "took_s": round(time.monotonic() - t0, 2), "lines": [line]}
    put(a.out / "answer.json", json.dumps(say, ensure_ascii=False))
    print(line, flush=True)


def stream(a, rs=None):
    """(pipeline, device): opened and set as the captures are, again if the camera's option writes fail. Failed twice, the device
    itself is started anew once, its lock kept: on 2026-12-30 ``get_xu`` failed for over a minute until a person did that."""
    from tools import capture_d435i_noise as cap
    if rs is None:
        import pyrealsense2 as rs
    from forklift_core.sensors.device_lock import DeviceLock
    serial = cap._choose_serial(rs, None)
    lock = DeviceLock(serial).acquire()
    opts = argparse.Namespace(fps=FPS, color=True, warmup_s=3.0, preset=1, auto_exposure=1, exposure=None, emitter=1, laser_power=150)
    for left in (3, 2, 1, 0):
        pipe, conf = rs.pipeline(), rs.config()
        conf.enable_device(serial)
        conf.enable_stream(rs.stream.depth, W, H, rs.format.z16, FPS)
        conf.enable_stream(rs.stream.color, W, H, rs.format.rgb8, FPS)
        gen = cap._streaming(rs, pipe, conf, opts, W, H, True)
        try:
            return pipe, next(gen)[1], (lock, gen)
        except RuntimeError as exc:
            if not left:
                lock.release()  # opened again later, by this program too
                raise
            print(f"카메라 열기 다시 ({exc})", flush=True)
            try:
                pipe.stop()
            except RuntimeError:
                pass
            time.sleep(2.0)
            if left == 2:
                reset(rs, serial)


def reset(rs, serial):
    """The device started anew (about 3 s, 20 at most); one that does not come back is only told: it is opened again anyway."""
    print("카메라 장치를 다시 시작합니다", flush=True)
    sys.path.insert(0, str(pl.REPO / "src"))  # this tree's own, before one that is installed
    sys.path.append(str(pl.REPO / "tools"))  # that module imports its neighbours by their bare names
    try:
        import d435i_owner

        d435i_owner.reset_device(serial, rs=rs)
    except Exception as exc:  # noqa: BLE001 -- whatever it was, the lock is still held and the camera is tried on
        print(f"카메라 장치를 다시 시작하지 못함 ({exc})", flush=True)


def shut(pipe, keep):
    """The pipeline and its lock let go, whatever state they are in."""
    for do in (pipe.stop, keep[0].release):
        try:
            do()
        except RuntimeError:
            pass


def opened(a, tries=REOPENS):
    """``stream``, again after a while when it fails: a D435i that was just let go, or its first option writes, sometimes do."""
    for left in range(tries, -1, -1):
        try:
            return stream(a)
        except RuntimeError as exc:
            if not left:
                raise
            print(f"카메라를 못 엶, 5 초 뒤 다시 ({exc})", flush=True)
            time.sleep(5.0)


def stop(*_):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ask", action="store_true")
    ap.add_argument("--teach")
    ap.add_argument("--repo", type=Path, default=pl.REPO)
    ap.add_argument("--out", type=Path, default=pl.LOOKS)
    ap.add_argument("--rec", type=Path, default=Path.home() / "hwday_video")
    ap.add_argument("--port", type=int, default=8781)
    ap.add_argument("--max-s", type=float, default=3600.0)
    ap.add_argument("--save-fps", type=float, default=float(FPS), help="frames a second to the disk outside a look")
    a = ap.parse_args()
    if not 0.1 <= a.save_fps <= FPS:
        ap.error(f"--save-fps 0.1 to {FPS}")
    if a.ask:
        return ask(a)
    if a.teach:
        ap.error("--teach goes with --ask")
    a.setup = pl.setup(a.repo)
    os.nice(pl.NICE)  # the console and the leg go first
    own_cores.keep_off(own_cores.CAMERA)  # the reading processes and the camera's threads start with it
    a.out.mkdir(parents=True, exist_ok=True)
    rec = a.rec / time.strftime("%Y%m%d_%H%M%S")
    rec.mkdir(parents=True)
    with contextlib.closing(Readers(str(a.repo))) as pool:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):  # also when a shell started it in the background
            signal.signal(sig, stop)
        pipe, dev, held = opened(a)
        (rec / "device.json").write_text(json.dumps(dev, indent=1))
        for old in ("ask.json", "taken.json"):
            (a.out / old).unlink(missing_ok=True)
        put(a.out / "camera.json", json.dumps({"pid": os.getpid(), "begun": time.time()}))  # after it: who asked of the one before asks again
        q, stats, state = queue.Queue(maxsize=90), {}, {"new": None, "end": False}
        writer = threading.Thread(target=write_all, args=(q, rec, stats))
        writer.start()
        threading.Thread(target=show_all, args=(state, dev, a.out), daemon=True).start()
        pl.serve(a.out, a.port, PAGE)
        print(f"저장 {rec}", flush=True)
        n = dropped = 0
        asked, some, jobs, begun, counts, job, t0, last, gaps = None, [], [], 0.0, None, None, time.monotonic(), None, []
        track, forks = Track(a), Forks(a)
        saved, away, steady, rested, split_at = 0.0, 0, None, 0.0, -math.inf  # away: openings since frames last came steadily
        try:
            while time.monotonic() - t0 < a.max_s and writer.is_alive():
                if own_cores.here() and time.monotonic() - split_at > own_cores.AGAIN_S:
                    split_at, moved = time.monotonic(), own_cores.split()
                    if moved:
                        print(f"콘솔 코어 나눔 {({k: sorted(v) for k, v in moved.items()})}", flush=True)
                try:
                    if pipe is None:
                        pipe, dev_now, held = stream(a)
                        dev.update(dev_now)
                    got = pipe.wait_for_frames(5000)
                except RuntimeError as exc:  # no frame came, or it does not open yet
                    if pipe is not None:
                        shut(pipe, held)
                    pipe, some, jobs, last, steady, away = None, [], [], None, None, away + 1
                    if (a.out / "ask.json").exists():
                        asked = None  # asked anew meanwhile
                    print(f"카메라가 끊김, 다시 엽니다 ({away} 번째: {exc})" + (" — 보기는 열린 뒤 새로 찍습니다" if asked else ""), flush=True)
                    time.sleep(min(AWAY_S, 2.0 ** away))
                    continue
                state["rest"] = asked is None and (job is None or not job.is_alive()) and not (a.out / "ask.json").exists() and resting(a.out)
                if state["rest"]:
                    if last is not None:
                        print("쉼(지도 이동 중)", flush=True)
                        rested, last = time.monotonic(), None
                    continue
                if rested:
                    print(f"다시 저장 ({time.monotonic() - rested:.0f} s 쉼)", flush=True)
                    rested = 0.0
                now, d, c = time.monotonic_ns(), got.get_depth_frame(), got.get_color_frame()
                if not d or not c:
                    continue
                steady = steady or now
                if away and now - steady > STEADY_S * 1e9:
                    away = 0
                z, rgb = np.asanyarray(d.get_data()).copy(), np.asanyarray(c.get_data()).copy()
                row = {"n": n, "wall": time.time(), "mono_ns": now, "depth_ts": d.get_timestamp(), "color_ts": c.get_timestamp(),
                       "depth_no": d.get_frame_number()}
                if asked is None:
                    forks.frame(z, dev, now / 1e9, row["wall"], pool)
                tracked = asked is None and track.frame(z, dev, now / 1e9, row["wall"], pool)
                if asked is not None or tracked or now / 1e9 - saved >= 0.9 / a.save_fps:
                    saved = now / 1e9
                    try:
                        q.put_nowait((row, z, rgb))
                        n += 1
                    except queue.Full:
                        dropped += 1
                state["new"] = (z, rgb)
                if last is not None:
                    gaps.append((now - last) / 1e6)
                last = now
                if asked is None and (job is None or not job.is_alive()) and (a.out / "ask.json").exists():
                    asked, some, jobs, begun, counts = json.loads((a.out / "ask.json").read_text()), [], [], time.time(), pl.wheel_counts()
                    (a.out / "ask.json").unlink()
                elif asked is not None:
                    if away and not some:
                        begun, counts = time.time(), pl.wheel_counts()  # the look begins with this frame, not with those lost
                    some.append((z, rgb))
                    platform = asked.get("platform") is not None
                    if not platform:
                        jobs.append(reading(a, asked, z, dev, pool))  # as it comes: the last one's is waited for alone
                    if len(some) == int(asked.get("n") or LOOK_N):  # relook.py asks 15 (plan 3.2)
                        put(a.out / "taken.json", json.dumps({"id": asked["id"]}))  # what follows is reckoned: the steering may be set meanwhile
                        job = threading.Thread(target=platform_asked, args=(a, asked, some, dev, pool)) if platform else \
                            threading.Thread(target=judge_asked, args=(a, asked, some, begun, counts, dev, pool, jobs))
                        job.start()
                        asked = None
        except KeyboardInterrupt:
            pass
        finally:
            state["end"] = True
            q.put(None)
            writer.join(20)
            if pipe is not None:
                shut(pipe, held)
            if gaps:
                print(f"프레임 {stats.get('written')} 저장, 못 넣음 {dropped}, 프레임 간격 중앙 {np.median(gaps):.0f} ms 최대 {max(gaps):.0f} ms, {rec}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
