#!/usr/bin/env python3
"""How long a look at the pallet is reckoned on this computer, step by step, from a look the truck kept (docs/plans/2026-12-30-pallet-read-time.md).
Under a minute; no camera is opened and nothing is driven. With the truck's own Python, best with nothing else running:

    PYTHONPATH=src:. .venv/bin/python tools/hwday/read_time.py LOOK [LOOK ...]

LOOK: an operating run's recognition/obs_*_C.pkl (real_autonomy --record-recognition), or a folder: the newest one under it. Told of each:
  - the seconds of one read of three frames, by numpy and compiled, and of its steps (the answers of the two compared);
  - the seconds from the look's last frame to its answer on three reading processes as the operating run has them: all of it read at the end,
    and read while the frames come, 15 a second;
  - the seconds of the round tool's one more read about the mark, where neither of its reads found the pallet (pallet_look.py ``about``).
"""
import argparse
import dataclasses
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):  # as the reading processes
    os.environ[_k] = "1"
import numpy as np

HERE = Path(__file__).resolve().parents[2]
sys.path[:0] = [p for p in (str(HERE), str(HERE / "src")) if p not in sys.path]
STEPS = {"three frames as one": ("whole_pallet", "one_scene"), "floor": ("floor_refit", "refit"), "place": ("whole_pallet", "locate"),
         "openings": ("bundled_recognition", "bundled_evidence"), "blades' way": ("blade_way", "low_points"),
         "nearest ahead": ("blade_way", "ahead_cells")}
REPEATS, FPS = 3, 15.0
ABOUT = (0.35, 20.0)  # pallet_look.ABOUT, not imported: that takes the look tool's own setup with it


class Coming:
    """A kept look's frames as they came: one more each fifteenth of a second."""

    def __init__(self, frames):
        self.frames, self.t0 = frames, time.monotonic()

    def now_ns(self):
        return time.monotonic_ns()

    def window(self, _from, _to, n, min_n=None):
        got = self.frames[:int((time.monotonic() - self.t0) * FPS)][-n:]
        return SimpleNamespace(frames=tuple(got)) if len(got) >= (min_n or n) else None


def newest(path: Path) -> Path:
    if path.is_file():
        return path
    found = sorted(path.rglob("obs_*_C.pkl"), key=lambda p: p.stat().st_mtime)
    if not found:
        raise SystemExit(f"{path}: obs_*_C.pkl 없음 (--record-recognition 으로 돈 운용 기록이 있어야 합니다)")
    return found[-1]


def steps_of(go) -> tuple:
    """(seconds of one ``go``, {step: seconds of it}), the least of ``REPEATS``."""
    import importlib

    best = None
    for _ in range(REPEATS):
        spent, was = dict.fromkeys(STEPS, 0.0), []
        for name, (module, fn) in STEPS.items():
            m = importlib.import_module(f"forklift_core.perception.{module}")
            real = getattr(m, fn)

            def timed(*a, _real=real, _name=name, **kw):
                t = time.perf_counter()
                try:
                    return _real(*a, **kw)
                finally:
                    spent[_name] += time.perf_counter() - t
            was.append((m, fn, real))
            setattr(m, fn, timed)
        try:
            t = time.perf_counter()
            go()
            t = time.perf_counter() - t
        finally:
            for m, fn, real in was:
                setattr(m, fn, real)
        if best is None or t < best[0]:
            best = t, spent
    return best


def one(path: Path, pool) -> dict:
    from forklift_core.live import real_recognition_feed as feed
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import fast, whole_pallet
    from tools.gate_replay import mount_of
    from tools.recorded_reads import rules

    q, (params, decision) = rec.load(path), rules()
    fz, mount = dataclasses.replace(q["frozen"], params=params, decision=decision), mount_of(q["mount"])
    told, through = rw.look_params(fz), fz.handoff.b_openings_through
    threes = [tuple(feed.scene_from_frame(f, mount)[0] for f in g) for g in whole_pallet.grouped(fz.frames, told.whole_frames)]

    def go(scenes=threes[0]):
        return [(repr((r.entries, r.floor, r.counts)), *(None if a is None else a.tobytes() for a in (r.low, r.ahead)))
                for r in bd.read_frame(scenes, fz.spec, stage="C", params=told, b_openings_through=through)]

    eight = tuple(feed.scene_from_frame(f, mount)[0] for f in fz.frames[:8])
    wide = dataclasses.replace(told, look_at=(*told.look_at[:3], *ABOUT))
    out = {"look": str(path), "frames": len(fz.frames)}
    fast.off()
    out["numpy"], said = steps_of(go), [go(g) for g in threes]
    if fast.warm_up():
        out["same"] = [go(g) for g in threes] == said  # every frame of the look, all that is read of it
        out["compiled"] = steps_of(go)
    t = time.perf_counter()
    bd.read_frame(eight, fz.spec, stage="C", params=wide, b_openings_through=True)
    out["about"] = time.perf_counter() - t
    if pool.state != "ready":
        return out
    asked = (fz.frames, fz.spec, "C", told, through)
    at_end = feed.make_read(mount, pool)
    at_end(*asked)
    t = time.perf_counter()
    at_end(*asked)
    out["at the end"] = time.perf_counter() - t
    coming = Coming(fz.frames)
    ahead = feed.ReadAhead(coming, mount, pool, fz.spec)
    ahead.begin(0, len(fz.frames), told, through)
    while coming.window(0, 0, len(fz.frames)) is None:
        time.sleep(0.002)
    t, begun = time.perf_counter(), ahead._job  # noqa: SLF001
    feed.make_read(mount, pool, None, ahead)(*asked)
    out["while they come"] = time.perf_counter() - t
    out["ahead"] = begun is not None and begun["out"] is not None
    return out


def show(r: dict) -> None:
    print(f"\n{r['look']} ({r['frames']} 장)")
    a, b = r["numpy"], r.get("compiled")
    print(f"  세 장 한 번 읽기: numpy {a[0]:.3f} s" + ("" if b is None else f", 컴파일 {b[0]:.3f} s ({a[0] / b[0]:.1f} 배 빠름)")
          + ("" if b is None else f", 모든 장의 답 {'같음' if r['same'] else '다름!'}"))
    for name in STEPS:
        print(f"    {name:20s} {a[1][name]:.3f}" + ("" if b is None else f"  {b[1][name]:.3f}"))
    print(f"  찍은 자리 둘레를 한 번 더 읽기 (한 바퀴 도구, 여덟 장): {r['about']:.2f} s")
    if "at the end" in r:
        print(f"  마지막 장 → 답: 다 찍고 읽기 {r['at the end']:.2f} s, 찍는 동안 읽기 {r['while they come']:.2f} s"
              + ("" if r["ahead"] else " (미리 읽은 것을 못 씀!)"))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("look", nargs="+", type=Path)
    a = ap.parse_args(argv)
    looks = [newest(p) for p in a.look]
    from forklift_core.live.read_pool import ReadPool
    from forklift_core.perception import fast

    t = time.perf_counter()
    works = fast.warm_up()  # before the reading processes: they find it compiled
    print(f"컴파일 {'됨' if works else '안 됨 (numba 없음): numpy 로만'} {time.perf_counter() - t:.1f} s")
    pool = ReadPool().start()
    try:
        while pool.state == "starting":
            time.sleep(0.05)
        if pool.state != "ready":
            print(f"읽는 프로세스가 안 뜸: {pool.reason}")
        for p in looks:
            show(one(p, pool))
    finally:
        pool.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
