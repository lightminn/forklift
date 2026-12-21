#!/usr/bin/env python3
"""How far the bundled pallet's recognition carries before it refuses (plan docs/plans/2026-12-21-recognition-start-over-refusal.md).

  recognition_margin.py mount [--frames F]    recorded depth read with the stated floor wrong by each of ERRORS
  recognition_margin.py windows [--frames F]  C's vote and blocked reads over 15 frames in a row; there is no B look
                                              here, so the window stands on the reads' own median and neither B's
                                              search window nor the placement range is tried
  recognition_margin.py scenes [--limit N]    tools/bundled_scenes.py's dev scenes under the same errors

F: the committed fixture (default), a folder of ``set_*.npy`` with ``device.json``, or a recording folder of
``pallet_cam.py`` (``z16.bin``, ``device.json``: 15 frames in a row, every ``--step``). No pose was measured by hand, so
the tables say whether the pallet was read and how far two readings of one frame differ -- never how accurate it is.

The reference floor is fitted here on the whole lower image, apart from the product's own code."""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import sys
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
for _p in (str(REPO), str(REPO / "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from forklift_core.geometry import RigidTransform  # noqa: E402
from forklift_core.perception import bundled_decision as bd  # noqa: E402
from forklift_core.perception import bundled_recognition as br  # noqa: E402
from forklift_core.perception.scene_dataset import SceneInput  # noqa: E402
from forklift_core.sensors.rgbd import PinholeIntrinsics  # noqa: E402

FIXTURE = REPO / "tests/fixtures/truck_pallet_20261221/frames.npz"
CONFIG = REPO / "config/real/recognition_bundled.yaml"
LENS_X = 0.619  # base_link, the nominal mount's
# (lens height cm, pitch deg, roll deg) added to the reference floor's mount
ERRORS = ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (2, 0, 0), (-2, 0, 0), (0, 2, 0), (0, -2, 0), (0, 0, 2), (0, 0, -2),
          (2, 2, 0), (-2, -2, 0), (2, -2, 0), (-2, 2, 2))
NEAR_Y_M, WINDOW = 0.30, 15


@dataclasses.dataclass(frozen=True)
class Frames:
    sets: dict     # stand -> uint16[N, H, W], 0 = no return
    k: tuple       # fx, fy, cx, cy
    scale: float   # m per count


def load(path=FIXTURE, step: int = 1) -> Frames:
    path = Path(path)
    if path.suffix == ".npz":
        f = np.load(path)
        full = {}
        for name in f["stands"]:
            part = f[f"z16_{name}"]
            whole = np.zeros((len(part), int(f["rows"]), part.shape[2]), np.uint16)
            whole[:, int(f["first_row"]):] = part
            full[str(name)] = whole
        return Frames(full, tuple(float(v) for v in f["k"]), float(f["scale"]))
    dev = json.loads((path / "device.json").read_text())
    i = dev["intrinsics"]
    k, scale = tuple(float(i[n]) for n in ("fx", "fy", "ppx", "ppy")), float(dev["depth_scale_m"])
    if (path / "z16.bin").exists():
        z = np.memmap(path / "z16.bin", np.uint16, "r").reshape(-1, int(i.get("height", 480)), int(i.get("width", 640)))
        return Frames({f"{a:05d}": np.asarray(z[a:a + WINDOW]) for a in range(0, len(z) - WINDOW + 1, WINDOW * step)}, k, scale)
    sets = {p.stem.removeprefix("set_"): np.load(p) for p in sorted(path.glob("set_*.npy"))}
    if not sets:
        raise FileNotFoundError(f"{path}: no z16.bin and no set_*.npy")
    return Frames(sets, k, scale)


def spec():
    import yaml

    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build
    got = build(yaml.safe_load(Path(DEFAULT_MEASUREMENTS).read_text()))
    return got[0] if isinstance(got, tuple) else got


def metres(z16, scale) -> np.ndarray:
    d = z16.astype(float) * scale
    d[z16 == 0] = np.nan
    return d


def reference_mount(depth_m, k, *, lens_h=(0.21, 0.42), tilt=0.10):
    """(rotation, translation) base_link <- optical from the floor in the lower 45 % of the whole image: the plane of
    most points with nothing below it. None without one."""
    v0 = int(depth_m.shape[0] * 0.55)
    v, u = np.nonzero(np.isfinite(depth_m[v0:]))
    if len(v) < 3000:
        return None
    rng = np.random.default_rng(0)
    pick = rng.choice(len(v), min(len(v), 12000), replace=False)
    v, u = v[pick] + v0, u[pick]
    z = depth_m[v, u]
    p = np.stack([(u - k[2]) / k[0] * z, (v - k[3]) / k[1] * z, z], 1)
    p = p[z < 1.6]
    if len(p) < 1500:
        return None
    up0, best, keep = np.array([0.0, -math.cos(tilt), -math.sin(tilt)]), 0, None
    for _ in range(300):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-6:
            continue
        n = n / np.linalg.norm(n)
        n = n if n @ up0 > 0 else -n
        h = -(n @ a)
        if n @ up0 < math.cos(math.radians(12.0)) or not lens_h[0] < h < lens_h[1]:
            continue
        up = p @ n + h
        near = np.abs(up) < 0.006
        if near.sum() > best and (up < -0.012).mean() < 0.03:
            best, keep = int(near.sum()), near
    if keep is None or best < 0.25 * len(p):
        return None
    q = p[keep]
    c = q.mean(0)
    n = np.linalg.eigh((q - c).T @ (q - c))[1][:, 0]
    n = n if n @ up0 > 0 else -n
    f = np.array([0.0, 0.0, 1.0]) - n[2] * n
    f /= np.linalg.norm(f)
    return np.stack([f, np.cross(n, f), n]), np.array([LENS_X, 0.0, float(-(n @ c))])


def wrong(rot, trans, error):
    """The mount as stated when its height and tilt are off by ``error``."""
    dh, p, r = error[0] / 100, math.radians(error[1]), math.radians(error[2])
    pitch = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    roll = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return pitch @ roll @ rot, np.asarray(trans, float) + [0, 0, dh]


def scene(depth_m, k, rot, trans) -> SceneInput:
    h, w = depth_m.shape
    return SceneInput(np.zeros((h, w, 3), np.uint8), depth_m, PinholeIntrinsics(w, h, *k, "camera_optical_frame"),
                      RigidTransform("camera_optical_frame", "base_link", rot, trans), 0, "device", "replay")


def ahead(read) -> list:
    """The confirmed pallets straight ahead of the truck."""
    return [e for e in read.entries if e.identity == "confirmed_shape" and not e.evidence_only and abs(e.y) < NEAR_Y_M]


def _setup():
    return spec(), br.load_recognition_config(CONFIG)


def _mount(task):
    z16, k, scale, errors = task
    sp, cfg = _setup()
    d = metres(z16, scale)
    ref = reference_mount(d, k)
    if ref is None:
        return None
    out = []
    for e in errors:
        got = ahead(bd.read_frame(scene(d, k, *wrong(*ref, e)), sp, stage="C", params=cfg["params"],
                                  b_openings_through=True))
        out.append([(e_.x, e_.y, e_.yaw) for e_ in got])
    return out


def mount(frames: Frames, *, per_set: int | None = None, errors=ERRORS, jobs: int = 4) -> dict:
    tasks = [(z, frames.k, frames.scale, errors) for s in frames.sets.values() for z in s[:per_set]]
    rows = _map(_mount, tasks, jobs)
    return {"frames": len(tasks), "no_reference_floor": sum(r is None for r in rows),
            "read": {e: sum(1 for r in rows if r is not None and r[k]) for k, e in enumerate(errors)}}


def _window(task):
    name, zs, k, scale = task
    sp, cfg = _setup()
    reads, unknown = [], 0
    for z in zs:
        d = metres(z, scale)
        ref = reference_mount(d, k)
        if ref is not None:
            reads.append(bd.read_frame(scene(d, k, *ref), sp, stage="C", params=cfg["params"], b_openings_through=True))
        else:
            unknown += 1
    hard = set(bd.HARD_REASONS) - {"opening_blocked"}
    near = [e for r in reads for e in r.entries if not e.evidence_only and abs(e.y) < NEAR_Y_M
            and not set(e.reasons) & hard]
    if not near:
        return name, None
    seed = np.median([(e.x, e.y, e.yaw) for e in near], axis=0)
    dec = bd.c_decide(reads, tuple(float(v) for v in seed), (0.10, 10.0), cfg["decision"], frames_wanted=WINDOW)
    refused = dec.status != "c_result" or bool(dec.blocked)
    return name, {"status": dec.status, "votes": dec.votes, "blocked": dec.blocked, "flags": list(dec.flags),
                  "frames": len(zs), "no_reference_floor": unknown,
                  # a frame left out may have been the one that refuses
                  "refused": True if refused else None if unknown else False}


def windows(frames: Frames, *, jobs: int = 4) -> dict:
    return dict(_map(_window, [(n, z[:WINDOW], frames.k, frames.scale) for n, z in frames.sets.items()], jobs))


def _scene(task):
    from tools import bundled_scenes as bs

    case, rank, errors = task
    sc, sp = bs.recipe(case, rank, "dev"), bs.synthetic_spec()
    fr, params = bs.render(sc, sp), br.load_recognition_config(CONFIG)["params"]
    t, out = fr.base_from_optical, []
    for e in errors:
        r, x = wrong(np.asarray(t.rotation, float), t.translation_m, e)
        off = dataclasses.replace(fr, base_from_optical=RigidTransform(t.source_frame, t.target_frame, r, x))
        got = bs.score(sc, bs.judge(off, sp, sc.stage, params))
        out.append((bool(got["ok"]), int(got["n_false"])))
    return (case, sc.stage), out


def scenes(*, limit: int | None = None, errors=ERRORS, jobs: int = 4) -> dict:
    from tools import bundled_scenes as bs

    tasks = [(c, k, errors) for c, n in bs.COUNTS.items() for k in range(n if limit is None else min(n, limit))]
    out = defaultdict(Counter)
    for key, row in _map(_scene, tasks, jobs):
        for e, (ok, false) in zip(errors, row, strict=True):
            out[(*key, e)].update(n=1, ok=ok, false=bool(false))
    return dict(out)


def _map(fn, tasks, jobs):
    if jobs <= 1:
        return [fn(t) for t in tasks]
    with ProcessPoolExecutor(jobs) as pool:
        return list(pool.map(fn, tasks))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("mount", "windows", "scenes"))
    ap.add_argument("--frames", type=Path, default=FIXTURE)
    ap.add_argument("--step", type=int, default=1, help="a recording: every STEP-th window of 15")
    ap.add_argument("--per-set", type=int, help="mount: this many frames of each stand")
    ap.add_argument("--limit", type=int, help="scenes: this many of each case")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args(argv)
    if a.what == "scenes":
        for (case, stage, e), c in scenes(limit=a.limit, jobs=a.jobs).items():
            print(f"{case} {stage} {e}: ok {c['ok']}/{c['n']}, a wrong thing read as the pallet in {c['false']}")
        return 0
    if not a.frames.exists():
        print(f"SKIPPED: {a.frames} is not here (the plan's 4.2 says where the recordings are kept)")
        return 0
    frames = load(a.frames, a.step)
    if a.what == "mount":
        got = mount(frames, per_set=a.per_set, jobs=a.jobs)
        for e, n in got["read"].items():
            print(f"height {e[0]:+d} cm, pitch {e[1]:+d} deg, roll {e[2]:+d} deg: read {n}/{got['frames']}")
        print(f"no reference floor: {got['no_reference_floor']}")
    else:
        for name, w in windows(frames, jobs=a.jobs).items():
            print(name, "no pallet read" if w is None else w)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
