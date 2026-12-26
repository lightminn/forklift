"""How long this computer takes to read the pallet's deck while the forks go in, before the truck moves: no camera, no pallet, no
wheels. pallet_cam.py's own ``Track`` on its own reading processes is given drawn depth frames at the camera's rate, the
pallet coming nearer at 0.10 m/s.

    cd ~/forklift && .venv/bin/python tools/hwday/deck_time.py

One read is under way at a time, so a slow computer reads less often by itself. In the simulation (2026-12-27) the way in is
steered as well with a read 0.8 s old as with one 0.3 s old."""

import os

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):  # before numpy, as pallet_cam.py
    os.environ[_k] = "1"
import argparse
import io
import json
import math
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / "src"), str(Path(__file__).resolve().parent)]

from tools.hwday import pallet_cam as pc  # noqa: E402

DEV = {"depth_scale_m": 0.001, "intrinsics": {"fx": 388.8, "fy": 388.8, "ppx": 318.7, "ppy": 238.6}}
LENS_M, SPEED_MPS, TILL_M = 0.48, 0.10, 0.18  # the lens to the face: at the near stand, and where the sides leave the picture


def picture(mount, face, deck):
    """z16 of a deck whose front face's middle is ``face`` (x, y, way in, in base_link) on an endless floor, 1.5 mm of scatter."""
    fx, fy, cx, cy = pc.lens_of(DEV)
    u, v = np.meshgrid(np.arange(pc.W), np.arange(pc.H))
    ray, at = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], axis=-1) @ mount[:3, :3].T, mount[:3, 3]
    with np.errstate(divide="ignore", invalid="ignore"):
        floor, top = (np.where(ray[..., 2] < 0, (z - at[2]) / ray[..., 2], 0.0) for z in (0.0, deck.top_m))
    x, y, c, s = at[0] + ray[..., 0] * top - face[0], at[1] + ray[..., 1] * top - face[1], math.cos(face[2]), math.sin(face[2])
    along, across = c * x + s * y, -s * x + c * y
    d = np.where((top > 0) & (along >= 0) & (along <= deck.depth_m) & (np.abs(across) <= deck.width_m / 2), top, floor)
    d = d + np.random.default_rng(0).normal(0.0, 0.0015, d.shape)
    return np.where((d > 0.1) & (d < 6.0), np.round(d * 1000), 0).astype(np.uint16)


def measure(out: Path, pool, setup) -> dict:
    """The rows of one drawn way in: how old each read was as it came, and how many there were in how long."""
    n = round((LENS_M - TILL_M) / SPEED_MPS * pc.FPS)
    faces = [(setup["lens_x"] + LENS_M - i * SPEED_MPS / pc.FPS, 0.004, math.radians(0.5)) for i in range(n)]
    frames = [picture(setup["mount"], f, pc.pl.deck_of(setup)) for f in faces]
    track = pc.Track(argparse.Namespace(out=out, repo=REPO, setup=setup))
    rows, t0 = [], time.monotonic()
    for i, (face, z) in enumerate(zip(faces, frames, strict=True)):
        time.sleep(max(0.0, t0 + i / pc.FPS - time.monotonic()))
        (out / "track.json").write_text(json.dumps({"id": "time", "face": face, "on_m": 0.0}))
        track.frame(z, DEV, time.monotonic(), time.time(), pool)
        back = out / "tracked.json"
        if back.exists():
            rows.append(json.loads(back.read_text()))
            back.unlink()
    s, pose, alone = time.monotonic() - t0, track.pose, []
    for z, face in list(zip(frames, faces, strict=True))[:10]:  # the read by itself, no frame waited for
        t = time.monotonic()
        pool.submit(pc.pl.deck, (str(REPO), z, 0.001, pc.lens_of(DEV), face, 0.0, pose)).result(60)
        alone.append((time.monotonic() - t) * 1e3)
    return {"rows": rows, "s": s, "frame": frames[0], "alone": alone}


def told(got) -> list[str]:
    took = [r["took_ms"] for r in got["rows"] if r.get("face") is not None]
    if len(took) < 3:  # the way in is steered from the third on
        return [f"못 잼: {len(got['rows'])} 장 가운데 자리가 나온 것 {len(took)} 장 — 이 출력을 총괄에 보낸다"]
    t0 = time.perf_counter()
    np.savez_compressed(io.BytesIO(), z16=got["frame"])
    kept = (time.perf_counter() - t0) * 1e3
    rest = took[1:] or took
    return [f"한 장 읽기: 가운데값 {np.median(got['alone']):.0f} ms, 가장 긴 것 {max(got['alone']):.0f} ms",
            f"받을 때 그 값의 나이: 처음 {took[0]} ms, 그 뒤 가운데값 {np.median(rest):.0f} ms, 가장 긴 것 {max(rest)} ms",
            f"1초에 {len(took) / got['s']:.1f} 장 ({got['s']:.1f} 초에 자리가 나온 것 {len(took)} 장, 본 것 {len(got['rows'])} 장)",
            f"운용 모드는 한 장마다 저장 {kept:.0f} ms 를 더 쓴다"]


def main() -> int:
    argparse.ArgumentParser(description=__doc__.split("\n\n")[0]).parse_args()
    os.nice(pc.pl.NICE)  # as pallet_cam.py runs: behind the console, on the camera's cores
    pc.own_cores.keep_off(pc.own_cores.CAMERA)
    pool = pc.Readers(str(REPO))
    try:
        with tempfile.TemporaryDirectory() as out:
            print("\n".join(told(measure(Path(out), pool, pc.pl.setup(REPO)))), flush=True)
    finally:
        pool.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
