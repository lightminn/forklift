#!/usr/bin/env python3
"""Hardware day: whether the forks may go into the bundled pallet before them, from the D435i (nothing is driven here).
Moved in from the 2026-12-21 truck day (plan docs/plans/2026-12-21-recognition-start-over-refusal.md 4.1). The reading
and its judgements are the operating C's: ``bundled_decision.read_frame`` through the nominal mount with each frame's
own floor (``floor_refit``), the blades' way (``blade_way``) and the C fit's gap (``fork_trial.insert_gap_m``), all on
the registered spec and the chassis model. A manual tool for supervised hardware days, not the autonomous insert.

  pallet_look.py                     one look: 8 frames, the reading, LOOKS/latest.{json,png}
  pallet_look.py --serve             look after look, shown at http://127.0.0.1:8781 (Ctrl+C ends it)
  pallet_look.py --teach "LG RG LT RT"   the pallet stands still, taped (mm): left gap, right gap (pallet's end to the
                                     fork's outside edge), left tip to the face, right tip to the face; the reading is
                                     set to the tape and kept in LOOKS/teach.json for the looks after it
  pallet_look.py --far               also a rough place of a pallet up to 1.5 m before the lens: to drive toward, never to go in
  pallet_look.py --folder DIR        the same on saved z16_*.png + capture.json (no camera)

LOOKS is ~/hwday_looks unless --out says. The console must not hold the camera (run it with the camera off, or stop it).
Exit 0: "들어가도 됩니다"; 1: not."""
import argparse
import dataclasses
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "src") not in sys.path:
    sys.path.insert(0, str(REPO / "src"))
from forklift_core.perception.fork_height import load_settings  # noqa: E402

LOOKS = Path.home() / "hwday_looks"
AHEAD_M, AHEAD_SIDE_M = 0.08, 0.35  # so near the face, and so far beside the truck's middle, nothing is noted
GAP_STOP, GAP_WARN = 0.010, 0.025  # m, a blade's side to its opening's wall anywhere on the way in: less stops / is told
AGREE = (0.020, 0.015, 2.5)      # m along, m across, deg: readings this near their median are one reading; two are enough
SPREAD = (0.010, 0.020, 1.5)     # the same three, their whole scatter: more is told (and refuses --teach)
# beside a running console, as the operating reads (live.read_pool): three of the Jetson's six cores, behind the control
# loop -- four at the loop's own priority went with its 40-70 ms gaps and a COMMAND_TIMEOUT stop on 2026-12-21
WORKERS, NICE = 3, 10
# a look from afar (2026-10-16 captures at a lens-to-face of 1.0 and 1.5 m: a third to two thirds of the frames read, hardly
# one surely, and all of those by the B stage's rules; the medians 1 cm aside, 3 to 8 cm farther and up to 10 deg off): a rough place to drive toward, never one to go in on
FAR_LENS_M, FAR_SIDE_M = 1.8, 0.60  # the lens to the face at most (nothing reads at 2 m), and to either side
FAR_AGREE = (0.10, 0.06, 8.0)
# neither read finds it, and it is taken to stand farther off than ABOUT_FROM_M: looked for once more by its whole shape, this near
# where it is taken to be (m, deg), a person's mark being 0.3 m and 15 deg off (docs/plans/2027-01-01-look-where-marked.md). A
# rough place too: a closed box as large as a pallet is taken for one, and is told from it nearer, where this is not asked
ABOUT, ABOUT_FROM_M = (0.35, 20.0), 0.80
# a deck read wider than the reader's 3 cm over (its edges blur: 48-50 cm of 45.5 at 1.45 and 1.72 m, 2026-12-22, 2/5 and
# 3/4 of what is read there, the place as good as the others') counts only for the rough place, this near where the
# pallet is taken to be (a person's mark: 0.3 m and 15 deg off, and the drive's own); WIDE_M over its width, something
# may stand against it, which moves the middle: told, and looked at again from nearer as every rough place is
WIDE, WIDE_NEAR, WIDE_M = "deck_span_long", (0.60, 0.60, 30.0), 0.06
# the lens over the floor a look finds with the forks down: config/real/fork_camera.yaml's, the one place it is kept. By the day the
# middle was 0.334 to 0.337 m, by the place 0.331 to 0.341 (2026-12-28 to 30). The camera is on the mast's carriage and rises with the forks
LENS_DOWN_M, FORKS_UP_M = load_settings().lens_down_m, 0.015
# at 0, the end of the lift's rail, the blades do not lie on the floor: so far over it, as the pallets of 2026-12-29 were gone into on their
# platform (the lens 336 to 344 mm over it). By ruler never measured
BLADES_HANG_M = 0.003
# what the C reader refuses for its legs' depth behind the face alone, its openings seen free: the place is as good as a sure
# read's (1 mm and 0.1 deg of it on the same frames, 2026-12-23), the 14 mm of the legs drown when the depth is noisy (deck
# 5-6 mm instead of 3: 0 of 40 frames sure, 36 of these). Taken where too few are sure and this share of the frames agree
KIND, KIND_SHARE = {"setback_mismatch"}, 0.5
SOFT = {"opening_blocked", "opening_unobserved", "lane_unobserved", "exterior_unobserved"}  # not a doubt about the pallet


def setup(repo=REPO) -> dict:
    """What the look reads, once per process: the spec, the recognition config, the nominal mount (4 x 4, base_link <-
    optical), the chassis (base_link to the tips, to the rear axle), the blades and the C fit on the spec."""
    for p in (str(repo), f"{repo}/src"):
        if p not in sys.path:
            sys.path.insert(0, p)
    import yaml

    from forklift_core.live import fork_trial as ft
    from forklift_core.live import real_recognition_feed as feed
    from forklift_core.live import real_run
    from forklift_core.perception import bundled_recognition as br
    from forklift_core.perception import geometric_proposals as gp
    from forklift_core.plant.real_vehicle import chassis_model_path
    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

    spec = build(yaml.safe_load(Path(DEFAULT_MEASUREMENTS).read_text()))
    spec = spec[0] if isinstance(spec, tuple) else spec
    mount = feed.mount_from_depth(yaml.safe_load((repo / "config/real/depth.yaml").read_text()), base_z_m=0.0)
    urdf = chassis_model_path(repo / "config/real/vehicle.yaml").parent / "forklift.urdf"
    axle_to_tip, rear_x, _ = real_run.chassis_reference(urdf)
    fit, blades = feed.nominal_fork_fit(spec)
    deck = float(spec.deck_depth_m)
    cfg = br.load_recognition_config(repo / "config/real/recognition_bundled.yaml")
    # the evidence on the rays that can count alone: the same answer, half a frame's time (2026-12-23)
    cfg["params"] = dataclasses.replace(cfg["params"], evidence_ray_subset=True)
    # what has no point within the farthest a pallet is read at, near the floor, is not fitted: the walls behind took a third
    crop = gp.ProposalCrop(range_max_m=FAR_LENS_M + 0.4, z_max_m=0.25, z_max_per_m=0.05)
    return {"spec": spec, "cfg": cfg, "crop": crop,
            "mount": np.asarray(mount.transform, float), "axle_to_tip": float(axle_to_tip), "rear_x": float(rear_x),
            "tip_x": float(axle_to_tip) - float(rear_x), "lens_x": float(np.asarray(mount.transform)[0, 3]),
            "fit": fit, "blades": tuple(tuple(b) for b in (blades or ft.NOMINAL_REAL_FORK["blades"])),
            # the tips behind the face when lifting, and the most: the 2026-12-21 truck day's 28 and 29.5 cm on its 30 cm
            # deck, kept as the deck's depth less 2 cm and less 5 mm (not the autonomy's insertion rule, which is 18 cm)
            "insert_m": deck - 0.02, "deepest_m": deck - 0.005}


_SETUP = _FORK = None


def _fork(d, k):
    """The forks' height (m) by one depth frame; None: no floor in it, or put off (``LOOKS``/fork_camera_off)."""
    from forklift_core.perception import fork_height as fh

    if (LOOKS / fh.OFF_FILE).exists():
        return None
    global _FORK
    s = _FORK = _FORK or load_settings()
    seen = fh.floor_under(d, tuple(k), s.up).lens_m
    return None if seen is None else seen - s.lens_down_m


def fork(task):
    """One depth frame's forks' height alone (m), None: not told."""
    _, z16, scale, k = task
    return _fork(np.where(z16 == 0, np.nan, z16 * scale), k)


def _ready(repo):
    """This reading process's own setup, and the reads' compiled steps."""
    global _SETUP
    _SETUP = setup(Path(repo))
    from forklift_core.perception import fast

    fast.warm_up()


def _scene(z16, scale, k, on_m):
    """(the depth frame as the readers take it, the level its floor was put at: None on the room's own)."""
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception import raised_level
    from forklift_core.perception.scene_dataset import SceneInput
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    d = z16.astype(float) * scale
    d[z16 == 0] = np.nan
    rows, cols = z16.shape
    m = _SETUP["mount"]
    scene = SceneInput(np.zeros((rows, cols, 3), np.uint8), d, PinholeIntrinsics(cols, rows, *k, "camera_optical_frame"),
                       RigidTransform("camera_optical_frame", "base_link", m[:3, :3], m[:3, 3]), 0, "device", "replay")
    return raised_level.raised(scene, on_m, LENS_DOWN_M) if on_m > 0.0 else (scene, None)


def about(task):
    """A look's frames read together for the pallet about where it is taken to stand: rows as ``one``'s for ``rough``. The task:
    (repo, [z16], scale, k, the face looked for (x, y, yaw) in base_link as the camera stands, the platform's height m)."""
    repo, frames, scale, k, face, on_m = task
    if _SETUP is None:
        _ready(repo)
    from forklift_core.perception import bundled_decision as bd

    s, half = _SETUP, ABOUT
    got = bd.read_frame(tuple(_scene(z, scale, k, on_m)[0] for z in frames), s["spec"], stage="C",
                        params=dataclasses.replace(s["cfg"]["params"], look_at=(*face, *half)), b_openings_through=True)
    return [{"far": [(e.x, e.y, e.yaw, e.identity, bool(e.blocked), list(e.reasons), None) for e in g.entries if not e.evidence_only]} for g in got]


def one(task):
    """One depth frame read as the operating C reads it: (faces, the blades' height returns, the camera on its floor). A true
    fifth item of the task: also ``far``, the faces the B stage reads where C reads none (a second reading's time). A sixth: the
    height (m) of the platform the pallet stands on, the forks raised to it. A seventh: the face (x, y, yaw) in base_link as the camera stands
    where the pallet is taken to stand: read by itself where nothing is read with what stands beside and behind it."""
    repo, z16, scale, k, *more = task
    far, on_m, only = (*more, *(False, 0.0, None)[len(more):])
    if _SETUP is None:
        _ready(repo)
    s = _SETUP
    from forklift_core.perception import blade_way as bw
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import floor_refit

    scene, level = _scene(z16, scale, k, on_m)
    fork = _fork(np.where(z16 == 0, np.nan, z16 * scale), k)
    shared = {}  # the second stage's reading starts from the first's floor, proposals and fits

    def faces_at(stage, wide=False, shared=shared, **alone):
        got = bd.read_frame(scene, s["spec"], stage=stage, params=s["cfg"]["params"], b_openings_through=True, crop=s["crop"],
                            shared=shared, oversize=False, **alone)
        return got, [(e.x, e.y, e.yaw, e.identity, bool(e.blocked), list(e.reasons), e.deck_span_m) for e in got.entries
                     if (not e.evidence_only or wide and WIDE in e.reasons) and all(map(math.isfinite, (e.x, e.y, e.yaw)))]
    read, faces = faces_at("C")
    on_floor, fl = shared["scene"] if s["cfg"]["params"].floor_refit else floor_refit.refit(scene)
    rot, t = np.asarray(on_floor.base_from_optical.rotation, float), np.asarray(on_floor.base_from_optical.translation_m)
    n = rot[2]  # base_link's up in the camera's axes

    def doubted(read):
        return [(e.x, e.y, e.yaw, e.identity, bool(e.blocked), list(e.reasons), e.deck_span_m) for e in read.entries
                if e.evidence_only and not e.blocked and set(e.reasons) == KIND and all(map(math.isfinite, (e.x, e.y, e.yaw)))]

    kind = doubted(read)
    if only is not None and not faces and not kind:
        by_itself, own = faces_at("C", shared={"scene": shared["scene"]}, only=only)
        if own or doubted(by_itself):
            read, faces, kind = by_itself, own, doubted(by_itself)
    # C reads from 0.5-0.7 m, B up to 1.5 m: not asked where C places it, the legs' depth alone in doubt (half a look's time)
    more = {"far": faces or kind or faces_at("B", wide=True)[1]} if far else {}
    return {"faces": faces, "kind": kind, **more, "low": ((bw.low_points(on_floor) if read.low is None else read.low) * 1000).round().astype(int).tolist(),
            "floor_found": bool(fl.found), "fork_m": fork, "level": None if level is None else (level.lens_m, level.surface, level.room, level.room_m), "counts": dict(read.counts), "height_m": float(t[2]), "rot": rot.tolist(),
            "pitch_deg": math.degrees(math.atan2(-n[2], -n[1])), "roll_deg": math.degrees(math.atan2(n[0], -n[1])),
            "valid": float((z16 > 0).mean())}


def deck(task):
    """One depth frame read by the pallet's deck while the forks go in (``perception.deck_tracking``): (DeckRead, the camera's
    pose it was read by, to give to the next one). ``pose`` None: found from this frame's floor first."""
    global _SETUP
    repo, z16, scale, k, face, on_m, pose = task
    if _SETUP is None:
        _SETUP = setup(Path(repo))
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception import deck_tracking as dt
    from forklift_core.perception import raised_level
    from forklift_core.perception.scene_dataset import SceneInput
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    d = z16.astype(float) * scale
    d[z16 == 0] = np.nan
    rows, cols = z16.shape
    m = _SETUP["mount"]
    scene = SceneInput(np.zeros((rows, cols, 3), np.uint8), d, PinholeIntrinsics(cols, rows, *k, "camera_optical_frame"),
                       pose or RigidTransform("camera_optical_frame", "base_link", m[:3, :3], m[:3, 3]), 0, "device", "replay")
    if pose is None and on_m > 0.0:
        scene, _ = raised_level.raised(scene, on_m, LENS_DOWN_M)
    return dt.read_scene(scene, face, deck_of(_SETUP), refit=pose is None and on_m <= 0.0)


def deck_of(s):
    from forklift_core.perception.deck_tracking import Deck

    return Deck.of(s["spec"])


def floor_height(rows):
    """The forks' height (m) over the room's floor by that floor alone, whatever height the look was for; None: too few frames tell."""
    high = [r["fork_m"] for r in rows if r.get("fork_m") is not None]
    return None if len(high) < min(2, len(rows)) else float(np.median(high))


def lens_height(rows):
    """The lens's height (m) by the frames' median floor; None: too few of them found it. As the operating run and the console have the
    forks' height (``fork_m``; docs/plans/2026-12-30-fork-height-used.md), told as the lens over a floor it is LENS_DOWN_M over with the forks down."""
    high = [LENS_DOWN_M + r["fork_m"] for r in rows if r.get("fork_m") is not None]
    if len(high) < min(2, len(rows)):
        high = [r["height_m"] for r in rows if r.get("floor_found") and "height_m" in r]
    return None if len(high) < min(2, len(rows)) else float(np.median(high))


def over(rows):
    """How high (m) the blades hang over the platform they were raised to, by the frames' median; None: too few saw it. The
    room's floor under it has to be seen too: the forks still down take that for the platform. Where enough of them saw its top as well,
    those alone: the others have it as high as it was drawn."""
    high = [r["level"][0] for r in rows if r.get("level") and r["level"][2]]
    if step(rows) is not None:
        high = [r["level"][0] for r in rows if r.get("level") and r["level"][1] and r["level"][2]]
    return None if len(high) < min(2, len(rows)) else float(np.median(high)) - LENS_DOWN_M + BLADES_HANG_M


def step(rows):
    """The platform's height over the room's floor (m) by the frames that saw both; None: too few did."""
    high = [r["level"][3] - r["level"][0] for r in rows if r.get("level") and r["level"][1] and r["level"][2]]
    return None if len(high) < min(2, len(rows)) else float(np.median(high))


def forks_up(rows):
    """(m the forks stand off the floor, the lens's height) by the frames' median floor; None: down, or no floor found."""
    m = lens_height(rows)
    return (m - LENS_DOWN_M, m) if m is not None and m - LENS_DOWN_M > FORKS_UP_M else None


def told_up(up):
    return (f"포크가 바닥에서 약 {up[0] * 100:.0f} cm 떠 있음(카메라 높이 {up[1]:.3f} m, 바닥이면 {LENS_DOWN_M:.2f}) — "
            "내리려면 steer_lift_run.py lift down 1")


def moved(m, f):
    c, s = math.cos(m[2]), math.sin(m[2])
    return c * f[0] - s * f[1] + m[0], s * f[0] + c * f[1] + m[1], f[2] + m[2]


HEIGHTS, MISFIT = (0.025, 0.045, 0.07, 0.10, 0.14, 0.19), 0.09  # the truck's looks of 2026-12-29: 0.05 to 0.07 at the board, 0.115 at a pallet's top


def unmoved(m, f):
    """``moved``'s way back."""
    c, s, x, y = math.cos(m[2]), math.sin(m[2]), f[0] - m[0], f[1] - m[1]
    return c * x + s * y, -s * x + c * y, f[2] - m[2]


def lens_to(face, move, s):
    return face[0] - s["lens_x"] - move[0]


def whole(got):
    """Seen well enough to be put on the map with nothing drawn to compare with: its front and both sides, and it fits."""
    return got is not None and got.misfit < MISFIT and {"front", "left", "right"} <= set(got.edges)


def lacks(got):
    """What keeps one from being ``whole``: "nothing" was seen, the edges not seen, else "fit"."""
    return ["nothing"] if got is None else [k for k in ("front", "left", "right") if k not in got.edges] or ["fit"]


def _standing(task):
    """(the points of a stand's depth frames before the camera is turned by ``move``, the lens, the surface's height, move)."""
    repo, frames, scale, k, on_m, move = task
    global _SETUP
    if _SETUP is None:
        _SETUP = setup(Path(repo))
    z = np.stack(frames)
    z = np.sort(np.where(z == 0, np.uint16(65535), z), axis=0)[len(frames) // 2]  # each pixel's middle one, those without a depth last
    v, u = np.nonzero(z != 65535)
    d, m = z[v, u] * scale, _SETUP["mount"]
    return np.stack([(u - k[2]) / k[0] * d, (v - k[3]) / k[1] * d, d], 1) @ m[:3, :3].T + m[:3, 3], m[:3, 3], on_m, move


def _outlined(p, lens, on_m):
    """(the outline or None, what it ``lacks`` where it is None)."""
    from forklift_core.perception.platform_outline import outline

    got = first = outline(p, lens, surface_m=on_m)
    if on_m is None and not whole(got):  # a pallet's own top may have been the larger one: the best at any height
        got = min(filter(whole, (outline(p, lens, surface_m=h) for h in HEIGHTS)), key=lambda q: q.misfit, default=None)
    return got, None if got is not None else lacks(first)


def platform_cells(task):
    """What platform_scan.py puts together from several stands: the 2 cm cells of the platform's top and of the floor round it, x and y in
    mm from the rear axle and the top's share in tenths; ``platform``'s task and the point (x, y from the rear axle) where one of a height
    not known yet lies. None: nothing seen, or nothing there."""
    from forklift_core.perception.platform_outline import cells

    *task, near = task
    p, lens, on_m, move = _standing(task)
    if on_m is None and near is not None:
        near = (near[0] - _SETUP["rear_x"], near[1])
    at, top, high = cells(p, lens, surface_m=on_m, near=near if on_m is None else None)
    if high is None or on_m is None and top is None:
        return None
    x, y, _ = moved(move, (at[:, 0], at[:, 1], 0.0))
    lx, ly, _ = moved(move, (float(lens[0]), float(lens[1]), 0.0))
    return {"cells": np.rint(np.column_stack(((x + _SETUP["rear_x"]) * 1000, y * 1000, at[:, 2] * 10))).astype(int).tolist(),
            "surface_m": top, "lens": [lx + _SETUP["rear_x"], ly], "lens_m": high}


def platform(task):
    """``platform_told``'s platform alone."""
    return platform_told(task)[0]


def platform_told(task):
    """The low platform before the truck, from a stand's depth frames: its front edge's middle and the way into it (x, y, rad) from the
    rear axle, what perception/platform_outline.py says of it besides; None: not seen, and with it what was lacking (``lacks``). ``on_m``: its surface's
    height as drawn, None: not drawn yet."""
    p, lens, on_m, move = _standing(task)
    got, why = _outlined(p, lens, on_m)
    if got is None:
        return None, why
    x, y, w = moved(move, (*got.front, got.yaw))
    parts = [(*moved(move, q[:3]), *q[3:]) for q in got.parts]  # [middle x, y, rad, depth, width], where its far end is seen
    return {"front": [x + _SETUP["rear_x"], y, w], "width_m": got.width_m, "surface_m": got.surface_m, "edges": list(got.edges), "misfit": got.misfit,
            "parts": [[q[0] + _SETUP["rear_x"], *q[1:]] for q in parts]}, None


def judge(rows, move, s=None, kind=False):
    """The frames' median face before the forks; ok unless a blade would touch or a thing stands in its way. ``kind``: where
    too few reads are sure, the ones that doubt the legs' depth alone (KIND) count with them (``kind`` in the answer)."""
    from forklift_core.live import fork_trial as ft
    from forklift_core.perception import blade_way as bw
    from forklift_core.perception import bundled_decision as bd

    s = s or _SETUP or setup()
    faces, whys, blocked = [], [], []
    for k, r in enumerate(rows):
        near = [f for f in r.get("faces", []) if abs(f[1]) < 0.30 and abs(f[2]) < math.radians(30) and f[0] < 2.2]
        sure = [f for f in near if f[3].startswith("confirmed") or (f[5] and set(f[5]) <= SOFT)]
        if len(sure) == 1:
            faces.append(moved(move, sure[0][:3]))
            blocked.append((k, bool(sure[0][4])))
        else:
            whys.append(r.get("why") or ("several" if len(sure) > 1 else json.dumps(
                [[f[3], *f[5]] for f in near] or r.get("counts", {}))))
    out = {"frames": len(rows), "reads": 0, "taught": tuple(move) != (0.0, 0.0, 0.0), "not_read": whys[:4], "forks_up": forks_up(rows),
           "lens_m": lens_height(rows), "floor_m": floor_height(rows)}
    if faces:
        a = np.array(faces)
        off = np.abs(a - np.median(a, 0)) <= [AGREE[0], AGREE[1], math.radians(AGREE[2])]
        a = a[off.all(1)]
        blocked = [b for b, keep in zip(blocked, off.all(1), strict=True) if keep]  # the reads kept (Codex r2 P2-1)
        out["reads"] = len(a)
    if out["reads"] < min(2, len(rows)):
        both = [{**r, "faces": [*r.get("faces", []), *([*f[:3], "confirmed_place", *f[4:]] for f in r.get("kind", []))]} for r in rows]
        g = judge(both, move, s) if kind else {"reads": 0}
        if g["reads"] >= max(2, KIND_SHARE * len(rows)):
            return {**g, "kind": True, "say": [*g["say"], "  주의: 다리 깊이는 떨림에 묻혀 못 봄 — 자리는 여러 장이 서로 맞음"]}
        return {**out, "ok": False, "stops": ["not_read"], "say": ["서로 맞는 읽기가 2 장이 안 됨 — 다시 보세요"]}
    x, y, w = np.median(a, 0)
    tip = float(x - s["tip_x"] + y * math.tan(w))  # the two tips' mean to the face
    # the nearer blade's outer corner to the face: the turn brings one tip nearer than the mean (Codex stage 4 r1 P1-1)
    near_tip = tip - max(abs(at) + wb / 2 for at, wb in s["blades"]) * abs(math.tan(w))
    yaw = math.degrees(w)
    # the truck's centre line where it crosses the face, off the pallet's centre line, and the C fit's gap at the lift
    across = float(-y / math.cos(w))
    gap = ft.insert_gap_m(s["fit"], offset_m=across, yaw_rad=float(w), depth_m=s["insert_m"])
    spread = (float(np.ptp(a[:, 0])), float(np.ptp(a[:, 1])), float(np.degrees(np.ptp(a[:, 2]))))
    low = [None if "low" not in r else bw.moved(np.asarray(r["low"], float).reshape(-1, 2) / 1000, move) for r in rows]
    # base_link points on the rear axle's frame, the axle along straight to the lift depth (as the loop's look does)
    frames = [bw.moved(q, (s["rear_x"], 0.0, 0.0)) for q in low if q is not None]
    counts = bw.in_the_way(frames, [(0.0, 0.0, 0.0), (max(0.0, tip) + s["insert_m"], 0.0, 0.0)], blades=s["blades"],
                           tip_m=s["axle_to_tip"])
    way = bw.judge(counts, seen=sum(1 for r in rows if r.get("floor_found") and r.get("low")), looked=bw.looked(frames))
    # what lies low before the tips up to the face: for the bend by which the round tool may go on (pallet_go.py)
    ahead = []
    for q in frames:
        on, off = q[:, 0] - s["axle_to_tip"], q[:, 1]
        own = np.any([(on < bw.OWN_M) & (np.abs(off - at) < wb / 2 + bw.OWN_M) for at, wb in s["blades"]], axis=0)
        ahead.append(q[(on > -bw.BLADE_M) & (on < tip - AHEAD_M) & (np.abs(off) < AHEAD_SIDE_M) & ~own])
    out.update(ahead_mm=[(q[:, :2] * 1000).round().astype(int).tolist() for q in ahead],
               face=[float(x), float(y), float(w)], tip_to_face_m=tip, near_tip_to_face_m=float(near_tip), lens_to_face_m=float(x - s["lens_x"] - move[0]),
               across_m=float(y), yaw_deg=yaw, side_left_m=float(gap) if gap is not None else None,
               spread_m_m_deg=spread, way=way, insert_m=s["insert_m"])
    stop, tell, codes = [], [], []  # codes: what stopped it, for relook.py (not_read / opening_blocked: look again)
    if bd.mostly_blocked(blocked):
        codes.append("opening_blocked")  # the operating C's gate on the openings (recognition_worker.c_gate)
        stop.append("포켓 입구가 대부분의 프레임에서 막혀 보임 — 입구를 확인하고 다시 보세요")
    if gap is None and "m_eff_negative" in (s["fit"].not_ready or []):
        codes.append("m_eff_negative")
        stop.append("포크가 이 팔레트의 포켓에 들어갈 폭이 아님(포크 맞춤 m_eff 음수)")
    elif gap is None:
        tell.append("포크 틈을 계산하지 못함(포크 맞춤 값 없음)")
    elif gap < GAP_STOP:
        codes.append("gap")
        turn = f"위에서 볼 때 {'시계' if yaw > 0 else '반시계'} 방향으로 {abs(yaw):.0f}° 돌리고 " if abs(yaw) > 3.0 else ""
        stop.append(f"이대로면 포크가 포켓 벽에 닿음(틈 {gap*1000:.0f} mm) — 팔레트를 {turn}차 기준 "
                    f"{'오른쪽' if y > 0 else '왼쪽'}으로 {abs(y)*100:.1f} cm 옮기세요")
    elif gap < GAP_WARN:
        tell.append(f"포크 옆 틈이 {gap*1000:.0f} mm 로 좁음")
    if way["why"] is not None:
        codes.append("blade_way")
        stop.append("포크가 지나갈 자리에 물건이 보임 — 치우고 다시 보세요")
    elif way["warning"] is not None:
        tell.append("포크 자리를 충분히 보지 못함(바닥을 못 찾은 프레임이 많음)")
    if any(v > most for v, most in zip(spread, SPREAD, strict=True)):
        tell.append(f"프레임끼리 흔들림 {spread[0]*1000:.0f}/{spread[1]*1000:.0f} mm, {spread[2]:.1f}°")
    if not out["taught"]:
        tell.append("줄자로 맞추지 않음(--teach): 좌우와 각도는 카메라 기준 값")
    out.update(ok=not stop, stops=codes, say=[*(stop or ["들어가도 됩니다"]), *[f"  주의: {w_}" for w_ in tell]])
    return out


def rough(rows, move, s=None, expect=None):
    """The pallet's rough place from afar ({face, reads, lens_to_face_m, spread_m_m_deg}), any read of it counted, sure or
    not, but one whose reasons say it is no pallet; None when under two frames with one read agree. To drive toward and look again: ``judge`` alone says go in.
    ``expect``: the face (x, y, yaw) where the pallet is taken to stand, near which a deck read too wide counts too
    (``wide``: in how many of the reads; ``span_m``: how wide, their median)."""
    from forklift_core.perception.bundled_decision import NON_PALLET

    s = s or _SETUP or setup()
    faces, spans, wide = [], [], []

    def expected(f):
        if WIDE not in f[5]:
            return True
        at = moved(move, f[:3])
        return expect is not None and all(abs(v) <= m for v, m in zip(
            (at[0] - expect[0], at[1] - expect[1], math.degrees(at[2] - expect[2])), WIDE_NEAR, strict=True))
    for r in rows:
        near = [f for f in r.get("far", []) if expected(f) and abs(f[1]) < FAR_SIDE_M and abs(f[2]) < math.radians(30)
                and 0.0 < f[0] - s["lens_x"] < FAR_LENS_M and not set(f[5]) & set(NON_PALLET)]
        if len(near) == 1:
            faces.append(moved(move, near[0][:3]))
            spans.append(near[0][6] if len(near[0]) > 6 and near[0][6] is not None else math.nan)
            wide.append(WIDE in near[0][5])
    if len(faces) < 2:
        return None
    a = np.array(faces)
    agree = (np.abs(a - np.median(a, 0)) <= [FAR_AGREE[0], FAR_AGREE[1], math.radians(FAR_AGREE[2])]).all(1)
    a, spans = a[agree], np.array(spans)[agree]
    if len(a) < 2:
        return None
    span = None if np.isnan(spans).all() else float(np.nanmedian(spans))
    x, y, w = (float(v) for v in np.median(a, 0))
    return {"face": [x, y, w], "reads": len(a), "lens_to_face_m": lens_to((x, y, w), move, s),
            "spread_m_m_deg": [float(np.ptp(a[:, 0])), float(np.ptp(a[:, 1])), float(np.degrees(np.ptp(a[:, 2])))],
            "wide": int(np.array(wide)[agree].sum()), "span_m": span,
            "beside": span is not None and span > float(s["spec"].deck_width_m) + WIDE_M}


def lines(g):
    head = f"읽은 프레임 {g['reads']}/{g['frames']}"
    if "face" in g:
        gap = "?" if g["side_left_m"] is None else f"{g['side_left_m']*1000:.0f}"
        head += (f" · 포크 끝→앞면 {g['tip_to_face_m']*100:.1f} cm · 좌우 {g['across_m']*100:+.1f} cm(+왼쪽) · "
                 f"각 {g['yaw_deg']:+.1f}°(+반시계) · 포크 옆 가장 좁은 틈 {gap} mm")
    far = g.get("rough")
    if "face" not in g and far:
        head += (f" · {'찍은 자리 둘레에서 찾은 ' if far.get('about') else ''}대강의 자리(들어가는 데 못 씀): 렌즈→앞면 {far['lens_to_face_m']:.2f} m · 좌우 {far['face'][1]*100:+.0f} cm(+왼쪽) · "
                 f"각 {math.degrees(far['face'][2]):+.0f}°")
        if far.get("beside"):
            head += f" · 주의: 앞면이 {far['span_m'] * 100:.0f} cm 로 넓게 읽힘, 옆에 무엇이 붙어 있을 수 있음"
    up = [f"  주의: {told_up(g['forks_up'])}"] if g.get("forks_up") else []
    return [head, *up, *g["say"], *[f"  못 읽은 이유: {w}" for w in g["not_read"]]]


def picture(path, back, k, row, g, move, s=None):
    """The face, its two openings and the forks' way drawn over ``back`` (on the depth image's grid)."""
    from PIL import Image, ImageDraw

    from forklift_core.live import fork_trial as ft

    s = s or _SETUP or setup()
    spec = s["spec"]
    im = Image.fromarray(back).convert("RGB")
    if "face" in g and row is not None:
        dr, rot = ImageDraw.Draw(im), np.array(row["rot"])
        t = np.array([s["lens_x"], 0.0, row["height_m"]])
        c, sn = math.cos(-move[2]), math.sin(-move[2])

        def px(x, y, z):
            x, y = x - move[0], y - move[1]
            q = rot.T @ (np.array([c * x - sn * y, sn * x + c * y, z]) - t)
            return None if q[2] < 0.05 else (k[0] * q[0] / q[2] + k[2], k[1] * q[1] / q[2] + k[3])

        def shape(points, colour, width=3):
            at = [px(*p) for p in points]
            if None not in at:
                dr.line([*at, at[0]] if len(at) > 2 else at, fill=colour, width=width)
        x, y, w = g["face"]
        on = lambda side, z: (x - side * math.sin(w), y + side * math.cos(w), z)  # noqa: E731
        box = lambda a, b, z0, z1: [on(a, z0), on(b, z0), on(b, z1), on(a, z1)]  # noqa: E731
        width = float(spec.deck_width_m)
        entry = float(spec.entry_height_m)
        shape(box(-width / 2, width / 2, 0, entry + float(spec.deck_thickness_m)), (0, 220, 80))
        leg = max(float(spec.column_width_top_m), float(spec.column_width_bottom_m))
        walls = ft.estimated_walls_m(width, float(spec.column_spacing_m), leg)
        for lo, hi in ((walls[0], walls[1]), (walls[2], walls[3])):  # from the deck's left edge seen facing the face
            shape(box(width / 2 - hi, width / 2 - lo, 0, entry), (255, 210, 0))
        for at, bw_ in s["blades"]:
            for e in (-bw_ / 2, bw_ / 2):
                shape([(s["tip_x"] + 0.02, at + e, 0.03), (x, at + e, 0.03)], (60, 160, 255), 2)
    tmp = path.with_suffix(".tmp.png")
    im.save(tmp)
    os.replace(tmp, path)


def shade(z16, scale):
    d = np.clip(z16 * scale, 0.3, 2.0)
    g = (255 * (2.0 - d) / 1.7).astype(np.uint8)
    g[z16 == 0] = 0
    return np.repeat(g[:, :, None], 3, 2)


def seen(z16, scale, rgb):
    """The colour where it reaches (its view is narrower than the depth's: the bottom rows have none), else the depth."""
    back = shade(z16, scale)
    return back if rgb is None else np.where(rgb.any(2, keepdims=True), rgb, back)


PAGE = """<!doctype html><meta charset=utf-8><title>팔레트 인식</title><body style="background:#111;color:#eee;font:22px sans-serif;margin:16px">
<img id=i style="width:min(100%,960px)"><pre id=t style="font:inherit;white-space:pre-wrap"></pre><script>
setInterval(async()=>{try{const g=await(await fetch('latest.json?'+Date.now())).json();
document.getElementById('t').textContent=(g.ok?'✅ ':'⛔ ')+g.lines.join('\\n')+'\\n'+Math.round(Date.now()/1000-g.at)+' 초 전';
document.getElementById('t').style.color=g.ok?'#6f6':'#fc6';document.getElementById('i').src='latest.png?'+g.at}catch(e){}},700)</script>"""


def wheel_counts():
    """The two wheels' counts as the console last recorded them (within 2 s), or None."""
    runs = Path(os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    for rec in sorted(runs.glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)[:1]:
        with open(rec, "rb") as f:
            f.seek(max(0, rec.stat().st_size - 400_000))
            rows = [x for x in f.read().split(b"\n")[1:-1] if b'"t": "state"' in x]
        if rows and time.time() - rec.stat().st_mtime < 2.0:
            m = json.loads(rows[-1])
            return [m["wheel_count_left"], m["wheel_count_right"]]
    return None


def serve(out, port, page=PAGE):
    import functools
    import http.server
    import threading

    class Quiet(http.server.SimpleHTTPRequestHandler):
        def log_message(self, *a):
            pass
    (out / "index.html").write_text(page)
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", port), functools.partial(Quiet, directory=str(out)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"http://127.0.0.1:{port}/", flush=True)


def taught(rows, teach, s=None):
    """The correction that sets this look's face onto the tape (``--teach``), or SystemExit with why not."""
    from tools import capture_d435i_noise as cap
    from tools import mount_from_pallet as mfp

    s = s or _SETUP or setup()
    spacing = abs(s["blades"][0][0] - s["blades"][1][0])
    t, _gaps = cap.gaps_truth(teach, spacing)
    truth = (t["x_m"], t["y_m"], math.radians(t["yaw_deg"]))
    g = judge(rows, (0.0, 0.0, 0.0), s)
    if "face" not in g or any(v > most for v, most in zip(g["spread_m_m_deg"], SPREAD, strict=True)):
        raise SystemExit("못 맞춤: 읽기가 모자라거나 흔들립니다 · " + " / ".join(lines(g)))
    move = mfp.fit([tuple(g["face"])], [truth])
    if max(abs(move[0]), abs(move[1])) > 0.12 or abs(math.degrees(move[2])) > 8.0:
        raise SystemExit(f"보정이 너무 큽니다(앞뒤 {move[0]*1000:+.0f} mm, 좌우 {move[1]*1000:+.0f} mm, "
                         f"각 {math.degrees(move[2]):+.2f}°): 줄자 값과 순서를 다시 보세요(저장하지 않음)")
    return move


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", type=Path, default=REPO)
    ap.add_argument("--out", type=Path, help=f"where the looks go ({LOOKS}; {LOOKS}_saved with --folder)")
    ap.add_argument("--frames", type=int, default=8)
    ap.add_argument("--jobs", type=int, default=WORKERS, help=f"at most {WORKERS} with the camera")
    ap.add_argument("--warmup-s", type=float, default=4.0)
    ap.add_argument("--serve", action="store_true")
    ap.add_argument("--port", type=int, default=8781)
    ap.add_argument("--teach")
    ap.add_argument("--folder", type=Path)
    ap.add_argument("--far", action="store_true", help="also the pallet's rough place, to 1.5 m before the lens (up to twice the time)")
    a = ap.parse_args()
    if a.serve and (a.teach or a.folder):
        ap.error("--serve alone")
    if a.jobs < 1 or a.jobs > WORKERS and not a.folder:
        ap.error(f"--jobs 1 to {WORKERS} with the camera")
    if not a.folder:
        os.nice(NICE)  # the console and the loop go first; the children start with it
    a.out = a.out or (LOOKS.with_name(LOOKS.name + "_saved") if a.folder else LOOKS)
    s = setup(a.repo)
    from tools import capture_d435i_noise as cap
    a.out.mkdir(parents=True, exist_ok=True)
    kept = a.out / "teach.json"
    move = tuple(json.loads(kept.read_text())["move"]) if kept.exists() and not a.teach else (0.0, 0.0, 0.0)

    def look(frames, dev, pool, begun, counts=None):
        nonlocal move
        i, scale = dev["intrinsics"], float(dev["depth_scale_m"])
        k = (float(i["fx"]), float(i["fy"]), float(i["ppx"]), float(i["ppy"]))
        t0 = time.monotonic()
        rows = list(pool.map(one, [(str(a.repo), z, scale, k, a.far) for z, _ in frames]))
        if a.teach:
            move = taught(rows, a.teach, s)
            print(f"맞춤 보정: 앞뒤 {move[0]*1000:+.0f} mm, 좌우 {move[1]*1000:+.0f} mm, 각 {math.degrees(move[2]):+.2f}°")
            kept.write_text(json.dumps({"move": move, "taped": a.teach, "at": time.time()}))
        g = judge(rows, move, s, kind=True)
        if a.far:
            g["rough"] = rough(rows, move, s)
        good = [r for r in rows if "rot" in r]
        g.update({"from": begun}, live=a.folder is None, counts=counts, at=time.time(), lines=lines(g),
                 took_s=round(time.monotonic() - t0, 1),
                 camera=[{x: round(r[x], 3) for x in ("height_m", "pitch_deg", "roll_deg", "valid")} for r in good[:1]])
        z, rgb = frames[-1]
        picture(a.out / "latest.png", seen(z, scale, rgb), k, good[-1] if good else None, g, move, s)
        tmp = a.out / "latest.tmp"
        tmp.write_text(json.dumps(g, ensure_ascii=False, indent=1))
        os.replace(tmp, a.out / "latest.json")
        print("\n".join(g["lines"]), f"\n  카메라 {g['camera']} · 계산 {g['took_s']} s", flush=True)
        return g

    with ProcessPoolExecutor(a.jobs) as pool:
        if a.folder:
            from PIL import Image
            meta = json.loads((a.folder / "capture.json").read_text())
            files = sorted(a.folder.glob("z16_*.png"))[:a.frames]
            return 0 if look([(np.asarray(Image.open(f)).astype(np.uint16), None) for f in files], meta["device"], pool,
                             time.time())["ok"] else 1
        list(pool.map(math.sqrt, range(a.jobs)))  # the children start before the camera's threads do
        opts = argparse.Namespace(serial=None, fps=15, color=True, warmup_s=a.warmup_s, preset=1, auto_exposure=1,
                                  exposure=None, emitter=1, laser_power=150)

        class Open:  # the camera's option writes fail now and then right after another program closed it
            def __enter__(self):
                for left in (3, 2, 1, 0):
                    self.cm = cap.open_camera(opts, 640, 480)
                    try:
                        return self.cm.__enter__()
                    except RuntimeError as exc:
                        if not left:
                            raise
                        print(f"카메라 열기 다시 ({exc})", flush=True)
                        time.sleep(2.0)

            def __exit__(self, *exc):
                return self.cm.__exit__(*exc)
        with Open() as (grab, dev):
            if a.serve:
                serve(a.out, a.port)
            while True:
                begun, counts = time.time(), wheel_counts()
                g = look([(f.z16, f.rgb) for f in grab(a.frames)], dev, pool, begun, counts)
                if not a.serve:
                    return 0 if g["ok"] else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
