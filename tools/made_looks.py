#!/usr/bin/env python3
"""The truck's recorded looks with the pallet turned and moved aside in them, read by this checkout.

Nobody recorded a pallet turned 10-20 deg, or far aside. Here one is made from a real look: the pallet is found in it, and what each
pixel measured off its drawn shape -- its error, or nothing at all -- is carried with the pallet to the new pose and seen from the
camera again. The ground, the walls and the truck's own blades stay as they were measured. What the look never saw has no
measurement: a face that was turned away, the ground the pallet stood on. It is drawn, with the error of the nearest pixel of
its kind, and counted (``made``: the share of the pallet's pixels that are drawn), so a look that is mostly drawn can be left out.

``made_looks.py run OUT.jsonl OBS.pkl [...] --turn DEG [...] --aside CM [...] [--jobs N]``: every look at every pose, with the map right
about the new place (``map`` "right") and with the map still at the old one ("old").
``made_looks.py like OUT.json OBS.pkl [...] --stacks STACKS.npz --key KEY [...] --device device.json``: a look made in the pose of a real one, beside it.
``made_looks.py table OUT.jsonl [...]``: what came of them, by turn, offset and distance.

A made look is no truck look: the noise a slanted face makes and what moves behind it are not in it."""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, binary_erosion, distance_transform_edt

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [p for p in (str(HERE), str(HERE / "src")) if p not in sys.path]
ROUND_M = 0.05       # the ground this close round the pallet goes with it: its shadow in the depth does
SEEN_M = 0.012       # a point of the pallet was seen if the drawn depth of its old pixel is so near
OWN_M = 0.10         # further off the drawing than this a pixel measured something else
FRONT_M = 0.03       # what stands so much nearer than the ground is a thing before it (the blades)
FAR_M = 9.0
SECOND_M = 0.05      # the D435i's second infrared camera, to the right of the one the depth is told from
HALO_PX = 8          # the pallet's measured outline runs so far past the drawn one
CLEAR_PX = 12        # the ground's error is taken so far from the pallet and its shadow
WRONG_M, WRONG_DEG = 0.03, 5.0      # a place told wrong
OFF_M, OFF_DEG = 0.015, 2.0         # told less well than the looks of one stand agree


# --- the picture ----------------------------------------------------------------------------------------------------
@dataclasses.dataclass
class Camera:
    rot: np.ndarray
    at: np.ndarray
    k: tuple  # fx fy cx cy
    size: tuple  # rows, columns

    def rays(self):
        v, u = np.mgrid[0:self.size[0], 0:self.size[1]]
        fx, fy, cx, cy = self.k
        return np.column_stack((((u - cx) / fx).ravel(), ((v - cy) / fy).ravel(), np.ones(u.size))) @ self.rot.T

    def pixel(self, p):
        """(row, column, depth) of base_link points; -1 where out of the picture."""
        q = (p - self.at) @ self.rot
        fx, fy, cx, cy = self.k
        with np.errstate(divide="ignore", invalid="ignore"):
            u, v = np.rint(fx * q[:, 0] / q[:, 2] + cx), np.rint(fy * q[:, 1] / q[:, 2] + cy)
        ok = (q[:, 2] > 0.05) & (u >= 0) & (v >= 0) & (u < self.size[1]) & (v < self.size[0])
        return np.where(ok, v, -1).astype(int), np.where(ok, u, -1).astype(int), q[:, 2]


def camera_of(scene) -> Camera:
    k, tf = scene.intrinsics, scene.base_from_optical
    return Camera(np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float), (k.fx, k.fy, k.cx, k.cy), np.shape(scene.depth_m))


def drawn(cam: Camera, rays, boxes, pose):
    """(depth, kind) along every ray: -1 the level ground, else the first box met, of a thing whose middle stands at ``pose``."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    o = np.array([c * (cam.at[0] - x) + s * (cam.at[1] - y), -s * (cam.at[0] - x) + c * (cam.at[1] - y), cam.at[2]])
    d = np.column_stack((c * rays[:, 0] + s * rays[:, 1], -s * rays[:, 0] + c * rays[:, 1], rays[:, 2]))
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t = np.minimum(np.where(rays[:, 2] < 0, -cam.at[2] * inv[:, 2], FAR_M), FAR_M)
        kind = np.full(len(t), -1)
        for i, (lo, hi) in enumerate(boxes):
            a, b = (lo - o) * inv, (hi - o) * inv
            enter, leave = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
            hit = (enter <= leave) & (enter > 0) & (enter < t)
            t, kind = np.where(hit, enter, t), np.where(hit, i, kind)
    return t, kind


def shadowed(cam: Camera, points, boxes, pose):
    """Which of the points the second camera does not see for the thing at ``pose``: no depth is measured there."""
    other = dataclasses.replace(cam, at=cam.at + cam.rot @ (SECOND_M, 0.0, 0.0))
    t, kind = drawn(other, points - other.at, boxes, pose)
    return (kind >= 0) & (t < 0.985)


def boxes_of(spec) -> list:
    from forklift_core.perception.bundled_pallet import bundled_boxes

    return [(np.asarray(b.centre_m, float) - np.asarray(b.size_m, float) / 2, np.asarray(b.centre_m, float) + np.asarray(b.size_m, float) / 2)
            for b in bundled_boxes(spec)]


def _to(pose, p):
    """base_link points in the frame of ``pose``."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x, y = p[:, 0] - pose[0], p[:, 1] - pose[1]
    return np.column_stack((c * x + s * y, -s * x + c * y, p[:, 2]))


def _from(pose, p):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1], p[:, 2]))


def _nearest(good, shape):
    """For every pixel the flat index of the nearest ``good`` one, a step along the row for a quarter of one across."""
    if not good.any():
        return None
    r, c = distance_transform_edt(~good.reshape(shape), sampling=(4.0, 1.0), return_distances=False, return_indices=True)
    return (r * shape[1] + c).ravel()


def moved_look(depths, cam: Camera, spec, old, new):
    """(the frames with the pallet's middle at ``new`` and not at ``old``, what is made of them). ``depths``: (n, rows, columns)
    metres, NaN where nothing was measured; poses in base_link over the look's own ground."""
    n, shape, boxes, rays = len(depths), cam.size, boxes_of(spec), cam.rays()
    z = np.asarray(depths, float).reshape(n, -1)
    half = np.array([spec.deck_depth_m / 2 + ROUND_M, spec.deck_width_m / 2 + ROUND_M])
    was, was_kind = drawn(cam, rays, boxes, old)
    now, now_kind = drawn(cam, rays, boxes, new)

    def with_it(depth, kind, pose):
        q = _to(pose, cam.at + rays * depth[:, None])
        return (kind >= 0) | ((np.abs(q[:, :2]) < half).all(axis=1) & (depth < FAR_M)), q

    old_patch, _ = with_it(was, was_kind, old)
    new_patch, q = with_it(now, now_kind, new)
    r, c, far = cam.pixel(_from(old, q))
    src = np.where(r >= 0, r * shape[1] + c, 0)
    seen = new_patch & (r >= 0) & (np.abs(was[src] - far) < SEEN_M) & ((was_kind[src] >= 0) == (now_kind >= 0)) & old_patch[src]
    err = z - was
    own = ~(err < -OWN_M)  # nothing measured is a measurement of the pallet too
    out = np.empty_like(z)
    before = np.zeros(z.shape[1], bool)
    # the ground about the pallet: its shadow is that of the new pose, and what lay in the old one's was not measured
    was_dark, now_dark = (shadowed(cam, cam.at + rays * d[:, None], boxes, at) & (k < 0) for d, k, at in ((was, was_kind, old), (now, now_kind, new)))
    seen &= (now_kind >= 0) | ~was_dark[src]
    full = np.isfinite(z).mean(axis=0) > 0.9
    ground = binary_erosion((~old_patch & ~was_dark).reshape(shape), iterations=CLEAR_PX).ravel() & full
    ground[ground] = np.abs(np.nanmedian(err[:, ground], axis=0)) < 0.05 * np.maximum(was[ground], 0.5)
    fill = np.zeros(z.shape[1], int)
    # the unseen: the nearest pixel of its kind, at the old place for the pallet's, in the picture for the ground's
    solid, now_solid = (was_kind >= 0), (now_kind >= 0)
    grown = binary_dilation(solid.reshape(shape), iterations=HALO_PX).ravel()
    left = ~new_patch & (old_patch | was_dark | grown)
    for good, which, at_old in ((was_kind == 0, now_kind == 0, True), (was_kind > 0, now_kind > 0, True),
                                (ground, (new_patch & (now_kind < 0)) | left, False)):
        near = _nearest(good, shape)
        if near is not None:
            fill[which] = near[np.where(r >= 0, src, np.arange(len(src)))[which] if at_old else which]
    take = np.where(seen, src, fill)
    # the outline measured past the drawn one goes along: each pixel of it by the nearest of the pallet's own
    halo = np.flatnonzero(binary_dilation(now_solid.reshape(shape), iterations=HALO_PX).ravel() & ~now_solid)
    by = _nearest(now_solid, shape)
    rim = by[halo] if by is not None else halo[:0]
    halo = halo[:len(rim)]
    row, col = (src[rim] // shape[1] + halo // shape[1] - rim // shape[1], src[rim] % shape[1] + halo % shape[1] - rim % shape[1])
    ok = (row >= 0) & (col >= 0) & (row < shape[0]) & (col < shape[1]) & seen[rim]
    halo, rim, there = halo[ok], rim[ok], (row * shape[1] + col)[ok]
    ok = ~solid[there]
    halo, rim, there = halo[ok], rim[ok], there[ok]
    for i in range(n):
        e = np.where(own[i], err[i], 0.0)
        out[i] = np.where(new_patch | left, now + e[take], z[i])
        out[i][now_dark] = np.nan
        past = z[i][there] - was[src[rim]]
        on = np.abs(past) < FRONT_M
        out[i][halo[on]] = now[rim[on]] + past[on]
        # a thing of the look that stands before the new place: the truck's own blades
        thing = ~old_patch & ~grown & np.isfinite(z[i]) & (z[i] < np.minimum(now, was) - FRONT_M)
        before |= thing & new_patch
        out[i] = np.where(thing, z[i], out[i])
    face = now_kind >= 0
    total = max(1, int(face.sum()))
    edge = np.zeros(shape, bool)
    edge[[0, -1], :] = edge[:, [0, -1]] = True
    says = {"pixels": int(face.sum()), "made": round(float((face & ~seen).sum()) / total, 3),
            "made_front": round(float(((now_kind > 0) & ~seen).sum()) / max(1, int((now_kind > 0).sum())), 3),
            "ground_made": int(left.sum()), "behind_things": round(float((before & face).sum()) / total, 3),
            "cut_off": bool((edge.ravel() & face).any()),
            "no_depth": round(float(np.isnan(out[:, face]).mean()), 3)}
    return out.reshape(n, *shape), says


# --- what stands before it, and what is not measured -------------------------------------------------------------------
def _box(x, y, size, z0=0.0):
    """(low, high) of a box: its near face ``x`` ahead of the pallet's face (- before it), its middle ``y`` aside of the pallet's."""
    a, b, h = size
    return np.array([x, y - b / 2, z0]), np.array([x + a, y + b / 2, z0 + h])


FOOT, SHIN = (0.10, 0.27, 0.09), (0.11, 0.11, 0.60)  # a shoe from the side, and the leg over it
OPENING = 0.095  # the middle of an opening from the pallet's middle
# name: (does it stand in the way of a blade, its boxes)
THINGS = {
    "foot at an opening": (True, [_box(-0.20, OPENING, FOOT), _box(-0.20, OPENING + 0.08, SHIN)]),
    "foot at the middle leg": (True, [_box(-0.20, 0.0, FOOT), _box(-0.20, 0.08, SHIN)]),
    "foot 4 cm beside": (False, [_box(-0.05, 0.403, FOOT), _box(-0.05, 0.403, SHIN)]),
    "foot 8 cm beside": (False, [_box(-0.05, 0.443, FOOT), _box(-0.05, 0.443, SHIN)]),
    "box at an opening": (True, [_box(-0.16, -OPENING, (0.15, 0.15, 0.15))]),
    "large box at half": (True, [_box(-0.30, -0.15, (0.25, 0.30, 0.25))]),
    "small box in an opening": (True, [_box(0.02, OPENING, (0.06, 0.06, 0.06))]),
    "box on the deck": (False, [_box(0.08, 0.05, (0.15, 0.20, 0.12), 0.085)]),
}


def with_thing(depths, cam: Camera, spec, at, name: str):
    """The frames with a thing in them, by its drawn shape and the pallet's own error."""
    boxes = [(lo - (spec.deck_depth_m / 2, 0, 0), hi - (spec.deck_depth_m / 2, 0, 0)) for lo, hi in THINGS[name][1]]
    rays, z = cam.rays(), np.asarray(depths, float).reshape(len(depths), -1).copy()
    t, kind = drawn(cam, rays, boxes, at)
    own, on = drawn(cam, rays, boxes_of(spec), at)
    before = (kind >= 0) & (t < own)
    near = _nearest(on >= 0, cam.size)
    dark = shadowed(cam, cam.at + rays * own[:, None], boxes, at) & ~before
    for f in z:
        e = f - own
        f[before] = t[before] + np.where(np.abs(e) < OWN_M, e, 0.0)[near[before]]
        f[dark] = np.nan
    return z.reshape(len(depths), *cam.size), round(float((before & (on >= 0)).sum()) / max(1, int((on >= 0).sum())), 3)


def with_holes(depths, cam: Camera, spec, at, times: int):
    """The frames with the holes their own upper half has -- the wall's, no look has any on the pallet -- laid over the pallet,
    ``times`` over, each time a little aside."""
    z = np.asarray(depths, float).copy()
    rays, half = cam.rays(), cam.size[0] // 2
    on = (drawn(cam, rays, boxes_of(spec), at)[1] >= 0).reshape(cam.size)
    rows, cols = np.nonzero(on)
    holes = np.isnan(z[:, :half, 40:-40])  # its margin is dark in every look
    dense = np.argwhere(holes.mean(axis=0) > 0.5)
    v, u = np.median(dense, axis=0).astype(int) if len(dense) else (half // 2, cam.size[1] // 2)
    for i in range(times):
        dv, du = int(np.median(rows)) - v + (0, 14, -14, 7, -7, 21)[i], int(np.median(cols)) - u + (0, 70, -70, 140, -140, 35)[i]
        a, b = np.nonzero(holes.any(axis=0))
        ok = (a + dv >= 0) & (a + dv < cam.size[0]) & (b + du >= 0) & (b + du < cam.size[1])
        a, b = a[ok], b[ok]
        z[:, a + dv, b + du] = np.where(holes[:, a, b], np.nan, z[:, a + dv, b + du])
    return z, round(float(np.isnan(z[:, on]).mean()), 3)


# --- a look -----------------------------------------------------------------------------------------------------------
def middle(face, spec):
    x, y, w = face
    return x + math.cos(w) * spec.deck_depth_m / 2, y + math.sin(w) * spec.deck_depth_m / 2, w


def face_of(mid, spec):
    x, y, w = mid
    return x - math.cos(w) * spec.deck_depth_m / 2, y - math.sin(w) * spec.deck_depth_m / 2, w


def metres(frames) -> np.ndarray:
    z = np.stack([np.asarray(f["z16"]) for f in frames])
    return np.where(z > 0, z * float(frames[0]["depth_scale"]), np.nan)


def pallet_in(frames, mount, spec, look_at):
    """(the camera over the look's own ground, the pallet's middle there, all the look's frames taken as one)."""
    from forklift_core.live.real_recognition_feed import scene_from_frame
    from forklift_core.perception import floor_refit, whole_pallet

    scene = whole_pallet.one_scene([scene_from_frame(f, mount)[0] for f in frames])
    scene, floor = floor_refit.refit(scene)
    got = whole_pallet.locate(scene, spec, look_at)
    if not got or not floor.found:
        return None
    return camera_of(scene), middle(got[0][0], spec)


def framed(frames, depths):
    """The look's frames with these depths in them."""
    scale = float(frames[0]["depth_scale"])
    return tuple({**f, "z16": np.where(np.isfinite(d) & (d > 0), np.clip(np.rint(np.nan_to_num(d) / scale), 1, 65535), 0).astype(np.uint16)}
                 for f, d in zip(frames, depths, strict=True))


def surfaces(depths, cam: Camera, spec, at) -> dict:
    """By surface of the pallet at ``at``: the share with no depth, the error's median, its spread over the surface and from
    frame to frame (mm)."""
    rays = cam.rays()
    t, kind = drawn(cam, rays, boxes_of(spec), at)
    q, z = _to(at, cam.at + rays * t[:, None]), np.asarray(depths, float).reshape(len(depths), -1)
    front = np.isclose(q[:, 0], -spec.deck_depth_m / 2, atol=0.002)
    about = (kind < 0) & (np.abs(q[:, 0]) < spec.deck_depth_m / 2 + ROUND_M) & (np.abs(q[:, 1]) < spec.deck_width_m / 2 + ROUND_M)
    out = {}
    for name, on in (("top", (kind == 0) & ~front), ("edge", (kind == 0) & front), ("legs", kind > 0), ("ground", about)):
        e = 1000 * (z[:, on] - t[on])
        e = np.where(np.abs(e) < 1000 * OWN_M, e, np.nan)
        mid = np.nanmedian(e, axis=1)
        some = np.isfinite(e).sum(axis=0) >= len(e) / 2
        out[name] = {"pixels": int(on.sum()), "none": round(float(np.isnan(e).mean()), 3), "median": round(float(np.median(mid)), 1),
                     "over": round(float(np.nanmedian(np.nanpercentile(np.abs(e - mid[:, None]), 68, axis=1))), 1),
                     "in_time": round(float(np.median(np.nanstd(e[:, some], axis=0))), 1) if some.any() else None}
    return out


def groups_of(frames, mount, spec, params, near) -> list:
    """The place each group of a look's frames gives: ahead mm, aside mm, turn deg, off ``near``."""
    from forklift_core.live import real_recognition_feed as rf

    reads = rf.make_read(mount)(frames, spec, "C", dataclasses.replace(params, look_at=(*near, 0.3, 20.0)), False)
    seen = []
    for rd in reads:
        for e in rd.entries[:1]:
            v = [round(float(q), 2) for q in (1000 * (e.x - near[0]), 1000 * (e.y - near[1]), math.degrees(e.yaw - near[2]))]
            if v not in seen:
                seen.append(v)
    return seen


def like(out: Path, looks, stacks: Path, keys, device: Path) -> None:
    """Real looks at a turned pallet beside looks made in their pose from others."""
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from tools.gate_replay import mount_of
    from tools.recorded_reads import rules

    params, dev, rows = rules()[0], json.loads(device.read_text()), []
    i = dev["intrinsics"] | {"coeffs": [0.0] * 5}
    srcs = [rec.load(p) for p in looks]
    spec, mount = srcs[0]["frozen"].spec, mount_of(srcs[0]["mount"])
    for key in keys:
        frames = [{"z16": z, "depth_scale": dev["depth_scale_m"], "intrinsics": i, "lift_m": 0.0} for z in np.load(stacks)[key]]
        cam, at = pallet_in(frames, mount, spec, (1.5, 0.0, 0.0, 0.7, 30.0))
        rows.append({"look": key, "real": True, "at": at, "surfaces": surfaces(metres(frames), cam, spec, at),
                     "groups": groups_of(frames, mount, spec, params, face_of(at, spec))})
        for p, q in zip(looks, srcs, strict=True):
            fz, mt = q["frozen"], mount_of(q["mount"])
            base = rw.base_pose(fz.odom_rear, fz.rear_offset_m)
            mine, old = pallet_in(fz.frames, mt, spec, (*rw.compose(rw.inverse(base), tuple(fz.handoff.b_face_odom)), 0.3, 20.0))
            new = (at[0] - cam.at[0] + mine.at[0], at[1] - cam.at[1] + mine.at[1], at[2])
            z, says = moved_look(metres(fz.frames), mine, spec, old, new)
            made = framed(fz.frames, z)
            rows.append({"look": key, "real": False, "from": Path(p).parents[1].name + "/" + Path(p).stem, "at": new, "was": old, **says,
                         "source": surfaces(metres(fz.frames), mine, spec, old), "surfaces": surfaces(metres(made), mine, spec, new),
                         "groups": groups_of(made, mt, spec, params, face_of(new, spec))})
    out.write_text(json.dumps(rows, indent=1, default=float))
    for r in rows:
        print(f"{r['look']} {'REAL' if r['real'] else r['from']} made {r.get('made', 0):.0%}: " + "; ".join(
            f"{k} none {v['none']:.2f} median {v['median']} over {v['over']} in time {v['in_time']}" for k, v in r["surfaces"].items()))
        print("    groups", r["groups"])


def answered(res, truth_odom) -> dict:
    """What a look came to: ``read`` (gone in on it), ``again`` (looked at from nearer for the place), ``blocked`` (the openings),
    ``person`` or ``none``, and how far off its place lies."""
    out = {"status": res.status}
    if not res.candidates:
        return out | {"came": "none" if res.relook else "person"}
    c = res.candidates[0]
    x, y, w = c.face_odom
    cs, sn = math.cos(truth_odom[2]), math.sin(truth_odom[2])
    dx, dy = x - truth_odom[0], y - truth_odom[1]
    out |= {"came": {None: "read", "place": "again"}.get(res.look_for, "blocked"), "votes": c.votes, "flags": list(c.flags), "blocked_in": c.blocked,
            "off": [1000 * (cs * dx + sn * dy), 1000 * (-sn * dx + cs * dy), math.degrees(math.remainder(w - truth_odom[2], math.tau))]}
    return out


def one(job) -> list:
    from forklift_core.live import real_recognition_feed as rf
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from tools.gate_replay import mount_of
    from tools.recorded_reads import rules

    path, poses, as_in, device, things = job
    p, _, key = path.partition(":")
    p = Path(p)
    q, (params, decision) = rec.load(as_in if key else path), rules()
    fz, mount = dataclasses.replace(q["frozen"], params=params, decision=decision), mount_of(q["mount"])
    base = rw.base_pose(fz.odom_rear, fz.rear_offset_m)
    if key:  # a depth stack: what a look of the run ``as_in`` would have been
        dev = json.loads(Path(device).read_text())
        i = dev["intrinsics"] | {"coeffs": [0.0] * 5}
        stack = np.load(p)[key]
        fz = dataclasses.replace(fz, decision=decision | {"n_c_frames": len(stack)}, frames=tuple(
            {**fz.frames[0], "z16": z, "depth_scale": dev["depth_scale_m"], "intrinsics": i, "lift_m": 0.0} for z in stack))
    head = {"run": p.stem if key else p.parents[1].name, "look": key or int(p.stem.split("_")[1])}
    got = pallet_in(fz.frames, mount, fz.spec, (1.6, 0.0, 0.0, 0.7, 30.0) if key else
                    (*rw.compose(rw.inverse(base), tuple(fz.handoff.b_face_odom)), 0.3, 20.0))
    if got is None:
        return [head | {"came": "not found"}]
    cam, old = got
    if key:
        fz = dataclasses.replace(fz, handoff=dataclasses.replace(fz.handoff, b_face_odom=rw.compose(base, face_of(old, fz.spec))))
    h, fz = fz.handoff, dataclasses.replace(fz, relook_window=rw.MAP_WINDOW)
    depths, rows = metres(fz.frames), []
    lens = (old[0] - cam.at[0]) * math.cos(old[2]) + (old[1] - cam.at[1]) * math.sin(old[2]) - fz.spec.deck_depth_m / 2
    for turn, aside in poses:
        new = (old[0], old[1] + aside, math.radians(turn))
        z, says = moved_look(depths, cam, fz.spec, old, new)
        truth = rw.compose(base, face_of(new, fz.spec))
        more = [("", z)]
        if things:
            more = [(name, with_thing(z, cam, fz.spec, new, name)) for name in THINGS] + [
                (f"holes x{k}", with_holes(z, cam, fz.spec, new, k)) for k in (1, 3, 6)]
        go = rw.compose(rw.compose(base, new), rw.inverse(rw.compose(base, old)))
        for told, b in (("right", rw.compose(go, tuple(h.b_face_odom))), ("old", tuple(h.b_face_odom))):
            if told == "old" and (things or turn == 0 and aside == 0):
                continue
            for name, w in more:
                w, hid = w if name else (w, 0.0)
                asked = dataclasses.replace(fz, frames=framed(fz.frames, w), handoff=dataclasses.replace(h, b_face_odom=b))
                rows.append(head | {"lens": lens, "was": [old[1], math.degrees(old[2])], "turn": turn, "aside": aside, "map": told, **says,
                                    "thing": name, "hidden": hid} | answered(rw.compute(asked, read=rf.make_read(mount)), truth))
    return rows


def run(out: Path, looks, turns, asides, jobs: int, as_in=None, device=None, things=False) -> None:
    todo = [(str(p), [(t, a / 100.0) for a in asides], as_in, device, things) for p in looks for t in turns]
    with ProcessPoolExecutor(jobs) as pool, open(out, "w") as f:
        for rows in pool.map(one, todo):
            for row in rows:
                f.write(json.dumps(row, default=float) + "\n")
            f.flush()


# --- the tables -------------------------------------------------------------------------------------------------------
CAME = ("read", "again", "blocked", "none", "person")


def wrong(r) -> bool:
    return "off" in r and (math.hypot(*r["off"][:2]) > 1000 * WRONG_M or abs(r["off"][2]) > WRONG_DEG)


def off(r) -> bool:
    return "off" in r and (abs(r["off"][1]) > 1000 * OFF_M or abs(r["off"][2]) > OFF_DEG)


def cell(rows) -> str:
    n = Counter(r["came"] for r in rows)
    bad = Counter(r["came"] for r in rows if wrong(r))
    return " / ".join(str(n[k]) for k in CAME) + (f" ({'+'.join(f'{v} {k}' for k, v in bad.items())} WRONG)" if bad else "")


def table(paths, most_made: float) -> None:
    rows = [json.loads(x) for p in paths for x in Path(p).read_text().splitlines()]
    kept = [r for r in rows if r.get("made", 1.0) <= most_made and r["came"] != "not found"]
    print(f"{len(rows)} looks, {len(kept)} with at most {most_made:.0%} of the pallet drawn. A cell: {' / '.join(CAME)}\n")
    clear, things = [r for r in kept if not r.get("thing")], [r for r in kept if r.get("thing")]
    for told in ("right", "old"):
        for near, less in ((0.0, 0.8), (0.8, 1.08), (1.08, 1.4), (1.4, 2.0)):
            some = [r for r in clear if r["map"] == told and near <= r["lens"] < less]
            if not some:
                continue
            asides, turns = sorted({abs(r["aside"]) for r in some}), sorted({abs(r["turn"]) for r in some})
            print(f"map {told}, lens {near}-{less} m\n\n| turn | " + " | ".join(f"{100 * a:.0f} cm aside" for a in asides) + " |\n|" + "---|" * (1 + len(asides)))
            for t in turns:
                print(f"| {t:.0f} | " + " | ".join(cell([r for r in some if abs(r["turn"]) == t and abs(r["aside"]) == a]) for a in asides) + " |")
            print()
    for near, less in ((0.0, 0.8), (0.8, 1.4), (1.4, 2.0)):
        some = [r for r in things if near <= r["lens"] < less]
        if some:
            print(f"with a thing, lens {near}-{less} m\n\n| thing | hides | {' / '.join(CAME)} |\n|---|---|---|")
            for name in dict.fromkeys(r["thing"] for r in some):
                on = [r for r in some if r["thing"] == name]
                print(f"| {name} | {np.mean([r['hidden'] for r in on]):.0%} | {cell(on)} |")
            print()
    v = [r for r in kept if r["came"] == "read"]
    if v:
        o = np.abs([r["off"] for r in v])
        print(f"read ({len(v)}): off by (median, 95 %, most) ahead {_three(o[:, 0])} mm, aside {_three(o[:, 1])} mm, turn {_three(o[:, 2])} deg; "
              f"past {1000 * OFF_M:.0f} mm aside or {OFF_DEG:.0f} deg: {sum(map(off, v))}, wrong: {sum(map(wrong, v))}")


def _three(v) -> str:
    return f"{np.median(v):.1f} {np.percentile(v, 95):.1f} {v.max():.1f}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    a = sub.add_parser("run")
    a.add_argument("out", type=Path)
    a.add_argument("looks", nargs="+", help="obs_*_C.pkl, or STACKS.npz:KEY with --as and --device")
    a.add_argument("--as", dest="as_in", help="an obs file for the mount, the pallet and the run of the depth stacks")
    a.add_argument("--device", help="the stacks' device.json")
    a.add_argument("--turn", type=float, nargs="+", default=[0.0])
    a.add_argument("--aside", type=float, nargs="+", default=[0.0], help="cm, + left")
    a.add_argument("--things", action="store_true", help="each pose with a foot or a box before the pallet, and with holes in the depth")
    a.add_argument("--jobs", type=int, default=1)
    b = sub.add_parser("table")
    b.add_argument("out", nargs="+", type=Path)
    b.add_argument("--most-made", type=float, default=0.35)
    c = sub.add_parser("like")
    c.add_argument("out", type=Path)
    c.add_argument("looks", nargs="+", type=Path)
    c.add_argument("--stacks", type=Path, required=True)
    c.add_argument("--key", nargs="+", required=True)
    c.add_argument("--device", type=Path, required=True)
    o = ap.parse_args(argv)
    if o.do == "like":
        like(o.out, o.looks, o.stacks, o.key, o.device)
    elif o.do == "run":
        run(o.out, o.looks, o.turn, o.aside, o.jobs, o.as_in, o.device, o.things)
    else:
        table(o.out, o.most_made)
    return 0


if __name__ == "__main__":
    sys.exit(main())
