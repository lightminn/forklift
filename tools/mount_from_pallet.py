#!/usr/bin/env python3
"""The camera mount's angle and place on the floor plane, from captures of the bundled pallet before the forks
(docs/plans/2026-12-17-mount-from-pallet.md).

``real_calibrate.py camera-mount`` reads the mount's height, pitch and roll off the floor; its x, y and yaw are typed
from a tape. Here those three are fitted: every capture's pallet front, read by the operating recognition through the
mount the capture was taken with, is moved by one rigid motion of the floor plane onto where the gaps taped between the
forks and the pallet say it is (``setup.truth``, made of the four numbers by the capture tool).

  python tools/mount_from_pallet.py DATA [--width 640] [--frames 15] [--jobs 4] [--json OUT]

``DATA`` holds the capture folders of ``tools/capture_d435i_noise.py`` (``setup.mount`` and ``setup.truth`` in each).
Printed: each capture before and after the fit, the fitted correction, the ``camera-mount`` command that writes it, and
the verdict. The verdict is on what is left across the insertion, at the pocket's mouth and at the lift depth, whichever
is more: each capture read as the operating C reads it (its own choice of face and its own refusals) through the
fit of the others. At most 10 mm is the goal, at most 20 mm the limit. Exit 0 within the limit, 1 over it, 2 when there
is not enough to judge -- one of the poses missing or not decided. A pass means C may be tried: the gaps taped on the
first approach are the check of it. Nothing is written but ``--json``.

  python tools/mount_from_pallet.py DATA --check config/real/depth.yaml

judges the same captures through the mount that file holds, with no fit: ``camera-mount`` run again reads height, pitch
and roll off the floor anew, so what it stored is judged and not what was asked of it.

  python tools/mount_from_pallet.py DATA --widths     the pose taken at two widths, read at both: how far apart
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [p for p in (str(ROOT), str(ROOT / "src")) if p not in sys.path]

GOAL_M, LIMIT_M = 0.010, 0.020   # what is left across the insertion (lead 2026-12-17)
NEAR_M = 1.1                     # the last look's distances: read as the operating C's near look
INSERT_M = 0.177                 # the bundled pallet's lift depth behind its face (DEPTH_M x 0.6)
DEPTH_M = 0.295
WINDOW_M, WINDOW_DEG = 0.15, 15.0  # a read this near the taped face is the pallet
SIGMA = (0.003, 0.0035, math.radians(0.65))  # what the ruler and a read are worth: along, across, turned
MIN_READS = 3
CELLS = ROOT / "config/real/mount_fit_cells.yaml"


def _wrap(a: float) -> float:
    return math.remainder(a, math.tau)


def moved(move, face) -> tuple:
    """``face`` (x, y, yaw) under the floor-plane motion ``move`` (dx, dy, dyaw): turned about base_link, then shifted."""
    dx, dy, w = move
    c, s = math.cos(w), math.sin(w)
    return c * face[0] - s * face[1] + dx, s * face[0] + c * face[1] + dy, _wrap(face[2] + w)


def left(face, truth) -> tuple:
    """(along, across, turned) of ``face`` off ``truth``, in the pallet's own frame."""
    ex, ey = face[0] - truth[0], face[1] - truth[1]
    c, s = math.cos(truth[2]), math.sin(truth[2])
    return c * ex + s * ey, -s * ex + c * ey, _wrap(face[2] - truth[2])


def across_m(face, truth) -> float:
    """How far aside forks driven along the read face's line are, at the face or at the lift depth, whichever is more."""
    ahead, lat, turned = left(face, truth)
    mouth = lat - ahead * math.tan(turned)  # where that line crosses the pallet's real face, not the read one (Codex)
    return max(mouth, mouth + INSERT_M * math.tan(turned), key=abs)


def needed() -> list[str]:
    """The poses a verdict stands on: the list's own."""
    import yaml

    return [c["label"] for c in yaml.safe_load(CELLS.read_text())]


def fit(faces, truths) -> tuple:
    """The motion (dx, dy, dyaw) that puts the read ``faces`` on ``truths``, least squares weighed by ``SIGMA``."""
    m = np.zeros(3)

    def res(m):
        return np.array([v / s for f, t in zip(faces, truths, strict=True) for v, s in zip(left(moved(m, f), t), SIGMA)])

    for _ in range(20):
        r, step = res(m), 1e-6
        jac = np.stack([(res(m + step * e) - r) / step for e in np.eye(3)], axis=1)
        d = np.linalg.lstsq(jac, -r, rcond=None)[0]
        m = m + d
        if np.abs(d).max() < 1e-10:
            break
    return float(m[0]), float(m[1]), _wrap(float(m[2]))


def face_of(reads, truth) -> tuple:
    """(the median face over the frames, frames that had one): of each frame the read nearest the taped face."""
    got = []
    for r in reads:
        near = []
        for e in r.entries:
            if e.evidence_only or not all(math.isfinite(v) for v in (e.x, e.y, e.yaw)):
                continue
            along, lat, turned = left((e.x, e.y, e.yaw), truth)
            if max(abs(along), abs(lat)) <= WINDOW_M and abs(turned) <= math.radians(WINDOW_DEG):
                near.append((math.hypot(along, lat), e))
        if near:
            e = min(near, key=lambda n: n[0])[1]
            got.append((e.x, e.y, truth[2] + _wrap(e.yaw - truth[2])))
    return (None if not got else tuple(float(v) for v in np.median(np.array(got), axis=0))), len(got)


def _spec():
    import yaml

    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

    got = build(yaml.safe_load(Path(DEFAULT_MEASUREMENTS).read_text()))
    return got[0] if isinstance(got, tuple) else got


def _unverified(read):
    """``read`` as C has it when B did not see through the openings: no face is confirmed (``judge_evidence``)."""
    return replace(read, entries=tuple(
        replace(e, identity="unconfirmed", reasons=(*e.reasons, "b_openings_unverified")) for e in read.entries))


def as_operating(row: dict, move, *, seen_through: bool = True) -> tuple:
    """(the face the operating C takes of this capture with its reads moved by ``move``, None) or (None, why): its vote
    over the frames about where the pallet stands, not the read nearest the tape (Codex B1). ``seen_through``: B had seen through the openings (C then votes on the
    confirmed faces alone)."""
    if "reads" not in row:
        return moved(move, row["face"]), None
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import bundled_recognition as br

    d = br.load_recognition_config(ROOT / "config/real/recognition_bundled.yaml")["decision"]
    x, y, w = row["truth"]
    rng = bd.Range(x + DEPTH_M / 2 * math.cos(w), y + DEPTH_M / 2 * math.sin(w), w, float(d["range_half_m"]),
                   float(d["range_half_deg"]))  # the registration range: another pallet-like face in it refuses
    reads = [bd.moved(r if seen_through else _unverified(r), move) for r in row["reads"]]
    got = bd.c_decide(reads, row["truth"],
                      (float(d["c_search_half_m"]), float(d["c_search_half_deg"])), d, rng=rng, deck_depth_m=DEPTH_M,
                      frames_wanted=len(row["reads"]))
    if got.status != "c_result":
        return None, got.status
    why = bd.range_check_c(got.face, rng, deck_depth_m=DEPTH_M)
    if why is not None:
        return None, why
    return (None, "opening_blocked") if bd.mostly_blocked(got.blockage) else (tuple(got.face), None)


def _read(task):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import bundled_recognition as br
    from tools import recognition_rejudge as rj

    folder, k, near, mount = task
    meta = rj.without_truth(json.loads((folder / "capture.json").read_text()))
    meta["setup"]["mount"] = mount
    row = (meta.get("frames") or [{"file": p.name} for p in sorted(folder.glob("z16_*.png"))])[k]
    from PIL import Image

    scene, why = rj.scene_input(meta, np.asarray(Image.open(folder / row["file"])))
    if scene is None:
        raise ValueError(f"{folder.name}: {why}")
    cfg = br.load_recognition_config(ROOT / "config/real/recognition_bundled.yaml")
    # the mount is what is judged here: read through it as it is
    return bd.read_frame(scene, _spec(), stage="C" if near else "B", params=replace(cfg["params"], floor_refit=False),
                         b_openings_through=True if near else None)


def captures(data: Path, width: int | None) -> list[dict]:
    out = []
    for path in sorted(Path(data).glob("*/capture.json")):
        meta = json.loads(path.read_text())
        setup = meta["setup"]
        w = int(meta["device"]["stream"]["width"])
        if (width is not None and w != width) or not setup.get("truth") or not setup.get("mount"):
            continue
        t = setup["truth"]
        frames = len(meta.get("frames") or list(path.parent.glob("z16_*.png")))
        out.append({"cell": setup["label"], "width": w, "folder": path.parent, "label": path.parent.name, "distance_m": float(setup["distance_m"]),
                    "truth": (float(t["x_m"]), float(t["y_m"]), math.radians(float(t["yaw_deg"]))),
                    "mount": setup["mount"], "n": frames,
                    "serial_sha256": meta["device"].get("serial_sha256")})
    return out


def judge(rows: list[dict], *, fitted: bool = True) -> dict:
    """``rows``: captures with ``face`` (None: not read). The fit, what is left of each, and the verdict.
    ``fitted`` False: through the mount as it is."""
    use = [r for r in rows if r["face"] is not None]
    out = {"used": len(use), "unread": [r["label"] for r in rows if r["face"] is None]}
    missing = [w for w in needed() if w not in {r.get("cell", r["label"]) for r in use}]
    if missing:
        return {**out, "missing": missing, "verdict": "not_judged"}
    still = (0.0, 0.0, 0.0)
    chosen = [as_operating(r, still) for r in use]  # the faces fitted are the operating C's own too (Codex P2-1)
    undecided = {r["label"]: why for r, (_, why) in zip(use, chosen, strict=True) if why is not None}
    if undecided:
        return {**out, "undecided": undecided, "verdict": "not_judged"}
    read, use = use, [{**r, "face": face} for r, (face, _) in zip(use, chosen, strict=True)]
    faces, truths = [r["face"] for r in use], [r["truth"] for r in use]
    move = fit(faces, truths) if fitted else still
    table = []
    for i, (r, raw) in enumerate(zip(use, read, strict=True)):
        rest = fit(faces[:i] + faces[i + 1:], truths[:i] + truths[i + 1:]) if fitted else still
        alone = None
        for through in (True, False):  # whichever B saw at this stand: the worse of the two is the pose's (Codex)
            face, why = as_operating(raw, rest, seen_through=through)
            if why is not None:
                undecided[r["label"]] = why
            elif alone is None or abs(across_m(face, r["truth"])) > abs(across_m(alone, r["truth"])):
                alone = face
        table.append({"label": r["label"], "distance_m": r["distance_m"], "before_m": across_m(r["face"], r["truth"]),
                      "after_m": across_m(moved(move, r["face"]), r["truth"]),
                      "alone_m": None if alone is None else across_m(alone, r["truth"]),
                      "turned_deg": math.degrees(left(moved(move, r["face"]), r["truth"])[2])})
    if undecided:  # the operating C would not register the pallet there
        return {**out, "move": move, "captures": table, "undecided": undecided, "verdict": "not_judged"}
    worst = max(abs(t["alone_m"]) for t in table)
    return {**out, "move": move, "captures": table, "worst_m": worst,
            "verdict": "goal" if worst <= GOAL_M else "limit" if worst <= LIMIT_M else "over"}


def mount_args(mount: dict, move, rear_axle_offset_m: float) -> tuple:
    """(X, Y, yaw deg) for ``camera-mount``: its X is taped from the rear axle, its yaw is the optical axis's heading."""
    x, y, _ = (float(v) for v in mount["xyz_m"])
    nx, ny, yaw = moved(move, (x, y, float(mount["rpy_rad"][2])))
    return nx + rear_axle_offset_m, ny, math.degrees(yaw)


def read_faces(rows: list[dict], frames: int, jobs: int) -> None:
    """Each row's ``face`` (None: not read) and ``read`` (frames that had one)."""
    tasks, owner = [], []
    for i, r in enumerate(rows):
        for k in np.unique(np.linspace(0, r["n"] - 1, min(frames, r["n"])).astype(int)):
            tasks.append((r["folder"], int(k), r["distance_m"] <= NEAR_M, r["mount"]))
            owner.append(i)
    if jobs > 1:
        with ProcessPoolExecutor(jobs) as ex:
            reads = list(ex.map(_read, tasks))
    else:
        reads = [_read(t) for t in tasks]
    for i, r in enumerate(rows):
        r["reads"] = [q for q, o in zip(reads, owner, strict=True) if o == i]
        face, n = face_of(r["reads"], r["truth"])
        r["face"], r["read"] = (face if n >= MIN_READS else None), n


def widths(data: Path, *, frames: int = 8, jobs: int = 4) -> list[str]:
    """The cells taken at more than one width: what each width reads, off the tape, through the same mount."""
    rows = captures(data, None)
    rows = [r for r in rows if len({q["width"] for q in rows if q["cell"] == r["cell"]}) > 1]
    read_faces(rows, frames, jobs)
    return [f"{r['cell']} 폭 {r['width']}: " + ("못 읽음" if r["face"] is None else "옆 {:+.1f} mm, 앞뒤 {:+.1f} mm".format(
        1e3 * across_m(r["face"], r["truth"]), 1e3 * left(r["face"], r["truth"])[0])) + f" ({r['read']} 장)" for r in rows]


def run(data: Path, *, width: int = 640, frames: int = 15, jobs: int = 4, mount: dict | None = None,
        serial: str | None = None) -> dict:
    rows = captures(data, width)
    if not rows:
        return {"used": 0, "unread": [], "verdict": "not_judged"}
    if any(r["mount"] != rows[0]["mount"] for r in rows):
        raise ValueError("the captures were taken with different mounts")
    if serial is not None and any(r["serial_sha256"] != hashlib.sha256(serial.encode()).hexdigest() for r in rows):
        raise ValueError("이 장착은 다른 카메라의 것입니다: 촬영한 카메라와 depth.yaml 의 카메라가 다릅니다")
    if mount is not None:
        for r in rows:
            r["mount"] = mount
    read_faces(rows, frames, jobs)
    return {**judge(rows, fitted=mount is None), "fitted": mount is None, "mount": rows[0]["mount"], "width": width,
            "reads": {r["label"]: [r["read"], r["face"]] for r in rows}}


def report(got: dict, rear_axle_offset_m: float) -> list[str]:
    if got["verdict"] == "not_judged":
        why = ("빠졌거나 못 읽은 자세: " + ", ".join(got["missing"]) if got.get("missing") else
               "카메라 등록이 팔레트를 고르지 못한 자세: " + ", ".join(f"{k} ({v})" for k, v in got["undecided"].items())
               if got.get("undecided") else f"팔레트를 읽은 촬영이 {got['used']} 개")
        return [f"판정 못 함: {why} (못 읽은 것: {', '.join(got['unread']) or '없음'})"]
    out = ["촬영                     맞추기 전  맞춘 뒤  그것만 빼고 맞췄을 때 (옆 mm, 앞면과 삽입 끝 중 큰 쪽)"]
    for t in got["captures"]:
        out.append(f"{t['label']:24s} {t['before_m'] * 1e3:8.1f} {t['after_m'] * 1e3:8.1f} {t['alone_m'] * 1e3:8.1f}")
    dx, dy, w = got["move"]
    x, y, yaw = mount_args(got["mount"], got["move"], rear_axle_offset_m)
    tilt = math.degrees(float(got["mount"]["rpy_rad"][1]))
    if got.get("fitted", True):
        out += [f"장착 보정: 앞 {dx * 1e3:+.1f} mm, 왼쪽 {dy * 1e3:+.1f} mm, 방향 {math.degrees(w):+.2f}°",
                f"넣을 값: camera-mount --xy {x:.4f} {y:.4f} --yaw-deg {yaw:.2f} --nominal-pitch-deg {tilt:.1f}"]
    if got["unread"]:
        out.append("팔레트를 못 읽은 촬영: " + ", ".join(got["unread"]))
    if got["verdict"] != "goal":
        far = max(got["captures"], key=lambda t: abs(t["alone_m"]))
        out.append(f"{far['label']} 이(가) 나머지와 가장 안 맞습니다: 자로 잰 네 값을 다시 보고, 세 장을 새로 찍어 보세요")
    text = {"goal": "합격 (목표 10 mm 안) — C 를 시도해도 됨, 첫 접근에서 틈으로 확인", "limit": "합격 (한계 20 mm 안, 목표 10 mm 는 넘음) — C 를 시도해도 됨, 첫 접근에서 틈으로 확인",
            "over": "불합격 (20 mm 를 넘음): 카메라로 찾는 등록은 쓰지 않는다"}[got["verdict"]]
    return [*out, f"남은 옆 오차 최대 {got['worst_m'] * 1e3:.1f} mm — {text}"]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("data", type=Path)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--frames", type=int, default=15, help="frames read of each capture, spread over it")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--json", type=Path)
    p.add_argument("--check", type=Path, metavar="DEPTH_YAML", help="judge through the mount this file holds, no fit")
    p.add_argument("--widths", action="store_true", help="compare the pose taken at two widths instead of fitting")
    a = p.parse_args(argv)
    if a.widths:
        print("\n".join(widths(a.data, frames=a.frames, jobs=a.jobs)) or "두 폭으로 찍은 자세가 없음")
        return 0
    from tools.real_calibrate import chassis_frame, default_paths

    mount = serial = None
    if a.check is not None:
        from tools.capture_d435i_noise import mount_from_depth

        xyz, rpy, _, serial = mount_from_depth(a.check)
        mount = {"xyz_m": list(xyz), "rpy_rad": list(rpy)}
    got = run(a.data, width=a.width, frames=a.frames, jobs=a.jobs, mount=mount, serial=serial)
    print("\n".join(report(got, abs(float(chassis_frame(default_paths())["rear_axle_offset_m"])))))
    if a.json is not None:
        a.json.write_text(json.dumps(got, indent=1, ensure_ascii=False) + "\n")
    return {"goal": 0, "limit": 0, "over": 1}.get(got["verdict"], 2)


if __name__ == "__main__":
    sys.exit(main())
