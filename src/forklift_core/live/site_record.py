"""The hand-written site files of a real survey (docs/plans/2026-12-03-real-survey-map.md 2.5).

Two files, because the registration finds its row by the record's sha256 and the layout changes after the survey:

- ``site_record.yaml`` (``site_record/1``; hashed by the registration, never edited after the survey): the start mark,
  three check marks, the survey zone -- an axis-aligned ``[x_min, x_max, y_min, y_max]``, the one value the console,
  the build and S10-A's ``bounds`` share (plan 2.3, 2.5) -- and the tape tolerance. Site frame: the start mark's rear-axle centre is the
  origin, the start heading +x, left +y; metres and degrees. A T mark's long line is the truck's side, its short line
  the rear wheels' contact centre (the rear axle's x).
- ``site_layout.yaml`` (``site_layout/1``; edited at will, read at operation): pallets, drop slots, the fixed objects
  inside the zone (boxes, posts: the build's evidence for a person-sized cluster that is not a person, plan 2.3), photos.

The loader checks the form only -- numbers, counts, names, inside the zone. Whether the marks were taped where the file
says is the survey build's site check, not this. Every refusal is ``SiteFileRefused`` with a short ``what``."""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

import yaml

RECORD_KIND = "site_record/1"
LAYOUT_KIND = "site_layout/1"
MARK_COUNT = 3  # the site check's marks (plan 2.6: start + three, leave-one-out over a rigid fit)
MARK_SPACING_M = 1.0  # marks and the start at least this far apart: a fit on two of them fixes the rotation
TAPE_TOLERANCE_MAX_CM = 5.0  # the tape's own error must sit well inside the site check's 0.10 m
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")
DATE = re.compile(r"\d{4}-\d{2}-\d{2}")
RECORD_KEYS = {"kind", "site", "date", "start_rear", "marks", "zone", "tape_tolerance_cm"}
LAYOUT_KEYS = {"kind", "site", "pallets", "drop_slots", "fixed_objects", "photos"}


class SiteFileRefused(ValueError):
    def __init__(self, what: str, detail: str = "") -> None:
        super().__init__(f"{what}: {detail}" if detail else what)
        self.what = what


@dataclass(frozen=True)
class Mark:
    id: str
    pose: tuple  # (x, y, yaw rad), the rear axle in the site frame


@dataclass(frozen=True)
class SiteRecord:
    site: str
    date: str
    start_rear: tuple
    marks: tuple
    zone: tuple  # (x_min, x_max, y_min, y_max), site metres
    tape_tolerance_m: float
    sha256: str


@dataclass(frozen=True)
class Pallet:
    id: str
    type: str
    pose: tuple
    depth_m: float
    width_m: float
    surface_m: float = 0.0  # 17-a: the support's top (m above the floor, 0 = on the floor), measured


@dataclass(frozen=True)
class DropSlot:
    id: str
    pose: tuple
    surface_m: float = 0.0  # 17-a: the support's top the pallet is put on (0 = the floor), measured


@dataclass(frozen=True)
class FixedObject:
    id: str
    xy: tuple
    size_m: float


@dataclass(frozen=True)
class SiteLayout:
    site: str
    pallets: tuple
    drop_slots: tuple
    fixed_objects: tuple
    photos: tuple


def sha256_of(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def fixed_objects_sha256(layout: SiteLayout) -> str:
    """The hash of the fixed objects the build judged ``person_suspected`` against (plan 2.6): their ids, positions and
    sizes as canonical JSON, ordered by id -- a layout edit that leaves them alone (pallets, drop slots, photos) keeps
    it; any change to them needs a new build."""
    items = sorted(({"id": o.id, "xy": [float(v) for v in o.xy], "size_m": float(o.size_m)}
                    for o in layout.fixed_objects), key=lambda d: d["id"])
    return hashlib.sha256(json.dumps(items, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def _num(v) -> float | None:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return None
    return float(v)


def _xy(v):
    if not isinstance(v, list) or len(v) != 2:
        return None
    xy = tuple(_num(c) for c in v)
    return None if None in xy else xy


def _pose(item: dict, what: str) -> tuple:
    xy, yaw = _xy(item.get("xy")), _num(item.get("yaw_deg"))
    if xy is None or yaw is None:
        raise SiteFileRefused(what, str(item.get("id")))
    return (*xy, math.radians(yaw))


def _name(v) -> bool:
    return isinstance(v, str) and NAME.fullmatch(v) is not None


def _mapping(path, keys: set, data: bytes | None = None) -> dict:
    try:
        body = yaml.safe_load((Path(path).read_bytes() if data is None else data).decode("utf-8"))
    except (UnicodeDecodeError, yaml.YAMLError) as err:
        raise SiteFileRefused("unreadable", f"{path}: {type(err).__name__}") from err
    if not isinstance(body, dict):
        raise SiteFileRefused("not_a_mapping", str(path))
    if set(body) - keys:
        raise SiteFileRefused("unknown_key", ", ".join(sorted(set(body) - keys)))
    if keys - set(body):
        raise SiteFileRefused("missing_key", ", ".join(sorted(keys - set(body))))
    return body


def inside(zone: tuple, xy) -> bool:
    """``xy`` inside the zone ``(x_min, x_max, y_min, y_max)`` or on its edge."""
    x, y = xy
    return zone[0] <= x <= zone[1] and zone[2] <= y <= zone[3]


def load_site_record(path, data: bytes | None = None) -> SiteRecord:
    """``data``: the file's bytes already read (a caller that hashed them parses the same bytes)."""
    b = _mapping(path, RECORD_KEYS, data)
    if b["kind"] != RECORD_KIND:
        raise SiteFileRefused("kind", repr(b["kind"]))
    if not _name(b["site"]):
        raise SiteFileRefused("site", repr(b["site"]))
    date = b["date"].isoformat() if hasattr(b["date"], "isoformat") else b["date"]  # YAML reads a bare date
    if not isinstance(date, str) or DATE.fullmatch(date) is None:
        raise SiteFileRefused("date", repr(b["date"]))
    start = b["start_rear"]
    if not isinstance(start, list) or len(start) != 3 or any(_num(v) != 0.0 for v in start):
        raise SiteFileRefused("start_rear", "the site frame's origin is the start mark: [0, 0, 0]")
    marks = b["marks"]
    if not isinstance(marks, list) or len(marks) != MARK_COUNT:
        raise SiteFileRefused("marks", f"{MARK_COUNT} marks")
    out, ids = [], set()
    for m in marks:
        if not isinstance(m, dict) or set(m) != {"id", "xy", "yaw_deg"} or not _name(m.get("id")):
            raise SiteFileRefused("mark", repr(m))
        if m["id"] in ids:
            raise SiteFileRefused("mark_id", m["id"])
        ids.add(m["id"])
        out.append(Mark(m["id"], _pose(m, "mark")))
    zone = b["zone"]
    zone = tuple(_num(v) for v in zone) if isinstance(zone, list) and len(zone) == 4 else None
    if zone is None or None in zone or not (zone[0] < zone[1] and zone[2] < zone[3]):
        raise SiteFileRefused("zone", "[x_min, x_max, y_min, y_max], each min below its max")
    tol = _num(b["tape_tolerance_cm"])
    if tol is None or not 0.0 < tol <= TAPE_TOLERANCE_MAX_CM:
        raise SiteFileRefused("tape_tolerance_cm", f"in (0, {TAPE_TOLERANCE_MAX_CM}]")
    points = [("start", (0.0, 0.0))] + [(m.id, m.pose[:2]) for m in out]
    for name, xy in points:
        if not inside(zone, xy):
            raise SiteFileRefused("outside_zone", name)
    for i, (a, pa) in enumerate(points):
        for c, pc in points[i + 1:]:
            if math.dist(pa, pc) < MARK_SPACING_M:
                raise SiteFileRefused("mark_spacing", f"{a}-{c} {math.dist(pa, pc):.2f} m")
    # the hash of the bytes parsed: a caller's ``data`` is not read again from a file that may have changed since
    # (Codex code re-review P2)
    digest = sha256_of(path) if data is None else hashlib.sha256(data).hexdigest()
    return SiteRecord(b["site"], date, (0.0, 0.0, 0.0), tuple(out), zone, tol / 100.0, digest)


def load_site_layout(path, data: bytes | None = None) -> SiteLayout:
    """``data``: the file's bytes already read (a caller that hashed them parses the same bytes, real survey plan
    2.7-2: the registration reads the layout once for the S10-A and the fixed objects)."""
    b = _mapping(path, LAYOUT_KEYS, data)
    if b["kind"] != LAYOUT_KIND:
        raise SiteFileRefused("kind", repr(b["kind"]))
    if not _name(b["site"]):
        raise SiteFileRefused("site", repr(b["site"]))
    for key in ("pallets", "drop_slots", "fixed_objects", "photos"):
        if not isinstance(b[key], list):
            raise SiteFileRefused(key, "a list (empty is fine)")
    ids: set = set()

    def new_id(item, what):
        if not isinstance(item, dict) or not _name(item.get("id")):
            raise SiteFileRefused(what, repr(item))
        if item["id"] in ids:
            raise SiteFileRefused("duplicate_id", item["id"])
        ids.add(item["id"])

    pallets = []
    for p in b["pallets"]:
        new_id(p, "pallet")
        if set(p) != {"id", "type", "xy", "yaw_deg", "depth_m", "width_m", "surface_m"} or not _name(p.get("type")):
            raise SiteFileRefused("pallet", p["id"])
        depth, width, surface = _num(p["depth_m"]), _num(p["width_m"]), _num(p["surface_m"])
        if depth is None or width is None or surface is None or depth <= 0 or width <= 0 or surface < 0:
            raise SiteFileRefused("pallet", p["id"])
        pallets.append(Pallet(p["id"], p["type"], _pose(p, "pallet"), depth, width, surface))
    slots = []
    for d in b["drop_slots"]:
        new_id(d, "drop_slot")
        surface = _num(d.get("surface_m"))
        if set(d) != {"id", "xy", "yaw_deg", "surface_m"} or surface is None or surface < 0:
            raise SiteFileRefused("drop_slot", d["id"])
        slots.append(DropSlot(d["id"], _pose(d, "drop_slot"), surface))
    fixed = []
    for f in b["fixed_objects"]:
        new_id(f, "fixed_object")
        xy, size = _xy(f.get("xy")), _num(f.get("size_m"))
        if set(f) != {"id", "xy", "size_m"} or xy is None or size is None or size <= 0:
            raise SiteFileRefused("fixed_object", f["id"])
        fixed.append(FixedObject(f["id"], xy, size))
    photos = []
    for ph in b["photos"]:
        rel = PurePosixPath(ph) if isinstance(ph, str) and ph else None
        if rel is None or rel.is_absolute() or ".." in rel.parts:
            raise SiteFileRefused("photo", repr(ph))
        photos.append(ph)
    return SiteLayout(b["site"], tuple(pallets), tuple(slots), tuple(fixed), tuple(photos))


def check_pair(record: SiteRecord, layout: SiteLayout) -> None:
    """The layout belongs to the record's site and puts every pallet, drop slot and fixed object inside its zone."""
    if layout.site != record.site:
        raise SiteFileRefused("site_mismatch", f"{layout.site} != {record.site}")
    for item in (*layout.pallets, *layout.drop_slots):
        if not inside(record.zone, item.pose[:2]):
            raise SiteFileRefused("outside_zone", item.id)
    for item in layout.fixed_objects:
        if not inside(record.zone, item.xy):
            raise SiteFileRefused("outside_zone", item.id)
