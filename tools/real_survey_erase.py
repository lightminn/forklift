"""The real survey build's mask (docs/plans/2026-12-03-real-survey-map.md 2.3-1..3, PR-C3c-2a): what the final mapping
does not let into its map, and the files it was chosen from.

A mask is a set of cells on the site lattice (phase 0: cell (i, j) centred on (i * res, j * res)), in entries chosen on
some map -- ``auto`` on the first map (0.25 s samples of every scan, person-sized components that were seen and then
seen through), ``manual`` on an earlier build b<j>'s final map (a hand rectangle in site metres). Each entry belongs to
a chain: the pass whose graph places a scan of the current pass on the map the entry was chosen on. A chain's cells are
dilated by one cell and must not touch the zone (``mask_inside_zone``). The masker sets a beam of the current pass to
NaN when its Karto end falls in its chain's dilated cells.

A chain puts the current pass's scan at stamp t on the site (Codex C3c-2 round 1 D3): with O_cur(t) the pose the
current pass sends (its start ``origin_cur``), the chain pass's odometry is O_chain(t) = (origin_chain ∘ origin_cur⁻¹)
∘ O_cur(t) (each record's frame is ``compose(origin, invert(raw0))``); the chain's last processed node of that record
at or before t (the first before it) has graph pose G and sent odometry O; the site pose is P ∘ G ∘ O⁻¹ ∘ O_chain(t),
P the chain map's transform to the site (the fit F for the first map, identity for a site-fitted final map).

Every file is read once and hashed where it is read: a pass's files against the hashes its build report took where
they were made (``pass_files``), a bundle's against its manifest and ``map_id``.
"""

from __future__ import annotations

import contextlib
import csv
import hashlib
import io
import json
import math
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import slam_survey_bundle as ssb
from forklift_core.live import survey_erase as se
from forklift_core.live.survey_site import compose, invert

MASK_KIND = "survey_mask/1"
MASK_EDIT_KIND = "survey_mask_edit/1"
REFUSAL_KIND = "survey_mask_refusal/1"
SELECT_KIND = "survey_supplement_select/1"  # the supplement selection (real_survey_build select, plan 2.9)
PASS_FILES = ("drive/sends.jsonl", "drive/drive.json", "readback/dump/nodes.csv")
SAMPLE_S = 0.25  # plan 2.3-1: the auto candidates' samples
_EPS = 1e-9
IDENTITY = (0.0, 0.0, 0.0)


class Refused(Exception):
    """An input the mask (or the drive with it) does not take: ``reason`` is the line's reason (exit 2)."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


def sha256_bytes(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def nodes_from_bytes(raw: bytes) -> dict:
    """``slam_survey_bundle.read_nodes`` on bytes already read and hashed."""
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    return {key: np.asarray([float(r[key]) for r in rows]) for key in
            ("unique_id", "state_id", "stamp_s", "x", "y", "yaw", "odom_x", "odom_y", "odom_yaw")}


def _read(path: Path, reason: str) -> bytes:
    try:
        return Path(path).read_bytes()
    except OSError as exc:
        raise Refused(reason, f"{path}: {type(exc).__name__}") from exc


@contextlib.contextmanager
def record_snapshot(raws: dict):
    """Codex C3c-2 code round 1 P2-2: the records' bytes already read and hashed, as files under their own names in a
    private temporary folder -- the replay (``SurveyInputs`` opens each record more than once) reads what was hashed,
    never the survey folder again. Yields the paths in ``raws``' order."""
    with tempfile.TemporaryDirectory(prefix="survey_records_") as d:
        paths = []
        for name, raw in raws.items():
            p = Path(d) / Path(name).name
            p.write_bytes(raw)
            paths.append(p)
        yield paths


# --- a pass and a bundle, read once -----------------------------------------------------------------------------------
@dataclass(frozen=True)
class PassData:
    folder: Path
    report: dict
    report_sha256: str
    drive: dict
    rows: list
    nodes: dict
    files: dict  # path from the pass folder -> sha256: the pass files and build_report.json


def read_pass(folder: Path, *, reason: str = "pass_files_changed") -> PassData:
    """A pass's build report and the files it bound (``pass_files``), each read once and hashed: a file other than
    the one the pass made, or a report without the binding, is ``reason``."""
    folder = Path(folder)
    raw = _read(folder / "build_report.json", reason)
    try:
        report = json.loads(raw)
        bound = report["pass_files"]
        if set(bound) != set(PASS_FILES):
            raise KeyError("pass_files")
    except (ValueError, KeyError, TypeError) as exc:
        raise Refused(reason, f"{folder}/build_report.json binds no pass files") from exc
    data = {}
    for rel in PASS_FILES:
        data[rel] = _read(folder / rel, reason)
        if sha256_bytes(data[rel]) != bound[rel]:
            raise Refused(reason, f"{folder / rel}")
    try:
        rows = [json.loads(x) for x in data["drive/sends.jsonl"].decode().splitlines()]
        drive = json.loads(data["drive/drive.json"])
        nodes = nodes_from_bytes(data["readback/dump/nodes.csv"])
    except (ValueError, KeyError, TypeError) as exc:
        raise Refused(reason, f"{folder}: unreadable pass files") from exc
    return PassData(folder, report, sha256_bytes(raw), drive, rows, nodes,
                    {**dict(bound), "build_report.json": sha256_bytes(raw)})


@dataclass(frozen=True)
class Bundle:
    map_id: str
    values: np.ndarray  # /map values [row = y, col = x]
    origin: tuple  # the /map origin (x, y, yaw) as grid.npz holds it
    resolution_m: float  # grid.npz's (float32 in /map)
    files: dict  # name -> sha256, manifest.json included

    def karto_grid(self, res: float) -> se.KartoGrid:
        """The map's Karto grid on the parameter's double resolution (Codex C3c-2 round 2 P2-2)."""
        if abs(self.resolution_m - res) > 1e-6:
            raise Refused("erase_inputs_mismatch", f"grid resolution {self.resolution_m} is not the parameter's {res}")
        if abs(float(self.origin[2])) > 1e-12:
            raise Refused("erase_inputs_mismatch", f"grid yaw {self.origin[2]}")
        h, w = self.values.shape
        return se.KartoGrid(offset=(float(self.origin[0]), float(self.origin[1])), resolution=float(res),
                            width=int(w), height=int(h))


def read_bundle(folder: Path, map_id: str | None, *, reason: str = "bundle_changed") -> Bundle:
    """A bundle's four files read once: the manifest's file hashes and ``map_id`` recomputed from the bytes read, and
    that ``map_id`` the one expected (``slam_map.load_bundle``'s check, on the bytes the grid is loaded from)."""
    folder = Path(folder)
    raws = {n: _read(folder / n, reason) for n in ("manifest.json", *ssb.BUNDLE_FILES)}
    hashes = {n: sha256_bytes(raws[n]) for n in ssb.BUNDLE_FILES}
    try:
        manifest = json.loads(raws["manifest.json"])
        ok = manifest.get("files") == hashes and manifest.get("map_id") == ssb.map_id(hashes) == map_id
    except (ValueError, AttributeError):
        ok = False
    if not ok or map_id is None:
        raise Refused(reason, f"{folder} is not the bundle {map_id}")
    with np.load(io.BytesIO(raws["grid.npz"])) as m:
        values = np.asarray(m["data"]).astype(np.int8)
        origin = tuple(float(v) for v in np.asarray(m["origin"], float).ravel()[:3])
        res = float(m["resolution_m"])
    return Bundle(map_id, values, origin, res, {**hashes, "manifest.json": sha256_bytes(raws["manifest.json"])})


# --- chains ------------------------------------------------------------------------------------------------------------
class Chain:
    """A pass's graph as a placement of another pass's scans (module docstring)."""

    def __init__(self, name: str, by_record: dict, origin, P) -> None:
        self.name, self._by_record = name, by_record
        self.origin, self.P = tuple(float(v) for v in origin), tuple(float(v) for v in P)

    @classmethod
    def of(cls, name: str, rows: list, nodes: dict, *, origin, P) -> "Chain":
        """The pass's processed rows matched to its graph's nodes by stamp (``nodes_check``'s rule)."""
        processed = [r for r in rows if r.get("status") == "processed"]
        table = np.asarray([float(r["stamp_s"]) for r in processed], float)
        stamps = np.asarray(nodes["stamp_s"], float)
        at = ssb.rows_at(stamps, table, ssb.STAMP_TOLERANCE_S) if len(table) else np.full(len(stamps), -1)
        per: dict = {}
        for i, j in enumerate(at):
            if j < 0:
                continue
            r = processed[j]
            g = (float(nodes["x"][i]), float(nodes["y"][i]), float(nodes["yaw"][i]))
            per.setdefault(int(r["record"]), []).append((float(r["stamp_s"]), g, tuple(float(v) for v in r["odom"])))
        by_record = {}
        for n, items in per.items():
            items.sort(key=lambda e: e[0])
            by_record[n] = (np.array([e[0] for e in items]), [e[1] for e in items], [e[2] for e in items])
        return cls(name, by_record, origin, P)

    def maps(self, record: int) -> bool:
        return record in self._by_record

    def map_base(self, record: int, stamp_s: float, base_cur, origin_cur) -> tuple:
        """The base pose in the chain's map frame of the current pass's scan at ``stamp_s``."""
        if record not in self._by_record:
            raise Refused("mask_source_mismatch", f"chain {self.name} mapped no node of record {record}")
        stamps, G, O = self._by_record[record]
        i = max(int(np.searchsorted(stamps, float(stamp_s) + ssb.STAMP_TOLERANCE_S, side="right")) - 1, 0)
        o_chain = compose(compose(self.origin, invert(tuple(origin_cur))), tuple(base_cur))
        return compose(G[i], compose(invert(O[i]), o_chain))

    def site_base(self, record: int, stamp_s: float, base_cur, origin_cur) -> tuple:
        return compose(self.P, self.map_base(record, stamp_s, base_cur, origin_cur))


# --- site cells ----------------------------------------------------------------------------------------------------------
def site_cell(x, y, res: float) -> tuple[np.ndarray, np.ndarray]:
    """The site lattice cell (i, j) of each point: the nearest multiple of ``res``."""
    return (np.floor(np.asarray(x, float) / res + 0.5).astype(np.int64),
            np.floor(np.asarray(y, float) / res + 0.5).astype(np.int64))


def cell_keys(cells) -> np.ndarray:
    c = np.asarray(cells, np.int64).reshape(-1, 2)
    return (c[:, 0] << 32) + (c[:, 1] & 0xFFFFFFFF)


def _unique(cells) -> np.ndarray:
    c = np.asarray(cells, np.int64).reshape(-1, 2)
    return np.unique(c, axis=0) if len(c) else c


def dilate_cells(cells) -> np.ndarray:
    """One cell of 8-neighbour dilation of global cells, sorted and unique."""
    c = np.asarray(cells, np.int64).reshape(-1, 2)
    steps = np.array([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)], np.int64)
    return _unique((c[:, None, :] + steps[None, :, :]).reshape(-1, 2))


def cells_touching_zone(cells, res: float, zone) -> np.ndarray:
    """Each cell whose square meets the closed zone (``survey_erase.touching_zone`` on global cells)."""
    c = np.asarray(cells, np.int64).reshape(-1, 2)
    x, y, h = c[:, 0] * res, c[:, 1] * res, res / 2
    return ((x + h >= zone[0] - _EPS) & (x - h <= zone[1] + _EPS)
            & (y + h >= zone[2] - _EPS) & (y - h <= zone[3] + _EPS))


def _lattice_cells(lat: se.Lattice, cells: np.ndarray) -> np.ndarray:
    """``(row, col)`` boolean cells of ``lat`` as global (i, j)."""
    rc = np.argwhere(cells)
    return np.stack([rc[:, 1] + lat.i0, rc[:, 0] + lat.j0], axis=1).astype(np.int64) if len(rc) \
        else np.zeros((0, 2), np.int64)


# --- the masker (C3c-2 D5) -----------------------------------------------------------------------------------------------
class Masker:
    """The beams of the current pass's scans that end in their chain's dilated cells. The Karto laser is the first
    scan's (``laser_model``: slam_toolbox makes it from the first LaserScan; Codex C3c-2 round 1 P2-3)."""

    def __init__(self, chains: dict, dilated: dict, res: float, *, laser, max_laser_range: float, origin_cur,
                 fallback: "Chain | None" = None) -> None:
        self.chains = {n: chains[n] for n in dilated}
        # a record a chain did not map (the supplement, on a chain of the main record alone) is placed through this
        # build's control pass (plan 2.9, Codex C3c rounds agreement 5): the same scans and selection, no mask
        self.fallback = fallback
        self.keys = {n: np.sort(cell_keys(dilated[n])) for n in dilated}
        self.res, self.mount = float(res), (float(laser[0]), float(laser[1]), float(laser[2]))
        self.max_laser_range, self.origin_cur = float(max_laser_range), tuple(float(v) for v in origin_cur)
        self.laser: se.KartoLaser | None = None
        self.fallback_info: dict | None = None  # load_masker: the control pass placing unmapped records

    def beams(self, scan, record: int) -> list:
        """Indices of ``scan``'s beams (a ``slam_link.Scan``) to send as NaN."""
        if self.laser is None:
            self.laser = se.laser_model(scan.range_min_m, scan.range_max_m, self.max_laser_range)
        laser = self.laser
        k = se.karto_scan(IDENTITY, scan.ranges_m, scan.angle_min_rad, scan.angle_increment_rad)
        r = k.ranges
        with np.errstate(invalid="ignore"):
            ok = np.isfinite(r) & (r > laser.range_min) & (r < laser.range_max) & (r < laser.threshold - se.KT_TOLERANCE)
        idx = np.flatnonzero(ok)
        out = np.zeros(len(r), bool)
        if not len(idx):
            return []
        for name, chain in self.chains.items():
            if not chain.maps(record) and self.fallback is not None:
                chain = self.fallback
            base = chain.site_base(record, float(scan.stamp_s), scan.odom_from_base, self.origin_cur)
            lx, ly, lyaw = compose(base, self.mount)
            angle = (lyaw + k.angle_min) + idx * k.angle_increment
            i, j = site_cell(lx + r[idx] * np.cos(angle), ly + r[idx] * np.sin(angle), self.res)
            keys = cell_keys(np.stack([i, j], axis=1))
            out[idx[np.isin(keys, self.keys[name])]] = True
        return [int(v) for v in np.flatnonzero(out)]


# --- auto entries (plan 2.3-1) -------------------------------------------------------------------------------------------
def sample_indices(times_s, *, start_s: float, every_s: float = SAMPLE_S) -> list:
    """The first time at or after each tick ``start_s + n * every_s`` (each time taken once)."""
    out, tick = [], float(start_s)
    for n, t in enumerate(times_s):
        if t >= tick - _EPS:
            out.append(n)
            tick = start_s + (math.floor((t - start_s) / every_s + _EPS) + 1) * every_s
    return out


def auto_entries(first_values: np.ndarray, first_grid: se.KartoGrid, counts: se.Counts, F, *, zone, res: float,
                 map_id: str) -> list:
    """Plan 2.3-1 on the first map's own grid: a cell is in the zone when its centre, put through F, is; each
    person-sized component (``auto_candidates``) carried to the site lattice through F, cell by cell. A carried
    component whose one-cell dilation covers another occupied cell of the first map, carried the same way, is dropped
    (Codex C3c-2 round 4 (a): the turn of F can bring a cell two away next to it)."""
    lat = se.Lattice(res, 0, 0, first_grid.width, first_grid.height, phase=first_grid.offset)
    x, y = lat.centres()
    c, s_ = math.cos(F[2]), math.sin(F[2])
    sx, sy = F[0] + c * x - s_ * y, F[1] + s_ * x + c * y
    in_zone = (sx >= zone[0] - _EPS) & (sx <= zone[1] + _EPS) & (sy >= zone[2] - _EPS) & (sy <= zone[3] + _EPS)
    comps = se.auto_candidates(first_values, counts, in_zone, res)
    corners = [compose(tuple(F), (cx, cy, 0.0)) for cx in (x.min(), x.max()) for cy in (y.min(), y.max())]
    site = se.Lattice.covering(res, min(p[0] for p in corners), max(p[0] for p in corners),
                               min(p[1] for p in corners), max(p[1] for p in corners), margin=2)
    out = []
    for comp in comps:
        values = np.full(first_values.shape, se.UNKNOWN, np.int8)
        values[comp[:, 0], comp[:, 1]] = se.OCC
        cells = _lattice_cells(site, se.occupied(se.carry(values, first_grid, tuple(F), site)))
        others = np.where(se.occupied(first_values), se.OCC, se.UNKNOWN).astype(np.int8)
        others[comp[:, 0], comp[:, 1]] = se.UNKNOWN
        landed = {tuple(c) for c in _lattice_cells(site, se.occupied(se.carry(others, first_grid, tuple(F), site)))}
        if landed & {tuple(c) for c in dilate_cells(cells)}:
            continue
        out.append({"source": "auto", "chain": "first", "map_id": map_id,
                    "centre": [float(v) for v in (cells * res).mean(axis=0)],
                    "diameter_m": se.diameter_m(comp, res), "cells": cells.tolist()})
    return out


def sample_scans(inputs) -> list:
    """The 0.25 s samples of every scan the first pass's inputs hold (``candidates()``, the first at or after each tick
    of each record's own time), placed in the first map's frame with the first pass's own graph."""
    chosen, ticks = [], {}
    for cand in inputs.candidates():
        tr = inputs.tracks[cand.n]
        t, start = tr.sec(cand.stamp_ns), tr.sec(tr.start_ns)
        tick = ticks.get(cand.n, start)
        if t < tick - _EPS:
            continue
        ticks[cand.n] = start + (math.floor((t - start) / SAMPLE_S + _EPS) + 1) * SAMPLE_S
        chosen.append(cand)
    return chosen


def laser_scans(cands, chain: Chain, mount, origin_cur=IDENTITY) -> list:
    """Each candidate's scan as Karto holds it, at its laser pose in the chain's map frame."""
    out = []
    for cand in cands:
        b = cand.scan
        base = chain.map_base(cand.n, b.stamp_s, cand.base, origin_cur)
        out.append(se.karto_scan(compose(base, tuple(mount)), b.ranges_m, b.angle_min_rad, b.angle_increment_rad))
    return out


# --- hand entries ----------------------------------------------------------------------------------------------------------
def read_mask_edit(raw: bytes, *, zone, k: int) -> tuple[dict | None, str | None]:
    """A hand edit (``survey_mask_edit/1``: ``rects`` of ``{build: j, rect: [x0, x1, y0, y1], at}`` in site metres,
    j an earlier build) or the reason it is refused: ``mask_inside_zone`` for a rectangle meeting the closed zone."""
    try:
        edit = json.loads(raw)
        if edit.get("kind") != MASK_EDIT_KIND or not isinstance(edit.get("rects"), list):
            raise ValueError("not a survey_mask_edit/1")
        for n, r in enumerate(edit["rects"]):
            j, rect = r["build"], [float(v) for v in r["rect"]]
            if not isinstance(j, int) or isinstance(j, bool) or not 1 <= j < k:
                raise ValueError(f"rect {n}: build {j!r} is not an earlier build")
            if len(rect) != 4 or not all(math.isfinite(v) for v in rect) or rect[0] > rect[1] or rect[2] > rect[3]:
                raise ValueError(f"rect {n}: {r['rect']!r}")
            if not isinstance(r.get("at"), str):
                raise ValueError(f"rect {n}: no at")
    except (ValueError, KeyError, TypeError, AttributeError) as exc:
        return None, f"mask_edit_unreadable: {exc}"
    for n, r in enumerate(edit["rects"]):
        if se.rect_touches_zone([float(v) for v in r["rect"]], zone):
            return None, f"mask_inside_zone: rect {n} {r['rect']}"
    return edit, None


def manual_entries(edit: dict, res: float, map_ids: dict) -> list:
    out = []
    for r in edit["rects"]:
        rect = [float(v) for v in r["rect"]]
        lat = se.Lattice.covering(res, rect[0], rect[1], rect[2], rect[3], margin=1)
        out.append({"source": "manual", "chain": f"b{r['build']}", "map_id": map_ids[r["build"]], "rect": rect,
                    "at": r["at"], "cells": _lattice_cells(lat, se.rect_cells(lat, rect)).tolist()})
    return out


# --- the mask --------------------------------------------------------------------------------------------------------------
def assemble(k: int, entries: list, *, zone, res: float, chains: dict, header: dict) -> tuple[dict | None, dict | None]:
    """``(mask, None)``, or ``(None, refusal)`` when a chain's dilated cells touch the zone (each touching cell with
    the entries of that chain within one cell of it)."""
    dilated, touching = {}, []
    for name in sorted({e["chain"] for e in entries}):
        mine = [e for e in entries if e["chain"] == name]
        cells = dilate_cells(np.concatenate([np.asarray(e["cells"], np.int64).reshape(-1, 2) for e in mine]))
        dilated[name] = cells
        for c in cells[cells_touching_zone(cells, res, zone)]:
            src = [{"source": e["source"], "map_id": e["map_id"]} for e in mine
                   if np.any(np.abs(np.asarray(e["cells"], np.int64).reshape(-1, 2) - c).max(axis=1) <= 1)]
            touching.append({"xy": [float(c[0] * res), float(c[1] * res)], "chain": name,
                             "sources": [dict(t) for t in {tuple(sorted(d.items())) for d in src}]})
    if touching:
        return None, {"kind": REFUSAL_KIND, "build": k, "zone": [float(v) for v in zone], "touching": touching}
    mask = {**header, "kind": MASK_KIND, "build": k, "res": float(res), "zone": [float(v) for v in zone],
            "entries": entries, "chains": {n: chains[n] for n in dilated},
            "dilated": {n: c.tolist() for n, c in dilated.items()}, "empty": not entries}
    return mask, None


# --- the parameters and the mask, read once ---------------------------------------------------------------------------
def karto_params(path: Path, raw: bytes | None = None) -> dict:
    """The SLAM parameter copy's Karto values, read once and hashed (its ``resolution`` the double Karto was given).
    ``raw``: the file's bytes already read."""
    import yaml

    raw = _read(path, "settings_unreadable") if raw is None else raw
    try:
        p = yaml.safe_load(raw)["slam_toolbox"]["ros__parameters"]
        out = {"sha256": sha256_bytes(raw), "resolution": float(p["resolution"]),
               "max_laser_range": float(p["max_laser_range"]), "min_pass_through": int(p["min_pass_through"]),
               "occupancy_threshold": float(p["occupancy_threshold"])}
    except (ValueError, KeyError, TypeError, AttributeError) as exc:
        raise Refused("settings_unreadable", f"{path}: {exc}") from exc
    return out


def chain_files(survey: Path, folder: str, data: PassData, *, fit: Path | None = None) -> dict:
    """A chain's files by path from the survey folder: its pass files, its build report and (b<j>) its fit."""
    out = {f"{folder}/{rel}": sha for rel, sha in data.files.items()}
    if fit is not None:
        out[str(Path(fit).relative_to(survey))] = sha256_bytes(_read(fit, "mask_source_mismatch"))
    return out


def read_chains(survey: Path, mask: dict, transform) -> dict:
    """The mask's chains from their files, each read once and required to be the files the mask was made from, and
    placed as those files say (Codex C3c-2 code round 2 P2-1), not as the mask says: ``first`` is b<k>'s first pass,
    origin 0, P the verified fit's ``transform``; ``b<j>`` is b<j>'s final pass, origin its report's fitted start, P
    identity, map its report's ``map_id`` -- a mask saying otherwise is ``mask_source_mismatch``."""
    out = {}
    k = mask.get("build")
    for name, info in (mask.get("chains") or {}).items():
        if name == "first":
            folder, fit = f"b{k}/first", None
        elif name.startswith("b") and name[1:].isdigit() and 1 <= int(name[1:]) < k:
            folder, fit = f"{name}/final", Path(survey) / name / "fit.json"
        else:
            raise Refused("mask_source_mismatch", f"chain {name}")
        if info.get("folder") != folder:
            raise Refused("mask_source_mismatch", f"chain {name}: folder {info.get('folder')!r}")
        data = read_pass(Path(survey) / folder, reason="mask_source_mismatch")
        if chain_files(Path(survey), folder, data, fit=fit) != info["files"]:
            raise Refused("mask_source_mismatch", f"chain {name}: its files are not the mask's")
        if name == "first":
            origin, P = IDENTITY, tuple(float(v) for v in transform)
        else:
            origin, P = tuple(float(v) for v in (data.report.get("fit") or {}).get("origin_rear")), IDENTITY
        if [float(v) for v in info["origin"]] != list(origin) or [float(v) for v in info["P"]] != list(P) or \
                info.get("map_id") != data.report.get("map_id"):
            raise Refused("mask_source_mismatch", f"chain {name}: not placed as its files place it")
        out[name] = Chain.of(name, data.rows, data.nodes, origin=origin, P=P)
    return out


def mask_cells_problem(mask: dict, *, zone, res: float) -> str | None:
    """Codex C3c-2 code round 1 P2-1: the cells a mask applies, checked where they are applied (the drive, the erase
    check), not only where ``mask`` wrote them -- each chain's ``dilated`` is the one-cell dilation of its entries'
    cells, the chains are exactly the entries', the mask was made on this zone and lattice, and no dilated cell touches
    the zone. ``None``, or ``mask_unreadable: ...`` / ``mask_inside_zone: ...``."""
    try:
        entries = mask.get("entries") or []
        dilated = mask.get("dilated") or {}
        names = {e["chain"] for e in entries}
        if set(dilated) != names or set(mask.get("chains") or {}) != names or mask.get("empty") is not (not entries):
            return "mask_unreadable: its chains are not its entries'"
        if [float(v) for v in mask.get("zone") or ()] != [float(v) for v in zone] or \
                abs(float(mask.get("res")) - float(res)) > 1e-12:
            return "mask_unreadable: made on another zone or lattice"
        for name in sorted(names):
            want = dilate_cells(np.concatenate([np.asarray(e["cells"], np.int64).reshape(-1, 2)
                                                for e in entries if e["chain"] == name]))
            got = _unique(np.asarray(dilated[name], np.int64).reshape(-1, 2))
            if cells_touching_zone(got, res, zone).any():
                return f"mask_inside_zone: chain {name}"
            if got.shape != want.shape or not np.array_equal(got, want):
                return f"mask_unreadable: chain {name}'s cells are not its entries' dilation"
    except (KeyError, TypeError, ValueError, AttributeError) as exc:
        return f"mask_unreadable: {type(exc).__name__}: {exc}"
    return None


def fallback_chain(folder: Path, *, records: list, fit_sha256: str, send_all_sha256: str | None,
                   origin_cur) -> tuple[Chain, dict]:
    """This build's control pass as the placement of the records a mask chain did not map (plan 2.9, Codex C3c-2b
    sketch round 2 P2-4): its files the ones its report bound, the report ok with its bundle, site-fitted on this fit,
    of these records, without a mask and with the same selection (``send_all``). ``(chain, {report_sha256, map_id})``
    or ``Refused("mask_fallback_mismatch")``."""
    data = read_pass(Path(folder), reason="mask_fallback_mismatch")
    rep, drv = data.report, data.drive
    if not (rep.get("ok") is True and rep.get("bundle_written") is True and rep.get("frame") == "site_fitted"
            and (rep.get("fit") or {}).get("sha256") == fit_sha256 and (drv.get("fit") or {}).get("sha256") == fit_sha256
            and rep.get("records") == records == drv.get("records") and rep.get("mask_sha256") is None
            and drv.get("mask") is None and isinstance(rep.get("map_id"), str)
            and (drv.get("send_all") or {}).get("sha256") == send_all_sha256):
        raise Refused("mask_fallback_mismatch", f"{folder} is not this build's control pass")
    chain = Chain.of("control", data.rows, data.nodes, origin=tuple(float(v) for v in origin_cur), P=IDENTITY)
    return chain, {"report_sha256": data.report_sha256, "map_id": rep["map_id"]}


def load_masker(path: Path, *, first_report_sha256: str, fit_sha256: str, slam_params: Path, laser_xyz_yaw,
                origin_cur, zone, mask_sha256: str, transform, records: list | None = None,
                fallback_pass: Path | None = None, send_all_sha256: str | None = None) -> tuple[Masker, str]:
    """The drive's masker from ``b<k>/mask.json`` (C3c-2 D5): refused (exit 2, before connecting) unless the mask was
    made from this first report, this fit and these SLAM parameters, and every chain file is the one it was made
    from. ``(masker, the mask's sha256)``. ``records`` (the drive's): a record some chain did not map needs
    ``fallback_pass`` (``fallback_chain``; ``mask_fallback_missing`` without it), and the masker's ``fallback_info``
    names it."""
    raw = _read(path, "mask_unreadable")
    if sha256_bytes(raw) != mask_sha256:  # the bytes the mask step published (Codex C3c-2 code round 2 P2-1)
        raise Refused("mask_not_this_build", f"{path} is not the mask published as {mask_sha256}")
    try:
        mask = json.loads(raw)
        ok = mask.get("kind") == MASK_KIND
    except ValueError:
        ok = False
    if not ok:
        raise Refused("mask_unreadable", str(path))
    params = karto_params(slam_params)
    if (mask.get("first_report_sha256") != first_report_sha256 or mask.get("fit_sha256") != fit_sha256
            or mask.get("slam_params_sha256") != params["sha256"]
            or mask.get("max_laser_range") != params["max_laser_range"]):
        raise Refused("mask_not_this_build", str(path))
    why = mask_cells_problem(mask, zone=zone, res=params["resolution"])
    if why:
        raise Refused(why.split(":")[0], f"{path}: {why}")
    survey = Path(path).resolve().parent.parent
    chains = read_chains(survey, mask, transform)  # ``transform``: the verified fit's (the drive's ``--fit``)
    dilated = {n: np.asarray(c, np.int64).reshape(-1, 2) for n, c in (mask.get("dilated") or {}).items()}
    lx, ly, _z, lyaw = (float(v) for v in laser_xyz_yaw)
    fallback = info = None
    unmapped = sorted({n for n in range(len(records or [])) for c in chains.values() if not c.maps(n)})
    if fallback_pass is not None:
        # this mask's build's own control pass (Codex C3c-2b-2 code round 1 P2-3), placing every record it must
        if Path(fallback_pass).resolve() != Path(path).resolve().parent / "control":
            raise Refused("mask_fallback_mismatch", f"{fallback_pass} is not this build's control pass")
        fallback, info = fallback_chain(fallback_pass, records=list(records or []), fit_sha256=fit_sha256,
                                        send_all_sha256=send_all_sha256, origin_cur=origin_cur)
        missing = [n for n in unmapped if not fallback.maps(n)]
        if missing:
            raise Refused("mask_fallback_mismatch", f"records {missing} have no node in {fallback_pass}")
    elif unmapped:
        raise Refused("mask_fallback_missing", f"records {sorted(set(unmapped))} have no node in a mask chain")
    masker = Masker(chains, dilated, float(mask["res"]), laser=(lx, ly, lyaw),
                    max_laser_range=params["max_laser_range"], origin_cur=origin_cur, fallback=fallback)
    masker.fallback_info = info
    return masker, sha256_bytes(raw)


# --- the erase check (C3c-2 D6) -----------------------------------------------------------------------------------------
SELECT_INPUTS = ("fit.json", "mask.json", "survey/site_record.yaml")  # with the SLAM parameter and layout copies


def _select_bound(sel, inputs: dict, k: int, copies: set | None = None) -> bool:
    """The supplement selection's main pass and inputs, each list the one this check requires, not the one select.json
    names (Codex C3c-2b-2 code round 2 P2): the main bundle's files (manifest and ``BUNDLE_FILES``), the main pass's
    files (``PASS_FILES`` and its report), and what select read -- the fit, the mask, the site record and the SLAM
    parameter and layout copies -- each path in ``inputs`` with that hash (a hash, never a missing path against a null:
    Codex round 4 P2-1). ``copies``: those two copies' paths from the build folder (``all``: ``inputs/<parameters>``
    and ``site_layout.yaml``; Codex rounds 3-4) -- required."""
    def has(rel: str, digest) -> bool:
        return isinstance(digest, str) and rel in inputs and inputs[rel] == digest

    try:
        sm, si = sel["main"], sel["inputs"]
        return (bool(copies) and None not in copies and set(sm["bundle"]) == {"manifest.json", *ssb.BUNDLE_FILES}
                and set(sm["pass_files"]) == {*PASS_FILES, "build_report.json"}
                and set(si) == {*SELECT_INPUTS, *copies}
                and all(has(f"b{k}/main/bundle/{r}", d) for r, d in sm["bundle"].items())
                and all(has(f"b{k}/main/{r}", d) for r, d in sm["pass_files"].items())
                and all(has(f"b{k}/{r}", d) for r, d in si.items()))
    except (KeyError, TypeError, AttributeError):
        return False


def _from_build(build: Path, path: Path) -> str | None:
    p = Path(path).resolve()
    return str(p.relative_to(build)) if p.is_relative_to(build) else None


def _fail(detail: str) -> Refused:
    return Refused("erase_inputs_mismatch", detail)


def _xy(lat: se.Lattice, cells) -> list:
    return [[round(float(v), 6) for v in lat.centre(r, c)] for r, c in np.asarray(cells, int).reshape(-1, 2)]


def erase_check(build: Path, *, final_bundle: Path, settings, slam_params: Path, layout_path: Path,
                make_inputs) -> dict:
    """Plan 2.3-4 on b<k>'s passes (C3c-2 D6): the erase block, or ``Refused`` -- ``erase_inputs_mismatch`` when a
    file is not what the build made (a pass's files against its report's ``pass_files``, a bundle against its manifest
    and ``map_id``, the passes' bindings to the fit and the mask, the final rows against the scans and NaN beams the
    records and the mask give again), ``erase_recount_mismatch`` when the masked scans at the final graph's poses do
    not give the final grid Karto made (its size and origin, and every cell) (exit 3 in ``all``: no block). Every file read under the survey folder is in
    ``evidence.inputs`` by its path from there; the final bundle (beside the folder) is bound by the final report's
    ``map_id``."""
    from forklift_core.live import site_record as sr

    build = Path(build).resolve()
    survey, k = build.parent, int(build.name[1:])
    inputs: dict = {}

    def take(path: Path) -> bytes:
        raw = _read(path, "erase_inputs_mismatch")
        inputs[str(Path(path).resolve().relative_to(survey))] = sha256_bytes(raw)
        return raw

    def bind(prefix: str, files: dict) -> None:
        for rel, digest in files.items():
            inputs[f"{prefix}/{rel}"] = digest

    try:
        params = karto_params(slam_params, take(slam_params))
        layout = sr.load_site_layout(layout_path, data=take(layout_path))
        zone = tuple(float(v) for v in sr.load_site_record(build / "survey" / "site_record.yaml",
                                                           data=take(build / "survey" / "site_record.yaml")).zone)
        mask_raw = take(build / "mask.json")
        mask = json.loads(mask_raw)
        edit_sha = sha256_bytes(take(build / "mask_edit.json")) if (build / "mask_edit.json").exists() else None
        fit_raw = take(build / "fit.json")
        fit = json.loads(fit_raw)
    except Refused:
        raise
    except (ValueError, KeyError, TypeError, AttributeError) as exc:
        raise _fail(f"{type(exc).__name__}: {exc}") from exc
    mask_sha, fit_sha = sha256_bytes(mask_raw), sha256_bytes(fit_raw)
    empty = mask.get("empty")
    if mask.get("kind") != MASK_KIND or mask.get("build") != k or not isinstance(empty, bool):
        raise _fail("mask.json is not this build's")
    res = params["resolution"]
    why = mask_cells_problem(mask, zone=zone, res=res)
    if why:
        raise _fail(why)
    if mask.get("mask_edit_sha256") != edit_sha:
        raise _fail("mask_edit.json is not the edit the mask was made from")
    names = ("first", "final") if empty else ("first", "control", "final")
    passes = {n: read_pass(build / n, reason="erase_inputs_mismatch") for n in names}
    for n, d in passes.items():
        bind(f"b{k}/{n}", d.files)
    first, final = passes["first"], passes["final"]
    fb = read_bundle(build / "first" / "bundle", first.report.get("map_id"), reason="erase_inputs_mismatch")
    bind(f"b{k}/first/bundle", fb.files)
    final_b = read_bundle(final_bundle, final.report.get("map_id"), reason="erase_inputs_mismatch")
    # a supplement build (plan 2.9): the main-only pass and the selection its control and final sent
    sup = len(final.report.get("records") or []) == 2
    main_p = main_b = sel = sel_sha = None
    if sup:
        main_p = read_pass(build / "main", reason="erase_inputs_mismatch")
        bind(f"b{k}/main", main_p.files)
        main_b = read_bundle(build / "main" / "bundle", main_p.report.get("map_id"), reason="erase_inputs_mismatch")
        bind(f"b{k}/main/bundle", main_b.files)
        sel_raw = take(build / "select.json")
        try:
            sel = json.loads(sel_raw)
        except ValueError as exc:
            raise _fail(f"select.json: {exc}") from exc
        sel_sha = sha256_bytes(sel_raw)
        if not isinstance(sel, dict) or not isinstance(sel.get("inputs"), dict):
            raise _fail("select.json is not an object")
    cb = None
    if not empty:
        cb = read_bundle(build / "control" / "bundle", passes["control"].report.get("map_id"),
                         reason="erase_inputs_mismatch")
        bind(f"b{k}/control/bundle", cb.files)
    # the passes' bindings: the first the fit was made from, the final and the control on that fit, the final with
    # this mask and the control without one, and the mask made from this first report, fit and parameters
    fr = final.report
    ok = (fit.get("report_sha256") == first.report_sha256 and fit.get("first_map_id") == fb.map_id
          and fr.get("bundle_written") is True and fr.get("frame") == "site_fitted"
          and (fr.get("fit") or {}).get("sha256") == fit_sha and fr.get("mask_sha256") == mask_sha
          and mask.get("fit_sha256") == fit_sha and mask.get("first_report_sha256") == first.report_sha256
          and mask.get("slam_params_sha256") == params["sha256"])
    if not empty:
        cr = passes["control"].report
        ok = ok and (cr.get("bundle_written") is True and cr.get("frame") == "site_fitted"
                     and (cr.get("fit") or {}).get("sha256") == fit_sha and cr.get("mask_sha256") is None)
    if sup:
        mr, recs, sm = main_p.report, fr.get("records") or [], sel.get("main") or {}
        ok = ok and (mr.get("bundle_written") is True and mr.get("frame") == "site_fitted"
                     and (mr.get("fit") or {}).get("sha256") == fit_sha and mr.get("mask_sha256") == mask_sha
                     and mr.get("records") == recs[:1]
                     and sel.get("kind") == SELECT_KIND and sel.get("build") == k and sel.get("records") == recs
                     and sel.get("fit_sha256") == fit_sha and sel.get("mask_sha256") == mask_sha
                     and sm.get("report_sha256") == main_p.report_sha256 and sm.get("map_id") == main_b.map_id
                     and sm.get("bundle") == main_b.files and sm.get("pass_files") == main_p.files
                     and _select_bound(sel, inputs, k, copies={_from_build(build, slam_params),
                                                                 _from_build(build, layout_path)})
                     and (final.drive.get("send_all") or {}).get("sha256") == sel_sha)
        if not empty:
            ok = ok and ((passes["control"].drive.get("send_all") or {}).get("sha256") == sel_sha
                         and passes["control"].report.get("records") == recs)
    else:
        ok = ok and final.drive.get("send_all") is None and final.drive.get("fallback") is None
    if not ok:
        raise _fail("the passes, the fit and the mask are not one build's")
    if mask.get("max_laser_range") != params["max_laser_range"]:
        raise _fail("the mask was made with another laser range")
    try:
        chains = read_chains(survey, mask, fit["transform"])
    except Refused as exc:
        raise _fail(str(exc)) from exc
    for info in (mask.get("chains") or {}).values():
        inputs.update(info["files"])
    records = fr.get("records") or []
    raws = {}
    for r in records:
        raw = take(build / "survey" / r["name"])
        if sha256_bytes(raw) != r["sha256"]:
            raise _fail(f"b{k}/survey/{r['name']} is not the record the final mapped")
        raws[r["name"]] = raw
        if (build / "survey" / f"{r['name']}.ok").exists():
            take(build / "survey" / f"{r['name']}.ok")

    # the final rows are the scans the records give again, with the NaN beams the mask gives again
    origin = tuple(float(v) for v in fit["origin_rear"])
    lx, ly, _z, lyaw = (float(v) for v in settings.laser_xyz_yaw)
    dilated = {n: np.asarray(c, np.int64).reshape(-1, 2) for n, c in (mask.get("dilated") or {}).items()}
    fallback = None
    fb_info = final.drive.get("fallback")
    if fb_info is not None:  # the final placed the records its chains did not map through the control (plan 2.9)
        cp = passes.get("control")
        if cp is None or fb_info != {"report_sha256": cp.report_sha256, "map_id": cp.report.get("map_id")}:
            raise _fail("the final's fallback is not this build's control pass")
        fallback = Chain.of("control", cp.rows, cp.nodes, origin=origin, P=IDENTITY)
    masker = Masker(chains, dilated, res, laser=(lx, ly, lyaw), max_laser_range=params["max_laser_range"],
                    origin_cur=origin, fallback=fallback)
    keys = None
    if sup:
        try:
            keys = [(int(n), int(t)) for n, t in sel["keys"]]
        except (KeyError, TypeError, ValueError) as exc:
            raise _fail(f"select.json keys: {exc}") from exc
    with record_snapshot(raws) as paths:
        sends = list(make_inputs(paths, settings, origin_rear=origin, send_all=keys).sends())
    rows = final.rows
    if len(sends) != len(rows):
        raise _fail(f"the records give {len(sends)} scans, the final sent {len(rows)}")
    regenerated = []
    for s, r in zip(sends, rows, strict=True):
        nan = masker.beams(s.scan, s.candidate.n)
        if (r.get("scan_id") != s.scan.scan_id or r.get("stamp_s") != s.scan.stamp_s or r.get("record") != s.candidate.n
                or r.get("odom") != list(s.candidate.base) or r.get("roles") != list(s.roles)
                or r.get("nan_beams") != nan):
            raise _fail(f"final row {r.get('scan_id')} is not the scan the records and the mask give")
        regenerated.append((s, nan))
    lim = final.drive.get("laser") or {}
    laser = se.laser_model(lim.get("range_min_m"), lim.get("range_max_m"), params["max_laser_range"])
    if masker.laser is not None and masker.laser != laser:
        raise _fail("the final's laser limits are not its first scan's")

    # the masked scans at the final graph's poses give the final grid (Karto's own dims) -- else no block
    stamps = np.asarray(final.nodes["stamp_s"], float)
    unmasked, masked, main_masked, main_unmasked = [], [], [], []
    for (s, nan), r in zip(regenerated, rows, strict=True):
        if r.get("status") != "processed":
            continue
        hit = np.flatnonzero(np.abs(stamps - float(s.scan.stamp_s)) <= ssb.STAMP_TOLERANCE_S)
        if len(hit) != 1:
            raise _fail(f"processed scan {s.scan.scan_id} has no node of its own")
        i = int(hit[0])
        g = (float(final.nodes["x"][i]), float(final.nodes["y"][i]), float(final.nodes["yaw"][i]))
        scan = se.karto_scan(compose(g, (lx, ly, lyaw)), s.scan.ranges_m, s.scan.angle_min_rad,
                             s.scan.angle_increment_rad)
        unmasked.append(scan)
        masked.append(se.with_nan(scan, nan) if nan else scan)
        if s.candidate.n == 0:
            main_masked.append(masked[-1])
            main_unmasked.append(scan)
    grid = final_b.karto_grid(res)
    dims = se.karto_dims(masked, laser, res)
    if (dims.width, dims.height) != (grid.width, grid.height) or \
            max(abs(dims.offset[0] - grid.offset[0]), abs(dims.offset[1] - grid.offset[1])) > 1e-6:
        raise Refused("erase_recount_mismatch", f"the masked scans give {dims}, the final grid is {grid}")
    # cell for cell too (Codex C3c-2 code round 1 P2-3; ws1 24624/24625: 0 cells differ on every real pass)
    mp, thr = params["min_pass_through"], params["occupancy_threshold"]
    own = se.occupancy(se.recount(grid, masked, laser), mp, thr)
    if own.shape != final_b.values.shape or not np.array_equal(own, final_b.values):
        n = int((own != final_b.values).sum()) if own.shape == final_b.values.shape else -1
        raise Refused("erase_recount_mismatch", f"the masked scans give {n} cells other than the final grid's")

    # the checks on the final grid's own lattice
    F = tuple(float(v) for v in fit["transform"])
    mgrid = None if not sup else main_b.karto_grid(res)
    lat, clat = check_lattices(grid, zone, fb.karto_grid(res), F, None if empty else cb.karto_grid(res), mgrid)

    def mask_on(L: se.Lattice) -> np.ndarray:
        x, y = L.centres()
        keys = cell_keys(np.stack([*site_cell(x.ravel(), y.ravel(), res)], axis=1))
        out = np.zeros(x.size, bool)
        for cells in dilated.values():
            out |= np.isin(keys, cell_keys(cells))
        return out.reshape(x.shape)

    mask_l = mask_on(lat)
    zone_l = se.zone_cells(lat, zone)
    final_v = se.on_lattice(final_b.values, grid, lat)
    ref = se.carry(fb.values, fb.karto_grid(res), F, lat)
    # the 2 % rule (Codex C3c-2 code rounds 1b (i) and 2): the net change -- the first map carried by the fit against
    # the final -- always; with a mask each step too: the refit (first carried against the unmasked control, on the
    # control's own lattice, so the masked final's grid cannot move it) and what the mask changed (the control against
    # the final, its pose change included: ws1 24624 b2, nodes moved 5-12 mm when 82 beams went)
    objects = list(layout.fixed_objects)
    metrics_refit = metrics_control = ref_c = None
    if sup:
        # a supplement build (plan 2.9): the 2 % rule on the main record alone -- the first map carried by the fit
        # against the main-only map, on its own lattice (the supplement may clear a suspect; the main map holds it,
        # and what the supplement cleared is supplement_cleared_other's); no refit (the control holds the supplement)
        lat_s = se.Lattice.around(mgrid, zone)
        found_m = se.suspects(se.on_lattice(main_b.values, mgrid, lat_s), se.zone_cells(lat_s, zone), lat_s, objects)
        before = [f for f in found_m if f["exempt"] is None]
        if before != sel.get("suspects"):
            raise _fail("select.json's suspects are not the main map's")
        lat_m = se.Lattice.around(mgrid, zone, also=[se.carried_box(fb.karto_grid(res), F)])
        mref = se.carry(fb.values, fb.karto_grid(res), F, lat_m)
        main_m, mzone, mmask = se.on_lattice(main_b.values, mgrid, lat_m), se.zone_cells(lat_m, zone), mask_on(lat_m)
        metrics = se.zone_metrics(se.occupied(mref), se.known(mref), main_m, mmask, mzone)
        metrics["reasons"] = [r for r in metrics["reasons"] if r != "mask_residual"]
        metrics["against"] = "main"
        one = {"metrics": se.one_to_one_metrics(se.occupied(mref), se.known(mref), main_m, mmask, mzone, lat_m,
                                                objects)}
        # where the supplement may clear: the suspects' cells on the main map's lattice, dilated, less the fixed
        # objects there, carried by cell centre, less the final lattice's own footprints
        sus = lat_s.empty()
        for f in before:
            for cx, cy in f["cells"]:
                sus[lat_s.index(cx, cy)] = True
        allowed_l = se.carry_cells(se.allowed_clear(sus, lat_s, objects), lat_s, lat)
        for obj in objects:
            allowed_l &= ~se.footprint(lat, obj)
    else:
        metrics = se.zone_metrics(se.occupied(ref), se.known(ref), final_v, mask_l, zone_l)
        metrics["against"] = "final"
        one = {"metrics": se.one_to_one_metrics(se.occupied(ref), se.known(ref), final_v, mask_l, zone_l, lat,
                                                objects)}
    if not empty and not sup:
        cref = se.carry(fb.values, fb.karto_grid(res), F, clat)
        czone = se.zone_cells(clat, zone)
        metrics_refit = se.zone_metrics(se.occupied(cref), se.known(cref),
                                        se.on_lattice(cb.values, cb.karto_grid(res), clat), np.zeros_like(czone), czone)
        metrics_refit["against"] = "control"
        one["metrics_refit"] = se.one_to_one_metrics(se.occupied(cref), se.known(cref),
                                                     se.on_lattice(cb.values, cb.karto_grid(res), clat),
                                                     np.zeros_like(czone), czone, clat, objects)
    if not empty:
        ref_c = se.on_lattice(cb.values, cb.karto_grid(res), lat)
        metrics_control = se.zone_metrics(se.occupied(ref_c), se.known(ref_c), final_v, mask_l, zone_l)
        metrics_control["against"] = "final"
        one["metrics_control"] = se.one_to_one_metrics(se.occupied(ref_c), se.known(ref_c), final_v, mask_l, zone_l,
                                                       lat, objects)
    kg = lat.karto_grid()
    held, after, cover = [se.recount(kg, unmasked, laser)], se.recount(kg, masked, laser), se.grid_cover(grid, lat)
    lost = se.zone_occupancy_lost(held[0], after, zone_l, mp, thr, cover,
                                  se.own_grid_occupied(unmasked, laser, res, mp, thr, lat))
    alignment = None
    if not empty:
        control = passes["control"]
        key = ("scan_id", "stamp_s", "record", "odom", "roles", "status")
        if [[r.get(q) for q in key] for r in control.rows] != [[r.get(q) for q in key] for r in rows]:
            raise _fail("the control pass did not send the final's scans")
        uncovered = se.match_cover(se.occupied(ref_c) & zone_l, se.occupied(final_v), lat, objects=objects)
        alignment = {"uncovered": _xy(lat, uncovered)}
    metrics_supplement = cleared = alignment_main = None
    if sup:
        # what the supplement changed: the main-only map against the final (a diagnostic: the allowed cells left out
        # of the wall loss), the cells it cleared outside the allowed ones (the same final poses recounted with the
        # main record's masked scans and with all of them), and the main map covered one to one by the final
        main_l = se.on_lattice(main_b.values, mgrid, lat)
        metrics_supplement = se.zone_metrics(se.occupied(main_l), se.known(main_l), final_v, mask_l | allowed_l,
                                             zone_l)  # allowed cells out of the wall loss only (Codex round 1 P3)
        metrics_supplement["mask_residual"] = int((mask_l & se.occupied(final_v)).sum())
        metrics_supplement["against"] = "final"
        metrics_supplement["reasons"] = []
        held += [se.recount(kg, main_masked, laser), se.recount(kg, main_unmasked, laser)]
        cleared = se.supplement_cleared_other(held[1], after, allowed_l, mp, thr, cover,
                                              se.own_grid_occupied(main_masked, laser, res, mp, thr, lat))
        uncovered_m = se.match_cover(se.occupied(main_l) & zone_l, se.occupied(final_v), lat,
                                     exclude=allowed_l | mask_l, objects=objects,
                                     ref_groups=se.carry_groups(lat_m, lat, objects),
                                     final_groups=se.carry_groups(se.Lattice.around(grid, zone), lat, objects))
        alignment_main = {"uncovered": _xy(lat, uncovered_m)}
    found = se.suspects(final_v, zone_l, lat, objects)
    reasons = [*metrics["reasons"], *(metrics_refit or {}).get("reasons", []),
               *(metrics_control or {}).get("reasons", [])]
    if len(lost):
        reasons.append("zone_occupancy_lost")
    if alignment is not None and alignment["uncovered"]:
        reasons.append("alignment_lost")
    if alignment_main is not None and alignment_main["uncovered"]:
        reasons.append("alignment_lost")
    if cleared is not None and len(cleared):
        reasons.append("supplement_cleared_other")
    if any(f["exempt"] is None for f in found):
        reasons.append("person_suspected")
    reasons = sorted(set(reasons))
    return {"verdict": "fail" if reasons else "pass", "reasons": reasons, "map_id": final_b.map_id,
            "fixed_objects_sha256": sr.fixed_objects_sha256(layout),
            "mask": {"sha256": mask_sha, "empty": empty,
                     "entries": [{k_: v for k_, v in e.items() if k_ != "cells"} for e in mask.get("entries") or []]},
            "metrics": metrics, "metrics_refit": metrics_refit, "metrics_control": metrics_control,
            "one_to_one": one, "zone_occupancy_lost": _xy(lat, lost), "alignment": alignment, "suspects": found,
            "metrics_supplement": metrics_supplement, "alignment_main": alignment_main,
            "supplement_cleared_other": None if cleared is None else _xy(lat, cleared),
            "suspects_before": None if not sup else before,
            # [row, col] of the final map: a goto does not take them for free floor (survey.drive_map_file.drive_area)
            "removed": se.removed_cells(held, after, cover, mp, thr).tolist(),
            "evidence": {"mask_sha256": mask_sha, "final_map_id": final_b.map_id, "inputs": dict(sorted(inputs.items())),
                         "two_percent": {"kind": "first_fit", "map_id": fb.map_id},
                         "alignment": None if empty else {"kind": "control", "map_id": cb.map_id},
                         "supplement": None if not sup else {"kind": "main_only_final", "map_id": main_b.map_id}}}


def check_lattices(final_grid: se.KartoGrid, zone, first_grid: se.KartoGrid, F, control_grid, main_grid=None):
    """The erase check's lattices: the final grid's own (its phase) over the zone, the first map carried by F and the
    control; and, with a control, the control's own over the zone and the first carried -- for the refit. Codex
    C3c-2 round 5 P2: a final grid the mask made smaller must not cut reference cells off the outside counts (the
    zone's cells are the same on either lattice). A supplement build's main-only map (``main_grid``) is covered by the
    final's lattice too."""
    first_box = se.carried_box(first_grid, F)
    extra = [] if main_grid is None else [se.grid_box(main_grid)]
    if control_grid is None:
        return se.Lattice.around(final_grid, zone, also=[first_box, *extra]), None
    return (se.Lattice.around(final_grid, zone, also=[first_box, se.grid_box(control_grid), *extra]),
            se.Lattice.around(control_grid, zone, also=[first_box]))


def recount_diagnostic(build: Path, *, final_bundle: Path, settings, slam_params: Path, make_inputs) -> dict:
    """A diagnostic for the ws1 runs (not part of ``all`` and not a verdict): how faithful the erase check's recount
    is and how large the 2 % noise is without a mask. For each pass of b<k> (first, a supplement build's main,
    control when the mask is not empty, final): its sent scans (the records given again with the selection a pass
    sent, each row's NaN beams) at its graph's poses, recounted on
    its own grid, against the grid Karto made -- ``dims_match`` and ``cells_differ``. ``first_fit_vs_control``: the
    zone metrics of the first map carried by the fit against the unmasked control (the final when there is none),
    with an empty mask, on the reference's lattice."""
    from forklift_core.live import site_record as sr

    build = Path(build).resolve()
    params = karto_params(slam_params)
    res, mp, thr = params["resolution"], params["min_pass_through"], params["occupancy_threshold"]
    fit = json.loads(_read(build / "fit.json", "settings_unreadable"))
    zone = tuple(float(v) for v in sr.load_site_record(build / "survey" / "site_record.yaml").zone)
    lx, ly, _z, lyaw = (float(v) for v in settings.laser_xyz_yaw)
    folders = {"first": build / "first" / "bundle", "main": build / "main" / "bundle",
               "control": build / "control" / "bundle", "final": final_bundle}
    keys = None  # a supplement build's selection (plan 2.9), for the passes that sent it
    if (build / "select.json").exists():
        keys = [(int(n), int(t)) for n, t in json.loads(_read(build / "select.json", "settings_unreadable"))["keys"]]
    out, bundles = {}, {}
    for name, bfolder in folders.items():
        if not (build / name).exists():
            continue
        data = read_pass(build / name)
        bnd = read_bundle(bfolder, data.report.get("map_id"))
        bundles[name] = bnd
        origin = IDENTITY if name == "first" else tuple(float(v) for v in fit["origin_rear"])
        raws = {r["name"]: _read(build / "survey" / r["name"], "records_changed")
                for r in data.report.get("records") or []}
        sent = keys if data.drive.get("send_all") is not None else None
        with record_snapshot(raws) as paths:
            sends = list(make_inputs(paths, settings, origin_rear=origin, send_all=sent).sends())
        if [s.scan.scan_id for s in sends] != [r.get("scan_id") for r in data.rows]:
            raise Refused("erase_inputs_mismatch", f"{name}: the records do not give its rows")
        lim = data.drive.get("laser") or {}
        laser = se.laser_model(lim.get("range_min_m"), lim.get("range_max_m"), params["max_laser_range"])
        stamps = np.asarray(data.nodes["stamp_s"], float)
        scans, nan_total = [], 0
        for s, r in zip(sends, data.rows, strict=True):
            if r.get("status") != "processed":
                continue
            hit = np.flatnonzero(np.abs(stamps - float(s.scan.stamp_s)) <= ssb.STAMP_TOLERANCE_S)
            if len(hit) != 1:
                raise Refused("erase_inputs_mismatch", f"{name}: scan {s.scan.scan_id} has no node of its own")
            i = int(hit[0])
            g = (float(data.nodes["x"][i]), float(data.nodes["y"][i]), float(data.nodes["yaw"][i]))
            scan = se.karto_scan(compose(g, (lx, ly, lyaw)), s.scan.ranges_m, s.scan.angle_min_rad,
                                 s.scan.angle_increment_rad)
            nan = r.get("nan_beams") or []
            nan_total += len(nan)
            scans.append(se.with_nan(scan, nan) if nan else scan)
        grid = bnd.karto_grid(res)
        dims = se.karto_dims(scans, laser, res)
        same = (dims.width, dims.height) == (grid.width, grid.height) and \
            max(abs(dims.offset[0] - grid.offset[0]), abs(dims.offset[1] - grid.offset[1])) <= 1e-6
        values = se.occupancy(se.recount(grid, scans, laser), mp, thr)
        differ = values != bnd.values
        out[name] = {"processed": len(scans), "nan_beams": nan_total, "dims_match": bool(same),
                     "dims": [dims.width, dims.height, *dims.offset], "grid": [grid.width, grid.height, *grid.offset],
                     "cells_differ": int(differ.sum()),
                     "cells_differ_occupied": int((differ & ((values == se.OCC) | (bnd.values == se.OCC))).sum())}
    ref = bundles.get("control", bundles["final"])
    lat = se.Lattice.around(ref.karto_grid(res), zone)
    F = tuple(float(v) for v in fit["transform"])
    carried = se.carry(bundles["first"].values, bundles["first"].karto_grid(res), F, lat)
    other = se.on_lattice(ref.values, ref.karto_grid(res), lat)
    zone_l = se.zone_cells(lat, zone)
    m = se.zone_metrics(se.occupied(carried), se.known(carried), other, np.zeros(zone_l.shape, bool), zone_l)
    n = max(m["zone_occupied_ref"], 1)
    m.update(zone_wall_lost_pct=100.0 * m["zone_wall_lost"] / n, zone_unknown_new_pct=100.0 * m["zone_unknown_new"] / n,
             against="control" if "control" in bundles else "final")
    return {"passes": out, "first_fit_vs_control": m}


def erase_evidence_problem(block: dict, survey: Path, k: int, fit_raw: bytes, final_raw: bytes,
                           copies: set | None = None) -> str | None:
    """C3c-2 D7: ``erase_unbound`` unless the block's evidence is this build's, read again now -- every input file
    has its hash, every build report's pass files theirs (exactly ``PASS_FILES``, each inside its pass folder and the
    survey folder: Codex C3c-2 code round 1 P2-4); the final build report the report took (``final_raw``) is the one
    the evidence bound (P2-5); the mask is b<k>'s on this fit and is the final's; the 2 %
    reference is the fit's first map; the alignment is the control's exactly when the mask is not empty; the
    supplement map is the main pass's exactly when the final mapped two records, with the selection its final sent
    (C3c-2b, plan 2.9); ``copies``: the build's SLAM parameter and layout copies from b<k>/ (the report's inputs
    manifest), which a supplement's selection must have read (Codex C3c-2b-2 code round 4 P2-2)."""
    survey = Path(survey)
    ev = block.get("evidence") or {}
    inputs = ev.get("inputs") or {}
    need = {f"b{k}/mask.json", f"b{k}/fit.json", f"b{k}/final/build_report.json"}
    if not need <= set(inputs) or inputs[f"b{k}/final/build_report.json"] != sha256_bytes(final_raw):
        return "erase_unbound"
    raws = {}
    for rel, digest in inputs.items():
        try:
            path = (survey / rel).resolve()
            path.relative_to(survey.resolve())
            raws[rel] = path.read_bytes()
        except (OSError, ValueError):
            return "erase_unbound"
        if sha256_bytes(raws[rel]) != digest:
            return "erase_unbound"
    try:
        root = survey.resolve()
        for rel in [r for r in raws if r.endswith("build_report.json")]:
            bound = json.loads(raws[rel]).get("pass_files")
            if not isinstance(bound, dict) or set(bound) != set(PASS_FILES):
                return "erase_unbound"
            folder = (survey / rel).parent.resolve()
            for name, digest in bound.items():
                path = (folder / name).resolve()
                if not (path.is_relative_to(folder) and path.is_relative_to(root)):
                    return "erase_unbound"
                if sha256_bytes(path.read_bytes()) != digest:
                    return "erase_unbound"
        mask = json.loads(raws[f"b{k}/mask.json"])
        fit = json.loads(fit_raw)
        final = json.loads(raws[f"b{k}/final/build_report.json"])
    except (OSError, ValueError, AttributeError, TypeError):
        return "erase_unbound"
    if not (sha256_bytes(raws[f"b{k}/mask.json"]) == ev.get("mask_sha256") == final.get("mask_sha256")
            and mask.get("build") == k and mask.get("fit_sha256") == sha256_bytes(fit_raw)
            and inputs[f"b{k}/fit.json"] == sha256_bytes(fit_raw)
            and final.get("map_id") == ev.get("final_map_id")):
        return "erase_unbound"
    if ev.get("two_percent") != {"kind": "first_fit", "map_id": fit.get("first_map_id")}:
        return "erase_unbound"
    if len(final.get("records") or []) == 2:
        rel, srel = f"b{k}/main/build_report.json", f"b{k}/select.json"
        if rel not in raws or srel not in raws:
            return "erase_unbound"
        try:
            main = json.loads(raws[rel])
            sel = json.loads(raws[srel])
        except ValueError:
            return "erase_unbound"
        try:
            fdrive = json.loads(raws[f"b{k}/final/drive/drive.json"])
            sm = sel["main"]
            ok = (isinstance(main, dict) and isinstance(fdrive, dict)
                  and ev.get("supplement") == {"kind": "main_only_final", "map_id": main.get("map_id")}
                  and sm["report_sha256"] == sha256_bytes(raws[rel]) and sm["map_id"] == main.get("map_id")
                  and sel.get("records") == final.get("records") and main.get("records") == final["records"][:1]
                  and (fdrive.get("send_all") or {}).get("sha256") == sha256_bytes(raws[srel])
                  # the main pass's files and bundle, and every file the selection read, as this check read them
                  and _select_bound(sel, inputs, k, copies=copies))
        except (KeyError, TypeError, AttributeError, ValueError):
            return "erase_unbound"
        if not ok:
            return "erase_unbound"
        if mask.get("empty") is not True:
            try:
                cdrive = json.loads(raws[f"b{k}/control/drive/drive.json"])
                crel = f"b{k}/control/build_report.json"
                fb = fdrive.get("fallback")
                ok = ((cdrive.get("send_all") or {}).get("sha256") == sha256_bytes(raws[srel])
                      and (fb is None or fb == {"report_sha256": sha256_bytes(raws[crel]),
                                                "map_id": json.loads(raws[crel]).get("map_id")}))
            except (KeyError, TypeError, AttributeError, ValueError):
                return "erase_unbound"
            if not ok:
                return "erase_unbound"
    elif ev.get("supplement") is not None:
        return "erase_unbound"
    if mask.get("empty") is True:
        if ev.get("alignment") is not None:
            return "erase_unbound"
    else:
        rel = f"b{k}/control/build_report.json"
        if rel not in raws:
            return "erase_unbound"
        try:
            control = json.loads(raws[rel])
        except ValueError:
            return "erase_unbound"
        if ev.get("alignment") != {"kind": "control", "map_id": control.get("map_id")}:
            return "erase_unbound"
    return None


__all__ = ["Bundle", "Chain", "MASK_EDIT_KIND", "MASK_KIND", "Masker", "PASS_FILES", "PassData", "REFUSAL_KIND",
           "Refused", "SAMPLE_S", "assemble", "auto_entries", "cell_keys", "cells_touching_zone", "chain_files",
           "compose", "dilate_cells", "erase_check", "erase_evidence_problem", "fallback_chain", "invert", "karto_params", "laser_scans", "load_masker", "manual_entries", "mask_cells_problem",
           "nodes_from_bytes", "read_bundle", "read_chains", "read_mask_edit", "read_pass", "recount_diagnostic", "record_snapshot", "sample_indices",
           "sample_scans", "sha256_bytes", "site_cell"]
