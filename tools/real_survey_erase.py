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

import csv
import hashlib
import io
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import slam_survey_bundle as ssb
from forklift_core.live import survey_erase as se
from forklift_core.live.survey_site import compose, invert

MASK_KIND = "survey_mask/1"
MASK_EDIT_KIND = "survey_mask_edit/1"
REFUSAL_KIND = "survey_mask_refusal/1"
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

    def __init__(self, chains: dict, dilated: dict, res: float, *, laser, max_laser_range: float, origin_cur) -> None:
        self.chains = {n: chains[n] for n in dilated}
        self.keys = {n: np.sort(cell_keys(dilated[n])) for n in dilated}
        self.res, self.mount = float(res), (float(laser[0]), float(laser[1]), float(laser[2]))
        self.max_laser_range, self.origin_cur = float(max_laser_range), tuple(float(v) for v in origin_cur)
        self.laser: se.KartoLaser | None = None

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
    person-sized component (``auto_candidates``) carried to the site lattice through F, cell by cell."""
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
def karto_params(path: Path) -> dict:
    """The SLAM parameter copy's Karto values, read once and hashed (its ``resolution`` the double Karto was given)."""
    import yaml

    raw = _read(path, "settings_unreadable")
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


def read_chains(survey: Path, mask: dict) -> dict:
    """The mask's chains from their files, each read once and required to be the files the mask was made from."""
    out = {}
    for name, info in (mask.get("chains") or {}).items():
        data = read_pass(Path(survey) / info["folder"], reason="mask_source_mismatch")
        fit = None
        if name != "first":
            fit = Path(survey) / Path(info["folder"]).parent / "fit.json"
        if chain_files(Path(survey), info["folder"], data, fit=fit) != info["files"]:
            raise Refused("mask_source_mismatch", f"chain {name}: its files are not the mask's")
        out[name] = Chain.of(name, data.rows, data.nodes, origin=info["origin"], P=info["P"])
    return out


def load_masker(path: Path, *, first_report_sha256: str, fit_sha256: str, slam_params: Path, laser_xyz_yaw,
                origin_cur) -> tuple[Masker, str]:
    """The drive's masker from ``b<k>/mask.json`` (C3c-2 D5): refused (exit 2, before connecting) unless the mask was
    made from this first report, this fit and these SLAM parameters, and every chain file is the one it was made
    from. ``(masker, the mask's sha256)``."""
    raw = _read(path, "mask_unreadable")
    try:
        mask = json.loads(raw)
        ok = mask.get("kind") == MASK_KIND
    except ValueError:
        ok = False
    if not ok:
        raise Refused("mask_unreadable", str(path))
    params = karto_params(slam_params)
    if (mask.get("first_report_sha256") != first_report_sha256 or mask.get("fit_sha256") != fit_sha256
            or mask.get("slam_params_sha256") != params["sha256"]):
        raise Refused("mask_not_this_build", str(path))
    survey = Path(path).resolve().parent.parent
    chains = read_chains(survey, mask)
    dilated = {n: np.asarray(c, np.int64).reshape(-1, 2) for n, c in (mask.get("dilated") or {}).items()}
    lx, ly, _z, lyaw = (float(v) for v in laser_xyz_yaw)
    return Masker(chains, dilated, float(mask["res"]), laser=(lx, ly, lyaw),
                  max_laser_range=float(mask["max_laser_range"]), origin_cur=origin_cur), sha256_bytes(raw)


__all__ = ["Bundle", "Chain", "MASK_EDIT_KIND", "MASK_KIND", "Masker", "PASS_FILES", "PassData", "REFUSAL_KIND",
           "Refused", "SAMPLE_S", "assemble", "auto_entries", "cell_keys", "cells_touching_zone", "chain_files",
           "compose", "dilate_cells", "invert", "karto_params", "laser_scans", "load_masker", "manual_entries",
           "nodes_from_bytes", "read_bundle", "read_chains", "read_mask_edit", "read_pass", "sample_indices",
           "sample_scans", "sha256_bytes", "site_cell"]
