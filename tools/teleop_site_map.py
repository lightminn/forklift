"""The teleop console's survey map background (teleop console (c), docs/plans/2026-12-07-teleop-console-site-map.md).

Loaded once per session in a daemon thread started after the console server and the control cycle (teleop never waits
on it): either the operating site -- the pointer ``current_site.json`` under the bundle root, its registry row and
bundle, under the registry's lock taken without waiting (a registration in progress is a refusal, never a wait) -- or
a bundle named for a format/display check. Sizes are capped before anything is read or expanded (the files' sizes and
the grid array's header), every bundle file is read once and hashed and parsed from the same bytes.

The result is one ``SiteMap`` for the session: its map id, registration id, the registered start (map <- base_link)
and the grid as an 8-bit grey+alpha PNG, rows top = highest y. The PNG is served over HTTP, never on the media
WebSocket. Any refusal is one warning; the console then stays on the local map as before."""

from __future__ import annotations

import fcntl
import hashlib
import io
import json
import math
import os
import queue
import struct
import threading
import zipfile
import zlib
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np

CELL_CAP = 4_000_000  # the grid's cells (2000 x 2000 at 5 cm is 100 x 100 m)
BYTES_CAP = 64 << 20  # the bundle's files together
MANIFEST_CAP = 1 << 20
EXTENT_M = 1000.0  # the origin's distance and the map's side, metres (a site is tens of metres)
RES_RANGE_M = (0.005, 1.0)
LABEL_SITE = "현장 지도"
LABEL_CHECK = "표시 확인용 지도 — 현장 지도 아님"
URL_PREFIX = "/api/v1/site_map/"
OCCUPIED = 65  # slam_map.OCCUPIED: /map values >= 65 are walls
# grey, alpha per cell class: unknown transparent, free faint, occupied strong (drawn under the scan and the truck)
PIXEL_UNKNOWN, PIXEL_FREE, PIXEL_OCCUPIED = (0, 0), (150, 70), (225, 235)


class SiteMapRefused(ValueError):
    """A map the console does not show; ``str`` is the reason for the operator's note."""


@dataclass(frozen=True)
class SiteMap:
    map_id: str
    registration_id: str | None
    start_pose: tuple  # map <- base_link of the registered start
    origin_m: tuple  # x, y of cell (0, 0)'s corner (an unrotated grid)
    resolution_m: float
    width: int
    height: int
    png: bytes
    label: str
    source: str  # "site" (the operating pointer) or "check" (a bundle named for a display check)

    @property
    def url(self) -> str:
        return f"{URL_PREFIX}{self.map_id}.png"

    def declaration(self) -> dict:
        """The state message's ``site_map``: present only while the map is attached."""
        return {"map_id": self.map_id, "url": self.url, "frame": "map", "origin_m": list(self.origin_m),
                "resolution_m": self.resolution_m, "width": self.width, "height": self.height, "label": self.label,
                "source": self.source}


# ------------------------------------------------------------------------------------------------------------- PNG
def _chunk(kind: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


def encode_png(data: np.ndarray) -> bytes:
    """``data``: the bundle grid (int8, rows = y, -1 unknown, 0-100 occupancy). An 8-bit grey+alpha PNG whose top row
    is the highest y (the page draws it with y up, as ``gridimage.js``)."""
    d = np.asarray(data)
    h, w = d.shape
    px = np.empty((h, w, 2), np.uint8)
    px[...] = PIXEL_UNKNOWN
    px[(d >= 0) & (d < OCCUPIED)] = PIXEL_FREE
    px[d >= OCCUPIED] = PIXEL_OCCUPIED
    rows = px[::-1].reshape(h, w * 2)
    raw = np.hstack([np.zeros((h, 1), np.uint8), rows]).tobytes()  # filter type 0 on every row
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 4, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, 6)) + _chunk(b"IEND", b"")


def decode_png(png: bytes) -> np.ndarray:
    """The PNG back to (h, w, 2) pixels, top row first (tests, and the server's own check)."""
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat = 8, b""
    w = h = 0
    while pos < len(png):
        (n,) = struct.unpack(">I", png[pos:pos + 4])
        kind, body = png[pos + 4:pos + 8], png[pos + 8:pos + 8 + n]
        if kind == b"IHDR":
            w, h = struct.unpack(">II", body[:8])
        elif kind == b"IDAT":
            idat += body
        pos += 12 + n
    raw = np.frombuffer(zlib.decompress(idat), np.uint8).reshape(h, 1 + w * 2)
    return raw[:, 1:].reshape(h, w, 2)


# ---------------------------------------------------------------------------------------------------------- bundle
SMALL_NPY = 4096  # origin.npy, resolution_m.npy: a header and a few floats


def _npz_check(blob: bytes) -> tuple:
    """The grid's shape, from the three arrays' headers and uncompressed sizes inside ``grid.npz`` (the bytes already
    read and hashed), before anything is expanded: ``data`` a 2-D integer array of 1-2 byte cells within the cell cap,
    ``origin`` three floats, ``resolution_m`` one float."""
    try:
        with zipfile.ZipFile(io.BytesIO(blob)) as z:
            heads = {}
            for name, limit in (("data.npy", CELL_CAP * 2 + SMALL_NPY), ("origin.npy", SMALL_NPY),
                                ("resolution_m.npy", SMALL_NPY)):
                if z.getinfo(name).file_size > limit:
                    raise SiteMapRefused(f"grid_member_too_large:{name}")
                with z.open(name) as f:
                    version = np.lib.format.read_magic(f)
                    read = (np.lib.format.read_array_header_1_0 if version == (1, 0)
                            else np.lib.format.read_array_header_2_0)
                    shape, _fortran, dtype = read(f)
                heads[name] = (tuple(int(v) for v in shape), np.dtype(dtype))
    except (OSError, KeyError, ValueError, zipfile.BadZipFile) as err:
        if isinstance(err, SiteMapRefused):
            raise
        raise SiteMapRefused(f"grid_unreadable:{type(err).__name__}") from err
    shape, dtype = heads["data.npy"]
    if len(shape) != 2 or not all(shape) or shape[0] * shape[1] > CELL_CAP or dtype.kind not in "iu" \
            or dtype.itemsize > 2:
        raise SiteMapRefused(f"grid_shape:{shape}:{dtype}")
    oshape, odtype = heads["origin.npy"]
    rshape, rdtype = heads["resolution_m.npy"]
    if oshape != (3,) or rshape not in ((), (1,)) or odtype.kind != "f" or rdtype.kind != "f":
        raise SiteMapRefused("grid_form")
    return shape


def _read_capped(path: Path, budget: int) -> bytes:
    """At most ``budget`` bytes: a file that grew past it since its stat is refused, never read to its end."""
    with open(path, "rb") as f:
        body = f.read(budget + 1)
    if len(body) > budget:
        raise SiteMapRefused("bundle_too_large")
    return body


def read_bundle(folder, expected_map_id: str | None = None) -> tuple:
    """``(map_id, data, origin, resolution_m)`` of a ``slam_map_bundle/1`` folder: sizes capped first, every file read
    once (capped), hashed and parsed from the same bytes; an unrotated origin and an extent the page can draw."""
    from forklift_core.localization import slam_map as sm

    folder = Path(folder)
    names = ("manifest.json", *sm.BUNDLE_FILES)
    try:
        sizes = [os.stat(folder / n).st_size for n in names]
    except OSError as err:
        raise SiteMapRefused(f"bundle_file_missing:{type(err).__name__}") from err
    if sum(sizes) > BYTES_CAP:
        raise SiteMapRefused(f"bundle_too_large:{sum(sizes)}")
    raw, budget = {}, BYTES_CAP
    try:
        for n in names:
            # the manifest is parsed holding the GIL: its own small cap keeps the parse short (Codex impl r2 P2-2)
            raw[n] = _read_capped(folder / n, min(budget, MANIFEST_CAP) if n == "manifest.json" else budget)
            budget -= len(raw[n])
        manifest = json.loads(raw["manifest.json"].decode("utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as err:
        if isinstance(err, SiteMapRefused):
            raise
        raise SiteMapRefused(f"manifest_unreadable:{type(err).__name__}") from err
    if not isinstance(manifest, dict) or manifest.get("format") != sm.FORMAT or not isinstance(manifest.get("files"), dict):
        raise SiteMapRefused("not_a_bundle")
    hashes = {n: hashlib.sha256(raw[n]).hexdigest() for n in sm.BUNDLE_FILES}
    if hashes != manifest["files"]:
        raise SiteMapRefused("bundle_files")
    map_id = sm.map_id_of(hashes)
    if map_id != manifest.get("map_id") or (expected_map_id is not None and map_id != expected_map_id):
        raise SiteMapRefused("map_id")
    shape = _npz_check(raw["grid.npz"])
    try:
        # exactly the members checked above, by their full names (np.load's z["data"] would prefer a "data" member
        # beside "data.npy"; Codex impl r2 P2-1)
        with zipfile.ZipFile(io.BytesIO(raw["grid.npz"])) as z:
            def member(name):
                with z.open(name) as f:
                    return np.lib.format.read_array(f, allow_pickle=False)

            data = np.asarray(member("data.npy"), np.int8)
            origin = tuple(float(v) for v in member("origin.npy"))
            res = float(np.asarray(member("resolution_m.npy")).reshape(-1)[0])
    except (OSError, ValueError, KeyError, TypeError, IndexError, zipfile.BadZipFile) as err:
        raise SiteMapRefused(f"grid_unreadable:{type(err).__name__}") from err
    if (data.ndim != 2 or data.shape != shape or len(origin) != 3 or not all(map(math.isfinite, origin))
            or not (math.isfinite(res) and res > 0)):
        raise SiteMapRefused("grid_form")
    if abs(origin[2]) > 1e-9:
        raise SiteMapRefused("rotated_origin")
    # the page draws metre lines over the map and runs teleop in the same frame loop: a far origin or a huge extent
    # would never finish a frame (Codex impl r1 P2-5)
    h, w = data.shape
    if not (RES_RANGE_M[0] <= res <= RES_RANGE_M[1]) or max(abs(origin[0]), abs(origin[1])) > EXTENT_M \
            or max(w, h) * res > EXTENT_M:
        raise SiteMapRefused("extent")
    return map_id, data, origin, res


def _pose3(v) -> tuple:
    if not (isinstance(v, (list, tuple)) and len(v) == 3
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)):
        raise SiteMapRefused("start_pose")
    return tuple(float(x) for x in v)


def _site_map(map_id, data, origin, res, *, registration_id, start_pose, label, source) -> SiteMap:
    h, w = data.shape
    return SiteMap(map_id=map_id, registration_id=registration_id, start_pose=_pose3(start_pose),
                   origin_m=(origin[0], origin[1]), resolution_m=res, width=int(w), height=int(h),
                   png=encode_png(data), label=label, source=source)


def load_check(folder, start_pose) -> SiteMap:
    """A bundle named for a format/display check (``--map-bundle`` / ``--map-start``): not the site's map."""
    map_id, data, origin, res = read_bundle(folder)
    return _site_map(map_id, data, origin, res, registration_id=None, start_pose=start_pose, label=LABEL_CHECK,
                     source="check")


def load_site(bundle_root) -> SiteMap:
    """The operating site the real runs use: the pointer, its registry row (the pointer's site record, the real
    encoder model) and bundle, all under the registry's shared lock taken without waiting."""
    import yaml

    from forklift_core.live import real_site as rs
    from forklift_core.live import site_pointer as sp

    if not bundle_root:
        raise SiteMapRefused("no_bundle_root")
    root = Path(os.path.realpath(bundle_root))
    registry = root / sp.REGISTRY
    try:
        lock = open(str(registry) + ".lock", "rb")  # noqa: SIM115 -- held for the whole read
    except OSError as err:
        raise SiteMapRefused("no_registry") from err
    with lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError as err:
            raise SiteMapRefused("registration_in_progress") from err
        try:
            if os.path.lexists(root / sp.PENDING):
                raise SiteMapRefused("registration_pending")
            try:
                pointer = sp.read_pointer(root)
            except ValueError as err:
                raise SiteMapRefused("no_pointer") from err
            if os.path.realpath(pointer["registry"]) != str(registry) \
                    or os.path.realpath(pointer["bundle_root"]) != str(root):
                raise SiteMapRefused("pointer_paths")
            try:
                book = yaml.safe_load(registry.read_bytes().decode("utf-8"))
                row = rs._registry_module().lookup_site(book, pointer["site_record_sha256"],  # noqa: SLF001
                                                        rs.REAL_ENCODER_MODEL)
            except (OSError, UnicodeDecodeError, yaml.YAMLError, ValueError, KeyError, TypeError, AttributeError,
                    rs.SiteRefused) as err:
                raise SiteMapRefused("registry_unreadable") from err
            if row is None:
                raise SiteMapRefused("no_registry_row")
            # the pointer, the live row and the files it names are one registration, as a real run checks it
            # (site_pointer.pointer_refusal; Codex impl r1 P2-3): its id, its map, the S10-A and site record bytes
            try:
                file_sha = {k: hashlib.sha256(_read_capped(Path(pointer[k]), 1 << 20)).hexdigest()
                            for k in ("s10a", "site_record")}
            except OSError as err:
                raise SiteMapRefused("pointer_files_unreadable") from err
            refused = sp.pointer_refusal(
                pointer, row=row, live_row=row, s10a_sha256=file_sha["s10a"],
                site_record_sha256=file_sha["site_record"],
                paths=SimpleNamespace(s10a=pointer["s10a"], site_record=pointer["site_record"], registry=registry,
                                      bundle_root=root))
            if refused:
                raise SiteMapRefused(f"pointer_row:{','.join(refused)}")
            folder = (root / str(row.get("folder"))).resolve()
            if folder.parent != root:
                raise SiteMapRefused("row_folder_outside_root")
            map_id, data, origin, res = read_bundle(folder, expected_map_id=row["map_id"])
            return _site_map(map_id, data, origin, res, registration_id=str(pointer["registration_id"]),
                             start_pose=row.get("start_pose"), label=LABEL_SITE, source="site")
        finally:
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


def rear_offset_from(vehicle_path) -> float:
    """base_link ahead of the rear axle, from the vehicle settings' chassis URDF (the survey build's own rule)."""
    import yaml

    from forklift_core.live.real_run import chassis_reference

    vpath = Path(vehicle_path).resolve()
    vdata = yaml.safe_load(vpath.read_bytes().decode("utf-8"))
    urdf = ((vpath.parent / vdata["chassis_model"]).resolve().parent / "forklift.urdf").read_bytes()
    _tip, rear_offset, _carriage = chassis_reference(urdf)
    return float(rear_offset)


class SiteMapLoader:
    """Runs ``load`` once in a daemon thread; ``on_ready(site)`` there when it gives a map. Its outcome -- the map or
    the refusal -- is one event for the bridge's cycle to drain (``take_events``): a note, a console event, a record
    row. Nothing here ever blocks the caller."""

    def __init__(self, load, on_ready) -> None:
        self._load, self._on_ready = load, on_ready
        self._events: queue.SimpleQueue = queue.SimpleQueue()
        self.site: SiteMap | None = None
        self.refused: str | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="teleop-site-map", daemon=True)
        self._thread.start()

    def join(self, timeout: float | None = None) -> None:
        if self._thread is not None:
            self._thread.join(timeout)

    def _run(self) -> None:
        try:
            site = self._load()
            self._on_ready(site)
            self.site = site
            self._events.put({"t": "site_map", "loaded": True, "map_id": site.map_id, "label": site.label,
                              "source": site.source, "registration_id": site.registration_id})
        except Exception as exc:  # noqa: BLE001 -- display only: any failure is no map and one warning
            self.refused = str(exc) if isinstance(exc, SiteMapRefused) else f"{type(exc).__name__}: {exc}"
            self._events.put({"t": "site_map", "loaded": False, "why": self.refused})

    def take_events(self) -> list:
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out
