"""The maps the console hub offers to drive on: every survey folder under the bundle root whose newest build is drivable, with
the name a person gave it and its picture (docs/design/2026-12-24-console-prototype/README.md).

- **The list** is judged as the last build is (``drive_map_file.judge_build``), off the event loop, each report once: a
  report's bytes never change after its build. The newest first, at most ``SHOWN``.
- **The name** a person reads is kept beside the maps in ``ROOT/map_titles.json``, never in a survey folder: a folder's own
  name is letters and digits only, and the build compares what lies in it.
- **The picture** is the teleop page's own (``teleop_site_map.encode_png``: rows top = highest y), made when the map is
  judged and served by the hub, so a map can be looked at before anything is started on it."""

from __future__ import annotations

import asyncio
import json
import math
import os
import re
import tempfile
from pathlib import Path

from forklift_core.survey import drive_map_file as dmf

SHOWN = 20
LOOKED_AT = 60  # folders judged at most: the newest
TITLES = "map_titles.json"
TITLE_MAX = 40
URL_PREFIX = "/hub/map/"
REPORT = re.compile(r"site_survey_b([1-9][0-9]*)\.json")


def unseen_of(folder: Path, start) -> list | None:
    """The places the explorer left out of this survey (``explorer_child.unseen_path``) in the map's frame, ``[]`` when it
    saw all; None when nobody counted them (a survey by hand, an older one)."""
    try:
        rows = json.loads((folder.parent / f"{folder.name}_unseen.json").read_text(encoding="utf-8"))["unseen"]
        x, y, yaw = (float(v) for v in start)
        c, s = math.cos(yaw), math.sin(yaw)
        return [{"at": [round(x + c * u["at"][0] - s * u["at"][1], 2), round(y + s * u["at"][0] + c * u["at"][1], 2)],
                 "size_m": float(u["size_m"]), "why": str(u["why"])} for u in rows]
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return None


def explored_of(folder: Path, start) -> dict | None:
    """How the explorer of this survey ended (its report's word) and, where it did not come home, where the truck stood
    in the map's frame: ``{"end", "ended_by"?, "at"?}`` (``ended_by``: what ended its exploring); None for a survey by hand or an older one. The map is as good without."""
    try:
        kept = json.loads((folder.parent / f"{folder.name}_unseen.json").read_text(encoding="utf-8"))
        out = {"end": str(kept["end"]), **({"ended_by": kept["ended_by"]} if isinstance(kept.get("ended_by"), str) else {})}
        if out["end"] not in ("complete", "partial"):
            (x, y, yaw), (u, v) = (float(a) for a in start), (float(a) for a in kept["stood"])
            c, s = math.cos(yaw), math.sin(yaw)
            out["at"] = [round(x + c * u - s * v, 2), round(y + s * u + c * v, 2)]
        return out
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return None


def clean_title(title) -> str | None:
    """A name as it is kept: one line, at most ``TITLE_MAX`` characters; None when it is no text."""
    if not isinstance(title, str):
        return None
    return " ".join("".join(c if c.isprintable() else " " for c in title).split())[:TITLE_MAX].rstrip()


def encode_png(data) -> bytes:
    import teleop_site_map

    return teleop_site_map.encode_png(data)


class Maps:
    def __init__(self, root, folder_name: re.Pattern, read_bundle, changed, encode=encode_png) -> None:
        self.root, self.folder_name = Path(root), folder_name
        self.read_bundle, self.encode, self._changed = read_bundle, encode, changed
        self.entries: list[dict] = []
        self._judged: dict = {}  # (report path, size, mtime) -> the entry without its title, or None: not drivable
        self._pictures: dict[str, bytes] = {}  # map id -> PNG
        self._titles: dict | None = None
        self._lock = asyncio.Lock()

    # --- the list -----------------------------------------------------------------------------------------------------
    async def refresh(self) -> None:
        async with self._lock:
            entries = await asyncio.to_thread(self._scan)
            if entries != self.entries:
                self.entries = entries
                self._changed()

    def _scan(self) -> list[dict]:
        folders = []
        try:
            for folder in self.root.iterdir():
                if self.folder_name.fullmatch(folder.name) is None:
                    continue
                reports = []
                for p in folder.glob("site_survey_b*.json"):
                    if (m := REPORT.fullmatch(p.name)) is not None:
                        st = p.stat()
                        reports.append((int(m[1]), (str(p), st.st_size, st.st_mtime_ns)))
                if reports:
                    folders.append((max(key[2] for _k, key in reports), folder, sorted(reports, reverse=True)))
        except OSError:
            return self.entries  # the disk's word for now: the list as it was
        out: list[dict] = []
        for _t, folder, reports in sorted(folders, key=lambda f: f[0], reverse=True)[:LOOKED_AT]:
            for k, key in reports:  # the newest build that can be driven on
                if self._judged.get(key) is None:  # one that was no map is judged again: its bundle may have come since
                    self._judged[key] = self._judge(folder, k, key[2] / 1e9)
                if self._judged[key] is not None:
                    out.append(self._judged[key])
                    break
            if len(out) == SHOWN:
                break
        return out

    def _judge(self, folder: Path, k: int, made_at: float) -> dict | None:
        seen = []

        def read(path):
            seen.append(self.read_bundle(path))
            return seen[-1]

        r = dmf.judge_build(folder, k, read)
        if not r["drivable"]:
            return None
        unseen = unseen_of(folder, r["start_pose"])
        explored = explored_of(folder, r["start_pose"])
        out = {**({} if unseen is None else {"unseen": unseen}), **({} if explored is None else {"explored": explored}),
               "folder": r["folder"], "build": r["build"], "report_sha256": r["report_sha256"], "map_id": r["map_id"],
               "made_at": round(made_at, 1), "warnings": len(r["warnings"]), "picture": None}
        try:
            _map_id, data, origin, res = seen[-1]
            self._pictures[r["map_id"]] = self.encode(data)
            h, w = data.shape
            out["picture"] = {"url": f"{URL_PREFIX}{r['map_id']}.png", "origin_m": [float(origin[0]), float(origin[1])],
                              "resolution_m": float(res), "width": int(w), "height": int(h)}
        except (ValueError, TypeError, AttributeError, MemoryError):
            pass  # a map without its picture is still one to drive on
        return out

    def find(self, folder, build, report_sha256) -> dict | None:
        return next((e for e in self.entries if (e["folder"], e["build"], e["report_sha256"]) == (
            folder, build, report_sha256)), None)

    def picture(self, path: str) -> bytes | None:
        """The PNG ``path`` (a request's) names."""
        return self._pictures.get(path[len(URL_PREFIX):].removesuffix(".png"))

    def status(self) -> list[dict]:
        return [dict(e, title=self.title(e["folder"])) for e in self.entries]

    # --- the names ----------------------------------------------------------------------------------------------------
    def titles(self) -> dict:
        if self._titles is None:
            try:
                got = json.loads((self.root / TITLES).read_text(encoding="utf-8"))
                self._titles = {k: v for k, v in got.items() if isinstance(v, str)} if isinstance(got, dict) else {}
            except (OSError, ValueError):
                self._titles = {}
        return self._titles

    def title(self, folder) -> str | None:
        return self.titles().get(folder)

    def set_title(self, folder: str, title) -> str | None:
        """None when kept, else why not. An empty name takes the name away."""
        title = clean_title(title)
        if title is None:
            return "bad_title"
        if not isinstance(folder, str) or self.folder_name.fullmatch(folder) is None or not (self.root / folder).is_dir():
            return "no_survey_folder"
        if title == (self.title(folder) or ""):
            return None
        titles = {**self.titles(), folder: title}
        if not title:
            del titles[folder]
        tmp = None
        try:
            fd, tmp = tempfile.mkstemp(prefix=TITLES + ".", dir=self.root)
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(titles, f, ensure_ascii=False, indent=1)
            os.replace(tmp, self.root / TITLES)
        except OSError as exc:
            if tmp is not None:
                Path(tmp).unlink(missing_ok=True)
            return f"title_not_written:{exc}"
        self._titles = titles
        self._changed()
        return None
