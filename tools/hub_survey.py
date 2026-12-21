"""The console hub's survey -> map -> drive flow (docs/plans/2026-12-22-drive-to-spot.md D7, PR-E).

Two teleop variants and one background build, all from the console's buttons; the operating registry and
``current_site.json`` are never touched.

- **Variants** of the teleop mode (not new modes): ``{"kind": "survey", "name": N}`` starts the teleop console with
  ``--survey N --site-record R --survey-socket S --bundle-root ROOT`` (the hub's own settings: one site), ``{"kind":
  "drive"}`` with ``--drive-map ROOT/drive_map.json --bundle-root ROOT``. The arguments go to the child as one JSON
  list in ``CONSOLE_HUB_TELEOP_ARGS`` (no word splitting); a plain teleop request has none.
- **The build** of a survey folder the bridge closed cleanly (its ``.ok``: [조사 끝] and the end's stop -- a SIGTERM
  closes a survey unfinished, so the folder is checked *before* the hub stops the console): ``real_survey_build.py
  all FOLDER --site-layout L`` in its own process group, its progress (stderr) tailed, its last stdout JSON line
  read, and the build judged by its report (``survey.drive_map_file.judge_build``), never by the exit code.
- **The drive map**: a drivable build written as ``ROOT/drive_map.json`` (bound to its report) and the teleop console
  started on it, inside the hub's switch lock (a refused switch leaves the file and the variant as they were).
"""

from __future__ import annotations

import asyncio
import collections
import contextlib
import json
import os
import re
import signal
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "src", REPO / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from forklift_core.live.survey_record import NAME, survey_complete  # noqa: E402
from forklift_core.survey import drive_map_file as dmf  # noqa: E402

FOLDER = re.compile(r"(?P<name>[A-Za-z0-9][A-Za-z0-9_.-]{0,47})_s(?P<n>[1-9][0-9]{0,5})")
TAIL = 8
BUILD_STOP_S = 30.0  # SIGTERM to the build's group, then SIGKILL: the runner's EXIT trap removes its containers


@dataclass
class SurveyConfig:
    """The hub's survey settings (its CLI): one site record, its layout and the second scan socket."""
    bundle_root: Path
    site_record: Path | None = None
    survey_socket: str | None = None
    site_layout: Path | None = None
    build_cmd: list = field(default_factory=lambda: [sys.executable, str(REPO / "tools" / "real_survey_build.py")])
    build_python: str = sys.executable  # VENV_PY of the runner (its default is python3)
    build_stop_s: float = BUILD_STOP_S

    @property
    def drive_map(self) -> Path:
        return Path(self.bundle_root) / dmf.FILE

    def survey_problem(self) -> str | None:
        if self.site_record is None or self.survey_socket is None or self.site_layout is None:
            return "survey_not_configured"
        return None

    def site(self) -> dict | None:
        """The site record's name and zone, shown beside the survey name (the record is the hub's, one site)."""
        if self.site_record is None:
            return None
        from forklift_core.live.site_record import load_site_record

        try:
            r = load_site_record(self.site_record)
        except (OSError, ValueError):
            return {"site": None, "zone": None, "problem": "site_record_unreadable"}
        return {"site": r.site, "zone": [float(v) for v in r.zone], "problem": None}


def drive_map_problem(cfg: SurveyConfig) -> str | None:
    """None when ``ROOT/drive_map.json`` reads and is its report's (the client's own reader)."""
    import goto_drive

    if not cfg.drive_map.is_file():
        return "no_drive_map"
    try:
        goto_drive.read_drive_map(cfg.drive_map)
    except (OSError, ValueError) as exc:
        return f"drive_map_refused:{exc}"
    return None


def variant_args(cfg: SurveyConfig | None, variant) -> tuple[list | None, str | None]:
    """``(the teleop child's extra arguments, None)`` or ``(None, refusal)``."""
    if variant is None:
        return [], None
    if cfg is None:
        return None, "survey_not_configured"
    if not isinstance(variant, dict):
        return None, "unknown_variant"
    root = str(Path(cfg.bundle_root).resolve())
    if variant.get("kind") == "survey":
        name = variant.get("name")
        if not isinstance(name, str) or NAME.fullmatch(name) is None:
            return None, "bad_survey_name"
        if (why := cfg.survey_problem()) is not None:
            return None, why
        return ["--survey", name, "--site-record", str(Path(cfg.site_record).resolve()), "--survey-socket",
                str(cfg.survey_socket), "--bundle-root", root], None
    if variant.get("kind") == "drive":
        if (why := drive_map_problem(cfg)) is not None:
            return None, why
        return ["--drive-map", str(cfg.drive_map.resolve()), "--bundle-root", root], None
    return None, "unknown_variant"


def clean_variant(variant) -> dict | None:
    """The variant as the hub keeps and shows it (only its known keys)."""
    if not isinstance(variant, dict):
        return None
    if variant.get("kind") == "survey":
        return {"kind": "survey", "name": variant.get("name")}
    if variant.get("kind") == "drive":
        return {"kind": "drive"}
    return None


def build_number(line: dict) -> int | None:
    """``k`` of the build a result line names (its ``build`` folder ``b<k>``, else its report's name)."""
    for key, pat in (("build", r"b([0-9]+)"), ("report", r"site_survey_b([0-9]+)\.json")):
        v = line.get(key)
        if isinstance(v, str) and (m := re.fullmatch(pat, Path(v).name)):
            return int(m.group(1))
    return None


class Builder:
    """One background build at a time; ``status()`` for the hub's state, ``result`` the last finished judgement."""

    def __init__(self, cfg: SurveyConfig, changed, read_bundle=None) -> None:
        self.cfg, self._changed = cfg, changed
        if read_bundle is None:
            import teleop_site_map

            read_bundle = teleop_site_map.read_bundle
        self.read_bundle = read_bundle
        self.reserved = False  # between the build request's checks and its process (the console being stopped)
        self.state: dict | None = None
        self.result: dict | None = None
        self.proc = None
        self._task: asyncio.Task | None = None

    @property
    def busy(self) -> bool:
        return self.reserved or (self._task is not None and not self._task.done())

    def folder_refusal(self, folder) -> str | None:
        """Why the survey folder ``folder`` (a name under the root) cannot be built now, or None."""
        if (why := self.cfg.survey_problem()) is not None:
            return why
        if not isinstance(folder, str) or FOLDER.fullmatch(folder) is None:
            return "bad_survey_folder"
        path = Path(self.cfg.bundle_root) / folder
        if not path.is_dir():
            return "no_survey_folder"
        if survey_complete(path / "survey.jsonl") is None:
            return "survey_not_ended"  # [조사 끝] and its stop first: the console's close would leave it unfinished
        if self.busy:
            return "building"
        return None

    def argv(self, folder: str) -> list:
        return [*self.cfg.build_cmd, "all", str(Path(self.cfg.bundle_root) / folder), "--site-layout",
                str(self.cfg.site_layout)]

    def start(self, folder: str) -> None:
        self.state = {"state": "running", "folder": folder, "started": time.time(), "tail": [], "exit": None,
                      "reason": None}
        self.result = None
        self._task = asyncio.get_running_loop().create_task(self._run(folder))
        self.reserved = False
        self._changed()

    async def _run(self, folder: str) -> None:
        tail: collections.deque = collections.deque(maxlen=TAIL)
        out_lines: list = []
        env = dict(os.environ, VENV_PY=self.cfg.build_python, PYTHONUNBUFFERED="1")
        try:
            self.proc = await asyncio.create_subprocess_exec(
                *self.argv(folder), stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE, env=env, start_new_session=True, cwd=str(REPO))
        except OSError as exc:
            self.state.update(state="failed", exit=None, reason=f"build_not_started:{exc}")
            self.result = {"drivable": False, "folder": folder, "refusals": [{"what": "build_not_started",
                                                                             "fix": "rebuild"}], "warnings": []}
            self._changed()
            return

        async def pump(stream, sink, show):
            while True:
                raw = await stream.readline()
                if not raw:
                    return
                line = raw.decode("utf-8", "replace").rstrip()
                sink.append(line)
                if show:
                    self.state["tail"] = list(sink)
                    self._changed()

        await asyncio.gather(pump(self.proc.stderr, tail, True), pump(self.proc.stdout, out_lines, False))
        code = await self.proc.wait()
        line = {}
        for raw in reversed(out_lines):
            with contextlib.suppress(ValueError):
                got = json.loads(raw)
                if isinstance(got, dict):
                    line = got
                    break
        k = build_number(line)
        path = Path(self.cfg.bundle_root) / folder
        if k is None:
            result = {"drivable": False, "folder": folder, "build": None,
                      "refusals": [{"what": line.get("reason") or "no_report", "fix": line.get("fix") or "rebuild"}],
                      "warnings": []}
        else:
            result = dmf.judge_build(path, k, self.read_bundle)
            if not result["drivable"] and result["report"] is None and line.get("reason"):
                result["refusals"] = [{"what": line["reason"], "fix": line.get("fix") or "rebuild"}]
        self.result = result
        self.state.update(state="done", exit=code, reason=line.get("reason"), elapsed_s=time.time() - self.state["started"])
        self.proc = None
        self._changed()

    def status(self) -> dict:
        return {"build": None if self.state is None else dict(self.state, result=self.result)}

    async def stop(self) -> None:
        """The build's group stopped (the hub's own shutdown): SIGTERM, then SIGKILL past the limit."""
        p, t = self.proc, self._task
        if p is None or t is None or t.done():
            return
        with contextlib.suppress(ProcessLookupError):
            os.killpg(p.pid, signal.SIGTERM)
        try:
            await asyncio.wait_for(asyncio.shield(t), self.cfg.build_stop_s)
        except (asyncio.TimeoutError, Exception):
            with contextlib.suppress(ProcessLookupError):
                os.killpg(p.pid, signal.SIGKILL)
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await asyncio.wait_for(t, 5.0)
