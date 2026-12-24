"""The console hub's survey -> map -> drive flow (docs/plans/2026-12-22-drive-to-spot.md D7, PR-E).

Two teleop variants and one background build, all from the console's buttons; the operating registry and
``current_site.json`` are never touched.

- **Variants** of the teleop mode (not new modes): ``{"kind": "survey", "name": N}`` starts the teleop console with
  ``--survey N --site-record R --survey-socket S --bundle-root ROOT`` (the hub's own settings: one site), and with
  ``"explore": true`` also ``--survey-explore --start-explorer`` (the bridge starts the explorer beside itself and ends
  it with the mode; the hand part to M3 stays); with ``"finish": true`` the map is made without anybody pressing: the
  bridge ends the record once the explorer is back (``--survey-finish``), the hub builds the record that ended (its
  ``_finish_loop``), and ``"title"`` is the name a person gave the map (``hub_maps.py``); ``{"kind": "drive"}`` with ``--drive-map ROOT/drive_map.json
  --bundle-root ROOT``. The arguments go to the child as one JSON list in ``CONSOLE_HUB_TELEOP_ARGS`` (no word
  splitting); a plain teleop request has none.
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

from forklift_core.live.survey_record import NAME, closed, survey_complete  # noqa: E402
from forklift_core.survey import drive_map_file as dmf  # noqa: E402
from hub_maps import clean_title  # noqa: E402

FOLDER = re.compile(r"(?P<name>[A-Za-z0-9][A-Za-z0-9_.-]{0,47})_s(?P<n>[1-9][0-9]{0,5})")
TAIL = 8
LINE_MAX = 400  # characters of one shown output line
RESULT_MAX = 1 << 20  # bytes of one result line kept
ENVIRONMENT = 3  # the build's exit code for what is not the survey's: docker, a timeout, the disk
BUILD_TRIES = 2  # about two minutes each; past them the page's [다시 만들기]
PIPE_GRACE_S = 10.0  # after the build's parent ended, its pipes must close within this, or its group is ended


def group_alive(pgid: int) -> bool:
    """Any process left in the process group ``pgid``."""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True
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


_DM_CACHE: dict = {}
DM_RECHECK_S = 5.0  # the status is pushed on every change: the drive map is read again at most this often


def drive_map_id(cfg: SurveyConfig) -> str | None:
    """The id of the map the drive mode is on; None without one that reads."""
    try:
        got = json.loads(cfg.drive_map.read_text(encoding="utf-8")).get("map_id")
        return got if isinstance(got, str) else None
    except (OSError, ValueError, AttributeError):
        return None


def drive_map_problem(cfg: SurveyConfig, *, cached: bool = False) -> str | None:
    """None when ``ROOT/drive_map.json`` reads and is its report's (the client's own reader). ``cached``: the last
    answer for the same file (size, mtime) within ``DM_RECHECK_S`` (the hub's pushed status; a switch reads it anew)."""
    import goto_drive

    try:
        st = cfg.drive_map.stat()
    except OSError:
        return "no_drive_map"
    key = (str(cfg.drive_map), st.st_size, st.st_mtime_ns)
    hit = _DM_CACHE.get(key)
    if cached and hit is not None and time.monotonic() - hit[0] < DM_RECHECK_S:
        return hit[1]
    try:
        goto_drive.read_drive_map(cfg.drive_map)
        problem = None
    except (OSError, ValueError) as exc:
        problem = f"drive_map_refused:{exc}"
    _DM_CACHE.clear()
    _DM_CACHE[key] = (time.monotonic(), problem)
    return problem


def drive_map_names(cfg: SurveyConfig) -> dict:
    """``{folder, build, map_id}`` of the map the drive mode starts on, for the list to mark it; empty without one."""
    try:
        meta = json.loads(cfg.drive_map.read_text(encoding="utf-8"))
        return {"folder": meta.get("folder"), "build": meta.get("build"), "map_id": meta.get("map_id")}
    except (OSError, ValueError, AttributeError):
        return {}


def registered(cfg: SurveyConfig) -> dict | None:
    """``{map_id, pending}`` of the site the operating run drives on, to tell the page whether places marked on the drive map are
    its places too; None without one. ``pending``: a registration is under way, the map is about to change. For the page alone:
    the run judges it under the registry's lock."""
    from forklift_core.live import site_pointer

    root = Path(cfg.bundle_root)
    try:
        map_id = site_pointer.read_pointer(root)["map_id"]
    except ValueError:
        map_id = None
    pending = (root / site_pointer.PENDING).exists()
    return {"map_id": map_id, "pending": pending} if map_id or pending else None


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
                str(cfg.survey_socket), "--bundle-root", root,
                *(["--survey-explore", "--start-explorer"] if variant.get("explore") is True else []),
                *(["--survey-finish"] if variant.get("explore") is True and variant.get("finish") is True else [])], None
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
        return {"kind": "survey", "name": variant.get("name"),
                **{key: True for key in ("explore", "finish") if variant.get(key) is True},
                **({"title": title} if (title := clean_title(variant.get("title"))) else {})}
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


# The build as the page tells it: what ends each stage in the runner's own words (real_survey_build.sh's progress).
STAGES = ("first", "mask", "final", "check")
SAID = {"first": "지도를 한 번 그려 봄", "mask": "지나가던 것을 지움", "final": "지도를 다시 그림", "check": "차 자리를 찾을 수 있는지 봄"}
STAGE_ENDS = (("first BUILD ", "mask"), ("mask exit ", "final"), ("final BUILD ", "check"))


def stage_after(stage: str, line: str) -> str:
    """The stage once the runner has said ``line``; never an earlier one."""
    for said, following in STAGE_ENDS:
        if line.startswith(said) and STAGES.index(following) > STAGES.index(stage):
            return following
    return stage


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
        self._stop = False
        self.on_end = None  # called once a build is over, however it ended

    @property
    def busy(self) -> bool:
        return self.reserved or (self._task is not None and not self._task.done())

    def folder_refusal(self, folder, current_survey: str | None = None) -> str | None:
        """Why the survey folder ``folder`` (a name under the root) cannot be built now, or None -- the cheap checks;
        ``complete`` reads the record. ``current_survey``: the folder the running survey child records into (its own
        start line; "" before it came): then only that folder may be built -- building another would close the
        survey under way unfinished (Codex E r2 P1-2, r3 P1-3)."""
        if (why := self.cfg.survey_problem()) is not None:
            return why
        m = FOLDER.fullmatch(folder) if isinstance(folder, str) else None
        if m is None:
            return "bad_survey_folder"
        path = Path(self.cfg.bundle_root) / folder
        if not path.is_dir():
            return "no_survey_folder"
        if current_survey is not None and folder != current_survey:
            return "not_current_survey"
        if self.busy:
            return "building"
        return None

    async def complete(self, folder: str) -> bool:
        """The record closed cleanly ([조사 끝] and its stop): read off the event loop (the record is ~150 MB and is
        hashed whole; Codex E r2 P1-1)."""
        path = Path(self.cfg.bundle_root) / folder / "survey.jsonl"
        return (await asyncio.to_thread(lambda: survey_complete(path))) is not None

    async def closed(self, folder: str) -> bool:
        """The recorder is done with the record, cleanly or not: the build ends one that is not (``finish_cut``)."""
        path = Path(self.cfg.bundle_root) / folder / "survey.jsonl"
        return await asyncio.to_thread(lambda: closed(path))

    def ok_written(self, folder: str) -> bool:
        """The clean end's marker is there (its hash is ``complete``'s to check)."""
        return (Path(self.cfg.bundle_root) / folder / "survey.jsonl.ok").exists()

    def argv(self, folder: str) -> list:
        return [*self.cfg.build_cmd, "all", str(Path(self.cfg.bundle_root) / folder), "--site-layout",
                str(self.cfg.site_layout)]

    def start(self, folder: str) -> None:
        self.state = {"state": "running", "folder": folder, "started": time.time(), "tail": [], "exit": None,
                      "reason": None}
        self._stage(STAGES[0])
        self.result = None
        self._stop = False
        self._task = asyncio.get_running_loop().create_task(self._run(folder))
        self.reserved = False
        self._changed()

    def _stage(self, name: str) -> None:
        """Which of ``steps`` runs (1 the first), its sentence and since when."""
        if self.state.get("stage") != name:
            self.state.update(stage=name, stage_text=SAID[name], step=STAGES.index(name) + 1, steps=len(STAGES),
                              stage_started=time.time())

    async def _run(self, folder: str) -> None:
        """The build to its end, whatever happens: an error of the hub's own (a pipe, a report it cannot read) ends
        the build's group before the state says failed (Codex E r2 P2-7)."""
        try:
            await self._run_build(folder)
        except Exception as exc:  # noqa: BLE001 -- every hub-side error ends as a failed build, the group ended first
            await self._end_group()
            self.state.update(state="failed", reason=f"hub_build_error:{type(exc).__name__}: {exc}")
            self.result = {"drivable": False, "folder": folder, "build": None, "warnings": [],
                           "refusals": [{"what": "hub_build_error", "fix": "rebuild"}]}
            self._changed()
        finally:
            self.proc = None
            if self.on_end is not None:
                self.on_end()

    async def _run_build(self, folder: str) -> None:
        tail: collections.deque = collections.deque(maxlen=TAIL)
        out_lines: collections.deque = collections.deque(maxlen=64)
        env = dict(os.environ, VENV_PY=self.cfg.build_python, PYTHONUNBUFFERED="1")
        try:
            self.proc = await asyncio.create_subprocess_exec(
                *self.argv(folder), stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE, env=env, start_new_session=True, cwd=str(REPO))
        except OSError as exc:
            self.state.update(state="failed", exit=None, reason=f"build_not_started:{exc}")
            self.result = {"drivable": False, "folder": folder, "build": None, "warnings": [],
                           "refusals": [{"what": "build_not_started", "fix": "rebuild"}]}
            self._changed()
            return
        if self._stop:  # the hub stopped while the process was being made (Codex E r2 P2-6)
            await self._end_group()

        async def pump(stream, sink, show):
            # read in chunks, not lines: a line past the reader's limit would raise (Codex E r2 P2-7); a shown
            # (stderr) line is cut at LINE_MAX characters, a result (stdout) line kept whole up to RESULT_MAX bytes
            # (Codex E r3 P2-4)
            cap = LINE_MAX if show else RESULT_MAX
            buf = b""
            while True:
                chunk = await stream.read(1 << 16)
                if not chunk:
                    break
                buf += chunk
                *lines, buf = buf.split(b"\n")
                if len(buf) > RESULT_MAX:  # an endless line: keep its end only
                    buf = buf[-RESULT_MAX:]
                for raw in lines:
                    sink.append(raw.decode("utf-8", "replace").rstrip()[-cap:])
                    if show:
                        self._stage(stage_after(self.state["stage"], sink[-1]))
                if lines and show:
                    self.state["tail"] = list(sink)
                    self._changed()
            if buf:
                sink.append(buf.decode("utf-8", "replace").rstrip()[-cap:])
                if show:
                    self.state["tail"] = list(sink)

        pumps = asyncio.ensure_future(asyncio.gather(pump(self.proc.stderr, tail, True),
                                                     pump(self.proc.stdout, out_lines, False)))
        # Process.wait() also waits for the pipes: the parent's exit is read from returncode, so a child of its own
        # still holding the pipes is ended with the group (Codex E r3 P2-7)
        while self.proc.returncode is None and not pumps.done():
            await asyncio.wait({pumps}, timeout=0.2)
        if not pumps.done():
            try:
                await asyncio.wait_for(asyncio.shield(pumps), PIPE_GRACE_S)
            except asyncio.TimeoutError:
                await self._end_group()
                with contextlib.suppress(asyncio.TimeoutError):
                    await asyncio.wait_for(pumps, 5.0)
        code = await self.proc.wait()
        if group_alive(self.proc.pid):
            await self._end_group()
        line = {}
        for raw in reversed(out_lines):
            with contextlib.suppress(ValueError):
                got = json.loads(raw)
                if isinstance(got, dict):
                    line = got
                    break
        k = build_number(line)
        path = Path(self.cfg.bundle_root) / folder
        if self._stop:
            result = {"drivable": False, "folder": folder, "build": None, "warnings": [],
                      "refusals": [{"what": "build_stopped", "fix": "rebuild"}]}
        elif k is None:
            result = {"drivable": False, "folder": folder, "build": None,
                      "refusals": [{"what": line.get("reason") or "no_report", "fix": line.get("fix") or "rebuild"}],
                      "warnings": []}
        else:
            result = await asyncio.to_thread(dmf.judge_build, path, k, self.read_bundle)
            if not result["drivable"] and result["report"] is None and line.get("reason"):
                result["refusals"] = [{"what": line["reason"], "fix": line.get("fix") or "rebuild"}]
        if code == ENVIRONMENT and not result["drivable"] and not self._stop and self.state.get("tries", 1) < BUILD_TRIES:
            # a container that did not start, a reply that did not come: nothing of the survey -- once more by itself
            print(f"survey build of {folder} stopped ({line.get('reason')}): once more", file=sys.stderr, flush=True)
            self.state.update(tries=self.state.get("tries", 1) + 1, first_reason=line.get("reason"), tail=[])
            self._stage(STAGES[0])
            self._changed()
            return await self._run_build(folder)
        self.result = result
        self.state.update(state="done", exit=code, reason=line.get("reason"),
                          elapsed_s=time.time() - self.state["started"])
        self._changed()

    async def _end_group(self) -> None:
        """SIGTERM to the build's group, SIGKILL past the limit -- the group, not just the parent (a parent that
        ended first can leave its children; Codex E r3 P2-7). Polled: Process.wait() would also wait for pipes a
        left child still holds."""
        p = self.proc
        if p is None or (p.returncode is not None and not group_alive(p.pid)):
            return

        async def gone(limit_s):
            end = time.monotonic() + limit_s
            while time.monotonic() < end:
                if p.returncode is not None and not group_alive(p.pid):
                    return True
                await asyncio.sleep(0.1)
            return False

        with contextlib.suppress(ProcessLookupError):
            os.killpg(p.pid, signal.SIGTERM)
        if not await gone(self.cfg.build_stop_s):
            with contextlib.suppress(ProcessLookupError):
                os.killpg(p.pid, signal.SIGKILL)
            await gone(5.0)

    def status(self) -> dict:
        return {"build": None if self.state is None else dict(self.state, result=self.result)}

    async def stop(self) -> None:
        """The build ended with the hub (its shutdown): asked to stop even before its process exists (Codex E r2
        P2-6), the group ended, the task awaited."""
        t = self._task
        if t is None or t.done():
            return
        self._stop = True
        await self._end_group()
        with contextlib.suppress(asyncio.CancelledError, asyncio.TimeoutError, Exception):
            await asyncio.wait_for(asyncio.shield(t), self.cfg.build_stop_s + 10.0)
        await self._end_group()  # a process made after the first look
