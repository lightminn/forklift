"""The console hub's flash job on disk (docs/plans/2026-12-10-console-hub.md 7.4, 7.9): ``state.json``, the pinned
image, the attempt folders and the site's board record, with no hub types.

A job lives in ``<state-dir>/maintenance/``. While ``state.json`` is there the hub runs no console:
- ``waiting_dfu`` / ``writing`` / ``verified`` / ``failed``: every switch, revert, restart and the boot mode are refused;
- ``done`` / ``ended``: the boot mode is still refused (the hub comes up ``off``); an explicit mode request from the page
  archives the job and goes on.

The site's board is ``<state-dir>/board.json``, written only by ``--register-board`` / ``--replace-board``, or the env
pair ``CONSOLE_HUB_BOARD_SERIAL`` + ``CONSOLE_HUB_BOARD_LOCATION``; one of the pair alone, or a pair that disagrees with
``board.json``, is a problem that disables flashing.
"""

from __future__ import annotations

import json
import os
import secrets
import shutil
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

from forklift_core.live.firmware_flash import Location

ACTIVE = ("waiting_dfu", "writing", "verified", "failed")  # nothing but the flash job runs
CLOSED = ("done", "ended")  # a page mode request archives these
STAGES = ACTIVE + CLOSED
ENV_SERIAL, ENV_LOCATION = "CONSOLE_HUB_BOARD_SERIAL", "CONSOLE_HUB_BOARD_LOCATION"


_TYPES = {"job_id": str, "stage": str, "label": str, "identity": str, "sha256": str, "size": int, "serial": str,
          "location": dict, "write_started": bool, "prompt": bool, "attempts": int, "history": list,
          "step": (str, type(None)), "reason": (str, type(None)), "why": (str, type(None)),
          "mismatch": (str, type(None))}


def new_job_id() -> str:
    return secrets.token_hex(6)


@dataclass
class Job:
    job_id: str
    stage: str
    label: str
    identity: str
    sha256: str
    size: int
    serial: str  # the target, fixed when the job is created (Codex 3a r2 P1-1)
    location: dict  # Location.public()
    write_started: bool = False  # the job's, never reset by a retry (r2 P2-1)
    prompt: bool = False  # the BOOT0 prompt may show: the child stopped and the board's lock is free
    step: str | None = None
    reason: str | None = None
    why: str | None = None  # an ended job's why (the escape CLI)
    # another UID seen at the job's place (any check): no BOOT0 until the job's own board is seen there again
    mismatch: str | None = None
    attempts: int = 0
    created_at: float = field(default_factory=time.time)
    updated_at: float = field(default_factory=time.time)
    history: list = field(default_factory=list)  # earlier job ids of this maintenance (retries)

    def public(self) -> dict:
        return asdict(self)

    @property
    def target(self) -> Location:
        return Location.of(self.location)


def _fsync_dir(d: Path) -> None:
    fd = os.open(d, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_json(path: Path, data: dict) -> None:
    """temp -> fsync -> rename -> fsync of the folder."""
    tmp = path.with_name(f".{path.name}.tmp")
    with open(tmp, "w") as f:
        json.dump(data, f, indent=1, ensure_ascii=False)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    _fsync_dir(path.parent)


class Store:
    def __init__(self, state_dir: Path) -> None:
        self.root = Path(state_dir)
        self.dir = self.root / "maintenance"
        self.state = self.dir / "state.json"
        self.pin = self.dir / "fw.bin"
        self.board_file = self.root / "board.json"
        self.lock_file = self.root / "hub.lock"

    # --- the job --------------------------------------------------------------------------------------------------
    def load(self) -> Job | None:
        """The job on disk, or None. A state.json that does not read as a job is a failed job with no target: never a
        normal boot (7.4)."""
        new = self.root / "maintenance.new"
        if self.state.exists() and new.exists():  # a swap cut before the old job moved: that request never answered
            shutil.rmtree(new)
            _fsync_dir(self.root)
        if not self.state.exists() and (new / "state.json").exists():  # a swap cut between its two renames
            if self.dir.exists():
                shutil.rmtree(self.dir)
            os.replace(new, self.dir)
            _fsync_dir(self.root)
        if not self.state.exists():
            return None
        try:
            data = json.loads(self.state.read_text())
            if not isinstance(data, dict) or not {"stage", "write_started", "location", "serial"} <= data.keys():
                raise ValueError("missing fields")  # a missing write_started never defaults to False (r1 P2)
            job = Job(**data)
            for name, kind in _TYPES.items():  # a wrong type stops nothing later (r2 P2); bool is not an int here
                v = getattr(job, name)
                if not isinstance(v, kind) or (kind is not bool and isinstance(v, bool)):
                    raise ValueError(f"{name}: {v!r}")
            if job.stage not in STAGES:
                raise ValueError(f"stage {job.stage!r}")
            if Location.of(job.location) is None or not isinstance(job.write_started, bool):
                raise ValueError("location / write_started")
            return job
        except (OSError, ValueError, TypeError, KeyError) as exc:
            return Job(job_id="corrupt", stage="failed", label="", identity="", sha256="", size=0, serial="",
                       location={"controller": "", "chain": ""}, write_started=True, step="state",
                       reason=f"state 파일 손상: {exc}")

    def save(self, job: Job) -> None:
        job.updated_at = time.time()
        fresh = not self.dir.exists()
        self.dir.mkdir(parents=True, exist_ok=True)
        if fresh:
            _fsync_dir(self.root)
        write_json(self.state, job.public())

    def replace(self, job: Job, pin_src: Path) -> None:
        """A new job (with its pin) in place of a closed one, a state file on disk at every step: built in
        ``maintenance.new``, the old folder archived, the new one renamed in; ``load`` finishes a half-done swap."""
        new = self.root / "maintenance.new"
        shutil.rmtree(new, ignore_errors=True)
        self.root.mkdir(parents=True, exist_ok=True)
        new.mkdir()
        os.replace(pin_src, new / "fw.bin")
        job.updated_at = time.time()
        write_json(new / "state.json", job.public())
        _fsync_dir(self.root)
        if self.dir.exists():
            self.archive()
        os.replace(new, self.dir)
        _fsync_dir(self.root)

    def begin(self) -> None:
        """A new maintenance: an old (closed) one is archived first, so the folder starts empty."""
        if self.dir.exists():
            self.archive()
        self.root.mkdir(parents=True, exist_ok=True)
        self.dir.mkdir()
        _fsync_dir(self.root)

    def archive(self) -> Path | None:
        """Move the maintenance folder to ``history/<time>-<job>`` (kept as the record)."""
        if not self.dir.exists():
            return None
        try:  # the id only: load() would also tidy maintenance.new, which replace() is building (r3)
            job_id = str(json.loads(self.state.read_text()).get("job_id", "none"))
        except (OSError, ValueError, AttributeError):
            job_id = "none"
        job_id = "".join(c for c in job_id if c.isalnum() or c in "-_")[:32] or "none"
        hist = self.root / "history"
        hist.mkdir(parents=True, exist_ok=True)
        dest = hist / f"{time.strftime('%Y%m%dT%H%M%S')}-{job_id}"
        n = 0
        while dest.exists():
            n += 1
            dest = dest.with_name(f"{dest.name}.{n}")
        shutil.move(str(self.dir), dest)
        _fsync_dir(self.root)
        return dest

    def attempt_dir(self, job: Job) -> Path:
        return self.dir / f"attempt-{job.attempts:02d}-{job.job_id}"

    # --- the site's board -----------------------------------------------------------------------------------------
    def board(self) -> dict | None:
        try:
            data = json.loads(self.board_file.read_text())
        except FileNotFoundError:
            return None
        except (OSError, ValueError) as exc:
            return {"problem": f"board.json 손상: {exc}"}
        if not isinstance(data, dict) or not isinstance(data.get("serial"), str) or not data["serial"]:
            return {"problem": "board.json 에 serial 없음"}
        if Location.of(data.get("location")) is None:
            return {"problem": "board.json 에 location 없음"}
        return data

    def write_board(self, serial: str, location: Location, *, replace: bool) -> dict:
        if not serial:
            raise ValueError("보드 UID 가 비어 있음")
        old = self.board()
        if old is not None and not replace:
            raise FileExistsError("board.json 이 이미 있음 (--replace-board)")
        data = {"serial": serial, "location": location.public(), "registered_at": time.time()}
        if old is not None:
            data["replaced"] = old
        self.root.mkdir(parents=True, exist_ok=True)
        write_json(self.board_file, data)
        return data


def site_board(store: Store, env: dict) -> tuple[tuple[str, Location] | None, str | None]:
    """The site's board (serial, location), or why flashing is off. The env pair stands for board.json; one of the pair
    alone, or a pair that disagrees with board.json, is refused (Codex 3a r2 P1-1)."""
    s, loc = env.get(ENV_SERIAL) or None, env.get(ENV_LOCATION) or None
    rec = store.board()
    if rec is not None and "problem" in rec:
        return None, rec["problem"]
    from_file = None if rec is None else (rec["serial"], Location.of(rec["location"]))
    if (s is None) != (loc is None):
        return None, f"{ENV_SERIAL} 와 {ENV_LOCATION} 중 하나만 있음"
    from_env = None
    if s is not None:
        ctrl, sep, chain = loc.rpartition(":")
        if not sep or not ctrl or not chain:
            return None, f"{ENV_LOCATION} 는 <controller>:<chain> 꼴"
        from_env = (s, Location(ctrl, chain))
    if from_env and from_file and from_env != from_file:
        return None, "환경 변수의 보드와 board.json 이 다름"
    got = from_env or from_file
    if got is None:
        return None, "등록된 보드 없음 (console_hub.py --register-board)"
    return got, None


def on_restart(job: Job) -> Job:
    """The stage a restarted hub resumes (7.4): writing -> waiting_dfu with write_started kept; verified stays (the hub
    checks the app first)."""
    if job.stage == "writing":
        job.stage, job.step, job.reason = "waiting_dfu", "restart", "쓰는 중 허브가 다시 켜짐: 다시 굽습니다"
    if job.stage == "waiting_dfu":
        job.prompt = False  # the watcher shows BOOT0 again once the board's lock is free
    return job
