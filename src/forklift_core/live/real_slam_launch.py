"""The operating SLAM bridge, one per autonomy run (docs/plans/2026-12-05-real-slam-bridge-launcher.md).

``start(prep, ...)`` runs ``forklift_ros.real_slam_bridge`` in a container with the very command the survey's L4 check
ran (``BRIDGE_SCRIPT``, which ``tools/real_survey_build.py`` takes as its ``L4_BRIDGE_SCRIPT``), on the run's own
inputs: the bundle and map of ``prep.site`` (the registry row the run prepared), the survey build's copy of the mapping
parameters (hashed against the row-checked report, then written to a file of this run's in its private runtime
folder, the one mounted), and
the laser the operating ``hello`` carries (``real_run.bridge_laser_xyz_yaw``). It returns once the bridge listens --
not once SLAM is up: slam_toolbox starts at the run's ``hello`` and the run's own start check judges it.
``Launch.socket`` is the run's ``slam_socket``. The container is created, started detached, and watched with
``docker wait`` (no attached CLI forwards a signal to it); ``close(launch)`` waits for the bridge to end by itself (it
ends when its one client closes), then stops it, keeps its log, removes it, the socket and parameter folders, and
releases the host lock; it never raises and its outcome is a record, not the run's verdict.

Every refusal is ``slam_launch:<what>`` (``LaunchRefused``) and leaves nothing behind. None judges accuracy: a launch is
refused only when nothing can be launched or a file is missing or not the one bound (user decision 2026-12-05); an
image or code other than L4's, or a leftover container that would not go, is a warning.
"""

from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import platform
import re
import secrets
import shutil
import socket as socket_
import stat
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

KIND = "real_slam_launch/1"
PREFIX = "slam_launch"
LABEL_KEY = "forklift.real_slam"  # its value names the lock (``lock_label``): only that lock's leftovers are removed
OWNER_KEY = "forklift.real_slam.owner"  # <uid>@<host>: outlives a lock generation, so older leftovers are still warned
IMAGE_ENV = "FORKLIFT_SLAM_IMAGE"
IMAGE_BASES = "deploy/ros2/scan_image_base.txt"  # <arch> <reference> <image ID>: the ROS image per architecture
RUN_USER_ROOT = "/run/user"
LOCK_DIR = "forklift-locks"  # as sensors/device_lock.py: one path per user, $XDG_RUNTIME_DIR not read
LOCK_NAME = "forklift-real-slam.lock"
SOCK_PARENT = "forklift"
READY_FILE = "bridge_ready"  # real_slam_bridge.serve writes it once it listens
SOCKET_NAME = "slam.sock"
SOCKET_MAX = 107  # AF_UNIX sun_path is 108 bytes with its terminating NUL
MEMORY = "3g"  # as the L4 bridge (deploy/survey/real_survey_build.sh)
DEFAULT_ENDPOINT = "unix:///var/run/docker.sock"
CLEANUP_S = 30.0  # a refused start's cleanup, all docker calls together
FINAL_CHECK_S = 5.0  # kept back for the last "is the container gone" question
REMOVE_S = 10.0  # kept back (before that) for listing and removing the container
MIN_CALL_S = 0.2
REPO = Path(__file__).resolve().parents[3]
REPORT_NAME = re.compile(r"site_survey_b([1-9][0-9]*)\.json")

# The bridge container's whole command, byte for byte the survey L4 check's (its report compares the container's
# Config.Cmd with it, Codex C3a round 9 P1). Each path is one of the mounts; the laser comes from LASER.
BRIDGE_SCRIPT = (
    "source /opt/ros/jazzy/setup.bash\n"
    "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=79\n"
    "export PYTHONPATH=/workspace/ros2/src/forklift_ros:/workspace/src:${PYTHONPATH:-}\n"
    "export PYTHONPYCACHEPREFIX=/tmp/l4_pycache\n"
    "exec python3 -m forklift_ros.real_slam_bridge --ros-args -p socket_path:=/run/slam/slam.sock "
    "-p localization_bundle:=/bundle -p \"laser_xyz_yaw:=$LASER\" -p mapping_params:=/params/slam.yaml "
    "-p output_dir:=/out\n")

# the code an L4 verdict depends on: the client (survey_l4, real_run, the layer), the bridge and its core, the
# localization keys -- every Python file of forklift_core and forklift_ros and the two tools (real_survey_build takes
# these as its own; the launcher compares the checkout it mounts with the report's L4 code hash, as a warning)
CODE_TREES = ("src/forklift_core", "ros2/src/forklift_ros/forklift_ros")
CODE_FILES = ("tools/slam_localization_params.py", "tools/real_survey_build.py")


def code_sha256(root: Path = REPO) -> str | None:
    """Codex C3a round 13 P1: one hash of the code L4 ran (paths and bytes), recorded with the verdict and compared
    when the report is written, so a checkout updated after L4 does not carry the old verdict. None when a file
    cannot be read (round 14 P2: an unbound L4, not a stopped report)."""
    h = hashlib.sha256()
    try:
        files = sorted({f for t in CODE_TREES for f in (Path(root) / t).rglob("*.py")}
                       | {Path(root) / f for f in CODE_FILES})
        for f in files:
            h.update(f.relative_to(root).as_posix().encode() + b"\0" + f.read_bytes() + b"\0")
    except OSError:
        return None
    return h.hexdigest()


class LaunchRefused(Exception):
    def __init__(self, what: str, detail: str = ""):
        self.reason = f"{PREFIX}:{what}"
        self.detail = detail
        super().__init__(self.reason + (f" ({detail})" if detail else ""))


@dataclass
class Launch:
    socket: str
    warnings: list
    record: Path
    container: str
    proc: subprocess.Popen = field(repr=False)  # ``docker wait <id>``: the exit code, no signal reaches the bridge
    sock_dir: Path = field(repr=False)
    in_dir: Path = field(repr=False)  # the mounted parameters, beside the socket folder
    lock_fd: int = field(repr=False)
    cid: str = field(repr=False)
    log: Path = field(repr=False)
    cli: list = field(repr=False)  # [docker, -H, endpoint]: one daemon from start to close
    out: Path = field(repr=False)
    body: dict = field(repr=False)
    result: dict | None = field(default=None, repr=False)
    guard: threading.Lock = field(default_factory=threading.Lock, repr=False)


# --- the inputs ------------------------------------------------------------------------------------------------------

def _hex64(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v)


def params_copy(site) -> tuple[Path, bytes, str]:
    """The survey build's copy of the mapping parameters, its bytes and their sha256:
    ``<survey>/b<k>/inputs/<kinds.slam_params>``, ``k`` from the row's report ``site_survey_b<k>.json``, the hash the
    report's ``inputs.files`` gives it. A regular file whose real path is under that ``inputs/``."""
    root = Path(site.bundle).resolve().parent  # real_site.resolve_site: the bundle is a direct child of the root
    rep = (site.row or {}).get("survey_report") or {}
    path = rep.get("path") if isinstance(rep, dict) else None
    inputs = (site.report or {}).get("inputs") or {}
    rel = (inputs.get("kinds") or {}).get("slam_params") if isinstance(inputs, dict) else None
    want = (inputs.get("files") or {}).get(rel) if isinstance(inputs, dict) and isinstance(rel, str) else None
    if not (isinstance(path, str) and path and isinstance(rel, str) and rel and _hex64(want)):
        raise LaunchRefused("params_unbound")
    report = (root / path).resolve()
    m = REPORT_NAME.fullmatch(report.name)
    relp = Path(rel)
    if m is None or root not in report.parents or relp.is_absolute() or ".." in relp.parts:
        raise LaunchRefused("params_unbound")
    inputs_dir = report.parent / f"b{m.group(1)}" / "inputs"
    if inputs_dir.resolve() != inputs_dir:  # b<k>/ or inputs/ a link: out of the survey folder (launcher round 2 P2-7)
        raise LaunchRefused("params_unbound")
    copy = (inputs_dir / relp).resolve()
    if inputs_dir not in copy.parents:
        raise LaunchRefused("params_unbound")  # a link out of the build's copies
    try:
        fd = os.open(copy, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
    except OSError as err:
        raise LaunchRefused("params_missing", str(copy)) from err
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise LaunchRefused("params_missing", f"{copy}: not a regular file")
        with os.fdopen(os.dup(fd), "rb") as f:
            raw = f.read()
    finally:
        os.close(fd)
    if hashlib.sha256(raw).hexdigest() != want:
        raise LaunchRefused("params_changed", str(copy))
    return copy, raw, want


def _fixed(x: float) -> str:
    text = f"{x:.15f}".rstrip("0")  # tools/ros_float_list.py: a point, no exponent
    return text + "0" if text.endswith(".") else text


def laser_list(xyz_yaw) -> str:
    """``[x, y, z, yaw]`` for ``-p laser_xyz_yaw:=$LASER``: every value a float as ROS reads it."""
    vals = [float(v) for v in xyz_yaw]
    if len(vals) != 4 or not all(map(math.isfinite, vals)):
        raise LaunchRefused("laser_invalid")
    return "[" + ", ".join(_fixed(v) for v in vals) + "]"


def _laser(prep) -> str:
    from forklift_core.live.real_run import bridge_laser_xyz_yaw
    from forklift_core.live.real_site import map_laser

    try:
        value = bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m)
        value = map_laser(getattr(getattr(prep, "site", None), "bundle", None)) or value
    except (TypeError, ValueError, AttributeError) as err:
        raise LaunchRefused("laser_invalid") from err
    return laser_list(value)


def default_image(repo: Path = REPO, machine: str | None = None) -> str:
    """The ROS image tag for this machine's architecture (``deploy/ros2/scan_image_base.txt``; on the Jetson the
    arm64 tag, not ``forklift/ros2-dev:jazzy`` which is amd64)."""
    arch = {"x86_64": "amd64", "amd64": "amd64", "aarch64": "arm64", "arm64": "arm64"}.get(
        (machine or platform.machine()).lower(), "amd64")
    try:
        for line in (Path(repo) / IMAGE_BASES).read_text().splitlines():
            parts = line.split()
            if len(parts) == 3 and not line.startswith("#") and parts[0] == arch:
                return parts[1]
    except OSError:
        pass
    return "forklift/ros2-dev:jazzy"


def lock_path(lock_dir=None) -> Path:
    return Path(lock_dir) / LOCK_NAME if lock_dir is not None else \
        Path(RUN_USER_ROOT) / str(os.getuid()) / LOCK_DIR / LOCK_NAME


def _boot_id() -> str:
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return "unknown"


def lock_label(path: Path, fd: int | None = None) -> str:
    """The label value of every container launched under this lock: the lock file itself (its real path, device and
    inode, and the boot), so two launchers share a label only when they hold the very same file -- a launcher whose
    ``/run/user`` is another mount (another namespace, a container) makes other labels and removes none of these
    (Codex launcher round 3 P1). The lock file is never deleted, so its label lasts while ``/run/user/<uid>`` does."""
    st = os.fstat(fd) if fd is not None else os.stat(path)  # the inode locked (round 4 P1-2)
    key = f"{Path(path).resolve()}\0{st.st_dev}\0{st.st_ino}\0{_boot_id()}"
    return hashlib.sha256(key.encode()).hexdigest()[:16]


def in_container() -> bool:
    return os.path.exists("/.dockerenv") or os.path.exists("/run/.containerenv")


def sock_root(runtime_dir=None) -> Path:
    return Path(runtime_dir) if runtime_dir is not None else Path(RUN_USER_ROOT) / str(os.getuid()) / SOCK_PARENT


# --- docker ----------------------------------------------------------------------------------------------------------

class _Budget:
    """One time bound over several docker calls: each takes at most what is left (less what is kept back)."""

    def __init__(self, seconds: float):
        self.end = time.monotonic() + float(seconds)

    def left(self) -> float:
        return self.end - time.monotonic()

    def take(self, cap: float, keep: float = 0.0):
        t = min(float(cap), self.left() - keep)
        return t if t >= MIN_CALL_S else None


def endpoint() -> str:
    """The local daemon's socket every docker call of a launch names with ``-H`` (so neither ``DOCKER_CONTEXT`` nor a
    stored current context picks another daemon, Codex launcher round 2 P1): ``$DOCKER_HOST`` when it is a unix
    socket, else the default socket; refused when it is not a socket on this machine."""
    host = os.environ.get("DOCKER_HOST", "")
    if host and not host.startswith("unix://"):
        raise LaunchRefused("docker_remote", host)  # its bind mounts and socket would be another machine's
    ep = host or DEFAULT_ENDPOINT
    path = ep[len("unix://"):]
    try:
        is_sock = stat.S_ISSOCK(os.stat(path).st_mode)
    except OSError as err:
        raise LaunchRefused("docker_unavailable", f"{path}: {type(err).__name__}: {err}") from err
    if not is_sock:
        raise LaunchRefused("docker_unavailable", f"{path}: not a socket")
    return ep


def _docker(cli: list, args: list, timeout_s) -> subprocess.CompletedProcess:
    if timeout_s is None:
        raise LaunchRefused("not_ready", "no time left for docker")
    try:
        return subprocess.run([*cli, *args], capture_output=True, text=True, timeout=timeout_s,
                              stdin=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired) as err:
        raise LaunchRefused("docker_unavailable", f"{type(err).__name__}: {err}") from err


def _docker_quiet(cli: list, args: list, timeout_s):
    """The call's result, or None when it could not run, timed out, or no time was left for it (``timeout_s`` None)."""
    if timeout_s is None:
        return None
    try:
        return subprocess.run([*cli, *args], capture_output=True, text=True, timeout=timeout_s,
                              stdin=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired):
        return None


def owner() -> str:
    return f"{os.getuid()}@{socket_.gethostname()}"


def create_argv(*, cli: list, name: str, label: str, image_id: str, laser: str, repo: Path,
                bundle: Path, params: Path, sock_dir: Path, out: Path, cpus: str | None, cpuset: str | None) -> list:
    """``docker create``: the container is made (and its ID known) before anything runs in it (Codex launcher round 2
    P2-1); the ID is the one it prints, checked against the daemon's listing (no ID file). No ``--rm``: the launcher
    keeps its log and removes it itself."""
    limits = [*(["--cpuset-cpus", cpuset] if cpuset else []), *(["--cpus", str(cpus)] if cpus else [])]
    groups = [x for g in sorted(set(os.getgroups()) - {os.getgid()}) for x in ("--group-add", str(g))]
    return [*cli, "create", "--name", name, "--label", f"{LABEL_KEY}={label}", "--label", f"{OWNER_KEY}={owner()}", "--entrypoint", "", "--network", "none", *limits, "--memory", MEMORY,
            "-u", f"{os.getuid()}:{os.getgid()}", *groups,
            "-e", "HOME=/tmp", "-e", "ROS_LOG_DIR=/tmp/roslog", "-e", f"LASER={laser}",
            "-v", f"{repo}:/workspace:ro", "-v", f"{bundle}:/bundle:ro", "-v", f"{params}:/params/slam.yaml:ro",
            "-v", f"{sock_dir}:/run/slam", "-v", f"{out}:/out", image_id, "bash", "-c", BRIDGE_SCRIPT]


def _write(path: Path, body: dict) -> None:
    tmp = path.with_name(f".{path.name}.tmp")
    tmp.write_text(json.dumps(body, indent=1, sort_keys=True) + "\n")
    os.replace(tmp, path)


def _tail(path: Path, n: int = 4000) -> str:
    try:
        return path.read_bytes()[-n:].decode("utf-8", "replace")
    except OSError:
        return ""


def _remove_dir(d: Path):
    """None, or what could not be removed (never raises: the lock is released after it, round 2 P2-2). Only this
    launch's folders: each made with mkdir by it."""
    try:
        shutil.rmtree(d)
    except FileNotFoundError:
        pass
    except OSError as err:
        if d.exists():
            return f"{d.name}:{type(err).__name__}: {err}"
    return None


def _release(fd: int | None) -> None:
    if fd is not None:
        try:
            os.close(fd)  # the flock goes with the descriptor
        except OSError:
            pass


def _listing(cli: list, label: str, timeout_s):
    """``{id: name}`` of every container of this lock's label (full IDs), or None when the daemon cannot tell."""
    ps = _docker_quiet(cli, ["ps", "-a", "--no-trunc", "--filter", f"label={LABEL_KEY}={label}",
                             "--format", "{{.ID}} {{.Names}}"], timeout_s)
    if ps is None or ps.returncode != 0:
        return None
    out = {}
    for line in ps.stdout.splitlines():
        parts = line.split()
        if parts:
            out[parts[0]] = parts[1] if len(parts) > 1 else ""
    return out


def _mine(listing: dict, name: str) -> list:
    """The IDs of this launch's container: this lock's label and this launch's random name -- what the daemon says,
    not a file (Codex launcher round 4 P1-1)."""
    return sorted(i for i, n in listing.items() if n.lstrip("/") == name)


def _stop_waiter(proc, budget: _Budget, keep: float = 0.0):
    """End the ``docker wait`` process (only a watcher: killing it touches no container) and reap it."""
    if proc is None:
        return
    if proc.poll() is None:
        proc.kill()
    try:
        proc.wait(timeout=max(0.01, min(2.0, budget.left() - keep)))
    except subprocess.TimeoutExpired:
        pass
    try:
        proc.stdout.close()
    except Exception:  # noqa: BLE001
        pass


def _wait_code(proc):
    """The container's exit code ``docker wait`` printed, or None."""
    try:
        return int(proc.stdout.read().strip().splitlines()[-1])
    except (ValueError, IndexError, OSError, AttributeError):
        return None


def _save_logs(cli: list, ref: str, path: Path, timeout_s):
    """The container's output into ``path`` as bytes; None, or why not (never raises: removal comes after it, round
    4 P2-2)."""
    if timeout_s is None:
        return "logs: no time left"
    try:
        got = subprocess.run([*cli, "logs", ref], capture_output=True, timeout=timeout_s, stdin=subprocess.DEVNULL)
        path.write_bytes((got.stdout or b"") + (got.stderr or b""))  # docker's own message kept when it fails
    except Exception as err:  # noqa: BLE001
        return f"logs:{type(err).__name__}: {err}"
    if got.returncode != 0:  # (round 5 P2-3)
        return f"logs:exit {got.returncode}: {(got.stderr or b'').decode('utf-8', 'replace').strip()[:200]}"
    return None


def _remove(cli: list, label: str, budget: _Budget, keep: float, cid: str):
    """``rm -f`` this launch's confirmed container ID and look for it again in this lock's listing: True gone, False
    still there, None unknown (no listing). The last ``keep`` seconds are for that listing (round 4 P2-3)."""
    _docker_quiet(cli, ["rm", "-f", cid], budget.take(15.0, keep))
    after = _listing(cli, label, budget.take(10.0))
    return None if after is None else cid not in after


def _bridge_events(out: Path):
    try:
        ev = json.loads((out / "bridge" / "events.json").read_text())
    except (OSError, ValueError):
        return None
    return {"failures": ev.get("failures"), "counts": ev.get("counts")} if isinstance(ev, dict) else None


def _unprivate(d: Path):
    """None when nobody but this account (or root) can rename ``d`` or anything above it: ``d`` this account's with no
    group/other write, and every folder above owned by it or root and either without group/other write or sticky
    (``/tmp``: others cannot move what is not theirs). Else why not."""
    d = Path(d)
    if d != d.resolve():
        return f"{d}: not its own real path"
    st = os.stat(d)
    if st.st_uid != os.getuid() or st.st_mode & 0o022:
        return f"{d}: owner {st.st_uid}, mode {oct(st.st_mode & 0o7777)}"
    for up in d.parents:
        st = os.stat(up)
        if st.st_uid not in (0, os.getuid()) or (st.st_mode & 0o022 and not st.st_mode & stat.S_ISVTX):
            return f"{up}: owner {st.st_uid}, mode {oct(st.st_mode & 0o7777)}"
    return None


def _printed_id(out):
    """The 64-hex container ID on the last line ``docker create`` printed, or None."""
    if isinstance(out, bytes):
        out = out.decode("utf-8", "replace")
    last = ((out or "").strip().splitlines() or [""])[-1].strip()
    return last if _hex64(last) else None


def _confirm(cli: list, name: str, state: dict, body: dict, budget: _Budget):
    """For a create not verified: the ID a fresh listing shows as this launch's (this lock's label, this launch's
    name) and, when create printed one, equal to it; else None (nothing to touch). Records what it saw."""
    listing = None
    for share in (3, 2):
        listing = _listing(cli, state["label"], budget.take(min(5.0, (budget.left() - FINAL_CHECK_S) / share),
                                                            FINAL_CHECK_S))
        if listing is not None:
            break
    if listing is None:
        body["cleanup_listing"] = None
        return None
    mine = _mine(listing, name)
    body["cleanup_listing"] = mine
    if state["cid"] is not None:
        if mine == [state["cid"]]:
            return state["cid"]
        if mine:
            body["id_mismatch"] = {"printed": state["cid"], "listed": mine}
        return None
    return mine[0] if len(mine) == 1 else None


def _read_regular(path: Path) -> bytes:
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise OSError(f"{path}: not a regular file")
        with os.fdopen(os.dup(fd), "rb") as f:
            return f.read()
    finally:
        os.close(fd)


# --- start / close ---------------------------------------------------------------------------------------------------

def start(prep, *, out_dir, timeout_s: float, stop: threading.Event | None = None, image: str | None = None,
          docker: str = "docker", runtime_dir=None, lock_dir=None, cpus: str | None = "2", cpuset: str | None = None,
          repo: Path = REPO, poll_s: float = 0.05) -> Launch:
    """The bridge listening on this run's socket, or ``LaunchRefused`` with nothing left behind."""
    try:
        timeout_s = float(timeout_s)
    except (TypeError, ValueError):
        timeout_s = math.nan
    if not (math.isfinite(timeout_s) and timeout_s > 0):
        raise LaunchRefused("timeout_invalid", repr(timeout_s))  # nan would never pass a deadline (round 3 P2-4)
    deadline = time.monotonic() + timeout_s

    def left() -> float:
        return deadline - time.monotonic()

    def call_s(cap: float):
        t = min(cap, left())
        return t if t >= MIN_CALL_S else None

    site = getattr(prep, "site", None)
    if site is None:
        raise LaunchRefused("no_site")
    params_src, params_raw, params_sha = params_copy(site)
    laser = _laser(prep)
    ep = endpoint()
    cli = [docker, "-H", ep]
    rt = sock_root(runtime_dir)
    token = secrets.token_hex(6)
    sock_dir = rt / f"slam_{token}"
    in_dir = rt / f"slam_{token}_in"  # the mounted parameters: a folder only this account can change (round 3 P2-6)
    slam_out = Path(out_dir) / "slam"
    try:
        slam_out.mkdir(mode=0o750)
    except FileExistsError as err:
        raise LaunchRefused("out_exists", str(slam_out)) from err
    except OSError as err:
        raise LaunchRefused("out_unwritable", f"{type(err).__name__}: {err}") from err
    record = slam_out / "launch.json"
    log = slam_out / "bridge_container.log"
    params = in_dir / "slam.yaml"  # the bytes hashed: the file mounted (Codex launcher round 1 P2-5)
    name = f"real_slam_{token}"
    lpath = lock_path(lock_dir)
    tag = image or os.environ.get(IMAGE_ENV) or default_image(repo)
    l4 = (site.report or {}).get("l4") or {}
    code = code_sha256(repo)
    body = {"kind": KIND, "started_unix_s": time.time(), "started_monotonic_ns": time.monotonic_ns(),
            "container": name, "container_id": None, "image": tag, "image_id": None,
            "l4_image_id": ((site.report or {}).get("inputs") or {}).get("bridge_image"),
            "code_sha256": code, "l4_code_sha256": l4.get("code_sha256") if isinstance(l4, dict) else None,
            "bundle": str(Path(site.bundle).resolve()), "map_id": getattr(prep, "map_id", None),
            "registration_id": (site.row or {}).get("registration_id"),
            "params": {"source": str(params_src), "mounted": str(params), "sha256": params_sha},
            "laser_xyz_yaw": laser, "socket": str(sock_dir / SOCKET_NAME), "lock": str(lpath), "label": None,
            "docker_endpoint": ep, "daemon_name": None, "clock": None, "argv": None,
            "warnings": [], "refused": None, "ready_s": None, "close": None}
    warnings: list = body["warnings"]
    if body["code_sha256"] is None or body["code_sha256"] != body["l4_code_sha256"]:
        warnings.append(f"{PREFIX}:code_differs_from_l4")
    state = {"fd": None, "proc": None, "dirs": [], "create": None, "cid": None, "label": None}

    def refuse(what: str, detail: str = ""):
        return cleanup(LaunchRefused(what, detail))

    def cleanup(err: LaunchRefused) -> LaunchRefused:
        """Every step guarded and bounded (``CLEANUP_S`` over all its docker calls); the lock goes last, always."""
        body["refused"] = err.reason
        if err.detail:
            body["refused_detail"] = err.detail
        budget = _Budget(CLEANUP_S)
        errors = []
        try:
            _stop_waiter(state["proc"], budget, FINAL_CHECK_S)
        except Exception as e:  # noqa: BLE001
            errors.append(f"watcher:{type(e).__name__}: {e}")
        if state["create"] == "mismatch":  # whose either ID is, is not shown: neither is touched (round 7 P1)
            body["container_left"] = None
        elif state["create"] is not None:  # a create was sent: a container of this name may exist
            try:
                # only an ID the daemon lists under this lock's label and this launch's name is read or removed
                # (round 8 P1): a verified one ("made"), else what a fresh listing confirms now
                cid = state["cid"] if state["create"] == "made" else _confirm(cli, name, state, body, budget)
                if cid:
                    bad = _save_logs(cli, cid, log, budget.take(5.0, FINAL_CHECK_S))
                    if bad:
                        errors.append(bad)
                    body["log_tail"] = _tail(log)
                    gone = _remove(cli, state["label"], budget, FINAL_CHECK_S, cid)
                    body["container_left"] = None if gone is None else not gone
                else:
                    # none confirmed as this launch's (no listing, none listed -- a create may still register later
                    # -- or another ID): unknown, nothing touched (round 2 P2-1, round 3 P2-2, round 8 P1); this
                    # lock's leftovers go at the next launch by its label
                    body["container_left"] = None
            except Exception as e:  # noqa: BLE001
                errors.append(f"container:{type(e).__name__}: {e}")
        for d in state["dirs"]:
            try:
                bad = _remove_dir(d)
                if bad:
                    errors.append(bad)
            except Exception as e:  # noqa: BLE001
                errors.append(f"{d.name}:{type(e).__name__}: {e}")
        _release(state["fd"])
        if errors:
            body["cleanup_errors"] = errors
        try:
            _write(record, body)
        except Exception:  # noqa: BLE001 -- the refusal itself is what the caller gets
            pass
        return err

    try:
        try:
            (slam_out / "bridge").mkdir()
        except OSError as err:
            raise refuse("out_unwritable", f"{type(err).__name__}: {err}") from err
        try:
            lpath.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            fd = os.open(lpath, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
        except OSError as err:
            raise refuse("lock_unavailable", f"{lpath}: {type(err).__name__}: {err}") from err
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            holder = ""
            try:
                holder = os.pread(fd, 512, 0).decode("utf-8", "replace").strip()
            except OSError:
                pass
            os.close(fd)
            raise refuse(f"busy:{holder}") from None
        state["fd"] = fd
        os.ftruncate(fd, 0)
        os.pwrite(fd, f"{os.getpid()} real_slam_launch {name}".encode(), 0)
        label = state["label"] = body["label"] = lock_label(lpath, fd)

        # the daemon answering is this machine's (round 2 P1)
        info = _docker(cli, ["info", "-f", "{{.Name}}"], call_s(10.0))
        if info.returncode != 0:
            raise refuse("docker_unavailable", (info.stderr or "").strip()[:300])
        body["daemon_name"] = info.stdout.strip()
        if body["daemon_name"] != socket_.gethostname():
            raise refuse("docker_remote", f"daemon {body['daemon_name']!r} is not this host {socket_.gethostname()!r}")
        body["clock"] = "local_daemon_same_kernel"
        got = _docker(cli, ["image", "inspect", "-f", "{{.Id}}", tag], call_s(10.0))
        if got.returncode != 0:
            if "no such image" in (got.stderr or "").lower():
                raise refuse("image_missing", tag)
            raise refuse("docker_unavailable", (got.stderr or "").strip()[:300])
        image_id = got.stdout.strip()
        body["image_id"] = image_id
        if body["l4_image_id"] != image_id:
            warnings.append(f"{PREFIX}:image_differs_from_l4")
        # leftovers of this very lock file only (its label, round 3 P1): holding it, no live launch of it exists
        # (round 1 P1-1). In a container the lock's sharing with the host is not shown: warn, remove nothing. A short
        # share of the start's time, so a slow removal leaves time to start (round 2 P2-4).
        ps = _docker(cli, ["ps", "-aq", "--no-trunc", "--filter", f"label={LABEL_KEY}={label}"], call_s(10.0))
        if ps.returncode != 0:
            raise refuse("docker_unavailable", (ps.stderr or "").strip()[:300])
        stale = ps.stdout.split()
        # an older lock generation's (logout, reboot): not this lock's to remove, but shown (round 4 P2-1)
        theirs = _docker_quiet(cli, ["ps", "-aq", "--no-trunc", "--filter", f"label={OWNER_KEY}={owner()}"],
                               call_s(min(5.0, left() * 0.25)))
        if theirs is not None and theirs.returncode == 0:
            warnings.extend(f"{PREFIX}:other_generation_leftover:{i}" for i in theirs.stdout.split() if i not in stale)
        try:  # the path still names the file locked: else another launcher's file, and its label is not ours
            st, here = os.fstat(fd), os.stat(lpath)
            same = (st.st_dev, st.st_ino) == (here.st_dev, here.st_ino)
        except OSError:
            same = False
        if stale and not in_container() and same:
            _docker_quiet(cli, ["rm", "-f", *stale], call_s(min(10.0, left() * 0.25)))
            again = _docker_quiet(cli, ["ps", "-aq", "--no-trunc", "--filter", f"label={LABEL_KEY}={label}"],
                                  call_s(min(5.0, left() * 0.25)))
            still = set(again.stdout.split()) if again is not None and again.returncode == 0 else set(stale)
        else:
            still = set(stale)
        warnings.extend(f"{PREFIX}:removed_leftover:{s}" for s in stale if s not in still)
        warnings.extend(f"{PREFIX}:leftover_left:{s}" for s in stale if s in still)
        try:
            rt.mkdir(mode=0o700, parents=True, exist_ok=True)
            rt = rt.resolve()  # the path checked is the path used: no link in it (round 6 P2-2)
            bad = _unprivate(rt)
            if bad:  # a runtime_dir (or a folder above it) others can change (round 4 P2-4, round 5 P2-4)
                raise refuse("runtime_dir", bad)
            sock_dir, in_dir = rt / f"slam_{token}", rt / f"slam_{token}_in"
            params = in_dir / "slam.yaml"
            body["socket"], body["params"]["mounted"] = str(sock_dir / SOCKET_NAME), str(params)
            if len(os.fsencode(str(sock_dir / SOCKET_NAME))) > SOCKET_MAX:
                raise refuse("socket_path_too_long", str(sock_dir / SOCKET_NAME))
            sock_dir.mkdir(mode=0o700)
            state["dirs"].append(sock_dir)
            in_dir.mkdir(mode=0o700)
            state["dirs"].append(in_dir)
        except OSError as err:
            raise refuse("runtime_dir", f"{rt}: {type(err).__name__}: {err}") from err
        try:
            pfd = os.open(params, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW | os.O_CLOEXEC, 0o444)
            with os.fdopen(pfd, "wb") as f:
                f.write(params_raw)
            if hashlib.sha256(_read_regular(params)).hexdigest() != params_sha:
                raise refuse("params_changed", str(params))
        except OSError as err:
            raise refuse("runtime_dir", f"{params}: {type(err).__name__}: {err}") from err
        if stop is not None and stop.is_set():
            raise refuse("stopped")
        argv = create_argv(cli=cli, name=name, label=label, image_id=image_id, laser=laser,
                           repo=Path(repo).resolve(), bundle=Path(site.bundle).resolve(), params=params.resolve(),
                           sock_dir=sock_dir.resolve(), out=(slam_out / "bridge").resolve(), cpus=cpus, cpuset=cpuset)
        body["argv"] = argv
        t_create = call_s(30.0)
        if t_create is None:
            raise refuse("not_ready", f"{timeout_s} s")
        state["create"] = "unknown"
        try:
            made = subprocess.run(argv, capture_output=True, text=True, timeout=t_create, stdin=subprocess.DEVNULL)
        except subprocess.TimeoutExpired as err:
            # an ID it printed before the deadline still binds the cleanup's check (round 9 P2)
            state["cid"] = _printed_id(err.stdout)
            raise refuse("docker_unavailable", f"create: no answer in {t_create:.1f} s") from err
        except OSError as err:
            raise refuse("docker_unavailable", f"create: {type(err).__name__}: {err}") from err
        printed = _printed_id(made.stdout)
        if made.returncode != 0:  # the daemon may still have made it: the cleanup asks it (round 3 P2-2)
            state["cid"] = printed  # (round 9 P2: a printed ID is still the one the cleanup must find)
            raise refuse("docker_unavailable", f"create: {(made.stderr or '').strip()[:300]}")
        if printed is None:
            raise refuse("docker_unavailable", f"create printed no container ID: {made.stdout.strip()[:120]!r}")
        state["cid"] = printed
        listing = _listing(cli, label, call_s(10.0))
        if listing is None:
            raise refuse("docker_unavailable", f"create: no listing to confirm {printed}")
        if _mine(listing, name) != [printed]:  # the daemon's word for what is started (P1-1)
            state["create"] = "mismatch"
            body["id_mismatch"] = {"printed": printed, "listed": _mine(listing, name)}
            raise refuse("docker_unavailable", f"create: {printed} not listed as {name} under this lock")
        state["create"] = "made"
        body["container_id"] = printed
        if stop is not None and stop.is_set():  # (round 3 P2-4: not started after a stop or the deadline)
            raise refuse("stopped")
        t_start = call_s(30.0)
        if t_start is None:
            raise refuse("not_ready", f"{timeout_s} s")
        began = _docker(cli, ["start", state["cid"]], t_start)
        if began.returncode != 0:
            raise refuse("docker_unavailable", f"start: {(began.stderr or '').strip()[:300]}")
        try:
            # a watcher of the exit code in its own session: it forwards no signal, and a signal to it (a terminal,
            # a service stop) touches no container (round 3 P2-5)
            state["proc"] = subprocess.Popen([*cli, "wait", state["cid"]], stdin=subprocess.DEVNULL,
                                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                                             start_new_session=True)
        except OSError as err:
            raise refuse("docker_unavailable", f"{type(err).__name__}: {err}") from err
        t0 = time.monotonic()
        ready = slam_out / "bridge" / READY_FILE
        sock = sock_dir / SOCKET_NAME
        while True:  # exit, stop and the deadline before the ready mark (round 2 P2-4)
            if state["proc"].poll() is not None:
                code = _wait_code(state["proc"])
                raise refuse("watcher_lost" if code is None else f"bridge_exited:{code}")
            if stop is not None and stop.is_set():
                raise refuse("stopped")
            if left() <= 0:
                raise refuse("not_ready", f"{timeout_s} s")
            if ready.exists() and sock.is_socket():
                break
            time.sleep(poll_s)
        body["ready_s"] = round(time.monotonic() - t0, 3)
        _write(record, body)
    except LaunchRefused as err:
        if body["refused"] is None:  # a helper's refusal (e.g. no docker executable): clean up as any other
            cleanup(err)
        raise
    except Exception as err:  # noqa: BLE001 -- anything else still leaves nothing behind
        raise refuse("internal", f"{type(err).__name__}: {err}") from err
    return Launch(socket=str(sock), warnings=list(warnings), record=record, container=name, proc=state["proc"],
                  sock_dir=sock_dir, in_dir=in_dir, lock_fd=state["fd"], cid=state["cid"], log=log, cli=cli,
                  out=slam_out, body=body)


def close(launch: Launch, *, wait_s: float = 10.0, stop_s: float = 5.0, budget_s: float = 40.0) -> dict:
    """End the bridge and release what the launch holds; the result (also in ``launch.json``). Never raises; a second
    call returns the first result. ``budget_s`` bounds all of it together (a hung daemon), the last share (at most
    ``FINAL_CHECK_S``, a quarter of a short budget) kept for removing the container and asking whether it is gone;
    with no time left to ask, ``container_left`` is None (unknown)."""
    with launch.guard:
        if launch.result is not None:
            return launch.result
        budget = _Budget(budget_s)
        # kept back from waiting and stopping: the removal (listing + rm) and, after it, the last listing (round 4 P2-3)
        check = min(FINAL_CHECK_S, float(budget_s) / 4)
        keep = check + min(REMOVE_S, float(budget_s) / 4)
        res = {"ok": False, "reason": None, "exit_code": None, "how": None, "container_left": None,
               "accepted": None, "bridge": None, "warnings": list(launch.warnings), "record": str(launch.record)}
        errors = []
        label = launch.body.get("label")
        try:
            proc = launch.proc
            # the bridge unlinks its socket's name when it accepts: a name still there means no client came, and
            # there is no EOF to wait for (Codex launcher round 1 P2-2)
            res["accepted"] = not (launch.sock_dir / SOCKET_NAME).exists()
            try:
                t = budget.take(wait_s, keep) if res["accepted"] else None
                proc.wait(timeout=t or 0.01)
                res["how"] = "exited"
            except subprocess.TimeoutExpired:
                _docker_quiet(launch.cli, ["stop", "-t", str(int(math.ceil(stop_s))), launch.cid],
                              budget.take(stop_s + 10.0, keep))
                try:
                    proc.wait(timeout=budget.take(5.0, keep) or 0.01)
                    res["how"] = "stopped"
                except subprocess.TimeoutExpired:
                    res["how"] = "killed"  # removed below with rm -f
            if proc.poll() is not None:
                res["exit_code"] = _wait_code(proc)
                if res["how"] == "exited" and res["exit_code"] is None:
                    res["how"] = "watcher_lost"  # the watcher ended without the container's code (round 3 P2-1)
                    # the bridge may still run: stopped first, so its log has its end (round 4 P2-2)
                    _docker_quiet(launch.cli, ["stop", "-t", str(int(math.ceil(stop_s))), launch.cid],
                                  budget.take(stop_s + 10.0, keep))
            _stop_waiter(proc, budget, keep)
            bad = _save_logs(launch.cli, launch.cid, launch.log, budget.take(5.0, keep))
            if bad:
                errors.append(bad)
            gone = _remove(launch.cli, label, budget, check, launch.cid)
            res["container_left"] = None if gone is None else not gone
            res["bridge"] = _bridge_events(launch.out)
            if res["container_left"]:
                res["reason"] = "container_left"
            elif res["container_left"] is None:
                res["reason"] = "container_unknown"
            elif res["how"] != "exited":
                res["reason"] = {"stopped": "stop_needed", "killed": "kill_needed"}.get(res["how"], res["how"])
            elif res["exit_code"] != 0:
                res["reason"] = f"exit:{res['exit_code']}"
            res["ok"] = res["reason"] is None
        except Exception as err:  # noqa: BLE001 -- close never raises
            res["reason"] = f"close_error:{type(err).__name__}: {err}"
        finally:
            for d in (launch.sock_dir, launch.in_dir):
                try:
                    bad = _remove_dir(d)
                    if bad:
                        errors.append(bad)
                except Exception as e:  # noqa: BLE001
                    errors.append(f"{d.name}:{type(e).__name__}: {e}")
            _release(launch.lock_fd)
            if errors:
                res["cleanup_errors"] = errors
                res["reason"] = res["reason"] or "cleanup_error"
                res["ok"] = False
            launch.body["close"] = res
            try:
                _write(launch.record, launch.body)
            except Exception:  # noqa: BLE001
                res["reason"] = res["reason"] or "record_unwritable"
                res["ok"] = False
            launch.result = res
        return res
