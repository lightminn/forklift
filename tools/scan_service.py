#!/usr/bin/env python3
"""The A2M12 scan service's wrapper (docs/plans/2026-12-03-real-full-pipeline.md 3.1, ④a Task 3).

Run by ``deploy/jetson/scan_service_run.sh`` under the user unit ``forklift-scan.service`` (Restart=always): it removes
a container a killed wrapper left (``docker rm -f forklift-scan``) and the status files of an older start, waits for
docker, the scan image (present locally -- never pulled) and the LiDAR device ``station.yaml`` names, decides this
start's run id and starts ``tools/ros2_dev.sh scan-a2m12`` with two adapters: raw to ``scan.sock`` (the teleop
bridge's floor permission) and SDK to ``scan_sdk.sock`` (survey records and the operating run).

Then it watches both adapters' status files (``status_<socket>.json``) and leaves -- systemd starts it again -- when
a file never comes within the first window, names another run id, is not rewritten for the stall window (the adapter
died), or when the raw ``driver_msgs`` stops growing (the device: a USB loss, a re-enumeration the container cannot
follow) or never starts. An SDK-only ``driver_msgs`` stop is the driver dropping low-quality arrival stamps: a
``sdk_quality`` warning, never a restart (user 2026-12-05: warn, record, go on). Frames failing their checks
(``filtering``) and no receiver bound (``no_receiver``) are shown, never restarted. ``service_status.json`` beside the
sockets says the state and why it last left.

Exit codes: 0 stopped by a signal, 1 a watch reason or the launcher ended, 2 the station file is unusable."""

from __future__ import annotations

import argparse
import json
import os
import platform
import secrets
import signal
import stat
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
CONTAINER = "forklift-scan"
SOCKETS = (("raw", "scan.sock"), ("sdk", "scan_sdk.sock"))
STATION_YAML = Path.home() / ".config" / "forklift-station" / "station.yaml"
CHILD_WAIT_S = 4.0  # the launcher's group after SIGTERM, before SIGKILL
RM_TIMEOUT_S = 6.0  # docker rm -f: both inside the unit's TimeoutStopSec=15


def new_run_id() -> str:
    """32 lowercase hex, the first a-f (the ROS parameter parser never reads it as a number; the SDK and the driver
    take 8-32 hex)."""
    h = secrets.token_hex(16)
    return "abcdef"[int(h[0], 16) % 6] + h[1:]


@dataclass
class Verdict:
    exit: str | None = None
    warnings: list = field(default_factory=list)
    seen: list = field(default_factory=list)


def _count(v) -> int | None:
    """A counter from a status file: a non-negative int, else None (a malformed field is no progress, never a crash)."""
    return v if isinstance(v, int) and not isinstance(v, bool) and v >= 0 else None


class Watch:
    """The status files judged at each poll (pure: the caller reads the files and gives the clock).

    The first window counts from the start only until a socket's first valid file; after it, a read that finds nothing
    (a replace in flight, an unreadable file) or a counter that does not rise is no progress, and every stall counts
    from that counter's last increase (Codex ④a impl round 1 P2)."""

    def __init__(self, run_id: str, *, started: float, first_s: float = 30.0, stall_s: float = 5.0) -> None:
        self.run_id, self.started, self.first_s, self.stall_s = run_id, started, first_s, stall_s
        self._top = {}  # (name, key) -> (highest value, time it last rose)
        self._seen = set()

    def _rose(self, name: str, key: str, value, now: float) -> tuple:
        """(highest value so far, time it last rose); the first value seen is the baseline, risen now."""
        prev = self._top.get((name, key))
        v = _count(value)
        if v is not None and (prev is None or v > prev[0]):
            self._top[(name, key)] = (v, now)
        return self._top.get((name, key), (None, None))

    def _stale(self, since, now: float) -> bool:
        return since is None or now - since > self.stall_s

    def judge(self, now: float, raw: dict | None, sdk: dict | None) -> Verdict:
        v = Verdict()
        early = now - self.started <= self.first_s
        for name, st in (("raw", raw), ("sdk", sdk)):
            if st is not None and st.get("run_id") != self.run_id:
                v.exit = v.exit or f"run_id:{name}"
                continue
            if name not in self._seen:
                # the start window holds until this socket's first file with a valid seq (Codex ④a impl round 2 P2)
                if not early:
                    v.exit = v.exit or f"no_status:{name}"
                    continue
                if st is None or _count(st.get("seq")) is None:
                    continue
                self._seen.add(name)
            st = st or {}
            if st:
                v.seen.append(name)
            _seq, seq_t = self._rose(name, "seq", st.get("seq"), now)
            if self._stale(seq_t, now):
                v.exit = v.exit or f"stalled:{name}"
            drv, drv_t = self._rose(name, "driver_msgs", st.get("driver_msgs"), now)
            _p, passed_t = self._rose(name, "passed", st.get("passed"), now)
            drv_fresh = bool(drv) and not self._stale(drv_t, now)
            if name == "raw":
                if not drv:
                    if not early:
                        v.exit = v.exit or "no_driver_msgs:raw"
                elif not drv_fresh:
                    v.exit = v.exit or "driver_stalled:raw"
            elif (not drv and not early) or (drv and not drv_fresh):
                v.warnings.append("sdk_quality")
            if drv_fresh and self._stale(passed_t, now):
                v.warnings.append(f"filtering:{name}")
            senders = st.get("senders")
            for i, snd in enumerate(senders if isinstance(senders, list) else ()):  # diagnostics: never a crash
                if not isinstance(snd, dict):
                    continue
                key = str(snd.get("path", i))
                _s, sent_t = self._rose(name, f"sent:{key}", snd.get("sent"), now)
                dropped, dropped_t = self._rose(name, f"dropped:{key}", snd.get("dropped"), now)
                # drops still rising while nothing was sent for the stall window (Codex ④a impl round 1 P3): nobody
                # bound (ENOENT / ECONNREFUSED) or a live receiver falling behind (a full queue; round 2 P3)
                if dropped and not self._stale(dropped_t, now) and self._stale(sent_t, now):
                    gone = snd.get("last_error") in ("ENOENT", "ECONNREFUSED")
                    w = f"{'no_receiver' if gone else 'send_stalled'}:{name}"
                    if w not in v.warnings:
                        v.warnings.append(w)
        return v


def _say(line: str) -> None:
    """A journal line; a journal that cannot be written is never a watch reason (Codex ④a impl round 2 P2)."""
    try:
        print(line, file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass


def _read(path: Path) -> dict | None:
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return d if isinstance(d, dict) and d.get("kind") == "scan_status/1" else None


def scan_dir_of(station: dict) -> Path:
    """The socket folder: station.yaml ``scan_dir``, else $XDG_RUNTIME_DIR/forklift."""
    return Path(station.get("scan_dir") or Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "forklift")


def make_scan_dir(d: Path) -> None:
    """The socket folder, this account's alone: the SLAM launcher puts its own socket here and refuses a folder others can
    write to (real_slam_launch ``runtime_dir``). Not by the umask -- the Jetson's user services have 0002. One that is
    there already keeps its mode but for the group's and others' write. The scan container runs as this account's uid."""
    for p in (*reversed(d.parents), d):  # the mode of mkdir(parents=True) is the last folder's only
        if not p.exists():
            p.mkdir(mode=0o700, exist_ok=True)
    st = d.stat()
    if st.st_uid == os.getuid() and st.st_mode & 0o022:
        d.chmod(stat.S_IMODE(st.st_mode) & ~0o022)


class Service:
    def __init__(self, args) -> None:
        self.args = args
        self.station = self._station(Path(args.station))
        self.scan_dir = scan_dir_of(self.station)
        self.device = str(self.station["lidar_device"])
        self.stop = False
        self.child: subprocess.Popen | None = None
        self.run_id: str | None = None
        self.launched: dict = {}  # this run's checkout (tools/hwday/scan_service_mode.sh compares it)

    @staticmethod
    def _station(path: Path) -> dict:
        import yaml

        try:
            d = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as err:
            raise SystemExit(f"station file {path}: {err}") from None
        if not isinstance(d, dict) or not isinstance(d.get("lidar_device"), str) or not d["lidar_device"]:
            raise SystemExit(f"station file {path}: lidar_device (the LiDAR's by-id or by-path link) is needed")
        return d

    def state(self, state: str, **kw) -> None:
        row = {"kind": "scan_service/1", "state": state, "run_id": self.run_id, **self.launched,
               "mono": time.monotonic(),
               "pid": os.getpid(), **kw}
        tmp = self.scan_dir / f".service_status.json.{os.getpid()}.tmp"
        try:
            tmp.write_text(json.dumps(row) + "\n", encoding="utf-8")
            os.replace(tmp, self.scan_dir / "service_status.json")
        except OSError as err:
            _say(f"scan service: status not written: {err}")
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass

    def _docker(self, *a, quiet=True, timeout_s: float = 30.0) -> int:
        out = subprocess.DEVNULL if quiet else None
        try:
            return subprocess.run(["docker", *a], stdout=out, stderr=out, check=False, timeout=timeout_s).returncode
        except (OSError, subprocess.TimeoutExpired):
            return 1

    def _image(self) -> str | None:
        if os.environ.get("FORKLIFT_ROS2_SCAN_IMAGE"):
            return os.environ["FORKLIFT_ROS2_SCAN_IMAGE"]
        arch = {"aarch64": "arm64", "arm64": "arm64", "x86_64": "amd64"}.get(platform.machine())
        if arch is None:
            return None
        r = subprocess.run([sys.executable, str(REPO / "tools" / "scan_image.py"), "configured", "--arch", arch],
                           capture_output=True, text=True, check=False)
        return r.stdout.strip() or None if r.returncode == 0 else None

    def _wait(self, state: str, ready) -> bool:
        while not self.stop:
            if ready():
                return True
            self.state(state)
            time.sleep(self.args.wait_s)
        return False

    def _clear(self) -> int:
        """A container a SIGKILLed wrapper left behind and an older start's status files (never counted for this one)."""
        rc = self._docker("rm", "-f", CONTAINER, timeout_s=RM_TIMEOUT_S)
        for p in self.scan_dir.glob("status_*.json"):
            p.unlink(missing_ok=True)
        return rc

    def run(self) -> int:
        make_scan_dir(self.scan_dir)
        self._clear()  # may fail while docker is not up yet; repeated just before the launch
        reason, code = "signal", 0
        try:
            reason, code = self._start_and_watch()
        except Exception as err:  # noqa: BLE001 -- the reason is kept; the launcher and the container still end
            reason, code = f"exception:{type(err).__name__}:{err}", 1
        finally:
            code = self._end(reason, code)
        return code

    def _start_and_watch(self) -> tuple:
        if not self._wait("waiting:docker", lambda: self._docker("info") == 0):
            return "signal", 0
        if not self._wait("waiting:image", lambda: (img := self._image()) is not None
                          and self._docker("image", "inspect", img) == 0):
            return "signal", 0
        if not self._wait("waiting:device", lambda: os.path.exists(self.device)):
            return "signal", 0
        self._clear()  # docker answers now: this removal counts (Codex ④a impl round 1 P2)
        if self.stop:  # a signal during the waits' last step: no launcher started (round 2 P2)
            return "signal", 0
        self.run_id = new_run_id()
        # the checkout this start runs from; the mode and lidar.yaml hash it started with are the launcher's own
        # _scan_launch.json (one read -- Codex impl r3 P2-1)
        self.launched = {"repo": str(REPO)}
        env = {**os.environ, "FORKLIFT_DOCKER_NAME": CONTAINER, "FORKLIFT_SCAN_SOURCE": "raw",
               "FORKLIFT_SURVEY_SOCKET": "scan_sdk.sock", "FORKLIFT_SCAN_RUN_ID": self.run_id}
        launcher = [self.args.launcher] if self.args.launcher else ["bash", str(REPO / "tools" / "ros2_dev.sh")]
        self.child = subprocess.Popen([*launcher, "scan-a2m12", self.device, str(self.scan_dir)], env=env,
                                      start_new_session=True)
        watch = Watch(self.run_id, started=time.monotonic(), first_s=self.args.first_s, stall_s=self.args.stall_s)
        shown: set = set()
        while not self.stop:
            code = self.child.poll()
            if code is not None:
                return f"launcher_exited:{code}", 1
            v = watch.judge(time.monotonic(), *(_read(self.scan_dir / f"status_{s}.json") for _n, s in SOCKETS))
            if v.exit is not None:
                return v.exit, 1
            now = set(v.warnings)
            for w in sorted(now - shown):
                _say(f"scan service: warning on: {w}")
            for w in sorted(shown - now):
                _say(f"scan service: warning off: {w}")
            shown = now
            self.state("running", warnings=v.warnings, seen=v.seen)
            time.sleep(self.args.poll_s)
        return "signal", 0

    def _end(self, reason: str, code: int) -> int:
        """The launcher's group and the container ended within the unit's stop budget (TimeoutStopSec=15: about 4 s
        for the group, 6 s for ``docker rm -f``); a container left behind is recorded."""
        # a run that is ending says so before the clean-up, so its last "running" row is never read as alive
        # (Codex impl r3 P2-2)
        self.state("stopping", reason=reason)
        c = self.child
        if c is not None and c.poll() is None:
            try:
                os.killpg(c.pid, signal.SIGTERM)
                c.wait(CHILD_WAIT_S)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(c.pid, signal.SIGKILL)
                except OSError:
                    pass
                try:
                    c.wait(1.0)
                except subprocess.TimeoutExpired:
                    pass
        left = self._docker("rm", "-f", CONTAINER, timeout_s=RM_TIMEOUT_S) != 0
        self.state("exited", reason=reason, container_left=left)
        _say(f"scan service: {reason}" + (" (container forklift-scan not removed)" if left else ""))
        return code


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--station", default=str(STATION_YAML))
    ap.add_argument("--launcher", default=None, help="tests: a stand-in for tools/ros2_dev.sh")
    ap.add_argument("--first-s", type=float, default=30.0)
    ap.add_argument("--stall-s", type=float, default=5.0)
    ap.add_argument("--poll-s", type=float, default=0.5)
    ap.add_argument("--wait-s", type=float, default=1.0)
    ap.add_argument("--print-scan-dir", action="store_true",
                    help="print the socket folder this station's service uses and exit (tools/hwday/scan_service_mode.sh)")
    args = ap.parse_args(argv)
    if args.print_scan_dir:
        print(scan_dir_of(Service._station(Path(args.station))))
        return 0
    try:
        svc = Service(args)
    except SystemExit as err:
        print(f"scan service: {err}", file=sys.stderr)
        return 2

    def stop(_sig, _frame):
        svc.stop = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    return svc.run()


if __name__ == "__main__":
    sys.exit(main())
