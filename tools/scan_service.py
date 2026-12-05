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
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
CONTAINER = "forklift-scan"
SOCKETS = (("raw", "scan.sock"), ("sdk", "scan_sdk.sock"))
STATION_YAML = Path.home() / ".config" / "forklift-station" / "station.yaml"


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


class Watch:
    """The status files judged at each poll (pure: the caller reads the files and gives the clock)."""

    def __init__(self, run_id: str, *, started: float, first_s: float = 30.0, stall_s: float = 5.0) -> None:
        self.run_id, self.started, self.first_s, self.stall_s = run_id, started, first_s, stall_s
        self._last = {}  # (name, key) -> (value, time it last grew)

    def _grew(self, name: str, key: str, value, now: float) -> float:
        prev = self._last.get((name, key))
        if prev is None or value != prev[0]:
            self._last[(name, key)] = (value, now)
            return now
        return prev[1]

    def judge(self, now: float, raw: dict | None, sdk: dict | None) -> Verdict:
        v = Verdict()
        for name, st in (("raw", raw), ("sdk", sdk)):
            if st is None:
                if now - self.started > self.first_s:
                    v.exit = v.exit or f"no_status:{name}"
                continue
            v.seen.append(name)
            if st.get("run_id") != self.run_id:
                v.exit = v.exit or f"run_id:{name}"
                continue
            if now - self._grew(name, "seq", st.get("seq"), now) > self.stall_s:
                v.exit = v.exit or f"stalled:{name}"
            drv = int(st.get("driver_msgs") or 0)
            drv_since = self._grew(name, "driver_msgs", drv, now)
            passed_since = self._grew(name, "passed", int(st.get("passed") or 0), now)
            if name == "raw":
                if drv == 0:
                    if now - self.started > self.first_s:
                        v.exit = v.exit or "no_driver_msgs:raw"
                elif now - drv_since > self.stall_s:
                    v.exit = v.exit or "driver_stalled:raw"
            elif drv > 0 and now - drv_since > self.stall_s:
                v.warnings.append("sdk_quality")
            if now - passed_since > self.stall_s and now - drv_since <= self.stall_s:
                v.warnings.append(f"filtering:{name}")
            if any(s.get("sent", 0) == 0 and s.get("dropped", 0) > 0 for s in st.get("senders") or []):
                v.warnings.append(f"no_receiver:{name}")
        return v


def _read(path: Path) -> dict | None:
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return d if isinstance(d, dict) and d.get("kind") == "scan_status/1" else None


class Service:
    def __init__(self, args) -> None:
        self.args = args
        self.station = self._station(Path(args.station))
        self.scan_dir = Path(self.station.get("scan_dir") or Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))
                             / "forklift")
        self.device = str(self.station["lidar_device"])
        self.stop = False
        self.child: subprocess.Popen | None = None
        self.run_id: str | None = None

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
        row = {"kind": "scan_service/1", "state": state, "run_id": self.run_id, "mono": time.monotonic(),
               "pid": os.getpid(), **kw}
        tmp = self.scan_dir / f".service_status.json.{os.getpid()}.tmp"
        try:
            tmp.write_text(json.dumps(row) + "\n", encoding="utf-8")
            os.replace(tmp, self.scan_dir / "service_status.json")
        except OSError as err:
            print(f"scan service: status not written: {err}", file=sys.stderr)

    def _docker(self, *a, quiet=True) -> int:
        out = subprocess.DEVNULL if quiet else None
        try:
            return subprocess.run(["docker", *a], stdout=out, stderr=out, check=False, timeout=30).returncode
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

    def run(self) -> int:
        self.scan_dir.mkdir(parents=True, exist_ok=True)
        self._docker("rm", "-f", CONTAINER)  # a container a SIGKILLed wrapper left behind
        for p in self.scan_dir.glob("status_*.json"):  # an older start's files never count for this one
            p.unlink(missing_ok=True)
        if not self._wait("waiting:docker", lambda: self._docker("info") == 0):
            return self._end("signal", 0)
        if not self._wait("waiting:image", lambda: (img := self._image()) is not None
                          and self._docker("image", "inspect", img) == 0):
            return self._end("signal", 0)
        if not self._wait("waiting:device", lambda: os.path.exists(self.device)):
            return self._end("signal", 0)
        self.run_id = new_run_id()
        env = {**os.environ, "FORKLIFT_DOCKER_NAME": CONTAINER, "FORKLIFT_SCAN_SOURCE": "raw",
               "FORKLIFT_SURVEY_SOCKET": "scan_sdk.sock", "FORKLIFT_SCAN_RUN_ID": self.run_id}
        launcher = [self.args.launcher] if self.args.launcher else ["bash", str(REPO / "tools" / "ros2_dev.sh")]
        self.child = subprocess.Popen([*launcher, "scan-a2m12", self.device, str(self.scan_dir)], env=env,
                                      start_new_session=True)
        watch = Watch(self.run_id, started=time.monotonic(), first_s=self.args.first_s, stall_s=self.args.stall_s)
        while not self.stop:
            code = self.child.poll()
            if code is not None:
                return self._end(f"launcher_exited:{code}", 1)
            v = watch.judge(time.monotonic(), *(_read(self.scan_dir / f"status_{s}.json") for _n, s in SOCKETS))
            if v.exit is not None:
                return self._end(v.exit, 1)
            self.state("running", warnings=v.warnings, seen=v.seen)
            time.sleep(self.args.poll_s)
        return self._end("signal", 0)

    def _end(self, reason: str, code: int) -> int:
        c = self.child
        if c is not None and c.poll() is None:
            try:
                os.killpg(c.pid, signal.SIGTERM)
                c.wait(5)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(c.pid, signal.SIGKILL)
                except OSError:
                    pass
                c.wait()
        self._docker("rm", "-f", CONTAINER)
        self.state("exited", reason=reason)
        print(f"scan service: {reason}", file=sys.stderr)
        return code


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--station", default=str(STATION_YAML))
    ap.add_argument("--launcher", default=None, help="tests: a stand-in for tools/ros2_dev.sh")
    ap.add_argument("--first-s", type=float, default=30.0)
    ap.add_argument("--stall-s", type=float, default=5.0)
    ap.add_argument("--poll-s", type=float, default=0.5)
    ap.add_argument("--wait-s", type=float, default=1.0)
    args = ap.parse_args(argv)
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
