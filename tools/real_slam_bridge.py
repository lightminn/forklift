#!/usr/bin/env python3
"""The operating SLAM bridge on its own, for a check (docs/plans/2026-12-05-real-slam-bridge-launcher.md 4).

    python tools/real_slam_bridge.py --bundle-root $SLAM_BUNDLE_ROOT --out <new folder> [--timeout-s 30]
        [--vehicle ...] [--lidar ...] [--image TAG] [--plan-check off] [--expect-map-id M --expect-registration-id R]

The current site (``$SLAM_BUNDLE_ROOT/current_site.json``) names the S10-A, site record and registry; ``prepare_run``
(REAL, no board) prepares them as an autonomy run would, and ``real_slam_launch.start`` launches the bridge on that
run's bundle, parameters and laser. Once it listens one JSON line goes to stdout -- ``{ok, socket, map_id,
registration_id, bundle, params_sha256, image_id, container, warnings}`` -- and the tool waits until the bridge ends
(its one client closed) or SIGTERM / SIGINT, then closes it and prints the close result as a last line.

The teleop console's live SLAM pose (f-2) runs it as a child with ``--plan-check off`` (a site registered with
``check_plan_failed`` still localizes for the display) and the site ids its map was loaded with: a current site that
differs is refused ``site_changed`` (exit 2) before any docker start.

Not the operating path (``real_autonomy`` starts its own bridge): a way to see the bridge come up on the Jetson's image
and to attach a client by hand. It holds the operating bridge lock while it runs, so an autonomy run meanwhile is
``slam_launch:busy``. Exit 0: the bridge ended and the close was clean (not a judged SLAM session -- the close line
carries the bridge's own failures); 2 an input refused (prepare_run, parameters, output); 3 environment (docker, image,
lock, runtime folder, a daemon not this machine's); 4 the bridge did not come up (``bridge_exited``, ``not_ready``);
5 it came up but the close was not clean, or the ready line could not be written (the bridge is then closed at once).
"""

from __future__ import annotations

import argparse
import io
import json
import math
import os
import signal
import sys
import threading
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
# hardware-day review item 10 (2026-12-08; docs/plans/2026-12-07-read-frame-speed.md 8.1): this process runs the real
# control loop, so its BLAS is single-threaded -- set before numpy is first imported (the forklift_core imports below)
# whether or not the launcher read the service's environment file
for _blas in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_blas] = "1"

from forklift_core.live import real_slam_launch as rsl  # noqa: E402
from forklift_core.live import site_pointer as sp  # noqa: E402
from forklift_core.live.real_assembly import AssemblyRefused  # noqa: E402
from forklift_core.live.real_run import RunPaths, prepare_run  # noqa: E402
from forklift_core.live.signal_stop import SignalStop  # noqa: E402

INPUT = ("no_site", "site_changed", "timeout_invalid", "params_unbound", "params_missing", "params_changed", "laser_invalid", "out_exists",
         "out_unwritable", "socket_path_too_long", "internal")
NOT_UP = ("bridge_exited", "not_ready", "stopped", "watcher_lost")


class _NoJobs:
    """``prepare_run``'s plan worker for a check: none is started."""

    alive = True

    def close(self) -> None:
        pass


def _seconds(text: str) -> float:
    v = float(text)
    if not (math.isfinite(v) and v > 0):
        raise argparse.ArgumentTypeError(f"a positive finite number of seconds, not {text!r}")
    return v


def registration_id(prep):
    """The registration ``prepare_run`` resolved (its site row), or None."""
    site = getattr(prep, "site", None)
    return None if site is None else (getattr(site, "row", None) or {}).get("registration_id")


def exit_code(reason: str) -> int:
    what = reason.split(":", 2)[1] if reason.count(":") else reason
    if what in INPUT:
        return 2
    if what in NOT_UP:
        return 4
    return 3


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--bundle-root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True, help="a new folder for launch.json and the bridge's output")
    ap.add_argument("--timeout-s", type=_seconds, default=30.0)
    ap.add_argument("--vehicle", type=Path, default=REPO / "config/real/vehicle.yaml")
    ap.add_argument("--lidar", type=Path, default=REPO / "config/real/lidar.yaml")
    ap.add_argument("--settings", type=Path, default=REPO / "config/real/autonomy.yaml")
    ap.add_argument("--image", default=None)
    # teleop console f-2 (plan 2026-12-07-teleop-console-site-map): the map display's launch
    ap.add_argument("--plan-check", choices=("on", "off"), default="on",
                    help="off: a site registered with check_plan_failed still launches (prepare_run "
                         "check_plan_refuses=False); never for an autonomy run")
    ap.add_argument("--expect-map-id", default=None,
                    help="refuse (site_changed) before the docker start unless the current site has this map")
    ap.add_argument("--expect-registration-id", default=None,
                    help="refuse (site_changed) before the docker start unless the current site is this registration")
    ap.add_argument("--cpuset", default=None, help="pin the container to these CPUs (a Slurm job) instead of --cpus 2")
    ap.add_argument("--docker", default="docker", help=argparse.SUPPRESS)  # the tests' stand-in
    a = ap.parse_args(argv)

    def say(body: dict) -> bool:
        try:
            print(json.dumps(body, sort_keys=True), flush=True)
            return True
        except (BrokenPipeError, ValueError):  # the reader went away (or stdout is closed)
            try:  # the interpreter's last flush must not fail too, or the exit code is 120, not ours (round 3 P3)
                os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
            except (OSError, ValueError, AttributeError, io.UnsupportedOperation):
                pass
            return False

    try:
        ptr = sp.read_pointer(a.bundle_root)
        prep = prepare_run(RunPaths(s10a=Path(ptr["s10a"]), hil=False, site_record=Path(ptr["site_record"]),
                                    registry=Path(ptr["registry"]), bundle_root=Path(ptr["bundle_root"]),
                                    vehicle=a.vehicle, lidar_config=a.lidar, settings=a.settings),
                           jobs_factory=_NoJobs, check_plan_refuses=a.plan_check == "on")
    except AssemblyRefused as err:
        say({"ok": False, "reason": f"prepare_run:{';'.join(err.reasons)}"})
        return 2
    except (ValueError, OSError) as err:
        say({"ok": False, "reason": f"input:{type(err).__name__}: {err}"})
        return 2
    got = {"map_id": getattr(prep, "map_id", None), "registration_id": registration_id(prep)}
    want = {"map_id": a.expect_map_id, "registration_id": a.expect_registration_id}
    differ = {k: {"expected": v, "current": got[k]} for k, v in want.items() if v is not None and got[k] != v}
    if differ:  # the pointer moved since the caller read its site: no container of another site comes up
        say({"ok": False, "reason": f"{rsl.PREFIX}:site_changed", "detail": differ})
        return 2
    expecting = a.expect_map_id is not None or a.expect_registration_id is not None

    def stale_site() -> list:
        # the pointer may have moved while prepare_run read the site it named (A read, B registered, A's row still in
        # the registry): the prepared registration must still be the current one (f-2 plan review r2 P2-2)
        hashes = getattr(prep, "hashes", None) or {}
        return list(sp.current_site_refusal(getattr(prep, "paths", None),
                                            row=(getattr(getattr(prep, "site", None), "row", None) or {}),
                                            s10a_sha256=hashes.get("s10a"),
                                            site_record_sha256=hashes.get("site_record"), wait_s=5.0))

    stale = stale_site() if expecting else []
    if stale:
        say({"ok": False, "reason": f"{rsl.PREFIX}:site_changed", "detail": {"current_site": stale}})
        return 2
    try:
        a.out.mkdir(parents=True, exist_ok=False)
    except OSError as err:
        say({"ok": False, "reason": f"{rsl.PREFIX}:out_exists", "detail": str(err)})
        return 2

    stop = SignalStop()
    if threading.current_thread() is threading.main_thread():  # (a test drives main() from a thread)
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, lambda *_: stop.set())
    kw = {"cpuset": a.cpuset, "cpus": None} if a.cpuset else {}
    kw["docker"] = a.docker
    try:
        launch = rsl.start(prep, out_dir=a.out, timeout_s=a.timeout_s, stop=stop, image=a.image, **kw)
    except rsl.LaunchRefused as err:
        say({"ok": False, "reason": err.reason, "detail": err.detail})
        return exit_code(err.reason)
    told, stale = False, []
    try:  # from here on the bridge is closed whatever happens, the ready line included (Codex launcher round 2 P2-5)
        # once more after the start: a registration that completed while the container came up (f-2 impl review r1
        # P2-3) -- no ready line for another site's bridge
        stale = stale_site() if expecting else []
        if stale:  # the refusal first (the caller's ready line), then the close line below
            say({"ok": False, "reason": f"{rsl.PREFIX}:site_changed", "detail": {"current_site": stale,
                                                                               "after_start": True}})
        else:
            body = launch.body
            told = say({"ok": True, "socket": launch.socket, "map_id": body.get("map_id"),
                        "registration_id": body.get("registration_id"), "bundle": body.get("bundle"),
                        "params_sha256": body["params"]["sha256"], "image_id": body.get("image_id"),
                        "container": launch.container, "warnings": launch.warnings, "record": str(launch.record)})
            while told and launch.proc.poll() is None and not stop.wait(0.2):  # nobody to attach: close at once
                pass
    finally:
        res = rsl.close(launch)
    say({"close": res})
    if stale:
        return 2
    return 0 if res.get("ok") and told else 5


if __name__ == "__main__":
    sys.exit(main())
