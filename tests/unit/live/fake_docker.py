#!/usr/bin/env python3
"""A stand-in for the docker CLI in the real SLAM launcher's tests (docs/plans/2026-12-05-real-slam-bridge-launcher.md 3).

Every call appends its argv (without the leading ``-H ENDPOINT``) to ``$FAKE_DOCKER_STATE/calls.jsonl`` and the endpoint
it named (or null) to ``hosts.jsonl``. A started container is a process of its own, apart from every CLI call, as
docker's are. ``$FAKE_DOCKER_MODE`` is a comma list of behaviours:

- ``info -f {{.Name}}``: this host's name (``other_host``: another name);
- ``image inspect -f {{.Id}} TAG``: prints ``$FAKE_DOCKER_IMAGE_ID`` (``no_image``: "No such image", exit 1;
  ``no_daemon``: "Cannot connect", exit 1);
- ``ps -a[q] [--no-trunc] --filter label=K=V [--format "{{.ID}} {{.Names}}"]``: the containers whose label K is V --
  those in ``leftover`` (``id lockvalue [owner]`` per line, owner defaulting to this user's) and those created -- as
  IDs (cut to 12 characters without ``--no-trunc``), or ``ID name`` with ``--format``; ``rm -f REF...`` kills and drops them (``rm_fail``: exit 1, nothing dropped;
  ``container_stays``: the entry stays after its process is killed); ``ps_fail``: every ps exits 1 (``ps_fail_after_create``: once a container is made);
- ``create ... --name N --label K=V ... IMAGE bash -c SCRIPT``: records the mounts and labels, prints the ID
  (``create_hang``: never answers; ``create_fail``: exit 125 with nothing made; ``create_fail_after``: the container is
  made, then exit 125 with no ID printed -- a CLI that failed after the daemon answered; ``create_prints_other``: it
  prints an ID other than the one made; ``create_prints_other_then_fails``: that, then exit 125;
  ``create_prints_other_then_hangs``: that, then no answer);
- ``start REF``: runs the container as a detached process: it listens on ``/run/slam/slam.sock`` (the
  ``-v host:/run/slam`` mount), writes ``/out/bridge_ready``, takes one connection, unlinks the name (as
  ``real_slam_bridge.serve``) and exits 0 once the peer closes. ``exit_before_ready``: prints to its log and exits 3;
  ``never_ready``: sleeps; ``linger``: after the peer closed it keeps sleeping; ``ignore_term``: SIGTERM ignored (PID 1
  without a handler);
- ``wait REF``: blocks until the container's process ends, prints its exit code (``wait_dies``: exits 1 at once, the
  container untouched);
- ``logs REF``: what the container printed (``logs_fail``: a driver that cannot be read, exit 1); ``stop -t S REF``: SIGTERM to the container, then SIGKILL after S seconds.
"""

from __future__ import annotations

import hashlib
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

STATE = Path(os.environ["FAKE_DOCKER_STATE"])
MODE = set(filter(None, os.environ.get("FAKE_DOCKER_MODE", "").split(",")))


LOCK_KEY, OWNER_KEY = "forklift.real_slam", "forklift.real_slam.owner"


def _leftover() -> list:
    """``[(id, labels)]``: one ``id lockvalue [owner]`` per line of ``leftover``."""
    f = STATE / "leftover"
    rows = [ln.split() for ln in f.read_text().splitlines()] if f.is_file() else []
    me = f"{os.getuid()}@{socket.gethostname()}"
    return [(r[0], {LOCK_KEY: r[1] if len(r) > 1 else "", OWNER_KEY: r[2] if len(r) > 2 else me}) for r in rows if r]


def _name(ref: str) -> str:
    f = STATE / f"{ref}.name"
    return f.read_text() if f.is_file() else ref


def _meta(name: str):
    f = STATE / f"{name}.created"
    return json.loads(f.read_text()) if f.is_file() else None


def _pid(name: str):
    try:
        return int((STATE / f"{name}.pid").read_text())
    except (OSError, ValueError):
        return None


def _alive(pid) -> bool:
    if pid is None:
        return False
    try:
        os.kill(pid, 0)
        stat = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return False
    return stat.rsplit(")", 1)[1].split()[0] != "Z"


def _kill(name: str, sig) -> None:
    pid = _pid(name)
    if _alive(pid):
        os.kill(pid, sig)


def create(argv: list) -> int:
    if "create_hang" in MODE:
        while True:
            time.sleep(0.1)
    if "create_fail" in MODE:
        print("docker: Error response from daemon: invalid mount", file=sys.stderr)
        return 125
    mounts, name, labels, i = {}, None, {}, 0
    while i < len(argv):
        a = argv[i]
        if a in ("-v", "--name", "--label"):
            v = argv[i + 1]
            if a == "-v":
                host, _, rest = v.partition(":")
                mounts[rest.split(":")[0]] = host
            elif a == "--name":
                name = v
            else:
                k, _, val = v.partition("=")
                labels[k] = val
            i += 2
            continue
        i += 1
    cid = hashlib.sha256(name.encode()).hexdigest()
    (STATE / f"{name}.created").write_text(json.dumps({"mounts": mounts, "labels": labels}))
    (STATE / f"{cid}.name").write_text(name)
    if "create_fail_after" in MODE:
        print("docker: lost the daemon's answer", file=sys.stderr)
        return 125
    if "create_prints_other_then_hangs" in MODE:  # (made, as the others above)
        print("e" * 64, flush=True)
        while True:
            time.sleep(0.1)
    if "create_prints_other_then_fails" in MODE:
        print("e" * 64, flush=True)
        print("docker: lost the daemon's answer", file=sys.stderr)
        return 125
    print("e" * 64 if "create_prints_other" in MODE else cid)
    return 0


def container(name: str) -> int:
    """The container's own process (started detached by ``start``)."""
    mounts = _meta(name)["mounts"]
    code = 0
    if "ignore_term" in MODE:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    else:
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    try:
        if "exit_before_ready" in MODE:
            print("bridge: localization bundle unreadable", flush=True)
            code = 3
            return code
        if "never_ready" in MODE:
            while True:
                time.sleep(0.1)
        path = Path(mounts["/run/slam"]) / "slam.sock"
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(str(path))
        server.listen(1)
        (Path(mounts["/out"]) / "bridge_ready").write_text("ready\n")
        print("bridge: listening", flush=True)
        conn, _ = server.accept()
        server.close()
        os.unlink(path)
        while conn.recv(4096):
            pass
        conn.close()
        while "linger" in MODE:
            time.sleep(0.1)
        return code
    except SystemExit as e:
        code = int(e.code or 0)
        raise
    finally:
        (STATE / f"{name}.exit").write_text(str(code))


def start(argv: list) -> int:
    name = _name(argv[-1])
    if _meta(name) is None:
        print(f"Error: No such container: {argv[-1]}", file=sys.stderr)
        return 1
    with (STATE / f"{name}.log").open("ab") as log:
        p = subprocess.Popen([sys.executable, __file__, "__container", name], stdin=subprocess.DEVNULL, stdout=log,
                             stderr=log, start_new_session=True)
    (STATE / f"{name}.pid").write_text(str(p.pid))
    return 0


def wait(argv: list) -> int:
    if "wait_dies" in MODE:
        return 1
    name = _name(argv[-1])
    if _meta(name) is None:  # removed (or never made): a new wait is an error, as docker's
        print(f"Error response from daemon: No such container: {argv[-1]}", file=sys.stderr)
        return 1
    while _alive(_pid(name)):
        time.sleep(0.02)
    f = STATE / f"{name}.exit"
    print(f.read_text() if f.is_file() else "137")
    return 0


def main() -> int:
    argv = sys.argv[1:]
    if argv[:1] == ["__container"]:
        return container(argv[1])
    host = None
    if argv[:1] == ["-H"]:
        host, argv = argv[1], argv[2:]
    with (STATE / "calls.jsonl").open("a") as f:
        f.write(json.dumps(argv) + "\n")
    with (STATE / "hosts.jsonl").open("a") as f:
        f.write(json.dumps(host) + "\n")
    cmd = argv[0] if argv else ""
    if cmd == "info":
        print("elsewhere" if "other_host" in MODE else socket.gethostname())
        return 0
    if cmd == "image":
        if "no_daemon" in MODE:
            print("Cannot connect to the Docker daemon", file=sys.stderr)
            return 1
        if "no_image" in MODE:
            print(f"Error: No such image: {argv[-1]}", file=sys.stderr)
            return 1
        print(os.environ.get("FAKE_DOCKER_IMAGE_ID", "sha256:" + "a" * 64))
        return 0
    if cmd == "ps":
        if "ps_fail" in MODE or ("ps_fail_after_create" in MODE and any(STATE.glob("*.created"))):
            print("Error response from daemon: timeout", file=sys.stderr)
            return 1
        filters = [argv[i + 1] for i, a in enumerate(argv) if a == "--filter"]
        k, _, v = next(f.removeprefix("label=") for f in filters if f.startswith("label=")).partition("=")
        rows = [(i, i, labels) for i, labels in _leftover()]
        for f in STATE.glob("*.created"):
            n = f.name.removesuffix(".created")
            rows.append((hashlib.sha256(n.encode()).hexdigest(), n, json.loads(f.read_text())["labels"]))
        fmt, full = "--format" in argv, "--no-trunc" in argv  # docker shortens IDs to 12 without --no-trunc
        print("\n".join(f"{i if full else i[:12]} {n}" if fmt else (i if full else i[:12])
                        for i, n, labels in rows if labels.get(k) == v))
        return 0
    if cmd == "rm":
        if "rm_fail" in MODE:
            return 1
        refs = {_name(r) for r in argv[2:]}
        keep = [f"{i} {lb[LOCK_KEY]} {lb[OWNER_KEY]}" for i, lb in _leftover() if i not in refs]
        (STATE / "leftover").write_text("\n".join(keep))
        for n in refs:
            _kill(n, signal.SIGKILL)
            if "container_stays" not in MODE:
                (STATE / f"{n}.created").unlink(missing_ok=True)
        return 0
    if cmd == "stop":
        t, name = float(argv[2]), _name(argv[3])
        pid = _pid(name)
        if _alive(pid):
            os.kill(pid, signal.SIGTERM)
            end = time.monotonic() + t
            while time.monotonic() < end and _alive(pid):
                time.sleep(0.02)
            if _alive(pid):
                os.kill(pid, signal.SIGKILL)
        return 0
    if cmd == "logs":
        if "logs_fail" in MODE:
            print('Error response from daemon: configured logging driver does not support reading', file=sys.stderr)
            return 1
        f = STATE / f"{_name(argv[-1])}.log"
        sys.stdout.write(f.read_text() if f.is_file() else "")
        return 0
    if cmd == "create":
        return create(argv[1:])
    if cmd == "start":
        return start(argv[1:])
    if cmd == "wait":
        return wait(argv[1:])
    print(f"fake docker: unknown {argv}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
