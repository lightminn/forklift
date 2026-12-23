"""A backend as the console hub starts it (tests/unit/tools/test_console_hub.py): serves CONSOLE_HUB_PORT, writes its
closing verdict on the --hub-fd it was given. Behaviour from FAKE_CHILD (comma separated):
  exit_now     exits 3 at once, after a line on stdout
  refuse_now   exits 2 at once, its refusal list on the hub fd (a hub_end line) and an indented JSON on stdout, as the
               operating run does (console hub PR-3)
  end_why      on SIGTERM-less exit (``exit`` sent on a control socket) ends 0 with a hub_end line ``mission_done``
  ignore_term  ignores SIGTERM (the hub must SIGKILL it)
  unconfirmed  its verdict says the stop was not confirmed
  lease=<id>   answers a control client's hello {"t": "hello", "client_id": ...} with a state saying <id> holds the
               lease, then an ack with the lease id L-<id>; a control message "release" is answered with a
               bench_state whose lease is null
  hold=<path>  takes an exclusive flock on <path> and keeps it
  slow_listen[=<s>]  waits 30 s (or <s>) before it listens
  loop[=<s>]   answers GET /api/v1/alive: a main loop that turns, and stops for good after <s> seconds
  loop_back=<s>  the stopped loop turns again <s> seconds after it stopped
  silent=<s>   after <s> seconds its server's thread answers nothing more
  group_stays  leaves a child process in its group that outlives it
"""

from __future__ import annotations

import asyncio
import faulthandler
import fcntl
import json
import os
import signal
import sys
import time

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response


def main() -> int:
    opts = [o for o in os.environ.get("FAKE_CHILD", "").split(",") if o]
    hub_args = os.environ.get("CONSOLE_HUB_ARGS", "").split()
    fd = int(hub_args[hub_args.index("--hub-fd") + 1]) if "--hub-fd" in hub_args else None
    port = int(os.environ["CONSOLE_HUB_PORT"])
    print(f"fake child up, args {hub_args}, web root {os.environ.get('CONSOLE_HUB_WEB_ROOT')}", flush=True)
    print(f"teleop args {os.environ.get('CONSOLE_HUB_TELEOP_ARGS')}", flush=True)  # the variant's (PR-E)
    if os.environ.get("FAKE_SURVEY_RECORD"):  # the survey's start line, as teleop_bridge prints it
        print(json.dumps({"survey": os.environ["FAKE_SURVEY_RECORD"]}), flush=True)
    if "exit_now" in opts:
        print("refused: fake failure", flush=True)
        return 3
    if "refuse_now" in opts:
        print(json.dumps({"run": False, "refused": ["current_site_stale:s10a", "device_busy:77"]}, indent=2), flush=True)
        if fd is not None:
            os.write(fd, b'{"t":"hub_end","mode":"operating","why":["current_site_stale:s10a","device_busy:77"]}\n')
        return 2
    held = None
    for o in opts:
        if o.startswith("hold="):
            held = open(o[5:], "w")  # noqa: SIM115 -- kept open for the lock
            fcntl.flock(held, fcntl.LOCK_EX)
    lease = next((o[6:] for o in opts if o.startswith("lease=")), None)
    if "group_stays" in opts:  # a grandchild in the same process group, ignoring nothing: SIGTERM ends it
        import subprocess

        subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"])
    stop = asyncio.Event()
    value = lambda name: next((float(o.partition("=")[2] or "inf") for o in opts if o.partition("=")[0] == name), None)  # noqa: E731
    loop_s, back_s, silent_s, t0 = value("loop"), value("loop_back"), value("silent"), time.monotonic()
    if loop_s is not None:
        faulthandler.register(signal.SIGUSR1, all_threads=True)

    async def handler(ws):
        control = ws.request.path.startswith("/api/v1/control")
        async for m in ws:
            if lease is not None and control and isinstance(m, str) and m.startswith('{"t": "hello"'):
                await ws.send(json.dumps({"t": "state", "lease": {"holder": lease}}))
                await ws.send(json.dumps({"t": "ack", "of": "lease_request", "request_id": "r1",
                                          "lease_id": f"L-{lease}"}))
                continue
            if m == "exit" and "end_why" in opts:
                if fd is not None:
                    os.write(fd, b'{"t":"hub_end","mode":"operating","why":["mission_done"]}\n')
                stop.set()
                return
            if m == "release":
                await ws.send(json.dumps({"t": "bench_state", "lease": None}))
                continue
            await ws.send(m)  # echo, text or binary

    def http(connection, request):
        up = time.monotonic() - t0
        if silent_s is not None and up > silent_s:
            time.sleep(300)
        if request.path == "/api/v1/alive" and loop_s is not None:
            age = up - loop_s if up > loop_s and not (back_s is not None and up > loop_s + back_s) else 0.01
            body = json.dumps({"loop_age_s": age, "stacks": True, "board": {"mode": "ARMED"}}).encode()
            return Response(200, "OK", Headers([("Content-Length", str(len(body)))]), body)
        if request.path == "/index.html":
            body = f"fake page {port}".encode()
            return Response(200, "OK", Headers([("Content-Type", "text/html"), ("Content-Length", str(len(body)))]),
                            body)
        if request.path == "/api/v1/control" and request.headers.get("Origin") not in (
                None, f"http://127.0.0.1:{port}"):
            return connection.respond(403, "origin not allowed\n")
        return None

    async def run():
        loop = asyncio.get_running_loop()
        if "ignore_term" in opts:
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        else:
            loop.add_signal_handler(signal.SIGTERM, stop.set)
        slow = next((o for o in opts if o.startswith("slow_listen")), None)
        if slow is not None:
            await asyncio.sleep(float(slow.partition("=")[2] or 30))
        async with serve(handler, "127.0.0.1", port, process_request=http):
            await stop.wait()
        if fd is not None:
            verdict = {"t": "hub_close", "mode": "fake", "stop": "unconfirmed" if "unconfirmed" in opts else "confirmed",
                       "reason": "fake_reason" if "unconfirmed" in opts else None}
            os.write(fd, (json.dumps(verdict) + "\n").encode())

    asyncio.run(run())
    return 0


if __name__ == "__main__":
    sys.exit(main())
