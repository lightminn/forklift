"""A backend as the console hub starts it (tests/unit/tools/test_console_hub.py): serves CONSOLE_HUB_PORT, writes its
closing verdict on the --hub-fd it was given. Behaviour from FAKE_CHILD (comma separated):
  exit_now     exits 3 at once, after a line on stdout
  ignore_term  ignores SIGTERM (the hub must SIGKILL it)
  unconfirmed  its verdict says the stop was not confirmed
  lease=<id>   answers a control client's hello {"t": "hello", "client_id": ...} with a state saying <id> holds the
               lease, then an ack with the lease id L-<id>; a control message "release" is answered with a
               bench_state whose lease is null
  hold=<path>  takes an exclusive flock on <path> and keeps it
  slow_listen[=<s>]  waits 30 s (or <s>) before it listens
  group_stays  leaves a child process in its group that outlives it
"""

from __future__ import annotations

import asyncio
import fcntl
import json
import os
import signal
import sys

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response


def main() -> int:
    opts = [o for o in os.environ.get("FAKE_CHILD", "").split(",") if o]
    hub_args = os.environ.get("CONSOLE_HUB_ARGS", "").split()
    fd = int(hub_args[hub_args.index("--hub-fd") + 1]) if "--hub-fd" in hub_args else None
    port = int(os.environ["CONSOLE_HUB_PORT"])
    print(f"fake child up, args {hub_args}, web root {os.environ.get('CONSOLE_HUB_WEB_ROOT')}", flush=True)
    if "exit_now" in opts:
        print("refused: fake failure", flush=True)
        return 3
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

    async def handler(ws):
        control = ws.request.path.startswith("/api/v1/control")
        async for m in ws:
            if lease is not None and control and isinstance(m, str) and m.startswith('{"t": "hello"'):
                await ws.send(json.dumps({"t": "state", "lease": {"holder": lease}}))
                await ws.send(json.dumps({"t": "ack", "of": "lease_request", "request_id": "r1",
                                          "lease_id": f"L-{lease}"}))
                continue
            if m == "release":
                await ws.send(json.dumps({"t": "bench_state", "lease": None}))
                continue
            await ws.send(m)  # echo, text or binary

    def http(connection, request):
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
