"""tools/hwday/pallet_far_record.sh on the real console bridge, the real legs and the model MCU; the camera is a stand-in that
answers with where the wheels' counts put the truck. Once through; and a STOP at the ruler, which ends it (a cleared one: the unit tests)."""

import asyncio
import json
import os
import shutil
import sys

import pytest
from test_console_hub_hil import (  # noqa: F401
    REPO,
    Page,
    ch,
    connect,
    free_port,
    mcu_model,
    serve,
    until,
)

CHILD = [sys.executable, str(REPO / "tests" / "integration" / "hub_teleop_lift_child.py")]
CAMERA = '''import json, os, signal, sys, time
from pathlib import Path
import pallet_look as pl
looks, args = Path(os.environ["LOOKS"]), sys.argv[1:]
if "--ask" in args:
    now, kept, begun = pl.wheel_counts(), looks / "first", time.time()
    if not kept.exists():
        kept.write_text(json.dumps(now))
    tip = 0.28 - sum(n - o for n, o in zip(now, json.loads(kept.read_text()))) / 2 * float(os.environ["PER_COUNT"])
    (looks / "latest.json").write_text(json.dumps({"id": "x", "ok": True, "live": True, "from": begun, "at": time.time(), "counts": now,
        "say": [], "tip_to_face_m": tip, "near_tip_to_face_m": tip, "across_m": 0.0, "yaw_deg": 0.0}))
    print(f"읽은 프레임 8/8 · 포크 끝→앞면 {tip * 100:.1f} cm")
elif "--max-s" in args:
    print("프레임 210 저장")
else:
    def stop(*_): raise SystemExit(print("프레임 9 저장"))
    signal.signal(signal.SIGINT, stop)
    while True:
        (looks / "live.jpg").write_text("x"); time.sleep(0.1)
'''


@pytest.mark.parametrize("stop", [False, True], ids=["through", "stopped at the ruler"])
def test_on_the_real_console(mcu_model, tmp_path, stop):  # noqa: F811
    from forklift_core.plant.real_vehicle import load_real_vehicle

    car = load_real_vehicle(REPO / "config/real/vehicle.yaml")
    per = 2 * 3.141592653589793 * car.wheel_radius_m[0] / car.counts_per_wheel_rev[0]
    runs, looks, tools = tmp_path / "runs" / "one", tmp_path / "looks", tmp_path / "hwday"
    runs.mkdir(parents=True)
    looks.mkdir()
    (looks / "teach.json").write_text("{}")
    shutil.copytree(REPO / "tools/hwday", tools, ignore=shutil.ignore_patterns("__pycache__"))
    (tools / "pallet_cam.py").write_text(CAMERA)
    leg = (tools / "insert_run.py").read_text()
    assert leg.count("COAST = 0.028 ") == 1
    (tools / "insert_run.py").write_text(leg.replace("COAST = 0.028 ", "COAST = -0.01 "))  # the model rolls on 4 cm more than the truck
    (tmp_path / "state").mkdir()
    (tmp_path / "mcu").write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(runs / "teleop.jsonl"), FORKLIFT_STATE_DIR=str(tmp_path / "state"))

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None, origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})
        reader = None
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
                page = Page(ws, "person")
                reader = asyncio.create_task(page.read())
                await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "person"}))
                await until(lambda: page.state is not None and (page.state.get("parts") or {}).get("mt"), 30, "no state")
                first = [w["count"] for w in page.state["parts"]["mt"]["wheels"]]
                p = await asyncio.create_subprocess_exec(
                    "bash", str(tools / "pallet_far_record.sh"), "go", stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
                    env=dict(os.environ, HOME=str(tmp_path), LOOKS=str(looks), PY=sys.executable, REPO=str(REPO), PORT=str(port), FREE_GB="0",
                             TELEOP_RUNS=str(tmp_path / "runs"), PER_COUNT=str(per)))
                text = ""
                async for raw in p.stdout:
                    text += raw.decode()
                    if "자로 재세요" in raw.decode():
                        assert not page.state["armed"]
                        if stop:
                            await ws.send(json.dumps({"t": "stop", "request_id": "person-1", "source": "gamepad"}))
                            await until(lambda: page.state["mode"] == "STOPPED", 5, "no STOP")
                        (looks / "ruler").write_text("120 98\n")
                code = await p.wait()
                await asyncio.sleep(1.0)
                assert not page.state["armed"] and page.state["lease"]["holder"] is None
                gone = [(w["count"] - n) * per for w, n in zip(page.state["parts"]["mt"]["wheels"], first, strict=True)]
                return code, text, sum(gone) / 2
        finally:
            if reader is not None:
                reader.cancel()
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    code, text, gone = asyncio.run(asyncio.wait_for(go(), 280))
    print(text, gone)
    if stop:
        assert code == 1 and "STOP" in text and gone > 0.4  # in it still
    else:
        assert code == 0 and gone == pytest.approx(0.28 + 0.275 - 0.45 - 1.0, abs=0.12), text
