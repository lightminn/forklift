"""tools/hwday/steer_lift_run.py and drive_run.py through the console hub against the model MCU: a run ends disarmed with
the lease given back, and somebody else's STOP while it rolls ends it with nothing moving or arming again."""

from __future__ import annotations

import asyncio
import json
import os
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


def test_a_press_a_roll_and_a_foreign_stop_while_rolling(mcu_model, tmp_path):  # noqa: F811
    runs = tmp_path / "runs" / "one"
    runs.mkdir(parents=True)
    (tmp_path / "state").mkdir()
    (tmp_path / "mcu").write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(runs / "teleop.jsonl"),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"))

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})

        async def script(name, *args, on=None):
            p = await asyncio.create_subprocess_exec(
                sys.executable, str(REPO / "tools" / "hwday" / name), *args, "--port", str(port), "--repo", str(REPO),
                "--log-dir", str(tmp_path / "logs"), stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            text = ""
            async for raw in p.stdout:
                text += raw.decode()
                if on is not None and on[0] in raw.decode():
                    asyncio.get_running_loop().create_task(on[1]())
            return await p.wait(), text

        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
                page = Page(ws, "person")
                reader = asyncio.create_task(page.read())
                await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "person"}))
                await until(lambda: page.state is not None, 30, "no state")

                code, text = await script("steer_lift_run.py", "lift", "up", "1", "--runs-dir", str(tmp_path / "runs"))
                assert code == 0, text
                assert "누름 1 · 올림 1 s 요청" in text and "보드 duty 최고" in text, text

                cap = page.state["parts"]["duty_cap"]
                code, text = await script("drive_run.py", "k", "1")
                assert code == 0 and "K 1/4 duty 상한 0.11: 왼 출발" in text, text
                await until(lambda: page.state["parts"]["duty_cap"] == cap and not page.state["parts"]["off"]["steering"],
                            3, "the cap and the steering are not back")

                code, text = await script("drive_run.py", "back", "0.4")
                assert code == 0 and "disarm ack, lease_release ack" in text, text
                await until(lambda: not page.state["armed"] and page.state["lease"]["holder"] is None, 3, "not given back")

                async def stop():
                    await asyncio.sleep(2.0)  # rolling
                    await ws.send(json.dumps({"t": "stop", "request_id": "person-1", "source": "gamepad"}))

                code, text = await script("drive_run.py", "curve", "1", "--still", "0.5", on=("주행 시작", stop))
                assert code == 1 and "mode STOPPED" in text, text
                await asyncio.sleep(1.0)
                counts = [w["count"] for w in page.state["parts"]["mt"]["wheels"]]
                await asyncio.sleep(2.0)
                s = page.state
                assert s["mode"] == "STOPPED" and not s["armed"] and s["lease"]["holder"] is None
                assert [w["count"] for w in s["parts"]["mt"]["wheels"]] == counts
                reader.cancel()
        finally:
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    asyncio.run(asyncio.wait_for(go(), 240))


@pytest.mark.parametrize("args", [("sweep", "9", "--legs", "2", "--per-m", "12"), ("stand", "2")], ids=["sweep", "stand"])
def test_the_steering_is_swept_and_stood_through_a_loose_link(mcu_model, tmp_path, args):  # noqa: F811
    """drive_run.py sweep on the model MCU with the 2026-12-21 play: each leg turns the motor from one end to the other
    while it rolls, the truck ends near where it began, and tools/hwday/steer_loop.py's track has both ways. ``stand``:
    set standing from the left, then half a metre at that angle."""
    from forklift_core.plant import steer_link as sl

    runs = tmp_path / "runs" / "one"
    runs.mkdir(parents=True)
    (tmp_path / "state").mkdir()
    (tmp_path / "mcu").write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(runs / "teleop.jsonl"),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"), HUB_MODEL_ARGS=f"--steer-link {sl.load(use='loose').model_arg()}")

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        hub.origins = frozenset({f"http://127.0.0.1:{port}"})
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            p = await asyncio.create_subprocess_exec(
                sys.executable, str(REPO / "tools/hwday/drive_run.py"), *args, "--still", "0.5", "--port", str(port), "--repo", str(REPO), "--log-dir", str(tmp_path / "logs"),
                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            return p, (await p.communicate())[0].decode()
        finally:
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    p, text = asyncio.run(asyncio.wait_for(go(), 200))
    assert p.returncode == 0, text
    log = [json.loads(x) for x in next((tmp_path / "logs").glob("*.jsonl")).read_text().splitlines()]
    if args[0] == "stand":
        end = next(r for r in log if "stand_end" in r.values())
        assert abs(end["left_m"] - 0.5) < 0.08 and abs(end["turned_deg"]) < 1.0, end
        return
    ends = [r for r in log if "sweep_end" in r.values()]
    assert len(ends) == 2, text
    assert abs(ends[0]["q_rad"] - 0.157) < 0.05 and abs(ends[1]["q_rad"] + 0.157) < 0.05, ends
    assert 1.2 < ends[0]["gone_m"] < 2.3 and abs(sum(ends[1]["travel"]) / 2) < 0.5, ends
