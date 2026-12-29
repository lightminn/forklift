"""tools/hwday/pallet_put.py on the mock truck: lowered and backed out of through the console hub, the lift wired and as fast
as the truck's (lift_timed.yaml: reverse, 6.3 cm/s up and 7.1 cm/s down at duty 0.6) with a floor that holds the motor; and
the loaded drive over the map to the drop place, on test_goto_drive_hil.py's bridge, map and goto client.

Not on it: the pallet itself. The mock's forks carry nothing, so neither a slower or faster loaded lowering nor a pallet that
sticks to the blades is seen here."""

import asyncio
import json
import math
import os
import subprocess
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
from test_goto_drive_hil import _attempt, _touched, run  # noqa: F401
from test_pallet_go_map_hil import rolled_a_little

CHILD = [sys.executable, str(REPO / "tests" / "integration" / "hub_teleop_lift_child.py")]
UP, DOWN = 0.06258 * 0.15 / 0.6, 0.07051 * 0.06 / 0.6  # m/s at the model's duties 0.15 and 0.06
HELD_A = 4.0  # over timed_lift.HELD_MA
# the current once something holds the forks, as the truck's record of 2026-12-29 has it (nine touch-downs): 0.6 A running, from 1 A
# to 5.2 A in 0.26 s on the floor, and on a platform 1.2 to 1.9 A over the first 0.25 s, before that climb
TOUCH = ("--lift-touch", "0.6:260:250")
TOUCH_A = 5.2
PRESS_MOST_A, ON_IT_MOST_A = 4.0, 2.5  # the truck's record by put_down.py's Touch, let go 70 ms after: 3.5 to 3.7 A at the rail's end, 1.6 to 1.7 on a platform


def pressed(rows):
    """Of a lowering's STATE rows (H driven): how hard the forks were pressed down onto what held them (the top current, A), and
    for how long over 1 A -- the truck's front came up under it (user, 2026-12-29)."""
    high = [abs(r["current_ma"][3]) / 1000.0 for r in rows if abs(r["current_ma"][3]) > 1000]
    return {"top_a": round(max(high, default=0.0), 1), "over_1a_s": round(len(high) * 0.01, 2)}


def on_the_hub(model, tmp_path, held_a, *args, tool="pallet_put.py", first=None, late=None, model_args=""):
    """The forks up by one second's press (or ``first(hub, page's counts, looks)`` instead), then ``tool`` (pallet_put.py) ``args``: (its exit code, its text, the wheels' mean way in m,
    the H rows of the record after it began)."""
    from forklift_core.plant import steer_link as sl
    from forklift_core.plant.real_vehicle import load_real_vehicle

    runs, looks = tmp_path / "runs" / "one", tmp_path / "looks"
    for p in (runs, looks, tmp_path / "state"):
        p.mkdir(parents=True, exist_ok=True)
    (tmp_path / "mcu").write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(model), HUB_RECORD=str(runs / "teleop.jsonl"), FORKLIFT_STATE_DIR=str(tmp_path / "state"),
               HUB_LIFT_OPEN=f"{UP:.6f}:{DOWN:.6f}:0:{held_a}",
               HUB_MODEL_ARGS=f"--lift-wired-reverse 1 --steer-link {sl.load(use='loose').model_arg()} {model_args}".strip())
    if late is not None:
        env["HUB_LATE"] = late
    car = load_real_vehicle(REPO / "config/real/vehicle.yaml")
    k = [2 * math.pi * r / n for r, n in zip(car.wheel_radius_m, car.counts_per_wheel_rev, strict=True)]

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})

        async def script(name, *more):
            p = await asyncio.create_subprocess_exec(
                sys.executable, str(REPO / "tools" / "hwday" / name), *more, "--port", str(port), "--repo", str(REPO), "--runs-dir",
                str(tmp_path / "runs"), "--log-dir", str(tmp_path / "logs"), stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            return (await p.communicate())[0].decode(), p.returncode

        reader = None
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
                page = Page(ws, "person")
                reader = asyncio.create_task(page.read())
                await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "person"}))
                await until(lambda: page.state is not None and (page.state.get("parts") or {}).get("mt"), 30, "no state")
                counts = lambda: [w["count"] for w in page.state["parts"]["mt"]["wheels"]]  # noqa: E731
                if first is None:
                    text, code = await script("steer_lift_run.py", "lift", "up", "1")
                    assert code == 0, text
                else:
                    looks.mkdir(exist_ok=True)
                    await first(hub, counts(), looks)
                    page = Page(ws, "person")
                    again = await connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None)
                    page.ws, _old = again, reader.cancel()
                    reader = asyncio.create_task(page.read())
                    await again.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "person"}))
                    await until(lambda: page.state is not None and (page.state.get("parts") or {}).get("mt"), 30, "no state")
                was, size = counts(), (runs / "teleop.jsonl").stat().st_size
                text, code = await script(tool, *args, "--looks", str(looks))
                await asyncio.sleep(1.0)
                assert not page.state["armed"] and page.state["lease"]["holder"] is None
                return code, text, sum((n - o) * m for n, o, m in zip(counts(), was, k, strict=True)) / 2.0, size
        finally:
            if reader is not None:
                reader.cancel()
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    code, text, gone, size = asyncio.run(asyncio.wait_for(go(), 240))
    print(text, gone)
    rows = [json.loads(x) for x in (runs / "teleop.jsonl").read_bytes()[size:].split(b"\n") if b'"t": "state"' in x and x.endswith(b"}")]
    return code, text, gone, [r for r in rows if r["duty_e4"][3] != 0]


def test_the_forks_go_down_to_the_floor_and_straight_out(mcu_model, tmp_path):  # noqa: F811
    code, text, gone, lift = on_the_hub(mcu_model, tmp_path, HELD_A, "down", "--lift-cm", "6")
    assert code == 0 and "끝까지 내려옴" in text, text
    assert gone == pytest.approx(-(0.275 + 0.45), abs=0.06)
    took = (lift[-1]["mcu_time_us"] - lift[0]["mcu_time_us"]) / 1e6
    assert 0.6 < took < 1.6  # ended by the floor, not by the time's margins (1.69 s)
    assert len({r["duty_e4"][3] > 0 for r in lift}) == 1  # one way only


@pytest.mark.parametrize("late", ["down,0.02,0.06,4", "down,0.2,2.0,2"], ids=["four-times", "for-2s"])
def test_a_lowering_cut_short_goes_on_to_the_floor(mcu_model, tmp_path, late):  # noqa: F811
    code, text, gone, lift = on_the_hub(mcu_model, tmp_path, HELD_A, "down", "--lift-cm", "6", late=late)
    assert code == 0 and "끝까지 내려옴" in text and text.count("남은 만큼 이어 누릅니다") >= int(late.split(",")[3]), text
    assert gone == pytest.approx(-(0.275 + 0.45), abs=0.06)
    assert len({r["duty_e4"][3] > 0 for r in lift}) == 1


def test_the_forks_let_down_on_the_floor_are_not_pressed_on(mcu_model, tmp_path):  # noqa: F811
    """The truck, four times on 2026-12-29: 5.2 A, 0.3 s of it over 3 A."""
    code, text, gone, lift = on_the_hub(mcu_model, tmp_path, TOUCH_A, "down", "--lift-cm", "6", model_args=" ".join(TOUCH))
    print("PRESSED", json.dumps(pressed(lift)), flush=True)
    assert code == 0 and "끝까지 내려옴" in text and gone == pytest.approx(-(0.275 + 0.45), abs=0.06), text
    assert pressed(lift)["top_a"] <= PRESS_MOST_A


def test_a_floor_never_felt_leaves_the_truck_where_it_is_until_a_person_says_out(mcu_model, tmp_path):  # noqa: F811
    code, text, gone, _ = on_the_hub(mcu_model, tmp_path / "a", 0.0, "down")
    assert code == 1 and "끝까지 내려온 전류가 안 보임" in text and "pallet_put.py out" in text and abs(gone) < 0.02, text
    code, text, gone, lift = on_the_hub(mcu_model, tmp_path / "b", 0.0, "out")
    assert code == 0 and gone == pytest.approx(-(0.275 + 0.45), abs=0.06) and not lift, text


def test_the_loaded_truck_drives_to_the_drop_place_on_the_loaded_outline(run, tmp_path):  # noqa: F811
    """The face at (4.0, 0.0): the rear axle about 3 m ahead of the start."""
    base, looks = tmp_path, tmp_path / "looks"

    def drive(port, truth):
        asyncio.run(rolled_a_little(port))
        return subprocess.Popen([sys.executable, str(REPO / "tools/hwday/pallet_put.py"), "put", "--at", "4.0", "0.0", "0", "--until", "there",
                                 "--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(base / "a" / "runs"),
                                 "--log-dir", str(base / "logs")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    a = _attempt(run, base / "a", drive=drive)
    print(a["page"]["out"], a["truth"], json.dumps(a["timing"]))
    assert a["page"]["code"] == 0 and "놓을 자리에 도착" in a["page"]["out"], a["page"]["out"]
    goal = [e for e in a["goto_events"] if e["event"] == "goal"][0]
    assert goal["outline"] == pytest.approx([1.42, 0.17, 0.36], abs=0.005) and goal["avoid"] == []
    x, y, yaw = a["truth"]
    assert math.hypot(x - (4.0 - 1.015), y) < 0.25 and abs(yaw) < math.radians(15)
    said = [e for f in (base / "logs").glob("*_pallet_put_*.jsonl") for line in f.read_text().splitlines()
            if (e := json.loads(line)).get("e") == "place"]
    assert len(said) == 1 and said[0]["by"] == "arrived"  # where the client believes it stands, near the truth
    assert math.dist(said[0]["face"][:2], (x + 1.015 * math.cos(yaw), y + 1.015 * math.sin(yaw))) < 0.15
    assert _touched(a["truth_path"]) is None
    assert a["strict"][:3] == [(False, True), (True, False), (False, True)]  # the strict permit for the drive only
    assert a["r"].b.scan_permit.outline is None  # the truck's own again afterwards
    assert a["r"].b.arbiter.lease is None and not a["r"].b.arbiter.armed
