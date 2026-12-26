"""TEST ONLY: two pallets placed on the console's map and carried one after the other in one operating run
(docs/plans/2026-12-17-map-placement.md PR-8) -- the presses of the operating card, in the order it offers them. Nothing
is read from the registration: each pallet's place and its drop are the person's placing on the map.

    python person_two.py PORT OUT
Writes OUT/person_two.json (person.py's form); exit 0: both were carried and the truck came back twice."""

from __future__ import annotations

import asyncio
import json
import math
import os
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import person  # noqa: E402
import world  # noqa: E402
from person import Person, Stopped, console  # noqa: E402

from forklift_core.live.real_loop import GO_STOPS  # noqa: E402

# (the pallet, its drop, a drop tried first that the map refuses), x m, y m, yaw deg: the world's first pallet is
# MOCK_PALLET. The second is set down where the first one stood (2 m before the fork tips), its drop beside the first
# one's by 1.1 m; nearer the block of the other side the truck has 0.1 m too little. A drop on something raised has three
# more numbers: its height, and the size of what is there along and across the pallet, m (world.STANDS). As many of the
# first ones as MOCK_PALLET names stand there from the beginning. world.job has the other form: one put down is taken again
TWO = json.loads(os.environ.get("MOCK_TWO_SPOTS",
                                "[[[3.6,0,0],[3.5,-1.5,-90],[3.0,-1.5,-90]],[[3.6,0,0],[4.6,-1.5,-90]]]"))
JOBS = [world.job(e) for e in TWO]
RAISED = any(len(j["drop"]) > 3 for j in JOBS)
CAMERA = os.environ.get("MOCK_CAMERA", "0") != "0"  # one start, the pallet read by the camera (operating_pty.camera)
PALLET_MISPLACED = [float(v) for v in os.environ.get("MOCK_MISPLACED", "0,0,0").split(",")]  # map minus true place


def _pose(spot) -> list:
    return [float(spot[0]), float(spot[1]), math.radians(float(spot[2]))]


class Cards(Person):
    """Every press with the status the page had then: the card it showed is the page's own rule on it (placement.js)."""

    async def press(self, kind: str, /, **kw) -> dict:
        with open(self.out / "cards.jsonl", "a") as f:
            f.write(json.dumps({"press": kind, "at": time.monotonic(), "status": self.status}, default=str) + "\n")
        return await super().press(kind, **kw)


async def _set_down(p: Person, pose: list, *, turn: bool = False) -> None:
    ask = p.out / "put.json"
    (p.out / "put.tmp").write_text(json.dumps({"turn": pose} if turn else pose))
    os.replace(p.out / "put.tmp", ask)
    await p.until(lambda: not ask.exists(), 10, "the world did not take the next pallet")
    p.saw("the pallet is turned" if turn else "the next pallet is set down", pose=pose)


async def _again(p: Person, kind: str, fields, timeout: float = 60.0) -> dict:
    """A press the page offers again while the truck has not stood long enough."""
    end = time.monotonic() + timeout
    while True:
        r = await p.press(kind, must=False, **fields())
        if r["t"] == "ack":
            return r
        if time.monotonic() > end:
            raise Stopped(f"{kind}: {r.get('reason')} {r.get('detail')}")
        await asyncio.sleep(0.5)


def _pallet_now(p: Person) -> list:
    """The pallet carried last, as a person sees it."""
    return list(struct.unpack("<3d", (p.out / "pallet_now").read_bytes()[:24]))


async def _carry(p: Person, n: int, mark: list, spot: list, tried: list | None, stay: int) -> None:
    """``mark``: the pallet's place as pressed on the map; ``stay``: how many stand where the truck put them, after it."""
    drop = _pose(spot)
    st = lambda: p.status or {}  # noqa: E731
    place = lambda: st().get("placement") or {}  # noqa: E731
    pid, did = place()["pallet_id"], place()["drop_id"]
    await p.press("place", item="pallet", id=pid, pose=mark)

    on = {"surface_m": spot[3], "support_m": spot[4:6]} if len(spot) > 3 else {"surface_m": 0} if RAISED else {}

    async def put_drop(at: list) -> dict:
        r = await p.press("place", item="drop", id=did, pose=at, **on)
        t0, seen = time.monotonic(), {}

        def judged() -> bool:
            c = place().get("check") or {}
            if c.get("rev") != r["placement_rev"] or c.get("state") == "checking":
                seen["for_s"] = c.get("for_s", seen.get("for_s"))
                return False
            return True

        await p.until(judged, 400, "the map gave no answer")
        c = {k: v for k, v in place()["check"].items() if k != "path"}
        p.saw("the map says", n=n, drop=at, after_s=round(time.monotonic() - t0, 1), searched_s=seen.get("for_s"), check=c,
              path_points=len(place()["check"].get("path") or []))
        return c

    if tried is not None and (c := await put_drop(tried))["state"] != "bad":
        raise Stopped(f"the spot with too little room was not told: {c}")
    c = await put_drop(drop)
    # as the page: with a way to where the camera reads it, the truck is asked all the same (operate.js)
    if not CAMERA and (c["state"] != "ok" or c.get("too_close")):
        raise Stopped(f"pallet {n} cannot be reached from here: {c}")
    if (st().get("permit") or {}).get("start_rearms"):  # [시작] lets the truck go after the last one's end, as the page's
        gen = (await p.press("rearm"))["control_gen"]
        await p.until(lambda: st()["permit"]["state"] == "OFF" and st()["control_gen"] == gen, 20, "not released")
    for check in ([] if CAMERA else ["d5_pocket"]) + (["imu"] if not CAMERA or st().get("imu_unqualified") else []):
        await p.press("check_bypass", check=check, on=True)
    camera = lambda: {}  # noqa: E731
    if CAMERA:  # the page's one start (operate.js, realpanel.js startFields): the way there, the camera's read, and in
        confirm = lambda: st().get("b_confirm") or {}  # noqa: E731
        camera = lambda: dict(b_key=confirm()["key"], relook=True, goes_on=True)  # noqa: E731
        await p.until(lambda: confirm().get("key") and confirm().get("goes_on") is True and isinstance(st().get("still_serial"), int)
                      and confirm().get("register_serial") == st().get("register_serial"), 60, f"no start by the camera is offered (the map: {c})")
    await _again(p, "operator_start", lambda: dict(pallet_id=pid, targets_revision=st()["targets_revision"],
                                                   register_serial=place()["pallet"]["register_serial"],
                                                   still_serial=st()["still_serial"], **camera()))
    await _again(p, "mission_submit", lambda: dict(pallet_id=pid, destination_id=did, targets_revision=st()["targets_revision"],
                                                   **({"register_serial": st()["register_serial"]} if CAMERA else {})))
    t0, answered, last, ran = time.monotonic(), set(), None, False
    while True:
        s = st()
        m = s.get("mission") or {}
        now = (m.get("phase"), m.get("status"), s.get("mode"), (s.get("permit") or {}).get("state"))
        if now != last:
            last = now
            p.saw("phase", n=n, phase=now[0], status=now[1], mode=now[2], permit=now[3], truth=p.truth()[1:6])
        ran = ran or now[1] not in (None, "idle")
        if p.final is not None or p.ws.state.name != "OPEN":
            raise Stopped(f"the run ended during pallet {n}: {p.final}")
        if (relook := s.get("c_relook") or {}).get("state") == "person":
            raise Stopped(f"pallet {n}: the camera's read calls the person: {relook}")
        op = s.get("operator_request")
        if op is not None and op["serial"] not in answered:
            p.saw("the truck asks", n=n, kind=op["kind"], truth=p.truth()[1:6])
            await asyncio.sleep(1.0)  # the person looks
            a = await p.press("operator_answer", must=False, kind=op["kind"], serial=op["serial"], verdict=p.looks(op))
            if a["t"] == "ack" or a.get("reason") in ("stale_operator_request", "no_operator_request"):
                answered.add(op["serial"])
        if now[1] == "recovery_required":
            raise Stopped(f"pallet {n} ended in {now[0]}: {m.get('end_reason')}")
        permit = s.get("permit") or {}
        on_way = CAMERA and m.get("end_reason") in ("approach_only_done", "b_plan_changed", *GO_STOPS)  # the way there; its read is next
        if ran and not on_way and now[1] == "idle" and now[3] == "LATCHED" and (
                permit.get("start_rearms") or str(permit.get("reason")).startswith("mission_end:")):
            break  # ended, or failed: only a finished one is let go by the next [시작] (29839 waited a failed one out)
        if time.monotonic() - t0 > 1700.0:
            raise Stopped(f"pallet {n} did not end in 1700 s: {now}")
        await asyncio.sleep(0.05)
    end = (st().get("mission") or {}).get("end_reason")
    p.saw("the mission ended", n=n, end_reason=end, took_s=round(time.monotonic() - t0, 1), put_down=place().get("put_down"),
          truth=p.truth()[1:6], pose=(st().get("map") or {}).get("pose"))
    if end != "complete" or len(place().get("put_down") or []) != stay:
        raise Stopped(f"pallet {n}: {end}, put down {place().get('put_down')}")


async def _come_up(p, *, first: bool = True) -> None:
    st = lambda: p.status or {}  # noqa: E731
    await p.until(lambda: (st().get("permit") or {}).get("state") == "OFF" and st().get("standing"), 90,
                  "the console did not open")
    await p.press("lease_request")
    # the first run of a truck with no record of its own (mock_ops.sbatch leaves none): [현장 복구 완료] first, then
    # [재위치 확인], as the page's card has them
    if first and not isinstance(st().get("field_recovery"), int):
        raise Stopped("the first run did not open with a field recovery: a record was there")
    if isinstance(rid := st().get("field_recovery"), int):
        await p.press("recovery", recovery_id=rid, action="done")
        await p.until(lambda: st().get("field_recovery") is None, 20, "the field recovery did not close")
    if (st().get("placement") or {}).get("put_down"):
        raise Stopped("the folder still has pallets put down by a run before: start from its own copy of the map")
    end = time.monotonic() + 60.0
    while (st().get("relocalize") or {}).get("state") != "confirmed":
        if (gen := st().get("relocalize_generation")) is not None:
            await p.press("relocalize_confirm", generation=gen, must=False)
        await asyncio.sleep(1.5)
        if time.monotonic() > end:
            raise Stopped(f"the start position was not confirmed: {st().get('relocalize')}")
    p.saw("the start position", start_choice=st().get("start_choice"), pose=(st().get("map") or {}).get("pose"), truth=p.truth()[1:4])


async def _says_where(port: int, out: Path, log: dict, *, must: bool = False) -> None:
    """The run asks where the truck stands when its scans fit more than one place of the map: a person presses the one it
    stands at, and the run started anew is there."""
    async with console(port, out, log) as p:
        st = lambda: p.status or {}  # noqa: E731
        await p.until(lambda: st().get("standing") and (st().get("start_choice") if must
                                                        else (st().get("permit") or {}).get("state") == "OFF"),
                      90, "the run does not ask where it is" if must else "the console did not open")
        choice, (tx, ty, tyaw) = st().get("start_choice"), p.truth()[1:4]
        if choice is None:
            return
        p.saw("the truck asks where it is", choice=choice, truth=(tx, ty, tyaw))
        at = min(choice["candidates"], key=lambda c: math.hypot(c[0] - tx, c[1] - ty))
        await p.press("lease_request")
        await p.press("start_place", id=choice["id"], pose=at)
        await p.press("lease_release")
    await person.mode(port, out, {}, "operating")


async def pick(port: int, out: Path, log: dict) -> None:
    """MOCK_PICK=1: the operating run ends, the place it left is made another one, and the run comes up asking. A person
    presses the place the truck stands at, and the run started anew is there (2026-12-25 operating-start-place)."""
    await _says_where(port, out, log)
    async with console(port, out, log) as p:
        await _come_up(p)
    await person.mode(port, out, {}, "off")
    left = next(Path(os.environ["SLAM_BUNDLE_ROOT"]).glob("last_place.json"))
    d = json.loads(left.read_text())
    x, y, yaw = d["pose"]
    left.write_text(json.dumps({**d, "pose": [x + 1.5, y + 0.5, yaw + 0.6]}))
    await person.mode(port, out, {}, "operating")
    await _says_where(port, out, log, must=True)


async def two(port: int, out: Path, log: dict) -> None:
    await _says_where(port, out, log)
    async with console(port, out, log) as p:
        st = lambda: p.status or {}  # noqa: E731
        await _come_up(p, first=not os.environ.get("MOCK_PICK"))
        if os.environ.get("MOCK_LATE"):  # something put down by the truck now: in no map (world.py LATE)
            (out / "blocks_now").touch()
            await asyncio.sleep(2.0)
        stay = 0
        for n, job in enumerate(JOBS, 1):
            if job["pallet"] == "put":
                mark = [float(v) for v in st()["placement"]["put_down"][-1]["pose"]]
                x, y, yaw = _pallet_now(p)
                if job["turn"]:
                    await _set_down(p, [x, y, yaw + math.radians(job["turn"])], turn=True)
            else:
                stay += 1
                x, y, yaw = _pose(job["pallet"])
                mark = [a + b for a, b in zip((x, y, yaw), _pose(PALLET_MISPLACED))]
                if n > len(world.PALLETS):
                    await _set_down(p, [x, y, yaw])
            p.saw("the job begins", n=n, mark=mark, pallet=[x, y, yaw + math.radians(job["turn"])])
            await _carry(p, n, mark, job["drop"], _pose(job["tried"]) if job["tried"] else None, stay)


def main() -> int:
    port, out = int(sys.argv[1]), Path(sys.argv[2])
    log: dict = {"phase": "two", "spots": TWO, "misplaced": PALLET_MISPLACED, "events": []}
    code = 0
    person.Person = Cards  # console() opens this one
    try:
        if os.environ.get("MOCK_PICK"):
            asyncio.run(pick(port, out, log))
        asyncio.run(two(port, out, log))
    except Exception as exc:  # noqa: BLE001 -- where it stopped is the result
        log["stopped"] = f"{type(exc).__name__}: {exc}"
        print("STOPPED", log["stopped"][:1500], flush=True)
        code = 1
    (out / "person_two.json").write_text(json.dumps(log, ensure_ascii=False, indent=1, default=str))
    return code


if __name__ == "__main__":
    sys.exit(main())
