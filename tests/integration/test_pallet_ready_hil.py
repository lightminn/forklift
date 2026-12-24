"""tools/hwday/pallet_ready.py through the console hub on the mock truck, the lift as fast as the truck's with a floor that
holds its motor (test_pallet_put_hil.py's rig): raised forks come down, the wheels roll once and count, and what is right
already is left alone. The camera is a stand-in that tells the lens's height by what the lift has done."""

import asyncio
import json
import sys
import threading
import time

import pytest
from test_pallet_put_hil import HELD_A, REPO, mcu_model, on_the_hub  # noqa: F401

sys.path.insert(0, str(REPO / "tools"))
import hub_round as hr  # noqa: E402

UP_M = 0.0626  # one second's press (lift_timed.yaml)
MODEL = 0.25  # test_pallet_put_hil's speeds are at the model's duties, 0.15 of the 0.6 up; down 0.06 of 0.6
UP, DOWN = 0.06258 * MODEL, 0.07051 * MODEL
LENS = 0.335


class Lens:
    """live.jpg and the answers of pallet_cam.py: the forks up until the lift has been driven down for as long as they need;
    ``blind``: no floor seen."""

    def __init__(self, tmp_path, *, blind=False, stuck=False, up=True):
        self.looks, self.record, self.blind, self.stuck, self.up = tmp_path / "looks", tmp_path / "runs" / "one" / "teleop.jsonl", blind, stuck, up
        self.asked, self.ends = [], threading.Event()
        threading.Thread(target=self.loop, daemon=True).start()

    def lowered(self):
        """By how long the motor was driven each way, as fast as lift_timed.yaml's; the first press was up."""
        rows = [json.loads(x) for x in self.record.read_text().splitlines() if '"t": "state"' in x and x.endswith("}")]
        high, up = 0.0, None
        for a, b in zip(rows, rows[1:], strict=False):
            if d := b["duty_e4"][3]:
                up = d > 0 if up is None else up
                s = min(0.1, (b["mcu_time_us"] - a["mcu_time_us"]) / 1e6)
                high = max(0.0, high + (UP if (d > 0) == up else -DOWN) * s / MODEL)
        return high < 0.01

    def loop(self):
        while not self.ends.wait(0.05):
            if not self.looks.exists():
                continue
            (self.looks / "live.jpg").write_text("x")
            if not (ask := self.looks / "ask.json").exists():
                continue
            me = json.loads(ask.read_text())["id"]
            ask.unlink()
            up = self.up and (self.stuck or not self.lowered())
            lens = None if self.blind else LENS + (UP_M if up else 0.0)
            self.asked.append(lens)
            (self.looks / "latest.json").write_text(json.dumps({"id": me, "ok": False, "at": time.time(), "lines": ["x"], "lens_m": lens}))
            (self.looks / "answer.json").write_text(json.dumps({"id": me, "ok": False, "lines": ["x"]}))


@pytest.mark.parametrize("blind", (False, True))
def test_raised_forks_come_down_and_the_wheels_roll_once(mcu_model, tmp_path, blind):  # noqa: F811
    eye = Lens(tmp_path, blind=blind)
    try:
        code, text, went, rows = on_the_hub(mcu_model, tmp_path, HELD_A, "all", "--counted", tool="pallet_ready.py")
    finally:
        eye.ends.set()
    print(text)
    assert code == 0 and "포크가 바닥에 있음" in text and len(eye.asked) == 2
    assert -0.25 < went < -0.02 and "정리: disarm ack, lease_release ack" in text


def test_forks_that_stay_up_are_a_persons_and_nothing_rolls(mcu_model, tmp_path):  # noqa: F811
    eye = Lens(tmp_path, stuck=True)
    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "all", "--counted", tool="pallet_ready.py")
    finally:
        eye.ends.set()
    assert code == 1 and "포크가 바닥까지 안 내려감(아직 약 6 cm)" in text and abs(went) < 0.02, text


def test_forks_on_the_floor_are_not_pressed_again(mcu_model, tmp_path):  # noqa: F811
    eye = Lens(tmp_path, up=False)
    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "all", "--counted", tool="pallet_ready.py")
    finally:
        eye.ends.set()
    assert code == 0 and "누름" not in text and -0.25 < went < -0.02, text


def test_wheels_that_never_count_are_rolled_three_times_and_told(mcu_model, tmp_path):  # noqa: F811
    eye = Lens(tmp_path, up=False)
    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "wheels", "--counted", tool="pallet_ready.py", model_args="--wheel-friction 0.98:0.99")
    finally:
        eye.ends.set()
    assert code == 1 and text.count("반대쪽으로 조금 더") == 2 and "앞뒤로 3번 굴려 봤는데" in text and abs(went) < 0.02, text


def test_forks_that_carry_a_pallet_are_not_lowered(mcu_model, tmp_path):  # noqa: F811
    eye = Lens(tmp_path)
    (tmp_path / "looks").mkdir()
    (tmp_path / "looks" / "on_forks.json").write_text(json.dumps({"at": time.time(), "pose": [0.0, 0.0, 0.0], "down": False}))
    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "all", "--counted", tool="pallet_ready.py")
    finally:
        eye.ends.set()
    assert code == 1 and "팔레트가 실려 있는 것으로" in text and "조종권 받음" not in text and abs(went) < 0.02, text


def test_the_hubs_round_with_the_real_scripts_tells_its_stage_and_why_it_stopped(mcu_model, tmp_path):  # noqa: F811
    """This rig's console has no map: the round readies itself, and the drive over the map says why it does not begin; asked to
    go on it finds the wheels in order and says the same."""
    eye, seen, ends = Lens(tmp_path, up=False), [], []

    async def first(hub, _, looks):
        port = int(next(iter(hub.origins)).rsplit(":", 1)[1])
        r = hr.Round(hr.RoundConfig(port, looks, tmp_path / "round_logs", tmp_path / "runs"), lambda: seen.append(r.status()), print)
        for go in (lambda: r.start([3.0, 0.0, 0.0], [5.0, 1.0, 90.0]), r.next):
            assert await go() == (True, None)
            while r.running:
                await asyncio.sleep(0.1)
            ends.append(r.status())
        await r.close()

    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "wheels", "--counted", tool="pallet_ready.py", first=first)
    finally:
        eye.ends.set()
    for st in ends:
        assert (st["state"], st["stage"], st["step"], st["done"], st["why"], st["can"]["next"]) == ("stopped", "goto", 2, ["ready"], "콘솔이 지도 이동 모드가 아님", True)
    stages = [x["stage"] for x in seen if x["state"] == "running" and x["stage"]]
    assert list(dict.fromkeys(stages)) == ["ready", "goto", "wheels"], stages
    assert code == 0 and abs(went) < 0.02 and "확인됨" in text, text  # rolled by the round already
