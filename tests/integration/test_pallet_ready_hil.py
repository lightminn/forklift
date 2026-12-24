"""tools/hwday/pallet_ready.py through the console hub on the mock truck, the lift as fast as the truck's with a floor that
holds its motor (test_pallet_put_hil.py's rig): raised forks come down, the wheels roll once and count, and what is right
already is left alone. The camera is a stand-in that tells the lens's height by what the lift has done."""

import json
import threading
import time

import pytest
from test_pallet_put_hil import HELD_A, mcu_model, on_the_hub  # noqa: F401

UP_M = 0.0626  # one second's press (lift_timed.yaml)
LENS = 0.335


class Lens:
    """live.jpg and the answers of pallet_cam.py: the forks up until the lift has been driven down for as long as they need;
    ``blind``: no floor seen."""

    def __init__(self, tmp_path, *, blind=False, stuck=False, up=True):
        self.looks, self.record, self.blind, self.stuck, self.up = tmp_path / "looks", tmp_path / "runs" / "one" / "teleop.jsonl", blind, stuck, up
        self.asked, self.ends = [], threading.Event()
        threading.Thread(target=self.loop, daemon=True).start()

    def lowered(self):
        rows = [json.loads(x) for x in self.record.read_text().splitlines() if '"t": "state"' in x and x.endswith("}")]
        signs = [(r["duty_e4"][3] > 0) - (r["duty_e4"][3] < 0) for r in rows if r["duty_e4"][3]]
        return bool(signs) and signs[-1] != signs[0]  # the first press was up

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
    assert -0.45 < went < -0.15 and "정리: disarm ack, lease_release ack" in text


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
    assert code == 0 and "누름" not in text and went < -0.15, text


def test_forks_that_carry_a_pallet_are_not_lowered(mcu_model, tmp_path):  # noqa: F811
    eye = Lens(tmp_path)
    (tmp_path / "looks").mkdir()
    (tmp_path / "looks" / "on_forks.json").write_text(json.dumps({"at": time.time(), "pose": [0.0, 0.0, 0.0], "down": False}))
    try:
        code, text, went, _ = on_the_hub(mcu_model, tmp_path, HELD_A, "all", "--counted", tool="pallet_ready.py")
    finally:
        eye.ends.set()
    assert code == 1 and "팔레트가 실려 있는 것으로" in text and "조종권 받음" not in text and abs(went) < 0.02, text
