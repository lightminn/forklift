"""tools/hwday/round_table.py: a record's rounds, their looks, legs and stands, and which of the holds the gyro turned."""

import importlib.util
import json
import math
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parents[3] / "tools" / "hwday" / "round_table.py"
spec = importlib.util.spec_from_file_location("round_table", TOOL)
rt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rt)


class Record:
    def __init__(self):
        self.rows, self.s, self.x = [], 100.0, 0.0

    def say(self, kind, **more):
        self.rows.append({"t": kind, "ns": int(self.s * 1e9), **more})

    def drive(self, phase, metres, mps, permit="DRIVING"):
        for _ in range(max(1, round(abs(metres) / mps / 0.02))):
            self.s, self.x = self.s + 0.02, self.x + (0.02 * mps if metres > 0 else -0.02 * mps)
            self.say("tick", phase=phase, odom=[self.x, 0.0, 0.0], permit=permit)

    def stand(self, phase, seconds, permit="DRIVING"):
        for _ in range(round(seconds / 0.02)):
            self.s += 0.02
            self.say("tick", phase=phase, odom=[self.x, 0.0, 0.0], permit=permit)

    def save(self, folder, cut=False):
        folder.mkdir(parents=True, exist_ok=True)
        text = "".join(json.dumps(r) + "\n" for r in self.rows)
        (folder / "run.jsonl").write_text(text + ('{"t": "tick", "ns": 1' if cut else ""), encoding="utf-8")
        return folder


def a_round(r, end="complete", gyro=True):
    r.say("b_mission")
    r.drive("approach", 1.0, 0.2)
    r.stand("approach", 1.0)  # a stand in the middle of a leg is no leg's end
    r.drive("approach", 0.5, 0.1)
    r.drive("approach", -0.4, 0.1)
    r.say("mission_result", reason="approach_only_done")
    r.say("c_relook", state="observing")
    r.stand("approach_stopped", 3.0, "LATCHED")
    r.say("c_relook", state="going", why="not_in_line")
    r.say("held_heading", gyro_s=5.0 if gyro else 0.0, wheels_s=0.0 if gyro else 5.0, bias_age_s=12.0, why=None if gyro else "bias_old")
    r.drive("insert", 0.3, 0.06)
    r.say("mission_result", reason=end)


def test_a_round_is_told(tmp_path):
    r = Record()
    a_round(r)
    ticks, events = rt.load(r.save(tmp_path / "run") / "run.jsonl")
    (one,) = rt.rounds(ticks, events)
    c = rt.tell(ticks, events, *one)
    assert (c["reason"], c["looks"], c["refused"], c["person"]) == ("complete", 1, 1, 0)
    assert (c["legs"], c["approach_legs"]) == (3, 2)
    assert c["total_s"] == pytest.approx(23.0, abs=0.1) and c["to_insert_s"] == pytest.approx(18.0, abs=0.1)
    assert c["still_s"] == pytest.approx(4.0, abs=0.1) and c["longest_still_s"] == pytest.approx(3.0, abs=0.1)
    assert c["look_s"] == pytest.approx(3.0, abs=0.1)
    assert c["end_s"] == pytest.approx(0.5 + 0.5 + 0.05 / 0.06, abs=0.1)
    assert (c["holds"], c["gyro_holds"], c["bias_age_s"], c["wheels_why"]) == (1, 1, 12.0, None)


def test_two_rounds_one_by_the_wheels_and_one_cut_off(tmp_path, capsys):
    r = Record()
    a_round(r, gyro=False)
    r.say("b_mission")
    r.drive("approach", 0.5, 0.1)
    folder = r.save(tmp_path / "run_1", cut=True)
    assert rt.main(["--json", str(folder)]) == 0
    first, second = json.loads(capsys.readouterr().out)
    assert (first["gyro_holds"], first["wheels_why"]) == (0, "bias_old 1")
    assert (second["reason"], second["holds"], second["to_insert_s"]) == ("not_ended", None, None)
    assert rt.main([str(folder)]) == 0
    out = capsys.readouterr().out
    assert "12-28 실차 1판" in out and "618.5" in out and "bias_old 1" in out


def test_a_record_with_no_round_says_so(tmp_path, capsys):
    r = Record()
    r.stand("idle", 1.0, "OFF")
    assert rt.main([str(r.save(tmp_path / "run"))]) == 1
    assert "운용 모드로 달린 판이 없습니다" in capsys.readouterr().err
    assert rt.main([str(tmp_path / "run" / "..")]) == 1  # the folder above finds the same record
    (tmp_path / "none").mkdir()
    assert rt.main([str(tmp_path / "none")]) == 1


def told(tmp_path, r):
    ticks, events = rt.load(r.save(tmp_path / "run") / "run.jsonl")
    return [rt.tell(ticks, events, *x) for x in rt.rounds(ticks, events)]


def test_what_it_tried_again_by_itself_is_the_same_round(tmp_path):
    r = Record()
    r.say("b_mission")
    r.drive("approach", 1.0, 0.1)
    r.say("mission_result", reason="blade_way_blocked")
    r.say("c_relook", state="going", why="blade_way_blocked")
    a_round(r)
    (one,) = told(tmp_path, r)
    assert one["reason"] == "complete" and one["total_s"] == pytest.approx(33.0, abs=0.1)
    assert one["approach_legs"] == 3  # each drive's own


def test_a_job_that_failed_on_the_carry_is_not_the_next_one(tmp_path):
    r = Record()
    r.say("b_mission")
    r.drive("transport", 1.0, 0.1)
    r.say("mission_result", reason="cusp_off_tolerance")
    r.stand("transport", 30.0, "LATCHED")
    a_round(r)
    first, second = told(tmp_path, r)
    assert (first["reason"], second["reason"]) == ("cusp_off_tolerance", "complete")
    assert first["total_s"] == pytest.approx(10.0, abs=0.1)


@pytest.mark.parametrize("goes_on", [True, False])
def test_a_person_called_after_a_drives_end_is_told_with_its_round(tmp_path, goes_on):
    r = Record()
    r.say("b_mission")
    r.drive("approach", 1.0, 0.1)
    r.say("mission_result", reason="prepare:known:approach:invalid_start")
    r.stand("approach", 0.1)
    r.say("c_relook", state="person", why="invalid_start")
    r.stand("approach", 20.0, "LATCHED")
    if goes_on:
        r.say("c_relook", state="observing")
    a_round(r)
    got = told(tmp_path, r)
    assert [c["reason"] for c in got] == (["complete"] if goes_on else ["prepare:known:approach:invalid_start", "complete"])


def test_a_wait_for_the_persons_press_is_told(tmp_path):
    r = Record()
    r.say("b_mission")
    r.drive("approach", 0.2, 0.1)
    r.say("operator_wait", event="start", reason="layer_latency_exceeded")
    r.stand("approach", 4.0, "REARMING")
    r.say("operator_wait", event="again", reason="layer_latency_exceeded")
    r.say("operator_wait", event="end", reason="layer_latency_exceeded", length_s=4.0)
    r.drive("approach", 0.2, 0.1)  # the same leg goes on
    r.say("mission_result", reason="complete")
    (one,) = told(tmp_path, r)
    assert (one["waits"], one["wait_s"], one["legs"]) == (1, 4.0, 1)
    assert one["end_s"] == pytest.approx(0.5, abs=0.1)


def test_a_record_cut_as_a_drive_began_took_no_time(tmp_path):
    r = Record()
    r.stand("idle", 1.0, "OFF")
    r.s += 0.1
    r.say("b_mission")
    (one,) = told(tmp_path, r)
    assert (one["reason"], one["total_s"]) == ("not_ended", 0.0)


def test_what_a_look_took(tmp_path):
    r = Record()
    r.say("b_mission")
    r.drive("approach", 0.2, 0.1)
    r.say("recognition_observed", stage="B", took_ms={"all": 60000.0})
    for all_, read in ((3000.0, 1900.0), (4000.0, 2100.0), (9000.0, None)):  # the last one's worker failed
        r.say("recognition_observed", stage="C", took_ms={"all": all_, **({} if read is None else {"read": read})})
    r.say("recognition_observed", stage="C", took_ms={})
    a_round(r)
    (one,) = told(tmp_path, r)
    assert one["look_took"] == "4.0, 최대 9.0, 읽기 2.0"


def test_where_the_truck_stood_before_the_pallet_is_told_below(tmp_path, capsys):
    r = Record()
    a_round(r)
    for aside, turned, votes, back in ((0.02, 1.0, 3, 1.7), (0.02, 1.0, 3, 1.7), (0.02, 1.0, 3, 1.7), (0.5, 9.0, 1, 1.7), (0.5, 9.0, 3, 3.4)):
        # the pallet's way in points along +y: its left is -x
        r.say("tick", phase="approach", odom=[r.x, 0.0, 0.0], permit="DRIVING", rear=[1.0 - aside, 5.0 - back, math.radians(90 + turned)])
        r.say("recognition_observed", stage="C", clusters=[{"votes": votes, "face_map": [1.0, 5.0, math.pi / 2]}])
    _, events = rt.load(r.save(tmp_path / "run_a") / "run.jsonl")
    n, aside, turned = rt.stood(events)  # neither the look of one vote nor the far one
    assert n == 3 and aside == pytest.approx((2.0, 2.0, 2.0)) and turned == pytest.approx((1.0, 1.0, 1.0))
    assert rt.main([str(tmp_path / "run_a")]) == 0
    out = capsys.readouterr().out
    assert "옆 +2.0 cm (+2.0 ~ +2.0), 방향 +1.0° (+1.0 ~ +1.0), 읽은 보기 3번" in out and "12-28 실차 (라이다 1.2°" in out


@pytest.mark.parametrize("gyro", [True, False])
def test_what_it_turned_beside_its_wheels_in_each_way_in_is_told(tmp_path, gyro):
    """The gyro's part is in the odometry already: the SLAM's is told with it, beside the wheels alone."""
    r = Record()
    r.say("b_mission")
    r.drive("approach", 1.0, 0.2)
    r.say("held_heading", phase="approach", gyro_s=5.0, wheels_s=0.0, turned_deg=0.7, bias_age_s=9.0, why=None)
    for k in range(60):
        r.drive("insert", 0.006, 0.06)
        beside = -0.30 * min(max(k - 10, 0) / 40, 1.0)
        r.say("docking_slam", phase="insert", applied=[0.0, 0.0, 0.01], received=[0.0, 0.0, 0.01 + rt.math.radians(beside)])
    if gyro:
        r.say("held_heading", phase="insert", gyro_s=6.0, wheels_s=0.0, turned_deg=0.05, bias_age_s=15.0, why=None)
    r.say("mission_result", reason="complete")
    ticks, events = rt.load(r.save(tmp_path / "run") / "run.jsonl")
    (one,) = rt.rounds(ticks, events)
    c = rt.tell(ticks, events, *one)
    assert c["in_turned"] == ("-0.25 / +0.05" if gyro else "-0.30 / -") and c["holds"] == 1
