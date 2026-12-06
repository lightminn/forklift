"""Transport plan PR-c1 C2b (docs/plans/2026-12-03-real-full-pipeline.md, PR-c rows): the loaded stop record -- a
record, not a gate. Each zero cap, motion hold or STOP while loaded and moving gives one ``loaded_stop`` row with the
achieved stop distance against the model's; ``undetermined`` when the evidence is not there."""

from forklift_core.live.loaded_stop import LoadedStopWatch, stop_model_m

MODEL = {"latency_s": 0.52, "decel_mps2": 0.5, "margin_m": 0.05}


def step(w, t, speed, odom, **kw):
    args = {"loaded": True, "trigger": False, "sent": "wheel0", "fresh": True, "resumed": False,
            "link_lost": False, "model": MODEL, "odom_broken": False}
    args.update(kw)
    return w.step(t, speed=speed, odom=odom, **args)


def test_the_model_is_the_permissions_stop_distance():
    assert abs(stop_model_m(0.12, MODEL) - (0.12 * 0.52 + 0.12 ** 2 / 1.0 + 0.05)) < 1e-12
    assert stop_model_m(0.12, None) is None


def test_a_stop_inside_the_model_is_within():
    w = LoadedStopWatch()
    assert step(w, 0.0, 0.12, 1.0, trigger=True) == []
    assert step(w, 0.02, 0.08, 1.002) == []
    rows = step(w, 0.04, 0.0, 1.03)
    assert len(rows) == 1 and rows[0]["t"] == "loaded_stop" and rows[0]["verdict"] == "within", rows
    assert abs(rows[0]["distance_m"] - 0.03) < 1e-9 and rows[0]["sent"] == "wheel0"
    assert abs(rows[0]["model_m"] - stop_model_m(0.12, MODEL)) < 1e-12


def test_a_stop_beyond_the_model_is_over():
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0, trigger=True, sent="disarm")
    rows = step(w, 0.5, 0.0, 1.0 + stop_model_m(0.12, MODEL) + 0.01)
    assert rows[0]["verdict"] == "over" and rows[0]["sent"] == "disarm", rows


def test_one_row_per_stop_and_none_while_standing_or_unloaded():
    w = LoadedStopWatch()
    assert step(w, 0.0, 0.0, 1.0, trigger=True) == []  # standing: no stop to measure
    assert step(w, 0.1, 0.12, 1.0, trigger=True, loaded=False) == []  # unloaded
    step(w, 0.2, 0.12, 1.0, trigger=True)
    assert step(w, 0.22, 0.1, 1.01, trigger=True) == []  # a second trigger in the same stop
    assert len(step(w, 0.3, 0.0, 1.02)) == 1
    assert step(w, 0.32, 0.0, 1.02, trigger=True) == []


def test_the_evidence_gaps_are_undetermined():
    for kw, reason in (({"fresh": False}, "no_fresh_reading"),):
        w = LoadedStopWatch()
        rows = step(w, 0.0, 0.12, 1.0, trigger=True, **kw)
        assert rows and rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == reason, rows
    for kw, reason in (({"link_lost": True}, "link_loss"), ({"resumed": True}, "resumed")):
        w = LoadedStopWatch()
        step(w, 0.0, 0.12, 1.0, trigger=True)
        rows = step(w, 0.02, 0.1, 1.002, **kw)
        assert rows and rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == reason, rows
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0, trigger=True)
    rows = w.close(0.02)
    assert rows and rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == "shutdown", rows
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0, trigger=True, model=None)
    rows = step(w, 0.1, 0.0, 1.03, model=None)
    assert rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == "no_model", rows


def test_a_loaded_leg_end_records_the_achieved_deceleration():
    w = LoadedStopWatch()
    for i, v in enumerate((0.12, 0.12, 0.10, 0.06, 0.02, 0.0)):
        step(w, i * 0.1, v, 1.0 + i * 0.01)
    row = w.leg_end(0.5, 0.0)
    assert row["t"] == "loaded_leg_end" and abs(row["decel_mps2"] - 0.12 / 0.4) < 1e-9, row
    assert LoadedStopWatch().leg_end(0.0, 0.0) is None


def test_no_frame_written_on_the_decision_tick_is_undetermined():
    """Codex PR-c1 impl round 1 P2-3: a stop decided on a tick that wrote no frame (no wait frame sent) is not
    measured from there."""
    w = LoadedStopWatch()
    rows = step(w, 0.0, 0.12, 1.0, trigger=True, sent="none")
    assert rows and rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == "no_frame_sent", rows


def test_an_odometry_break_during_the_stop_is_undetermined():
    """Codex PR-c1 impl round 1 P2-3: a broken odometry drops that stretch's travel from the running total."""
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0, trigger=True)
    rows = step(w, 0.02, 0.1, 1.002, odom_broken=True)
    assert rows and rows[0]["verdict"] == "undetermined" and rows[0]["reason"] == "odometry_break", rows
    w = LoadedStopWatch()
    rows = step(w, 0.0, 0.12, 1.0, trigger=True, odom_broken=True)
    assert rows and rows[0]["reason"] == "odometry_break", rows


def test_the_frame_sent_is_what_was_written_whole_this_tick():
    """Codex PR-c1 impl round 2 P2-3: an emergency tick with no frame written whole is no DISARM sent -- the stop is
    measured only from a frame that went out."""
    from forklift_core.live.loaded_stop import sent_of

    assert sent_of([], wait=False) == "none"
    assert sent_of([("DISARM", None)], wait=False) == "disarm"
    assert sent_of([("drive", 0.1), ("DISARM", None)], wait=False) == "disarm"
    assert sent_of([("STOP", None)], wait=False) == "stop"
    assert sent_of([("hold", 0.0)], wait=True) == "wheel0"
    assert sent_of([("stop", 0.0)], wait=False) == "drive0"  # a zero DRIVE booked as ``stop``
    assert sent_of([("ARM", None)], wait=False) == "none"  # round 3: an ARM is no stop frame
    assert sent_of([("drive", 0.05)], wait=False) == "none"  # a moving DRIVE is no stop frame
    assert sent_of([("drive", None)], wait=False) == "none"  # nor one whose speed is not booked


def test_an_invalid_speed_is_no_standstill():
    """Codex PR-c1 impl round 4 P2: a speed with no delay bound reads 0.0 with ``valid`` False -- during a stop it
    concludes nothing (the stop is judged on the next valid reading); on the decision tick, a truck seen moving just
    before is a stop that cannot be measured (undetermined)."""
    w = LoadedStopWatch()
    assert step(w, 0.0, 0.12, 1.0, trigger=True) == []
    assert step(w, 0.02, 0.0, 1.01, speed_valid=False) == []  # not a standstill at 1 cm
    assert step(w, 0.04, 0.06, 1.03) == []
    rows = step(w, 0.10, 0.0, 1.06)
    assert len(rows) == 1 and rows[0]["verdict"] == "within" and abs(rows[0]["distance_m"] - 0.06) < 1e-9, rows
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0)  # moving, no trigger
    rows = step(w, 0.02, 0.0, 1.002, trigger=True, speed_valid=False)
    assert [(r["verdict"], r["reason"]) for r in rows] == [("undetermined", "no_valid_speed")], rows
    assert rows[0]["speed_mps"] == 0.12
    w = LoadedStopWatch()
    step(w, 0.0, 0.0, 1.0)  # standing
    assert step(w, 0.02, 0.0, 1.0, trigger=True, speed_valid=False) == []


def test_a_stop_undetermined_at_its_decision_is_not_measured_again_until_it_ends():
    """Codex PR-c1 impl round 5 P2: invalid decision ticks in a row give the stop's one undetermined row; when the
    reading comes back mid-stop the same stop is not measured afresh (it would see only the rest of the travel, 6.3 of
    8.5 cm, and say within). It ends on a valid standstill or a resume; the next trigger is a new stop."""
    w = LoadedStopWatch()
    step(w, 0.0, 0.12, 1.0)
    rows = step(w, 0.02, 0.0, 1.002, trigger=True, speed_valid=False)
    assert [r["reason"] for r in rows] == ["no_valid_speed"], rows
    assert step(w, 0.04, 0.0, 1.022, trigger=True, speed_valid=False) == []
    assert step(w, 0.06, 0.10, 1.04, trigger=True) == []  # valid and moving again: still the same stop
    assert step(w, 0.10, 0.0, 1.085, trigger=True) == []  # stands: ends quietly
    assert w.active is None and w.close(0.12) == []
    assert step(w, 0.2, 0.12, 1.2, trigger=True) == []  # a new stop, measured
    assert [r["verdict"] for r in step(w, 0.3, 0.0, 1.23)] == ["within"]
    w = LoadedStopWatch()
    rows = step(w, 0.0, 0.12, 1.0, trigger=True, fresh=False)
    assert [r["reason"] for r in rows] == ["no_fresh_reading"]
    assert step(w, 0.02, 0.10, 1.002, trigger=True, fresh=False, link_lost=True) == []  # no second row


def test_a_stop_broken_while_measured_is_not_measured_again_until_it_ends():
    """Codex PR-c1 impl round 6 P2: a stop whose odometry or link breaks while it is measured gives its one
    undetermined row and stays that stop -- the reading back mid-stop starts no new measurement of its rest."""
    for kw, reason in (({"odom_broken": True}, "odometry_break"), ({"link_lost": True}, "link_loss")):
        w = LoadedStopWatch()
        assert step(w, 0.0, 0.12, 1.0, trigger=True) == []
        rows = step(w, 0.02, 0.10, 1.022, trigger=True, **kw)
        assert [(r["verdict"], r["reason"]) for r in rows] == [("undetermined", reason)], rows
        assert step(w, 0.04, 0.08, 1.04, trigger=True) == []  # back, still moving: the same stop
        assert step(w, 0.10, 0.0, 1.085, trigger=True) == []  # stands: ends quietly
        assert w.active is None and w.close(0.2) == []
