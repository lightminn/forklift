"""#27 (lead 2026-12-07): the operating run's camera step (``real_autonomy._hold_camera``) -- a stream that never starts
is met with one hardware reset at the start (the owner closed first, a fresh lock and owner after), before any byte to
the board; depth or the IMU still silent refuses the start as any camera failure, colour alone is a warning."""
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import d435i_owner as d4  # noqa: E402
import real_autonomy as tool  # noqa: E402


class _Owner:
    serial = "SN1"

    def __init__(self, missing):
        self.missing = list(missing)

    def wait_first(self, timeout_s):
        return list(self.missing)

    def imu_face(self):
        return "face"


class _Hold:
    def __init__(self, log, missing):
        self.owner, self.log = _Owner(missing), log

    def start(self):
        self.log.append("start")

    def close(self):
        self.log.append("close")


def _factory(log, plan, reset=None):
    it = iter(plan)

    def make(cfgs):
        log.append("lock")
        return _Hold(log, next(it))

    def default_reset(serial):
        log.append(("reset", serial))
        return {"gone_s": 0.5, "back_s": 3.0}

    make.reset_device = reset or default_reset
    return make


def _run(plan, reset=None, changed=()):
    log = []
    rr = SimpleNamespace(owner_configs=lambda files: "cfgs", owner_config_changed=lambda paths, hashes: list(changed))
    prep = SimpleNamespace(owner_files=None, paths=None, hashes=None)
    held, end = SimpleNamespace(owner_hold=None), {}
    code = tool._hold_camera(rr, prep, held, end, _factory(log, plan, reset))  # noqa: SLF001
    return code, log, held, end


def test_every_stream_came_no_reset():
    code, log, held, end = _run([[]])
    assert code is None and log == ["lock", "start"] and held.owner_face == "face"
    assert getattr(held, "camera_reset", None) is None and "camera_reset" not in end


def test_a_silent_stream_is_met_with_one_reset_and_a_fresh_owner():
    code, log, held, end = _run([["g", "a"], []])
    assert code is None and log == ["lock", "start", "close", ("reset", "SN1"), "lock", "start"]
    assert held.camera_reset["missing"] == ["g", "a"] and held.camera_reset["still_missing"] == []
    assert end["camera_reset"]["back_s"] == 3.0 and held.owner_face == "face"


def test_depth_or_imu_still_silent_refuses_the_start():
    code, log, held, end = _run([["a"], ["a"]])
    assert code == 2 and end["refused"] == ["camera_first_sample_missing_after_reset:a"]
    assert held.owner_hold is not None  # the fresh hold: the run's cleanup closes it


def test_colour_alone_still_silent_goes_on_with_its_record():
    code, log, held, end = _run([["color"], ["color"]])
    assert code is None and held.camera_reset["still_missing"] == ["color"]


def test_a_failed_reset_refuses_with_both_reasons_and_holds_nothing():
    def reset(serial):
        raise d4.CameraResetFailed("camera_reset_failed: SN1 not back within 15 s")

    code, log, held, end = _run([["g"], []], reset=reset)
    assert code == 2 and end["refused"] == ["camera_first_sample_missing:g",
                                            "camera_reset_failed: SN1 not back within 15 s"]
    assert held.owner_hold is None and log == ["lock", "start", "close"]


def test_the_files_are_judged_again_under_the_fresh_lock():
    code, log, held, end = _run([["g"], []], changed=())
    assert code is None
    calls = {"n": 0}

    def changed(paths, hashes):
        calls["n"] += 1
        return [] if calls["n"] == 1 else ["config_changed_since_prep:depth"]

    log2 = []
    rr = SimpleNamespace(owner_configs=lambda files: "cfgs", owner_config_changed=changed)
    held2, end2 = SimpleNamespace(owner_hold=None), {}
    prep = SimpleNamespace(owner_files=None, paths=None, hashes=None)
    code2 = tool._hold_camera(rr, prep, held2, end2, _factory(log2, [["g"], []]))  # noqa: SLF001
    assert code2 == 2 and end2["refused"] == ["config_changed_since_prep:depth"] and calls["n"] == 2
