"""#27 (lead 2026-12-07): the operating run's camera step (``real_autonomy._hold_camera``) -- a stream that never starts
is met with one hardware reset at the start (the owner closed with its serial's lock kept, a fresh owner on that serial
after), before the sources and the console. What stays wrong is a warning, never a refusal (Codex #27 r1 P2-3): C7
judges the accelerometer as always; a failed reset leaves the camera off. A reported loss is never reset."""
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import d435i_owner as d4  # noqa: E402
import real_autonomy as tool  # noqa: E402


class _Lock:
    def __init__(self, log):
        self.log = log

    def release(self):
        self.log.append("release")


class _Owner:
    serial = "SN1"

    def __init__(self, log, missing, lost=None, close_fails=False):
        self.log, self.missing, self.lost, self.close_fails = log, list(missing), lost, close_fails

    def wait_first(self, timeout_s):
        return list(self.missing)

    def loss_probe(self):
        return self.lost

    def imu_face(self):
        return "face"

    def close(self):
        self.log.append("owner_close")
        if self.close_fails:
            raise OSError("stuck")


class _Hold:
    def __init__(self, log, owner, lock):
        self.owner, self.log, self.lock, self.started = owner, log, lock, False

    def start(self):
        self.started = True
        self.log.append("start")

    def close(self):
        self.log.append("close")


def _factory(log, plan, reset=None, lost=None, close_fails=False):
    it = iter(plan)

    def make(cfgs, keep=None):
        log.append(("lock", "kept") if keep is not None else "lock")
        lock = keep[1] if keep is not None else _Lock(log)
        return _Hold(log, _Owner(log, next(it), lost=lost, close_fails=close_fails), lock)

    def default_reset(serial):
        log.append(("reset", serial))
        return {"gone_s": 0.5, "back_s": 3.0}

    make.reset_device = reset or default_reset
    return make


def _run(plan, changed=(), **kw):
    log = []
    rr = SimpleNamespace(owner_configs=lambda files: "cfgs", owner_config_changed=lambda paths, hashes: list(changed))
    prep = SimpleNamespace(owner_files=None, paths=None, hashes=None)
    held, end = SimpleNamespace(owner_hold=None, owner_face=None), {}
    code = tool._hold_camera(rr, prep, held, end, _factory(log, plan, **kw))  # noqa: SLF001
    return code, log, held, end


def test_every_stream_came_no_reset():
    code, log, held, end = _run([[]])
    assert code is None and log == ["lock", "start"] and held.owner_face == "face"
    assert getattr(held, "camera_reset", None) is None and "camera_reset" not in end


def test_a_silent_stream_is_met_with_one_reset_on_the_same_serial_under_the_kept_lock():
    code, log, held, end = _run([["g", "a"], []])
    assert code is None
    assert log == ["lock", "start", "owner_close", ("reset", "SN1"), ("lock", "kept"), "start"]  # no release between
    assert held.camera_reset["missing"] == ["g", "a"] and held.camera_reset["still_missing"] == []
    assert held.camera_reset["why"] is None and end["camera_reset"]["back_s"] == 3.0 and held.owner_face == "face"
    assert getattr(held, "camera_off_reason", None) is None


def test_a_stream_still_silent_after_the_reset_is_a_warning_and_the_run_goes_on():
    code, log, held, end = _run([["a"], ["a"]])
    assert code is None and held.camera_reset["still_missing"] == ["a"] and held.owner_face == "face"


def test_a_failed_reset_leaves_the_camera_off_and_the_run_goes_on():
    def reset(serial):
        raise d4.CameraResetFailed("camera_reset_failed: SN1 not back within 15 s")

    code, log, held, end = _run([["g"], []], reset=reset)
    assert code is None and held.owner_hold is None and log == ["lock", "start", "owner_close", "release"]
    assert held.camera_off_reason.startswith("camera_reset:CameraResetFailed") and held.owner_face is None


def test_an_owner_that_will_not_close_is_not_reset_and_keeps_its_lock_for_the_cleanup():
    resets = []
    code, log, held, end = _run([["g"]], close_fails=True, reset=lambda s: resets.append(s))
    assert code is None and resets == [] and held.owner_hold is not None and held.owner_hold.lock is not None
    assert held.camera_off_reason.startswith("camera_reset:OSError")


def test_a_reported_loss_is_never_reset():
    resets = []
    code, log, held, end = _run([["g"]], lost="device_removed", reset=lambda s: resets.append(s))
    assert code is None and resets == [] and log == ["lock", "start"] and held.owner_face == "face"


def test_the_files_are_judged_again_under_the_kept_lock():
    calls = {"n": 0}

    def changed(paths, hashes):
        calls["n"] += 1
        return [] if calls["n"] == 1 else ["config_changed_since_prep:depth"]

    log = []
    rr = SimpleNamespace(owner_configs=lambda files: "cfgs", owner_config_changed=changed)
    held, end = SimpleNamespace(owner_hold=None, owner_face=None), {}
    prep = SimpleNamespace(owner_files=None, paths=None, hashes=None)
    code = tool._hold_camera(rr, prep, held, end, _factory(log, [["g"], []]))  # noqa: SLF001
    assert code == 2 and end["refused"] == ["config_changed_since_prep:depth"] and calls["n"] == 2


def test_an_accel_still_silent_takes_the_imu_face_away_and_a_depth_still_silent_the_recognition():
    code, log, held, end = _run([["a"], ["a"]])
    assert code is None and held.imu_off_reason == "camera_reset:accel_silent"
    assert getattr(held, "recognition_off_reason", None) is None
    code, log, held, end = _run([["depth"], ["depth"]])
    assert code is None and held.recognition_off_reason == "camera_reset:depth_silent"
    assert getattr(held, "imu_off_reason", None) is None


def test_a_loss_reported_while_the_owner_closes_is_not_reset():
    log = []
    plan = iter([["g"]])

    def make(cfgs, keep=None):
        log.append("lock")
        owner = _Owner(log, next(plan))
        real = owner.close

        def close():
            real()
            owner.lost = "device_removed"
        owner.close = close
        return _Hold(log, owner, _Lock(log))

    make.reset_device = lambda serial: log.append("reset") or {}
    rr = SimpleNamespace(owner_configs=lambda files: "cfgs", owner_config_changed=lambda p, h: [])
    held, end = SimpleNamespace(owner_hold=None, owner_face=None), {}
    prep = SimpleNamespace(owner_files=None, paths=None, hashes=None)
    assert tool._hold_camera(rr, prep, held, end, make) is None  # noqa: SLF001
    assert "reset" not in log and held.camera_off_reason == "camera_reset:ResetSkipped: lost:device_removed"


def test_the_default_owner_factory_takes_the_kept_lock(monkeypatch):
    """Codex #27 r2 P2-1: run_real's own factory rebuilds on the kept serial and lock."""
    seen = {}
    monkeypatch.setattr(d4, "hold_d435i", lambda *a, **k: seen.update(k) or "hold")
    cfgs = SimpleNamespace(depth="d", camera="c", imu=SimpleNamespace(accel_hz=200, gyro_hz=200), gap_max_s=0.1)
    assert tool._hold_d435i_owner(cfgs, keep=("SN1", "lock")) == "hold" and seen["keep"] == ("SN1", "lock")  # noqa: SLF001
