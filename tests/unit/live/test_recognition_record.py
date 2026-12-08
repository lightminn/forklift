"""``--record-recognition`` (lead 2026-12-08): each observation's input and result kept by a writer thread that never
holds the worker up, stops below the free-space floor with one warning row, and reads back as a ``Frozen``."""
import json
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import recognition_record as rr
from forklift_core.live import recognition_worker as rw


def _frozen(stage="B", n=3):
    frames = tuple({"frame_number": 100 + i, "t0_ns": i * 10, "t1_ns": i * 10 + 5,
                    "z16": np.arange(48, dtype=np.uint16).reshape(6, 8) + i, "lift_m": 0.0} for i in range(n))
    return rw.Frozen(stage=stage, pallet_id="p", stop_id=("s", 1), frames=frames, t_first_ns=0, t_last_ns=25,
                     token=(1, 2), odom_rear=(0.1, 0.2, 0.03), rear_offset_m=0.3, correction=(0.0, 0.0, 0.0),
                     reloc_key=("r", 1), mount_record="abc", spec=SimpleNamespace(deck_depth_m=0.5), spec_hash="sh",
                     config_hash="ch", range_map=None, range_revision=2, decision={"n_b_frames": 3}, params=None,
                     start_ref_odom=(0.0, 0.0, 0.0), frames_wanted=5)


def _wait(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.01)
    assert cond()


def test_an_observation_reads_back_whole(tmp_path):
    rows = []
    rec = rr.ObservationRecorder(tmp_path / "recognition", mount={"sha12": "abc"}, events=rows.append,
                                 disk_free=lambda p: 10 ** 12)
    fz = _frozen()
    rec(fz, rw.Result(fz, "candidate", (), (), counts={"oversize": 1}, frames=(3, 5)))
    st = rec.close()
    assert st["written"] == 1 and st["dropped"] == st["failed"] == 0 and st["stopped"] is None
    (path,) = sorted((tmp_path / "recognition").glob("obs_*.pkl"))
    assert path.name == "obs_0001_B.pkl"
    got = rr.load(path)
    assert got["schema"] == rr.SCHEMA and got["mount"] == {"sha12": "abc"} and got["result_error"] is None
    back = got["frozen"]
    assert isinstance(back, rw.Frozen) and back.odom_rear == fz.odom_rear and back.frames_wanted == 5
    assert dict(back.decision) == {"n_b_frames": 3}
    for a, b in zip(back.frames, fz.frames):
        assert a["frame_number"] == b["frame_number"] and np.array_equal(a["z16"], b["z16"])
    assert got["result"]["status"] == "candidate" and got["result"]["frames"] == (3, 5)
    assert "frozen" not in got["result"]  # kept once, beside it
    assert json.loads((tmp_path / "recognition" / "summary.json").read_text())["written"] == 1
    assert rows[-1]["t"] == "recognition_record" and rows[-1]["event"] == "closed"


def test_low_disk_stops_the_record_once_and_nothing_else(tmp_path):
    rows = []
    rec = rr.ObservationRecorder(tmp_path, events=rows.append, disk_free=lambda p: rr.MIN_FREE_BYTES - 1)
    for _ in range(3):
        rec(_frozen(), None)
    _wait(lambda: rec.stopped is not None)
    rec(_frozen(), None)  # stopped: not even queued
    st = rec.close()
    assert st["stopped"] == "disk_low" and st["written"] == 0 and not list(tmp_path.glob("obs_*"))
    stops = [r for r in rows if r.get("event") == "stopped"]
    assert len(stops) == 1 and stops[0]["min_free_bytes"] == rr.MIN_FREE_BYTES


def test_the_caller_never_waits_on_the_writer(tmp_path):
    gate = threading.Event()
    rec = rr.ObservationRecorder(tmp_path, queue_max=2, disk_free=lambda p: (gate.wait(10), 10 ** 12)[1])
    t = time.monotonic()
    for _ in range(6):
        rec(_frozen(), None)
    assert time.monotonic() - t < 0.5
    assert rec.dropped >= 3  # one with the writer, two queued, the rest dropped
    gate.set()
    st = rec.close()
    assert st["written"] + st["dropped"] == 6 and st["failed"] == 0


def test_a_failed_write_is_counted_and_warned_once(tmp_path):
    rows = []
    rec = rr.ObservationRecorder(tmp_path, events=rows.append, disk_free=lambda p: 1 / 0)
    rec(_frozen(), None)
    rec(_frozen(), None)
    st = rec.close()
    assert st["failed"] == 2 and st["written"] == 0
    assert [r["event"] for r in rows] == ["write_failed", "closed"]


def test_an_unpicklable_result_keeps_the_inputs(tmp_path):
    rec = rr.ObservationRecorder(tmp_path, disk_free=lambda p: 10 ** 12)
    fz = _frozen("C")
    rec(fz, rw.Result(fz, "c_result", (lambda: 0,), ()))
    assert rec.close()["written"] == 1
    got = rr.load(next(tmp_path.glob("obs_0001_C.pkl")))
    assert got["result"] is None and got["result_error"] and got["frozen"].stage == "C"


def test_the_worker_hands_each_result_to_the_record_and_survives_it():
    seen = []

    def record(fz, res):
        seen.append((fz.stage, res.status))
        raise RuntimeError("full disk")

    def read(frames, spec, stage, params, through):
        raise ValueError("bad frame")

    w = rw.Worker(read=read, record=record)
    try:
        fz = _frozen()
        w.submit(fz)
        w.submit(fz)
        _wait(lambda: len(seen) == 2)
        out = []
        _wait(lambda: out.extend(w.poll()) or len(out) == 2)
        assert [r.status for r in out] == ["error:ValueError"] * 2 and seen == [("B", "error:ValueError")] * 2
    finally:
        w.close()


def test_build_setup_records_only_when_asked_and_closes_after_the_worker(tmp_path):
    from test_bundled_layered_front import _spec
    from test_real_loop_recognition import DEC, PID, REAR
    from test_real_recognition_feed import BASE_Z, MOUNT, _ring

    from forklift_core.live import real_recognition_feed as feed

    mount = feed.Mount(transform=np.eye(4), record=MOUNT, rides_lift=False, base_z_m=BASE_Z)
    recognition = {"decision": dict(DEC), "params": None, "b_observe_distance_m": 1.75, "c_stop_distance_m": 0.8}
    kw = dict(ring=_ring(), mount=mount, spec=_spec(), spec_hash="sh", recognition=recognition, config_hash="ch",
              pallet_id=PID, check_pallet_pose=(0.0, 0.0, 0.0), map_id="m", rear_offset_m=REAR, clock=lambda: 0,
              read_workers=0)
    off = feed.build_setup(**kw)
    try:
        assert off.recorder is None and off.setup.worker._record is None  # noqa: SLF001
    finally:
        off.setup.worker.close()
    on = feed.build_setup(**kw, record_dir=tmp_path / "recognition")
    assert on.recorder is not None and on.setup.worker._record is on.recorder  # noqa: SLF001
    assert on.recorder.mount is mount
    on.setup.worker.close()
    assert on.recorder.status()["queued"] == 0 and (tmp_path / "recognition" / "summary.json").exists()


@pytest.mark.parametrize("argv", [["--dry-assemble"], ["--run", "--hil"]])
def test_the_flag_is_refused_outside_the_operating_run(tmp_path, capsys, argv):
    import real_autonomy as tool

    assert tool.main([*argv, "--out", str(tmp_path / "out.json"), "--record-recognition"]) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == ["record_recognition_only_on_the_operating_run"]


def test_the_assembly_passes_the_folder_and_its_closer_closes_the_record(tmp_path):
    from types import SimpleNamespace

    from test_real_recognition_feed import _assembly_prep, _ring, _spec_pair

    from forklift_core.live import real_run

    closers = []
    owner = SimpleNamespace(ring=_ring(), serial="123")
    made, why = real_run._real_recognition(_assembly_prep(), owner, _spec_pair(), closers, lambda: 0, {},  # noqa: SLF001
                                           record_dir=tmp_path / "recognition")
    assert why is None and made.recorder is not None and made.recorder.folder == tmp_path / "recognition"
    closers[0]()
    assert (tmp_path / "recognition" / "summary.json").exists()
