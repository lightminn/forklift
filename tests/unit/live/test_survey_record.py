"""The teleop bridge's survey record (docs/plans/2026-12-03-real-survey-map.md 2.1, PR-B): one folder per survey drive
under the bundle root, a header naming the site record and the configuration, every STATE with its connection number and
delay bound, the survey socket's raw datagrams (received on a thread of their own, never judged), the operator's start /
mark / end rows, and at the end a clean footer, flushed to disk."""

from __future__ import annotations

import base64
import json
import os
import socket
import threading
import time
from pathlib import Path

import pytest

from forklift_core.live import survey_record as sv
from forklift_core.plant.bringup import Sample

SITE = (Path(__file__).resolve().parents[3] / "config" / "real" / "site" / "example_site_record.yaml").read_bytes()


def _rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


@pytest.fixture
def site(tmp_path):
    p = tmp_path / "site_record.yaml"
    p.write_bytes(SITE)
    return p


BOOT = {"host_boot_id": "boot-1"}


def _open(tmp_path, site, **kw):
    root = tmp_path / "bundles"
    root.mkdir(exist_ok=True)
    return sv.SurveyRecorder.open(root, "hall-a", site_record=site, header={"config": {"lidar": "x"}, **BOOT},
                                  state_row=lambda sample: {"t": "state", "host_ns": sample.host_ns},
                                  **kw)


def _finish(rec, end_ns=2):
    rec.request("survey_start", 1)
    rec.request("survey_end", end_ns)
    rec.put_state(Sample(end_ns + 1, None), read_ns=None, conn=1, delay_bound_s=0.0)  # measured after the end
    rec.wait_closed(5.0)
    return rec.close(end_ns + 2)  # the bridge's exit: the folder's lock goes with it


def test_each_drive_gets_a_new_folder_with_the_site_record_beside_the_record(tmp_path, site):
    a = _open(tmp_path, site)
    b = _open(tmp_path, site)
    try:
        assert (a.folder.name, b.folder.name) == ("hall-a_s1", "hall-a_s2")
        assert (a.folder / "site_record.yaml").read_bytes() == SITE
    finally:
        for r in (a, b):
            r.request("survey_start", 1)
            r.close(0)
    head = _rows(a.path)[0]
    assert head["t"] == "header" and head["survey"]["name"] == "hall-a" and head["survey"]["drive"] == 1
    assert head["survey"]["site_record_sha256"] == sv.sha256(site) and head["config"] == {"lidar": "x"}


def test_a_name_that_is_not_a_plain_folder_name_is_refused(tmp_path, site):
    for bad in ("", "../x", "a/b", "a b"):
        with pytest.raises(ValueError):
            sv.SurveyRecorder.open(tmp_path, bad, site_record=site, header={}, state_row=dict)


def test_states_carry_conn_and_delay_bound(tmp_path, site):
    rec = _open(tmp_path, site)
    rec.put_state(Sample(10, None), read_ns=11, conn=2, delay_bound_s=0.012)
    rec.put_state(Sample(20, None), read_ns=None, conn=2, delay_bound_s=None)
    rec.request("survey_start", 25)
    rec.close(30)
    st = [r for r in _rows(rec.path) if r["t"] == "state"]
    assert st[0] == {"t": "state", "host_ns": 10, "read_ns": 11, "conn": 2, "delay_bound_s": 0.012}
    assert st[1]["delay_bound_s"] is None and "read_ns" not in st[1]


def test_the_request_order_start_marks_end(tmp_path, site):
    rec = _open(tmp_path, site)
    assert rec.request("survey_mark", 1) == ("survey_not_started", {"survey": rec.view()})
    assert rec.request("survey_end", 1)[0] == "survey_not_started"
    assert rec.request("survey_start", 5)[0] is None
    assert rec.request("survey_start", 6)[0] == "survey_started"
    for i, mark in enumerate(("M2", "M1", "M3")):  # any order: the operator names the mark at the press
        why, fields = rec.request("survey_mark", 10 + i, mark=mark)
        assert why is None and fields["survey"]["marks"] == i + 1
    assert rec.request("survey_mark", 20, mark="M1")[0] == "survey_marks_full"
    why, fields = rec.request("survey_end", 30)
    assert why is None and fields["survey"]["state"] in ("ending", "ended")  # closed off the control loop
    assert rec.wait_closed(5.0)["record"]["finished"] is True
    assert rec.view()["record"]["complete"] is True and sv.survey_complete(rec.path) is not None
    assert rec.request("survey_start", 40)[0] == "survey_ended"
    rows = _rows(rec.path)
    kinds = [r["t"] for r in rows]
    assert kinds == ["header", "survey_start", "survey_mark", "survey_mark", "survey_mark", "survey_end", "footer"]
    assert [r.get("index") for r in rows if r["t"] == "survey_mark"] == [1, 2, 3]
    assert [r.get("id") for r in rows if r["t"] == "survey_mark"] == ["M2", "M1", "M3"]
    assert rows[-1]["dropped"] == 0 and rows[-1]["write_errors"] == 0 and rows[-1]["end_ns"] == 30
    assert rows[-1]["after_end_states"] == 0 and rows[-1]["measured_after_end"] is False  # no STATE came: unjudged


def test_after_the_end_states_are_kept_until_one_was_measured_after_the_button(tmp_path, site):
    """Plan 2.2-4 (Codex 13th round): the end still period must reach the button; a STATE received after it may have
    been measured before it, so the record keeps STATEs (marked after_end) until one whose receipt minus its delay
    bound is after the button -- then closes."""
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1_000)
    rec.put_state(Sample(5_000, None), read_ns=None, conn=1, delay_bound_s=0.0)
    rec.request("survey_end", 10_000_000)
    rec.put_state(Sample(12_000_000, None), read_ns=None, conn=1, delay_bound_s=0.004)  # could be measured at 8 ms
    rec.put_state(Sample(13_000_000, None), read_ns=None, conn=1, delay_bound_s=None)  # no bound: proves nothing
    rec.put_state(Sample(15_000_000, None), read_ns=None, conn=1, delay_bound_s=0.004)  # measured after 11 ms
    rec.put_state(Sample(16_000_000, None), read_ns=None, conn=1, delay_bound_s=0.0)  # past the tail: not kept
    rec.wait_closed(5.0)
    rows = _rows(rec.path)
    st = [r for r in rows if r["t"] == "state"]
    assert [r["host_ns"] for r in st] == [5_000, 12_000_000, 13_000_000, 15_000_000]
    assert [r.get("after_end", False) for r in st] == [False, True, True, True]
    assert rows[-1]["after_end_states"] == 3 and rows[-1]["measured_after_end"] is True
    assert rows[-1]["dropped"] == 0  # nothing offered once the writer closed


def test_the_after_end_wait_is_bounded(tmp_path, site, monkeypatch):
    monkeypatch.setattr(sv, "END_TAIL_S", 0.05)
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1)
    rec.request("survey_end", 10_000_000)
    rec.put_state(Sample(12_000_000, None), read_ns=None, conn=1, delay_bound_s=0.004)
    t0 = time.monotonic()
    rec.wait_closed(5.0)
    assert time.monotonic() - t0 < 2.0
    rec.put_state(Sample(20_000_000, None), read_ns=None, conn=1, delay_bound_s=0.0)  # after the close: ignored
    foot = _rows(rec.path)[-1]
    assert foot["after_end_states"] == 1 and foot["measured_after_end"] is False and foot["dropped"] == 0


def test_a_mark_press_names_one_of_the_site_records_marks_once(tmp_path, site):
    """Codex C2c review 1 P2: the press names the mark (``M2 도착``) -- an id the site record does not hold, none, or one
    pressed already is refused and nothing is recorded; the view lists the marks pressed."""
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1)
    assert rec.request("survey_mark", 2)[0] == "survey_mark_unknown"
    assert rec.request("survey_mark", 3, mark="M9")[0] == "survey_mark_unknown"
    assert rec.request("survey_mark", 4, mark="M3")[0] is None
    why, fields = rec.request("survey_mark", 5, mark="M3")
    assert why == "survey_mark_repeated" and fields["survey"]["marked"] == ["M3"] and fields["survey"]["marks"] == 1


def test_a_site_record_that_does_not_load_starts_no_survey(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_bytes(b"kind: site_record/1\nsite: hall-a\n")
    with pytest.raises(ValueError):
        _open(tmp_path, bad)
    assert not (tmp_path / "bundles" / "hall-a_s1" / "survey.jsonl").exists()


def test_an_unknown_request_is_refused():
    assert sv.KINDS == ("survey_start", "survey_mark", "survey_end")


def test_scans_from_the_survey_socket_are_kept_raw_until_the_end(tmp_path, site):
    sock_path = tmp_path / "survey.sock"
    rec = _open(tmp_path, site, scan_socket=sock_path)
    tx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        frames = [os.urandom(900), os.urandom(17000)]
        tx.sendto(frames[0], str(sock_path))  # before the start: still raw, the build reads from survey_start on
        rec.request("survey_start", time.monotonic_ns())
        tx.sendto(frames[1], str(sock_path))
        deadline = time.monotonic() + 2.0
        while rec.scans < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        rec.request("survey_end", time.monotonic_ns())
        try:
            tx.sendto(b"after", str(sock_path))  # after the end: not recorded
        except OSError:
            pass  # the receiver's socket may already be gone
        rec.wait_closed(5.0)
    finally:
        tx.close()
    rows = _rows(rec.path)
    scans = [r for r in rows if r["t"] == "survey_scan"]
    assert [base64.b64decode(r["frame"]) for r in scans] == frames
    assert all(isinstance(r["host_recv_ns"], int) for r in scans)
    assert rows[-1]["t"] == "footer" and rows[-1]["scans"] == 2
    assert not sock_path.exists()  # the receiver's socket goes with the record


def test_the_close_flushes_to_disk(tmp_path, site, monkeypatch):
    synced = []
    real = os.fsync
    monkeypatch.setattr(sv.os, "fsync", lambda fd: (synced.append(fd), real(fd)))
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1)
    rec.request("survey_end", 2)
    rec.wait_closed(5.0)
    assert synced  # the file (and its folder) reach the disk before the end is acknowledged


def test_a_bridge_ending_mid_survey_leaves_a_footer_without_an_end(tmp_path, site):
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1)
    rec.close(9)
    rows = _rows(rec.path)
    assert [r["t"] for r in rows] == ["header", "survey_start", "footer"]
    assert rows[-1]["ended"] is False  # the build refuses a record without survey_end
    assert not (rec.folder / "survey.jsonl.ok").exists() and sv.survey_complete(rec.path) is None
    assert "after_end_states" not in rows[-1]


def test_a_survey_socket_that_cannot_be_bound_leaves_no_folder(tmp_path, site):
    taken = tmp_path / "taken"
    taken.write_text("not a socket")
    with pytest.raises(FileExistsError):
        _open(tmp_path, site, scan_socket=taken)
    assert list((tmp_path / "bundles").iterdir()) == []
    assert taken.read_text() == "not a socket"


def test_a_supplement_goes_into_the_same_folder_with_the_same_site_record(tmp_path, site):
    """Plan 2.3-6: a supplement drive (start and end only, no marks) is written beside the main record as
    survey_sup1.jsonl -- one only, with the folder's own site record, on the main drive's boot."""
    main = _open(tmp_path, site)
    _finish(main)
    sup = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT),
                                            state_row=lambda sample: {"t": "state"})
    assert sup.path.name == "survey_sup1.jsonl"
    sup.request("survey_start", 2)
    assert sup.request("survey_mark", 3)[0] == "survey_no_marks"
    sup.request("survey_end", 4)
    sup.close(5)
    head = _rows(sup.path)[0]
    assert head["survey"]["supplement"] == 1 and head["survey"]["drive"] == 1 and head["survey"]["name"] == "hall-a"
    with pytest.raises(ValueError, match="one only"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)


def test_a_supplement_is_refused_for_another_site_record_another_boot_or_no_survey_folder(tmp_path, site):
    main = _open(tmp_path, site)
    _finish(main)
    other = tmp_path / "other.yaml"
    other.write_bytes(SITE + b"# changed\n")
    with pytest.raises(ValueError, match="site record"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=other, header=dict(BOOT), state_row=dict)
    with pytest.raises(ValueError, match="another boot"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header={"host_boot_id": "boot-2"},
                                          state_row=dict)
    with pytest.raises(ValueError, match="survey folder"):
        sv.SurveyRecorder.open_supplement(tmp_path / "nope_s1", site_record=site, header=dict(BOOT), state_row=dict)
    assert not (main.folder / "survey_sup1.jsonl").exists()


def test_a_supplement_needs_a_main_record_that_ended_cleanly(tmp_path, site):
    """Codex 13th round: opening the one supplement before the main drive ended (or after it ended badly) would use it
    up on a record the build refuses anyway."""
    unfinished = _open(tmp_path, site)
    unfinished.request("survey_start", 1)
    unfinished.close(2)  # the bridge stopped mid-survey: footer ended false
    with pytest.raises(ValueError, match="did not end cleanly"):
        sv.SurveyRecorder.open_supplement(unfinished.folder, site_record=site, header=dict(BOOT), state_row=dict)
    dropped = _open(tmp_path, site)
    _finish(dropped)
    rows = dropped.path.read_text().splitlines()
    foot = json.loads(rows[-1])
    rows[-1] = json.dumps({**foot, "dropped": 3})
    dropped.path.write_text("\n".join(rows) + "\n")  # the .ok no longer names it either
    with pytest.raises(ValueError, match="did not end cleanly"):
        sv.SurveyRecorder.open_supplement(dropped.folder, site_record=site, header=dict(BOOT), state_row=dict)
    unproven = _open(tmp_path, site)  # ended cleanly, but no STATE was measured after the button
    unproven.request("survey_start", 1)
    unproven.request("survey_end", 2)
    unproven.close(3)
    with pytest.raises(ValueError, match="measured after"):
        sv.SurveyRecorder.open_supplement(unproven.folder, site_record=site, header=dict(BOOT), state_row=dict)
    for rec in (unfinished, dropped, unproven):
        assert not (rec.folder / "survey_sup1.jsonl").exists()


def test_a_failed_sync_leaves_no_ok_and_no_supplement(tmp_path, site, monkeypatch):
    """Codex 14th round: a failed fsync is counted after the footer was written (the file's footer says 0), so only
    the .ok -- made after a clean close -- tells another process the record is whole."""
    real = os.fsync
    rec = _open(tmp_path, site)
    fd_of_record = []

    def fsync(fd):
        if not fd_of_record:
            fd_of_record.append(fd)
            raise OSError("disk")
        return real(fd)

    monkeypatch.setattr(os, "fsync", fsync)  # the writer's sync of the record is the first
    view = _finish(rec)
    assert view["record"]["write_errors"] == 1 and view["record"]["complete"] is False
    assert _rows(rec.path)[-1]["write_errors"] == 0  # the footer was written before the sync failed
    assert not (rec.folder / "survey.jsonl.ok").exists()
    with pytest.raises(ValueError, match="did not end cleanly"):
        sv.SurveyRecorder.open_supplement(rec.folder, site_record=site, header=dict(BOOT), state_row=dict)


def test_a_supplement_socket_that_cannot_be_bound_does_not_use_the_supplement(tmp_path, site):
    main = _open(tmp_path, site)
    _finish(main)
    taken = tmp_path / "taken"
    taken.write_text("x")
    with pytest.raises(FileExistsError):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict,
                                          scan_socket=taken)
    assert not (main.folder / "survey_sup1.jsonl").exists()
    sup = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict,
                                            scan_socket=tmp_path / "sup.sock")
    sup.close(9)
    assert sup.path.name == "survey_sup1.jsonl" and not (tmp_path / "sup.sock").exists()


def test_the_ok_rename_is_the_completion(tmp_path, site, monkeypatch):
    """Codex rounds 15-17: the recorder's ``complete`` and what another process reads agree. A failed folder sync
    before the marker: no marker, not complete. A failed sync of the marker's own folder entry after its rename:
    complete (the marker is there for every reader), reported as ``ok_durable`` false."""
    real = sv._fsync_dir

    def failing(n):
        calls = []

        def fsync_dir(path):
            calls.append(path)
            if len(calls) == n:
                raise OSError("disk")
            return real(path)
        return fsync_dir

    before = _open(tmp_path, site)
    monkeypatch.setattr(sv, "_fsync_dir", failing(1))  # the record's folder entry
    view = _finish(before)
    assert view["record"]["complete"] is False and view["record"]["dir_fsync"] is False
    assert not (before.folder / "survey.jsonl.ok").exists() and sv.survey_complete(before.path) is None
    monkeypatch.setattr(sv, "_fsync_dir", real)
    after = _open(tmp_path, site)
    monkeypatch.setattr(sv, "_fsync_dir", failing(2))  # the marker's folder entry, after its rename
    view = _finish(after)
    assert view["record"]["complete"] is True and view["record"]["ok_durable"] is False
    assert sv.survey_complete(after.path) is not None


def test_a_drive_never_started_leaves_nothing(tmp_path, site):
    """Codex code review P2: a bridge that stops before [survey start] (the device busy, a refused start) keeps no
    record -- a main drive's folder goes, and a supplement does not use the one supplement up."""
    rec = _open(tmp_path, site)
    folder = rec.folder
    assert rec.close(1)["discarded"] is True and not folder.exists()
    main = _open(tmp_path, site)
    _finish(main)
    sup = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)
    sup.close(3)
    assert not sup.path.exists()
    # a supplement left by a crash before its start (header only) is replaced, not counted
    sup.path.write_text(json.dumps({"t": "header"}) + "\n")
    again = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)
    again.request("survey_start", 4)
    again.close(5)
    with pytest.raises(ValueError, match="one only"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)


def test_a_dead_scan_receiver_keeps_the_record_from_closing_clean(tmp_path, site):
    """Codex code review P1: the receiver ending on a socket error loses every later scan -- the footer says so and no
    .ok is published."""
    rec = _open(tmp_path, site, scan_socket=tmp_path / "s.sock")
    rec.request("survey_start", 1)
    rec._sock.close()  # noqa: SLF001 -- the socket fails under the receiver
    deadline = time.monotonic() + 2.0
    while rec.view()["scan_rx_error"] is None and time.monotonic() < deadline:
        time.sleep(0.01)
    assert rec.view()["scan_rx_error"] is not None
    view = _finish_started(rec)
    assert view["record"]["complete"] is False
    assert _rows(rec.path)[-1]["scan_rx_error"] is not None and sv.survey_complete(rec.path) is None


def _finish_started(rec, end_ns=2):
    rec.request("survey_end", end_ns)
    rec.put_state(Sample(end_ns + 1, None), read_ns=None, conn=1, delay_bound_s=0.0)
    return rec.wait_closed(5.0)


def test_no_scan_is_recorded_after_the_end_row(tmp_path, site):
    """Codex code review P2: the receiver checks the state and queues under the lock the end takes."""
    sock_path = tmp_path / "s.sock"
    rec = _open(tmp_path, site, scan_socket=sock_path)
    tx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    stop = threading.Event()

    def flood():
        while not stop.is_set():
            try:
                tx.sendto(b"x" * 64, str(sock_path))
            except OSError:
                time.sleep(0.001)

    t = threading.Thread(target=flood, daemon=True)
    try:
        rec.request("survey_start", 1)
        t.start()
        time.sleep(0.05)
        _finish_started(rec)
    finally:
        stop.set()
        t.join(2.0)
        tx.close()
    kinds = [r["t"] for r in _rows(rec.path)]
    assert "survey_scan" in kinds
    assert "survey_scan" not in kinds[kinds.index("survey_end"):]


def test_the_site_record_and_the_folder_are_synced_at_the_start(tmp_path, site, monkeypatch):
    """Codex code review P1: the site record's bytes, the folder's entry and the root's entry reach the disk before the
    drive (a power cut after the end must not lose what the build reads)."""
    synced = []
    real_dir = sv._fsync_dir
    monkeypatch.setattr(sv, "_fsync_dir", lambda p: (synced.append(Path(p).name), real_dir(p)))
    rec = _open(tmp_path, site)
    assert synced[:2] == ["hall-a_s1", "bundles"]
    rec.close(1)


def test_a_second_bridge_on_the_same_folder_is_refused_before_it_touches_anything(tmp_path, site):
    """Codex code re-review P1: while one bridge records a supplement (not yet started), another one on the same folder
    must not take that file for an abandoned one and delete it."""
    main = _open(tmp_path, site)
    _finish(main)
    main.close(3)
    first = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)
    with pytest.raises(ValueError, match="another bridge"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)
    assert first.path.exists()
    first.request("survey_start", 4)
    first.close(5)
    with pytest.raises(ValueError, match="one only"):  # the lock went with the close
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)


def test_a_supplement_is_refused_when_the_folders_site_record_was_edited(tmp_path, site):
    """Codex code re-review P2: the copy in the folder edited after the main drive -- compared with the main record's
    header, not with itself."""
    main = _open(tmp_path, site)
    _finish(main)
    main.close(3)
    edited = main.folder / "site_record.yaml"
    edited.write_bytes(SITE + b"# edited\n")
    with pytest.raises(ValueError, match="main record was made with"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=edited, header=dict(BOOT), state_row=dict)


@pytest.mark.parametrize("key, value", [("lidar", {"sha256": "b" * 64}), ("chassis_urdf", {"sha256": "c" * 64}),
                                        ("config", {"vehicle": {"calibration_id": "other"}})])
def test_a_supplement_is_refused_on_settings_the_main_record_was_not_made_with(tmp_path, site, key, value):
    """Codex code re-review 3 P2: the registration needs both records on the same lidar file, URDF and calibration --
    a supplement on changed ones would use the one supplement up on records that cannot be registered together."""
    same = {"lidar": {"sha256": "a" * 64}, "chassis_urdf": {"sha256": "d" * 64},
            "config": {"vehicle": {"calibration_id": "cal"}}}
    root = tmp_path / "bundles"
    root.mkdir()
    main = sv.SurveyRecorder.open(root, "hall-a", site_record=site, header={**same, **BOOT},
                                  state_row=lambda sample: {"t": "state", "host_ns": sample.host_ns})
    _finish(main)
    with pytest.raises(ValueError, match="main record was made with"):
        sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header={**same, key: value, **BOOT},
                                          state_row=dict)
    assert not (main.folder / "survey_sup1.jsonl").exists()
    sup = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header={**same, **BOOT}, state_row=dict)
    sup.close(9)


def test_the_main_record_is_checked_on_one_read(tmp_path, site, monkeypatch):
    """Codex code re-review 4 P2: the .ok's hash, the footer and the header the supplement is compared with come from
    one read of the main record -- it is never opened again after the hash."""
    main = _open(tmp_path, site)
    _finish(main)
    real_open = open
    reads = []

    def counting(path, *a, **k):
        if str(path).endswith("survey.jsonl"):
            reads.append(str(path))
        return real_open(path, *a, **k)

    monkeypatch.setattr("builtins.open", counting)
    monkeypatch.setattr(sv, "sha256", lambda p: (_ for _ in ()).throw(AssertionError("hashed apart")))
    sup = sv.SurveyRecorder.open_supplement(main.folder, site_record=site, header=dict(BOOT), state_row=dict)
    assert reads == [str(main.folder / "survey.jsonl")]
    monkeypatch.undo()
    sup.close(9)


# --- a survey record and its supplement as one pair (C3c-2b, Codex sketch rounds 1-2) ---------------------------------
def _room_pair(tmp_path):
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tests" / "fixtures" / "survey"))
    import make_survey as ms

    return ms.write_room_survey(tmp_path / "synth-room_s1", beams=16, supplement_people=[])


def _edit(path: Path, change) -> None:
    """TEST ONLY: change rows of a record and write its ``.ok`` again (a record that still ends cleanly)."""
    import hashlib

    rows = [json.loads(line) for line in path.read_text().splitlines()]
    rows = [change(r) for r in rows]
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    Path(str(path) + ".ok").write_text(hashlib.sha256(path.read_bytes()).hexdigest() + "\n")


def test_a_supplement_recorded_after_its_survey_on_the_same_boot_is_its_pair(tmp_path):
    folder = _room_pair(tmp_path)
    assert sv.record_pair_problem(folder / "survey.jsonl", folder / "survey_sup1.jsonl") is None


def _head_edit(**survey):
    def change(r):
        if r.get("t") == "header":
            r = {**r, "survey": {**r["survey"], **survey}}
        return r
    return change


@pytest.mark.parametrize("change, reason", [
    (_head_edit(supplement=None), "supplement_not_marked"),
    (_head_edit(name="other-room"), "supplement_other_survey"),
    (_head_edit(drive=2), "supplement_other_survey"),
    (_head_edit(site_record_sha256="1" * 64), "supplement_other_settings"),
    (lambda r: {**r, "lidar": {"sha256": "2" * 64}} if r.get("t") == "header" else r, "supplement_other_settings"),
    (lambda r: {**r, "chassis_urdf": {"sha256": "3" * 64}} if r.get("t") == "header" else r,
     "supplement_other_settings"),
    (lambda r: {**r, "config": {"vehicle": {"calibration_id": "x"}}} if r.get("t") == "header" else r,
     "supplement_other_settings"),
    (lambda r: {**r, "host_boot_id": "boot-2"} if r.get("t") == "header" else r, "supplement_other_boot"),
    (lambda r: {**r, "host_ns": 1} if r.get("t") == "survey_start" else r, "supplement_before_end"),
])
def test_a_supplement_that_is_not_its_surveys_is_refused(tmp_path, change, reason):
    """Codex C3c-2b sketch round 2 P2-5: the same site, settings and boot are not enough -- a second survey's supplement
    copied beside the first passes them; the survey's name and drive name the pair, and the supplement's start button
    follows the survey's end button."""
    folder = _room_pair(tmp_path)
    _edit(folder / "survey_sup1.jsonl", change)
    assert sv.record_pair_problem(folder / "survey.jsonl", folder / "survey_sup1.jsonl") == reason


def test_a_pair_with_a_record_not_ended_cleanly_is_refused(tmp_path):
    folder = _room_pair(tmp_path)
    (folder / "survey_sup1.jsonl.ok").write_text("0" * 64 + "\n")
    assert sv.record_pair_problem(folder / "survey.jsonl", folder / "survey_sup1.jsonl") == "record_incomplete"
    folder2 = _room_pair(tmp_path / "b")
    _edit(folder2 / "survey.jsonl", _head_edit(supplement=1))
    assert sv.record_pair_problem(folder2 / "survey.jsonl", folder2 / "survey_sup1.jsonl") == "survey_is_a_supplement"


def _heads():
    survey = {"name": "room", "drive": 1, "site_record_sha256": "a" * 64}
    common = {"host_boot_id": "b", "lidar": {"sha256": "l"}, "chassis_urdf": {"sha256": "u"},
              "config": {"vehicle": {"calibration_id": "c"}}}
    return {**common, "survey": survey}, {**common, "survey": {**survey, "supplement": 1}}


@pytest.mark.parametrize("main_s, sup_s, reason", [
    ({"supplement": 0}, {}, "survey_is_a_supplement"),
    ({}, {"supplement": True}, "supplement_not_marked"),
    ({}, {"supplement": 1.0}, "supplement_not_marked"),
    ({"drive": None}, {"drive": None}, "supplement_other_survey"),
    ({"drive": True}, {"drive": True}, "supplement_other_survey"),
    ({"name": ""}, {"name": ""}, "supplement_other_survey"),
    ({"drive": 0}, {"drive": 0}, "supplement_other_survey"),
])
def test_the_pair_marks_are_exact(main_s, sup_s, reason):
    """Codex C3c-2b-1 code round 1 P2-4: no drive on either side, a supplement marked True, a main record marked 0
    are not a pair."""
    main, sup = _heads()
    main = {**main, "survey": {**main["survey"], **main_s}}
    sup = {**sup, "survey": {**sup["survey"], **sup_s}}
    assert sv.pair_problem(main, 5, sup, 10) == reason


def test_a_record_with_two_end_buttons_is_no_pair(tmp_path):
    """Codex C3c-2b-1 code round 1 P2-4: ends at 5 and 15 with the supplement starting at 10 -- the build judged the
    first end; it now judges only a record with one such row, as the registration does."""
    folder = _room_pair(tmp_path)
    main = folder / "survey.jsonl"
    rows = [json.loads(x) for x in main.read_text().splitlines()]
    sup_start = next(json.loads(x) for x in (folder / "survey_sup1.jsonl").read_text().splitlines()
                     if json.loads(x).get("t") == "survey_start")["host_ns"]
    end = next(i for i, r in enumerate(rows) if r.get("t") == "survey_end")
    rows.insert(end + 1, {"t": "survey_end", "host_ns": sup_start + 1})
    _edit(main, lambda r: r)  # TEST ONLY: the .ok of the edited rows below
    main.write_text("".join(json.dumps(r) + "\n" for r in rows))
    _edit(main, lambda r: r)
    assert sv.record_pair_problem(main, folder / "survey_sup1.jsonl") == "supplement_before_end"


def _rebind_after_close(monkeypatch, path, newer):
    """The survey socket's close followed at once by a newer receiver on the same name (④a Task 1): what the
    recorder does after its close must not remove the newer name."""
    from forklift_core.sensors import scan_receiver as sr

    orig = sr.HeldSocket.close

    def close(self):
        mine = self._receiver is not None and str(self._receiver.path) == str(path) and not newer
        orig(self)
        if mine:
            newer.append(sr.claim(path))

    monkeypatch.setattr(sr.HeldSocket, "close", close)


def test_a_newer_receiver_bound_after_the_end_keeps_its_name(tmp_path, site, monkeypatch):
    sock_path = tmp_path / "survey.sock"
    newer = []
    _rebind_after_close(monkeypatch, sock_path, newer)
    rec = _open(tmp_path, site, scan_socket=sock_path)
    rec.request("survey_start", 1)
    rec.request("survey_end", 2)
    rec.wait_closed(5.0)
    try:
        assert newer and sock_path.exists()
    finally:
        for r in newer:
            r.close()


def test_a_newer_receiver_bound_after_an_open_failure_keeps_its_name(tmp_path, site, monkeypatch):
    sock_path = tmp_path / "survey.sock"
    newer = []
    _rebind_after_close(monkeypatch, sock_path, newer)

    real_open = open

    def refused(path, mode="r", *a, **kw):
        if mode == "x":  # the record file, opened after the socket is bound
            raise PermissionError("record")
        return real_open(path, mode, *a, **kw)

    monkeypatch.setattr(sv, "open", refused, raising=False)
    with pytest.raises(PermissionError):
        _open(tmp_path, site, scan_socket=sock_path)
    try:
        assert newer and sock_path.exists()
    finally:
        for r in newer:
            r.close()


@pytest.mark.parametrize("stage", ["writer", "receiver_thread"])
def test_a_failure_after_the_record_opened_gives_back_the_survey_socket(tmp_path, site, monkeypatch, stage):
    """Codex ④a impl round 1 P2: the writer or the scan thread failing to start leaves no receiver behind -- the name
    removed, the lock released -- and the record file closed."""
    import threading

    from forklift_core.sensors import scan_receiver as sr

    sock_path = tmp_path / "survey.sock"
    sinks = []
    real_writer = sv.RecordWriter

    def writer(sink, **kw):
        sinks.append(sink)
        if stage == "writer":
            raise RuntimeError("no writer thread")
        return real_writer(sink, **kw)

    class NoScanThread(threading.Thread):
        def start(self):
            if self.name == "survey-scans":
                raise RuntimeError("can't start new thread")
            super().start()

    monkeypatch.setattr(sv, "RecordWriter", writer)
    monkeypatch.setattr(sv.threading, "Thread", NoScanThread)
    with pytest.raises(RuntimeError):
        _open(tmp_path, site, scan_socket=sock_path)
    monkeypatch.undo()
    assert not sock_path.exists() and sr.holder(sock_path) is None
    assert sinks and all(s.closed for s in sinks)


@pytest.mark.parametrize("ended", (False, True))
def test_a_record_whose_console_was_killed_is_not_complete(tmp_path, site, ended):
    """The console hub ends a stuck console by force: no close, no footer, no ``.ok``, with [조사 끝] pressed or not.
    The build may end it where it stopped, not while a bridge still records it."""
    rec = _open(tmp_path, site)
    rec.request("survey_start", 1)
    rec.put_state(Sample(2, None), read_ns=None, conn=1, delay_bound_s=0.0)
    if ended:
        rec._tail_done.wait = lambda *_: threading.Event().wait(1.5)  # killed before it closed
        rec.request("survey_end", 3)
    end = time.monotonic() + 5.0
    while rec.w._pending and time.monotonic() < end:
        time.sleep(0.01)
    rec.w.sink.flush()  # a real one's rows leave the buffer every few of them
    copy = tmp_path / "killed"
    copy.mkdir()
    for f in rec.folder.iterdir():  # what a SIGKILL leaves on disk
        if f.is_file():
            (copy / f.name).write_bytes(f.read_bytes())
    assert sv.survey_complete(copy / "survey.jsonl") is None
    if not ended:
        with pytest.raises(ValueError, match="being recorded"):
            sv.finish_cut(rec.folder)
    rec.close(9)
    assert sv.finish_cut(copy) is not None and sv.survey_complete(copy / "survey.jsonl")["ended"]


def test_a_record_never_started_is_not_finished(tmp_path, site):
    rec = _open(tmp_path, site)
    (tmp_path / "left").mkdir()
    (tmp_path / "left" / "survey.jsonl").write_bytes(rec.path.read_bytes())
    rec.close(9)
    with pytest.raises(ValueError, match="never started"):
        sv.finish_cut(tmp_path / "left")
    assert not list((tmp_path / "left").glob(".survey.finish*"))
