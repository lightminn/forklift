"""The hub's flash job on disk (src/forklift_core/live/flash_state.py; docs/plans/2026-12-10-console-hub.md 7.4, 7.9)."""

import json

import pytest

from forklift_core.live import flash_state as fs
from forklift_core.live.firmware_flash import Location

LOC = Location("platform/3610000.usb", "2.3")


def _job(**over):
    base = dict(job_id="a1", stage="waiting_dfu", label="normal", identity="forklift-mcu normal OPEN x", sha256="0" * 64,
                size=10, serial="UID1", location=LOC.public())
    base.update(over)
    return fs.Job(**base)


def test_a_job_round_trips_and_its_target_is_fixed(tmp_path):
    st = fs.Store(tmp_path)
    assert st.load() is None
    st.begin()
    st.save(_job(write_started=True))
    got = st.load()
    assert got.stage == "waiting_dfu" and got.write_started and got.target == LOC
    assert not list(st.dir.glob(".*.tmp"))


@pytest.mark.parametrize("text", ["", "{", "[]", json.dumps({"job_id": "x"}),
                                  json.dumps(dict(_job().public(), stage="dancing")),
                                  json.dumps(dict(_job().public(), location="2.3")),
                                  json.dumps({k: v for k, v in _job(stage="writing").public().items()
                                              if k != "write_started"})],
                         # fixed: the job's own text holds the time, so xdist workers collected different ids
                         ids=["empty", "open_brace", "list", "id_only", "unknown_stage", "bad_location", "no_write_started"])
def test_a_state_file_that_does_not_read_is_a_failed_job_never_a_normal_boot(tmp_path, text):
    st = fs.Store(tmp_path)
    st.dir.mkdir(parents=True)
    st.state.write_text(text)
    got = st.load()
    assert got.stage == "failed" and got.reason.startswith("state 파일 손상") and got.write_started


def test_a_new_maintenance_archives_the_old_one(tmp_path):
    st = fs.Store(tmp_path)
    st.begin()
    st.save(_job(stage="done"))
    (st.dir / "attempt-01-a1").mkdir()
    st.begin()
    assert list(st.dir.iterdir()) == []
    (old,) = (tmp_path / "history").iterdir()
    assert old.name.endswith("-a1") and (old / "attempt-01-a1").is_dir()


def test_restart_resumes_writing_as_waiting_and_keeps_write_started():
    j = fs.on_restart(_job(stage="writing", write_started=True))
    assert j.stage == "waiting_dfu" and j.write_started and not j.prompt  # BOOT0 once the board's lock is free
    for stage in ("verified", "failed", "done", "ended"):
        assert fs.on_restart(_job(stage=stage)).stage == stage


def test_the_board_comes_from_the_register_or_the_env_pair_never_half_of_it(tmp_path):
    st = fs.Store(tmp_path)
    assert fs.site_board(st, {})[1].startswith("등록된 보드 없음")
    env = {fs.ENV_SERIAL: "UID1", fs.ENV_LOCATION: "platform/3610000.usb:2.3"}
    assert fs.site_board(st, env) == (("UID1", LOC), None)
    assert "하나만" in fs.site_board(st, {fs.ENV_SERIAL: "UID1"})[1]
    assert "꼴" in fs.site_board(st, {fs.ENV_SERIAL: "UID1", fs.ENV_LOCATION: "2.3"})[1]
    st.write_board("UID1", LOC, replace=False)
    assert fs.site_board(st, {}) == (("UID1", LOC), None)
    assert fs.site_board(st, env) == (("UID1", LOC), None)
    assert "다름" in fs.site_board(st, dict(env, **{fs.ENV_SERIAL: "UID2"}))[1]
    with pytest.raises(FileExistsError):
        st.write_board("UID2", LOC, replace=False)
    rec = st.write_board("UID2", LOC, replace=True)
    assert rec["replaced"]["serial"] == "UID1" and fs.site_board(st, {})[0][0] == "UID2"
    st.board_file.write_text("{")
    assert "손상" in fs.site_board(st, {})[1]
