"""How often the pallet's deck is read on the way in (tools/hwday/pallet_cam.py's ``Track``) and the tool that times it."""

import argparse
import json
from concurrent.futures import Future
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.perception.deck_tracking import DeckRead
from tools.hwday import deck_time as dti

READ = DeckRead((1.0, 0.004, 0.0), "", ("left", "right"), 4000, 0.001, 0.455)


@pytest.mark.parametrize("read_s, each_s", [(0.02, 0.2), (0.25, 0.27), (0.8, 0.8)])
def test_a_slow_read_is_waited_for_and_the_next_comes_later(tmp_path, monkeypatch, read_s, each_s):
    monkeypatch.setattr(dti.pc.pl, "deck_of", lambda setup: None)
    (tmp_path / "track.json").write_text(json.dumps({"id": "a", "face": [1.0, 0.0, 0.0], "on_m": 0.0}))
    track, jobs, now = dti.pc.Track(argparse.Namespace(out=tmp_path, repo=tmp_path, setup={"tip_x": 0.95})), [], 0.0

    def submit(*_):
        assert all(j.done() for _, j in jobs)  # one at a time
        jobs.append((now, Future()))
        return jobs[-1][1]

    for i in range(150):  # 10 s of frames
        now = i / dti.pc.FPS
        for at, job in jobs:
            if not job.done() and now - at >= read_s:
                job.set_result((READ, None))
        track.frame(None, dti.DEV, now, now, SimpleNamespace(submit=submit))
    apart = np.diff([at for at, _ in jobs])
    assert np.median(apart) == pytest.approx(each_s, abs=1 / dti.pc.FPS)
    assert json.loads((tmp_path / "tracked.json").read_text())["took_ms"] <= read_s * 1e3 + 2e3 / dti.pc.FPS


def test_the_drawn_pallet_is_read_where_it_is_drawn():
    setup = dti.pc.pl.setup(dti.REPO)
    face = (setup["lens_x"] + 0.35, 0.004, 0.01)
    read, _ = dti.pc.pl.deck((str(dti.REPO), dti.picture(setup["mount"], face, dti.pc.pl.deck_of(setup)), 0.001, dti.pc.lens_of(dti.DEV), face, 0.0, None))
    assert read.face == pytest.approx(face, abs=0.01)


def test_what_is_told_of_it():
    rows = [{"took_ms": t, "tip_m": 0.0, "face": [1, 0, 0]} for t in (400, 67, 133)]
    said = dti.told({"rows": rows, "s": 1.5, "frame": np.zeros((4, 4), np.uint16), "alone": [10.0, 12.0, 30.0]})
    assert "가운데값 12 ms" in said[0] and "처음 400 ms" in said[1] and "1초에 2.0 장" in said[2]
    missed = [{"took_ms": 67, "why": "no_plane"}] * 9
    assert "못 잼" in dti.told({"rows": [*missed, *rows[:2]], "s": 3.0, "frame": None, "alone": []})[0]  # quick, and nothing read
