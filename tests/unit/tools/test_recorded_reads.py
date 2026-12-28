"""tools/recorded_reads.py: recorded looks read again by this checkout."""
import json

import numpy as np
import pytest

from tools import recorded_reads as rr


def _row(run="run_a", look=1, rear=(0.0, 0.0, 0.0), **kw):
    return {"run": run, "look": look, "rear": list(rear), "base": [1.0, 2.0, np.pi / 2], "status": "c_result", "face": [0.9, 2.8, np.pi / 2],
            "votes": 5, "flags": [], "spread": [0.001, 0.002, 0.3], "then": {"votes": 2},
            "frames": [{"s": 0.5, "counts": {}, "entries": [{"lens": 0.7, "why": ["b_openings_unverified", "opening_blocked"]}]}]} | kw


def test_the_table_tells_the_face_from_the_trucks_own_frame_and_why_a_frame_was_not_counted(tmp_path, capsys):
    p = tmp_path / "r.jsonl"
    p.write_text("\n".join(json.dumps(r) for r in (_row(), _row(look=2, face=None, votes=None, status="c_unresolved", spread=None,
                                                                frames=[{"s": 0.1, "counts": {"whole:nothing_measured": 1}, "entries": []}]),
                                             _row(look=3, face=[0.9, 2.81, np.pi / 2 + 0.01]), _row(look=4))))
    rr.main(["table", str(p)])
    a, b, *_, last = capsys.readouterr().out.splitlines()[2:]
    assert "| 0.70 | 2 | 5 | 800 | 100 | 0.00 | 1.0 2.0 0.30 |" in a and "opening_blocked:1" in a and "unverified" not in a
    assert "c_unresolved" in b and "whole:nothing_measured:1" in b
    assert last == "Two looks from one stand, 1 pairs, rms: ahead 10.0 mm, left 0.0 mm, heading 0.57 deg"


def test_looks_from_one_stand_go_together():
    rows = [_row(look=1), _row(look=2, rear=(0.001, 0, 0)), _row(look=3, rear=(0.2, 0, 0)), _row(run="run_b", rear=(0.2, 0, 0)), _row() | {"rear": None}]
    assert [[r["look"] for r in s] for s in rr.stands(rows)] == [[1, 2], [3], [1]]


@pytest.mark.parametrize("whole", [None, 0, 5])
def test_the_rules_are_the_checkouts_own_but_for_the_switch(whole):
    from forklift_core.perception.bundled_recognition import load_recognition_config

    own = load_recognition_config(rr.HERE / "config/real/recognition_bundled.yaml")["params"]
    params, decision = rr.rules(whole)
    assert params.whole_frames == (own.whole_frames if whole is None else whole) and decision["n_c_frames"] == 15
