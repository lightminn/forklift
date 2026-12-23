"""The truck's own standing looks of 2026-12-22, asked where it is with no word of where it was. The records and the map
are a real room's and stay off the repository (data/ is git-ignored): skipped where they are not."""

from __future__ import annotations

import gzip
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from forklift_core.planning.geometry import Footprint
from forklift_core.survey import goto as G
from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher, compose

REPO = Path(__file__).resolve().parents[3]
DAY = Path(os.environ.get("FORKLIFT_RECORDS", REPO / "data" / "jetson_check")) / "2026-12-22"
MAP = DAY / "hand1_goto" / "map" / "drive_map.json"
MOUNT = (0.21, 0.0, math.pi)  # config/real/lidar.yaml

pytestmark = pytest.mark.skipif(not MAP.is_file(), reason="the truck's records are not on this machine")


@pytest.fixture(scope="module")
def room():
    import teleop_site_map

    meta = json.loads(MAP.read_text())
    map_id, data, origin, res = teleop_site_map.read_bundle(MAP.parent / meta["bundle"], meta["map_id"])
    dmap = G.DriveMap(data, tuple(origin), float(res), tuple(meta["zone"]), map_id)
    m = StandingMatcher(Footprint(1.29, 0.17, 0.36), MOUNT, StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80))
    m.preset(dmap.wall_points())
    m.fit()
    return m, G.MapSearch(dmap, MOUNT)


def looks(name):
    p = DAY / name
    with (gzip.open if p.suffix == ".gz" else open)(p, "rt") as f:
        return {q["look_id"]: q for q in json.load(f)["goto"]["looks"]}


def find(room, q):
    m, search = room
    scans = [(np.array([v / 1e3 if v else np.nan for v in r]), a0, da, (0.0, 0.0, 0.0)) for r, a0, da in q["scans_mm"]]
    got, status = G.localize_map(m, search, [], scans=scans, driven_m=0.0)
    assert status == "ok" and got.result is not None and got.rivals == [], (q["look_id"], status, got)  # one place alone
    return got.result.rear


def apart(a, b):
    return math.dist(a[:2], b[:2]), abs(math.degrees(math.remainder(a[2] - b[2], math.tau)))


@pytest.mark.parametrize(("name", "ks"), [("goto_2355/goto_drive.json", ["k11", "k13", "k15", "k16", "k17", "k19"]),
                                          ("hand1_goto/goto_drive.json.gz", ["k1", "k2"])])
def test_the_whole_map_finds_the_truck_where_its_accepted_looks_put_it(room, name, ks):
    q = looks(name)
    for k in ks:
        off, turn = apart(find(room, q[k]), q[k]["pose"])
        assert q[k]["status"] == "accepted" and off <= 0.02 and turn <= 0.2, (k, off, turn)


def test_the_half_minute_of_refused_looks_is_found_from_the_first(room):
    """goto_2355: ten looks at one stand refused, until the operator said where the truck was. The wheels say k11 is
    0.72 m on; the map 0.80, and the two stands' scans matched to each other, 0.77: within 0.1 m, no better known."""
    q = looks("goto_2355/goto_drive.json")
    a, b = q["k1"]["wheel"], q["k11"]["wheel"]
    c, s = math.cos(b[2]), math.sin(b[2])
    dx, dy = a[0] - b[0], a[1] - b[1]
    by_wheels = compose(q["k11"]["pose"], (c * dx + s * dy, -s * dx + c * dy, a[2] - b[2]))
    for k in ("k1", "k5", "k10"):
        off, turn = apart(find(room, q[k]), by_wheels)
        assert q[k]["status"] == "refused" and off <= 0.1 and turn <= 1.0, (k, off, turn)


def test_the_truck_moved_by_hand_is_found(room):
    """hand1_goto: every look after it was refused, looked for only where the wheels had it."""
    q = looks("hand1_goto/goto_drive.json.gz")
    at = [find(room, q[k]) for k in ("k3", "k4", "k5")]
    assert all(q[k]["status"] == "refused" for k in ("k3", "k4", "k5"))
    assert all(apart(p, at[0])[0] <= 0.03 for p in at)
    assert math.dist(at[0][:2], q["k3"]["believed"][:2]) > 0.3 if q["k3"].get("believed") else True
