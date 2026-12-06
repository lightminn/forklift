"""Bundle 5b plan 1-5 end to end on the adapter's own stream (tests/fixtures/replay/make_record.py): an nr1 start's
frames reach the operating scan source's layer scans with their no-return beams promoted under the run's policy; a
nan0 start's do not (the format named for the console); and a replay binds the record's policy -- its nr1 frames are
refused without one or with another."""

import base64
import dataclasses
import json
import socket
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.live import real_sources as rs
from forklift_core.live.replay_record import load_replay_record
from forklift_core.sensors import lidar_cfg as lc

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
import make_record as mr  # noqa: E402

CHASSIS = yaml.safe_load((REPO / "sim/models/dls08_measured/parameters.yaml").read_text())
LAYER = yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text())


def policy_cfg(no_return="nr1"):
    """The record's test lidar config (its bound on that range format's source facts) with the run's policy
    (lidar.yaml's 1.5 m / 0.05 m) built by the one rule."""
    cfg = dataclasses.replace(mr.lidar_config(no_return=no_return), no_return_clear_m=1.5,
                              no_return_ring_margin_m=0.05)
    return lc.run_no_return_policy(cfg, chassis=CHASSIS, layer_cfg=LAYER)


def frames(path):
    out = []
    for line in Path(path).read_text().splitlines():
        row = json.loads(line)
        if row.get("t") == "scan":
            out.append((int(row["host_recv_ns"]), base64.b64decode(row["frame"])))
    return out


def layer_scans(path, cfg):
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    b.setblocking(False)
    try:
        clock = {"ns": 0}
        src = rs.RealScanSource(b, cfg, 0, slam=None, clock=lambda: clock["ns"])
        got = []
        for recv, data in frames(path):
            a.send(data)
            clock["ns"] = recv
            src.scan_source_events(recv)
            got.extend(src.scans(recv))
        return got
    finally:
        a.close()
        b.close()


@pytest.fixture(scope="module")
def records(tmp_path_factory):
    d = tmp_path_factory.mktemp("nr")
    out = {}
    for name, fmt, pol in (("nr1", "nr1", lc.policy_head(policy_cfg())), ("nan0", "nan0", None),
                           ("nr1_bare", "nr1", "absent"), ("old", None, "absent")):
        out[name] = d / f"{name}.jsonl"
        # 22 s: the replay's start window ends 19 s past the anchor
        mr.write_record(out[name], seconds=22.0, imu=False, no_return=fmt, lidar_policy=pol)
    return out


def test_an_nr1_starts_no_return_beams_are_promoted_on_the_operating_source(records):
    got = layer_scans(records["nr1"], policy_cfg())
    assert got and mr.NR1_ANS_TYPE not in (0x84, 0x86)  # the record's start answers in a type 0003 names nr1
    for s in got:
        assert s.no_return_mode == "nr1" and s.no_return is not None
        nr = s.no_return
        assert nr.sum() > 0 and not nr[::4].any()  # the returns themselves are never promoted
        assert np.isposinf(s.ranges_m[nr]).all() and (s.limit_m[nr] == 1.5).all() and s.valid[nr].all()


def test_a_nan0_starts_frames_are_not_promoted_and_say_so(records):
    got = layer_scans(records["nan0"], policy_cfg("nan0"))
    assert got and all(s.no_return is None and s.no_return_mode == "nan0" for s in got)
    assert all(not s.valid[1::4].any() for s in got)  # +inf stays unknown


def test_without_a_policy_nothing_is_promoted(records):
    got = layer_scans(records["nr1"], mr.lidar_config(no_return="nr1"))
    assert got and all(s.no_return is None and s.no_return_mode is None for s in got)


def _binding(path, cfg):
    rec = load_replay_record(path, lidar_cfg=cfg, imu_required=False, allow_synthetic=True, min_s=0.5)
    head = (rec.header.get("lidar") or {}).get("no_return")
    return rec.counts.get("scans_nr1", 0), lc.no_return_binding_refusal(head, cfg, nr1_frames=rec.counts.get(
        "scans_nr1", 0))


def test_a_replay_takes_an_nr1_record_made_under_its_own_policy(records):
    n, why = _binding(records["nr1"], policy_cfg())
    assert n > 0 and why is None


def test_a_replay_refuses_nr1_frames_without_a_policy_or_with_another(records):
    assert _binding(records["nr1_bare"], policy_cfg())[1] == "no_return_policy_missing"
    other = lc.run_no_return_policy(dataclasses.replace(mr.lidar_config(no_return="nr1"), no_return_clear_m=1.2,
                                                        no_return_ring_margin_m=0.05), chassis=CHASSIS, layer_cfg=LAYER)
    assert _binding(records["nr1"], other)[1] == "no_return_policy_mismatch"


def test_an_old_record_replays_with_nothing_promoted(records):
    n, why = _binding(records["old"], policy_cfg(None))
    assert n == 0 and why is None
