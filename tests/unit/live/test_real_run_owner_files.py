"""5b-2b (5b-2 plan step 3): with ``--imu-device`` the operating preparation reads depth.yaml, camera_owner.yaml,
safety_watch.yaml and imu.yaml once, keeps their bytes and hashes, and the run compares the disk with them again
under the camera lock (``config_changed_since_prep``)."""

import hashlib
import shutil
from pathlib import Path

import pytest

from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused

REPO = Path(__file__).resolve().parents[3]
REAL = REPO / "config" / "real"


def _sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def paths(tmp_path, *, camera=True):
    for name in ("depth.yaml", "safety_watch.yaml", "imu.yaml") + (("camera_owner.yaml",) if camera else ()):
        shutil.copy(REAL / name, tmp_path / name)
    return rr.RunPaths(s10a=tmp_path / "s10a.yaml", watch=tmp_path / "safety_watch.yaml",
                       imu_config=tmp_path / "imu.yaml", depth=tmp_path / "depth.yaml",
                       camera_owner=tmp_path / "camera_owner.yaml", imu_owner=True)


def prep_hashes(p):
    return {"watch": _sha(p.watch), "imu": _sha(p.imu_config)}


def test_the_owner_files_are_read_once_with_their_hashes(tmp_path):
    p = paths(tmp_path)
    files, hashes = rr.read_owner_files(p, prep_hashes(p))
    assert set(files) == {"depth", "camera_owner", "watch", "imu"}
    assert files["depth"] == (tmp_path / "depth.yaml").read_bytes()
    assert hashes == {"depth": _sha(p.depth), "camera_owner": _sha(p.camera_owner)}


def test_without_camera_owner_yaml_it_stays_absent(tmp_path):
    p = paths(tmp_path, camera=False)
    files, hashes = rr.read_owner_files(p, prep_hashes(p))
    assert files["camera_owner"] is None and hashes["camera_owner"] is None
    assert rr.owner_config_changed(p, {**prep_hashes(p), **hashes}) == []


def test_a_watch_or_imu_file_changed_since_the_prep_hash_is_refused(tmp_path):
    p = paths(tmp_path)
    want = prep_hashes(p)
    (tmp_path / "imu.yaml").write_text((tmp_path / "imu.yaml").read_text() + "\n# changed\n")
    with pytest.raises(AssemblyRefused) as err:
        rr.read_owner_files(p, want)
    assert err.value.reasons == ["files_changed_while_preparing:imu"]


def test_a_malformed_owner_file_is_a_structural_refusal(tmp_path):
    p = paths(tmp_path)
    (tmp_path / "depth.yaml").write_text("schema: nope\n")
    with pytest.raises(AssemblyRefused) as err:
        rr.read_owner_files(p, prep_hashes(p))
    assert err.value.reasons[0].startswith("owner_config:depth:")


@pytest.mark.parametrize("name", ["depth", "camera_owner", "watch", "imu"])
def test_a_file_changed_after_the_prep_is_named(tmp_path, name):
    p = paths(tmp_path)
    want = prep_hashes(p)
    _files, hashes = rr.read_owner_files(p, want)
    target = {"depth": p.depth, "camera_owner": p.camera_owner, "watch": p.watch, "imu": p.imu_config}[name]
    Path(target).write_text(Path(target).read_text() + "\n# changed after the prep\n")
    assert rr.owner_config_changed(p, {**want, **hashes}) == [f"config_changed_since_prep:{name}"]


def test_a_camera_owner_yaml_present_at_prep_and_gone_later_is_a_change(tmp_path):
    p = paths(tmp_path)
    want = prep_hashes(p)
    _files, hashes = rr.read_owner_files(p, want)
    Path(p.camera_owner).unlink()
    assert rr.owner_config_changed(p, {**want, **hashes}) == ["config_changed_since_prep:camera_owner"]


def test_the_parsed_owner_configs_come_from_the_kept_bytes(tmp_path):
    p = paths(tmp_path)
    files, _hashes = rr.read_owner_files(p, prep_hashes(p))
    for f in (p.depth, p.camera_owner, p.watch, p.imu_config):
        Path(f).write_text("garbage: [")  # the disk changes; the kept bytes are what is parsed
    cfgs = rr.owner_configs(files)
    assert cfgs.imu.accel_hz == 200 and cfgs.approval.basis == "stand" and cfgs.camera is not None
    assert cfgs.gap_max_s == pytest.approx(0.1) and cfgs.depth.receive_gap_s > 0


# --- imu_delay_diag rows (5b-2 plan step 6) ---------------------------------------------------------------------------
class _Src:
    def delay_diag(self):
        return {"n": 3, "exceeded": False}


class _Rec:
    def __init__(self):
        self.rows = []

    def put(self, row):
        self.rows.append(row)


def test_the_delay_diag_is_recorded_every_10_s_and_once_more_at_the_end():
    rec, pace = _Rec(), rr.ImuDelayPace()
    for t_s in (0.0, 0.02, 5.0, 9.99, 10.0, 15.0, 20.01):
        pace.tick(_Src(), rec, int(t_s * 1e9))
    pace.tick(_Src(), rec, int(21e9), final=True)
    assert [(r["ns"], r["final"]) for r in rec.rows] == [(0, False), (int(10e9), False), (int(20.01e9), False),
                                                         (int(21e9), True)]
    assert all(r["t"] == "imu_delay_diag" and r["n"] == 3 for r in rec.rows)


def test_no_owner_source_records_no_delay_diag():
    rec, pace = _Rec(), rr.ImuDelayPace()
    pace.tick(None, rec, 0, final=True)
    pace.tick(object(), rec, 0, final=True)
    assert rec.rows == []
