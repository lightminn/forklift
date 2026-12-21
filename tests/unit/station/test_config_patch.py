"""config_patch: one-token edits of the real config files (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.6)."""

import fcntl
import os
import shutil
import threading
import time
from pathlib import Path

import pytest
import yaml

from forklift_core.station import config_patch as cp
from forklift_core.station.config_patch import ConfigPatchRefused, patch_config

REPO = Path(__file__).resolve().parents[3]


@pytest.fixture
def vehicle(tmp_path):
    dst = tmp_path / "vehicle.yaml"
    shutil.copyfile(REPO / "config/real/vehicle.yaml", dst)
    return dst


def _load(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def test_scalar_and_flow_mapping_edits_keep_every_other_byte(vehicle):
    before = vehicle.read_text(encoding="utf-8")
    prov = {"source": "real_calibrate:wheel-radius:0123456789ab", "measured": True, "until": None}
    res = patch_config(vehicle, {("wheel_radius", "left"): 0.0635, ("wheel_radius", "right"): 0.0641,
                                 ("wheel_radius", "provenance"): prov})
    assert res.status == "written"
    after = vehicle.read_text(encoding="utf-8")
    data = _load(vehicle)
    assert data["wheel_radius"] == {"left": 0.0635, "right": 0.0641, "provenance": prov}
    # the comment inside the block survives and only the three value tokens changed
    assert "# Effective rolling radius per side; null = the chassis model's nominal radius (provisional)." in after
    changed = [(a, b) for a, b in zip(before.splitlines(), after.splitlines(), strict=True) if a != b]
    assert [b.strip() for _a, b in changed] == [
        "left: 0.0635", "right: 0.0641",
        "provenance: {source: 'real_calibrate:wheel-radius:0123456789ab', measured: true, until: null}"]


def test_flow_mapping_with_other_keys_or_order_is_refused(vehicle):
    before = vehicle.read_bytes()
    for prov in ({"source": "x", "measured": True}, {"measured": True, "source": "x", "until": None},
                 {"source": "x", "measured": True, "until": None, "extra": 1}):
        with pytest.raises(ConfigPatchRefused) as e:
            patch_config(vehicle, {("wheel_radius", "provenance"): prov})
        assert e.value.code == "flow_mapping_keys"
    assert vehicle.read_bytes() == before


def test_key_inside_a_flow_mapping_is_refused(vehicle):
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius", "provenance", "measured"): True})
    assert e.value.code == "not_a_line_value"


def test_block_value_is_refused(vehicle):
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius",): {"left": 1.0}})
    assert e.value.code == "not_a_line_value"


def test_missing_key_is_refused(vehicle):
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius", "middle"): 1.0})
    assert e.value.code == "no_key"


def test_duplicate_key_in_the_original_is_refused(tmp_path):
    f = tmp_path / "c.yaml"
    f.write_text("a: 1\nb: 2\na: 3\n", encoding="utf-8")
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(f, {("b",): 5})
    assert e.value.code == "duplicate_key"


def test_anchor_or_alias_is_refused(tmp_path):
    f = tmp_path / "c.yaml"
    f.write_text("a: &x 1\nb: *x\n", encoding="utf-8")
    for key in ("a", "b"):
        with pytest.raises(ConfigPatchRefused) as e:
            patch_config(f, {(key,): 5})
        assert e.value.code == "anchor_or_alias"


def test_flow_list_value_is_replaced(tmp_path):
    f = tmp_path / "c.yaml"
    f.write_text("imu:\n  level_ref: [0.0, 0.0, 1.0] # placeholder\n  tol: 5.0\n", encoding="utf-8")
    patch_config(f, {("imu", "level_ref"): [0.01, -0.2, 0.979]})
    assert f.read_text(encoding="utf-8") == "imu:\n  level_ref: [0.01, -0.2, 0.979] # placeholder\n  tol: 5.0\n"


def test_types_are_compared_strictly():
    assert cp.strict_equal(False, False)
    assert not cp.strict_equal(False, 0)
    assert not cp.strict_equal(1, 1.0)
    assert not cp.strict_equal({"a": [1, True]}, {"a": [1, 1]})
    assert cp.strict_equal({"a": [1, None]}, {"a": [1, None]})


def test_a_string_that_reads_as_another_type_stays_a_string(tmp_path):
    f = tmp_path / "c.yaml"
    f.write_text("a: x\n", encoding="utf-8")
    patch_config(f, {("a",): "true"})
    assert _load(f) == {"a": "true"}


def test_loader_refusal_writes_nothing(vehicle):
    before = vehicle.read_bytes()

    def refuse(_data: bytes) -> None:
        raise ValueError("loader says no")

    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius", "left"): 0.0635}, validate=refuse)
    assert e.value.code == "loader_refused"
    assert vehicle.read_bytes() == before


def test_validate_sees_the_candidate_bytes(vehicle):
    seen = []
    patch_config(vehicle, {("wheel_radius", "left"): 0.0635}, validate=seen.append)
    assert _load_bytes(seen[0])["wheel_radius"]["left"] == 0.0635


def _load_bytes(raw):
    return yaml.safe_load(raw.decode("utf-8"))


def test_failure_before_rename_is_not_written(vehicle, monkeypatch):
    before = vehicle.read_bytes()

    def boom(*_a, **_k):
        raise OSError("disk full")

    monkeypatch.setattr(cp.os, "replace", boom)
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius", "left"): 0.0635})
    assert e.value.code == "not_written"
    assert vehicle.read_bytes() == before
    assert sorted(p.name for p in vehicle.parent.iterdir()) == ["vehicle.yaml", "vehicle.yaml.lock"]


def test_directory_fsync_failure_after_rename_is_reported_apart(vehicle, monkeypatch):
    def boom(_dir):
        raise OSError("dir fsync")

    monkeypatch.setattr(cp, "_fsync_dir", boom)
    res = patch_config(vehicle, {("wheel_radius", "left"): 0.0635})
    assert res.status == "written_durability_unknown"
    assert _load(vehicle)["wheel_radius"]["left"] == 0.0635


def test_two_writers_are_serialised(vehicle):
    lock = open(f"{vehicle}.lock", "a+")  # noqa: SIM115 -- held across the thread below
    fcntl.flock(lock, fcntl.LOCK_EX)
    done = threading.Event()

    def second():
        patch_config(vehicle, {("wheel_radius", "right"): 0.0641})
        done.set()

    t = threading.Thread(target=second)
    t.start()
    time.sleep(0.2)
    assert not done.is_set()  # waits on the lock
    # the first writer changes the file while holding the lock; the second must read after it
    text = vehicle.read_text(encoding="utf-8").replace("  left: 0.127\n", "  left: 0.0635\n", 1)
    vehicle.write_text(text, encoding="utf-8")
    fcntl.flock(lock, fcntl.LOCK_UN)
    lock.close()
    t.join(5)
    assert done.is_set()
    data = _load(vehicle)["wheel_radius"]
    assert (data["left"], data["right"]) == (0.0635, 0.0641)


def test_real_config_flow_mappings_as_shipped(tmp_path):
    """The two provenance mappings the calibration tool writes, in the files exactly as shipped (Codex round 2 P2-2)."""
    watch = tmp_path / "safety_watch.yaml"
    shutil.copyfile(REPO / "config/real/safety_watch.yaml", watch)
    prov = {"source": "real_calibrate:imu-level:0123456789ab", "measured": True, "until": None}
    patch_config(watch, {("imu", "level_ref"): [0.0123, -0.4567, 0.8895], ("imu", "provenance"): prov})
    data = _load(watch)
    assert data["imu"]["level_ref"] == [0.0123, -0.4567, 0.8895]
    assert data["imu"]["provenance"] == prov


def test_the_file_mode_is_kept(vehicle):
    os.chmod(vehicle, 0o640)
    patch_config(vehicle, {("wheel_radius", "left"): 0.0635})
    assert (vehicle.stat().st_mode & 0o777) == 0o640


def test_mapping_keys_are_compared_with_their_types():
    """Codex round 1 P3: ``False`` and ``0`` hash alike, so a dict lookup alone took one for the other."""
    assert not cp.strict_equal({False: "x"}, {0: "x"})
    assert not cp.strict_equal({1: "x"}, {1.0: "x"})
    assert cp.strict_equal({"a": 1}, {"a": 1})


@pytest.mark.parametrize("value", [1e-6, 1e-12, 2.5e20, -3e-7, 0.1, 1.0])
def test_small_and_large_floats_stay_floats(tmp_path, value):
    f = tmp_path / "c.yaml"
    f.write_text("a: 0.0\nb: [0.0, 0.0]\n", encoding="utf-8")
    patch_config(f, {("a",): value, ("b",): [value, 0.5]})
    assert _load(f) == {"a": value, "b": [value, 0.5]}


def test_the_result_carries_the_bytes_it_replaced(vehicle):
    import hashlib

    before = vehicle.read_bytes()
    res = patch_config(vehicle, {("wheel_radius", "left"): 0.0635})
    assert res.before == before and res.after == vehicle.read_bytes()
    assert res.before_sha256 == hashlib.sha256(before).hexdigest()
    assert res.after_sha256 == hashlib.sha256(res.after).hexdigest()


# --- Codex 5a round 2 P2-6: a precondition under the file lock ----------------------------------------------------------
def test_a_file_changed_since_it_was_read_is_not_written(vehicle):
    import hashlib

    seen = hashlib.sha256(vehicle.read_bytes()).hexdigest()
    changed = vehicle.read_bytes() + b"# another writer\n"
    vehicle.write_bytes(changed)
    with pytest.raises(ConfigPatchRefused) as e:
        patch_config(vehicle, {("wheel_radius", "left"): 0.0635}, expect_sha256=seen)
    assert e.value.code == "changed_since_read" and vehicle.read_bytes() == changed
    res = patch_config(vehicle, {("wheel_radius", "left"): 0.0635},
                       expect_sha256=hashlib.sha256(changed).hexdigest())
    assert res.status == "written" and res.before == changed
