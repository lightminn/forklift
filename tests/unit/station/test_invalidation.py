"""What a calibration write voids (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.6): the S10 items bound to
the file's old hash, C12 bound to the old vehicle calibration id, and the maps bound to them -- one line each, no
confirmation."""

from forklift_core.station.invalidation import invalidated_by

OLD, NEW = "a" * 64, "b" * 64


def _record(**items):
    return {"schema": "s10_preconditions/1", "items": {
        "scan_load": None, "scan_coverage": None, "stop_model": None, "s5_safety": None, "jetson_load": None,
        "firmware_build": None, "port_review": {"status": "approved_limited", "binds": {"approved_max_speed_mps": 0.15}},
        **items}}


def _item(**binds):
    return {"status": "pass", "evidence": "docs/x.md", "date": "2026-12-01", "binds": binds}


def test_lidar_change_voids_the_items_bound_to_its_old_hash_and_the_maps():
    rec = _record(scan_load=_item(lidar_sha256=OLD, scan_image="i"), stop_model=_item(lidar_sha256=OLD, stop_files={}),
                  scan_coverage=_item(lidar_sha256="c" * 64))
    lines = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=rec)
    assert any(line.startswith("C5 scan_load") for line in lines)
    assert any(line.startswith("C13 stop_model") for line in lines)
    assert not any("scan_coverage" in line for line in lines)  # bound to another hash: not this change
    assert any("survey map" in line for line in lines)


def test_stop_file_change_voids_items_bound_to_it():
    rec = _record(s5_safety=_item(stop_files={"vehicle": OLD, "watch": "w"}, board_serial="b", product="p"),
                  jetson_load=_item(stop_files={"vehicle": "z" * 64}))
    lines = invalidated_by("vehicle", old_sha=OLD, new_sha=NEW, s10=rec, old_calibration_id="cal1",
                           new_calibration_id="cal2")
    assert any(line.startswith("C2 s5_safety") for line in lines)
    assert not any("jetson_load" in line for line in lines)


def test_vehicle_calibration_id_change_voids_c12_and_maps():
    rec = _record(firmware_build=_item(product="p", firmware_vehicle_calibration_id="cal1", readback_sha256="r",
                                       board_lift_rate_max_mps=0.05))
    lines = invalidated_by("vehicle", old_sha=OLD, new_sha=NEW, s10=rec, old_calibration_id="cal1",
                           new_calibration_id="cal2")
    assert any(line.startswith("C12 firmware_build") for line in lines)
    assert any("survey map" in line for line in lines)


def test_same_hash_voids_nothing():
    rec = _record(scan_load=_item(lidar_sha256=OLD))
    assert invalidated_by("lidar", old_sha=OLD, new_sha=OLD, s10=rec) == []


def test_watch_and_depth_changes_name_their_consumers():
    rec = _record(jetson_load=_item(stop_files={"watch": OLD}))
    lines = invalidated_by("watch", old_sha=OLD, new_sha=NEW, s10=rec)
    assert any(line.startswith("C14 jetson_load") for line in lines)
    lines = invalidated_by("depth", old_sha=OLD, new_sha=NEW, s10=rec)
    assert any("imu-level" in line for line in lines)


def test_an_item_without_a_judgement_is_not_voided():
    rec = _record(scan_load={"status": None, "binds": {"lidar_sha256": OLD}})
    lines = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=rec)
    assert not any("scan_load" in line for line in lines)


def test_the_map_line_names_the_old_binding():
    """Every survey map whose report names the old lidar hash fails check_site:lidar; the line says which binding."""
    lines = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=_record())
    assert any("survey map" in line and OLD[:12] in line for line in lines)
    lines = invalidated_by("vehicle", old_sha=OLD, new_sha=NEW, s10=_record(), old_calibration_id="cal1",
                           new_calibration_id="cal2")
    assert any("survey map" in line and "cal1" in line for line in lines)



def test_a_lidar_write_that_changes_the_no_return_policy_voids_c14():
    """Codex implementation r1 P2-5: C14 binds the policy hash, not lidar_sha256 -- a mount write that changes the
    policy names C14; one that leaves the policy as it was does not."""
    pol_old, pol_new = "d" * 64, "e" * 64
    rec = _record(jetson_load=_item(no_return_policy_sha256=pol_old, scan_mode="Standard"))
    lines = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=rec, old_policy_sha=pol_old, new_policy_sha=pol_new)
    assert any(line.startswith("C14 jetson_load: bound to the old no-return policy") for line in lines)
    same = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=rec, old_policy_sha=pol_old, new_policy_sha=pol_old)
    assert not any("C14" in line for line in same)
    unread = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=rec, old_policy_sha=pol_old, new_policy_sha=None)
    assert any("could not be computed" in line for line in unread)
    old_unread = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=_record(jetson_load=_item(scan_mode="S")),
                                old_policy_sha=None, new_policy_sha=pol_new)
    assert not any("bound to the old" in line for line in old_unread)  # None == None is no binding (r2 P3)
    assert any("could not be computed" in line for line in old_unread)
    empty = invalidated_by("lidar", old_sha=OLD, new_sha=NEW, s10=_record(), old_policy_sha=pol_old,
                           new_policy_sha=pol_new)
    assert not any("C14" in line for line in empty)  # no approval yet: nothing to void


def test_each_voided_item_says_whether_it_refuses_or_warns():
    """Hardware-day review item 1 (user 2026-12-08): a vehicle.yaml write voids C2 s5_safety and C13 stop_model
    (refusals until measured again) and C14 jetson_load (a warning) -- the stop_files chain the day's order follows."""
    rec = {"items": {n: {"status": "pass", "binds": {"stop_files": {"vehicle": OLD}}}
                     for n in ("s5_safety", "stop_model", "jetson_load")}}
    lines = invalidated_by("vehicle", old_sha=OLD, new_sha="b" * 64, s10=rec)
    by = {line.split(":")[0]: line for line in lines if line.startswith("C")}
    assert by["C2 s5_safety"].endswith("(refused until then)")
    assert by["C13 stop_model"].endswith("(refused until then)")
    assert by["C14 jetson_load"].endswith("(warning: the run goes on)")
