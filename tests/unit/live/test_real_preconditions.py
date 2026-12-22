"""The operating unlock U1 (docs/plans/2026-11-26-real-operating-assembly.md 2.4, 2.10, 3): S10's operating
preconditions -- refused on today's settings, every item bound to what it was measured on so a later change voids it,
and, with everything filled in, nothing left (the unlock's lock was removed by U3e-2)."""

import copy
import shutil
from pathlib import Path

import pytest
import yaml

from forklift_core.live import real_preconditions as rp

REPO = Path(__file__).resolve().parents[3]
REAL = REPO / "config" / "real"
SERIAL = "0123456789ABCDEF01234567"
PRODUCT = "forklift-mcu normal open v1.2-3-gabcdef012345 waiver=0123abcd lift=mt"  # the site's lift is multi-turn
BOARD = {"usb_product": PRODUCT, "usb_serial": SERIAL, "state_seen": True, "drive_refusal": None, "boot_id": 7}


def _measure_all(node):
    if isinstance(node, dict):
        for k, v in node.items():
            if k == "provenance" and isinstance(v, dict):
                v["measured"] = True
            else:
                _measure_all(v)
    elif isinstance(node, list):
        for v in node:
            _measure_all(v)
    return node


class Site:
    """A temporary repository copy with every precondition met (``record`` built from the facts), so each test changes
    one thing and sees exactly its reason."""

    def __init__(self, root: Path):
        self.root = root
        cfg = root / "config" / "real"
        cfg.mkdir(parents=True)
        (root / "docs").mkdir()
        (root / "docs" / "evidence.md").write_text("evidence\n")
        (root / "docs" / "bound.md").write_text("bound\n")
        for name in ("autonomy.yaml", "imu.yaml"):
            shutil.copy(REAL / name, cfg / name)
        s10a = yaml.safe_load((REAL / "s10a.yaml").read_text())
        s10a["check_pallet_pose"] = [3.0, 0.0, 0.0]
        s10a["map_id"] = "site-map-1"
        s10a["pallet"].update(depth_m=0.6, width_m=0.8, surface_m=0.0)
        s10a["destination"].update(surface_m=0.0)
        (cfg / "s10a.yaml").write_text(yaml.safe_dump(s10a, sort_keys=False))
        layer = yaml.safe_load((REAL / "obstacle_layer_real.yaml").read_text())
        odo = REPO / layer["odometry_age"]
        (root / layer["odometry_age"]).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(odo, root / layer["odometry_age"])
        for name in ("vehicle.yaml", "obstacle_layer.yaml", "safety_watch.yaml", "obstacle_layer_real.yaml"):
            d = _measure_all(yaml.safe_load((REAL / name).read_text()))
            if name == "vehicle.yaml" and "chassis_model" in d:
                d["chassis_model"] = str((REAL / d["chassis_model"]).resolve())
            (cfg / name).write_text(yaml.safe_dump(d, sort_keys=False))
        lidar = yaml.safe_load((REAL / "lidar.yaml").read_text())
        from forklift_core.sensors.lidar_cfg import APPLIES_KEYS

        applies = {k: f"v-{k}" for k in APPLIES_KEYS}
        # usb as tools/ros2_dev.sh names it (vendor:product:serial, lidar_cfg.USB_FACT -- 4a Task 2)
        row = lidar["scan_modes"][lidar["scan_mode"]]  # the bound on the shipped mode's answer (the loader checks it)
        applies.update(image_id="img", usb="10c4:ea60:0001", ans_type=row["ans_type"],
                       sample_period_us=row["sample_period_us"], baudrate=256000)
        lidar["timing"].update(first_beam_err_s=0.002, basis="engineering", decision_id="D-1", basis_doc="docs/bound.md",
                               applies_to=applies)
        lidar["mount"]["measured"] = True
        (cfg / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
        self.record_path = cfg / "s10_preconditions.yaml"
        self.write_record(self.full_record())

    def paths(self):
        cfg = self.root / "config" / "real"
        return dict(record_path=self.record_path, lidar_path=cfg / "lidar.yaml", imu_path=cfg / "imu.yaml",
                    settings_path=cfg / "autonomy.yaml", s10a_path=cfg / "s10a.yaml",
                    layer_path=cfg / "obstacle_layer_real.yaml", budget_path=cfg / "obstacle_layer.yaml",
                    vehicle_path=cfg / "vehicle.yaml", watch_path=cfg / "safety_watch.yaml", repo=self.root)

    def facts(self, board=BOARD):
        if "vehicle_calibration" not in board:  # the board runs this site's calibration (lift L2a-1, C1)
            f = rp.gather(board=board, **self.paths())
            board = {**board, "vehicle_calibration": rp._short_calibration(f.vehicle_calibration_id)}
        return rp.gather(board=board, **self.paths())

    def write_record(self, rec):
        self.record_path.write_text(yaml.safe_dump(rec, sort_keys=False))

    def full_record(self):
        self.write_record({"schema": rp.SCHEMA, "items": {}, "config_exceptions": []})
        f = self.facts()
        stop = dict(f.stop_files)
        common = {"status": "pass", "evidence": "docs/evidence.md", "date": "2026-12-01"}
        binds = {
            "s5_safety": {"board_serial": SERIAL, "product": PRODUCT, "stop_files": stop},
            "iwdg_evidence": {"commit": "abcdef0123456789", "board_serial": SERIAL},
            "fault_detection": {"board_serial": SERIAL, "product": PRODUCT},
            "port_review": {},
            "scan_load": {"lidar_sha256": f.lidar_sha256, "scan_image": "img"},
            "scan_coverage": {"lidar_sha256": f.lidar_sha256, "start_rear": list(f.s10a.start_rear),
                              "check_pallet_pose": list(f.s10a.check_pallet_pose), "corridor_half_width_m": 0.10,
                              "map_id": f.s10a.map_id, "inserted_offset_m": f.inserted_offset_m},
            "s10_speed": {"approved_max_speed_mps": 0.15, "tested_speed_mps": 0.15, "approved_cases": ["A"]},
            "start_taped": {"start_rear": list(f.s10a.start_rear)},
            "lift": {"board_serial": SERIAL, "lift_target_m": f.settings["lift_target_m"],
                     "lift_rate_mps": f.settings["lift_rate_mps"], "test_pallet": f.s10a.pallet_id,
                     "lift_mechanism": "lead screw, docs/evidence.md", "pallet_mass_kg": 4.5,
                     "vehicle_calibration_id": f.vehicle_calibration_id},
            "firmware_build": {"product": PRODUCT, "firmware_vehicle_calibration_id": f.vehicle_calibration_id,
                               "readback_sha256": "0" * 64, "board_lift_rate_max_mps": 0.10},
            "stop_model": {"stop_files": stop, "lidar_sha256": f.lidar_sha256},
            "jetson_load": {"stop_files": stop, "scan_image_tag": f.scan_image_tag, "scan_mode": f.scan_mode,
                            "scan_image": "img", "scan_ranges": rp.expected_ranges(f),
                            "no_return_policy_sha256": f.no_return_policy_sha256, "kernels": f.kernel_mode},
        }
        items = {name: {**common, "binds": b} for name, b in binds.items()}
        target = float(f.settings["lift_target_m"])
        items["lift"].update(
            origin={"state_lift_m_at_floor": 0.0, "tape_cm_at_target": target * 100,
                    "state_lift_m_at_target": target},
            hold=[{"raised_cm": target * 40, "sag_cm_after_60s": 0.1, "worst": True, "worst_reason": "chain slack"},
                  {"raised_cm": target * 100, "sag_cm_after_60s": 0.2}],
            sag_limit_cm=1.0, sag_limit_decision_id="D-2")
        return {"schema": rp.SCHEMA, "items": items, "config_exceptions": []}

    def change_record(self, fn):
        rec = self.full_record()
        fn(rec)
        self.write_record(rec)
        return judged(self.facts())



def judged(f) -> list:
    """The refusals and the record items' warned reasons together (hardware-day review item 1, user decision
    2026-12-08: C5 load/coverage, C9, C10, C12 firmware_build and C14 are warned, not refused): a bind test reads
    the reason wherever the judgement puts it; ``test_the_record_items_are_warned_not_refused`` pins which side."""
    return rp.operating_preconditions(f) + [r for w in rp.record_warnings(f) for r in w["reasons"]]

@pytest.fixture
def site(tmp_path):
    return Site(tmp_path)


def test_todays_settings_are_refused_with_their_reasons():
    f = rp.gather(lidar_path=REAL / "lidar.yaml", imu_path=REAL / "imu.yaml", settings_path=REAL / "autonomy.yaml",
                  s10a_path=REAL / "s10a.yaml", layer_path=REAL / "obstacle_layer_real.yaml",
                  budget_path=REAL / "obstacle_layer.yaml", vehicle_path=REAL / "vehicle.yaml",
                  watch_path=REAL / "safety_watch.yaml")
    assert "precondition:C5:lidar:mount_unmeasured" not in [w["line"] for w in rp.operating_warnings(f)]  # 2026-12-21
    f.lidar["mount"]["measured"] = False  # as shipped before the tape
    out = judged(f)
    assert out and "precondition:unlock_incomplete" not in out  # U3e-2: what refuses is S10's own judgement
    for reason in ("precondition:C1:board:no_state", "precondition:C5:lidar:attended_only",
                   "precondition:C2:s5_safety:unset", "precondition:C11:lift:unset",
                   "precondition:C13:stop_model:unset"):
        assert reason in out
    # lead 2026-12-12: the watch thresholds unmeasured are warnings
    assert not any(":watch:" in r for r in out)
    # refusal bundle 2: the mount and the C12 accuracy keys run on nominal values with a warning
    assert "precondition:C5:lidar:mount_unmeasured" not in out
    assert "precondition:C12:vehicle:steering_map:unmeasured" not in out
    lines = [w["line"] for w in rp.operating_warnings(f)]
    assert "precondition:C5:lidar:mount_unmeasured" in lines
    assert "precondition:C12:vehicle:steering_map:unmeasured" in lines
    assert "precondition:C12:vehicle:wheel_radius:unmeasured" not in lines  # by tape, 2026-12-21
    assert {"precondition:C13:watch:current:unmeasured", "precondition:C13:watch:wheel:unmeasured"} <= set(lines)
    # the teleop bridge's own values are not S10's
    assert not any("teleop_speed_limit" in r or ":watch:tilt:" in r for r in out)


def test_everything_met_leaves_nothing(site):
    assert rp.operating_preconditions(site.facts()) == []


@pytest.mark.parametrize("board,reason", [
    ({**BOARD, "state_seen": False}, "precondition:C1:board:no_state"),
    ({**BOARD, "drive_refusal": "outputs_locked"}, "precondition:C1:board:outputs_locked"),
    ({**BOARD, "usb_product": None}, "precondition:C1:board:no_usb_product"),
    ({**BOARD, "usb_product": PRODUCT + "-dirty"}, "precondition:C1:board:dirty_image"),
    ({**BOARD, "usb_serial": None}, "precondition:C1:board:no_usb_serial"),
])
def test_board_facts(site, board, reason):
    assert reason in judged(site.facts(board))


def test_another_board_or_image_voids_the_bound_items(site):
    other = judged(site.facts({**BOARD, "usb_serial": "F" * 24}))
    for r in ("precondition:C2:s5_safety:board_serial", "precondition:C2:iwdg_evidence:board_serial",
              "precondition:C3:fault_detection:board_serial", "precondition:C11:lift:board_serial"):
        assert r in other
    image = judged(site.facts({**BOARD, "usb_product": PRODUCT.replace("abcdef0", "1234567")}))
    for r in ("precondition:C2:s5_safety:product", "precondition:C12:firmware_build:product"):
        assert r in image


def test_a_changed_stop_file_voids_the_stop_items(site):
    budget = site.root / "config/real/obstacle_layer.yaml"
    budget.write_text(budget.read_text() + "\n# changed\n")
    out = judged(site.facts())
    for r in ("precondition:C2:s5_safety:stop_files", "precondition:C13:stop_model:stop_files",
              "precondition:C14:jetson_load:stop_files"):
        assert r in out


def test_a_changed_lidar_file_voids_the_scan_items(site):
    lidar = site.root / "config/real/lidar.yaml"
    lidar.write_text(lidar.read_text() + "\n# changed\n")
    out = judged(site.facts())
    assert "precondition:C5:scan_load:lidar_sha256" in out and "precondition:C5:scan_coverage:lidar_sha256" in out


def _c14(site):
    return [r for r in judged(site.facts()) if r.startswith("precondition:C14:")]


def _edit_lidar(site, fn):
    p = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(p.read_text())
    fn(d)
    p.write_text(yaml.safe_dump(d, sort_keys=False))


def test_c14_is_bound_to_the_scan_image_the_mode_and_the_no_return_policy(site):
    """Lead decision 2 (2026-12-07): the load approval names what it was measured with -- the scan image tag of this
    machine's architecture, the A2M12 mode, and the no-return policy the run builds (a hash of its head)."""
    f = site.facts()
    assert f.scan_mode == "Standard" and f.scan_image_tag == yaml.safe_load(
        (REAL / "lidar.yaml").read_text())["scan_image"][rp.machine_arch()]
    assert len(f.no_return_policy_sha256) == 64 and _c14(site) == []


def _sensitivity(d):
    d["scan_mode"] = "Sensitivity"
    d["timing"]["applies_to"].update(ans_type=0x84, sample_period_us=63)


@pytest.mark.parametrize("change,reason", [
    (_sensitivity, "scan_mode"),  # an approval taken in Standard (nr1) does not stand for Sensitivity (nan0)
    (lambda d: d["scan_image"].update({rp.machine_arch(): "forklift/ros2-scan:jazzy-s" + "0" * 8
                                       + ("-arm64" if rp.machine_arch() == "arm64" else "")}), "scan_image_tag"),
    (lambda d: d["no_return"].update(clear_m=0.0), "no_return_policy_sha256"),  # clearing off -> on is another load
    (lambda d: d["no_return"].update(clear_m=1.2), "no_return_policy_sha256"),
    (lambda d: d["mount"].update(xyz=[0.25, 0.0, 1.05]), "no_return_policy_sha256"),  # the ring moves with the mount
])
def test_a_change_of_the_scan_side_voids_c14(site, change, reason):
    _edit_lidar(site, change)
    assert f"precondition:C14:jetson_load:{reason}" in _c14(site)


def test_a_changed_body_outline_voids_c14(site):
    """The policy's body is the chassis model's nominal outline: a new outline is a new policy."""
    f = site.facts()
    lay = site.root / "config/real/obstacle_layer_real.yaml"
    d = yaml.safe_load(lay.read_text())
    d["range_min_m"] = 0.25  # the ring follows the layer's minimum range too
    lay.write_text(yaml.safe_dump(d, sort_keys=False))
    assert site.facts().no_return_policy_sha256 != f.no_return_policy_sha256
    assert "precondition:C14:jetson_load:no_return_policy_sha256" in _c14(site)


@pytest.mark.parametrize("bind,value,reason", [
    ("scan_image", "another-image-id", "scan_image"),  # an override image ran (FORKLIFT_ROS2_SCAN_IMAGE): not C5's
    ("scan_ranges", "nan0", "scan_ranges"),  # measured while the node could not mark no-return beams: no clearing load
])
def test_c14_names_the_image_that_ran_and_the_range_format_it_saw(site, bind, value, reason):
    """Codex plan r1 P2-1: the record also says which image ID ran (C5's applies_to.image_id) and which range format
    that run's scan_sdk_info showed -- it must be the mode's (Sensitivity's Ultra answer: nan0; Standard: nr1)."""
    # the shipped file runs Standard (expects nr1), so a record that saw nan0 is not its load
    def change(rec):
        rec["items"]["jetson_load"]["binds"][bind] = value
    assert f"precondition:C14:jetson_load:{reason}" in [r for r in site.change_record(change)
                                                         if r.startswith("precondition:C14:")]


def test_standard_expects_nr1_and_sensitivity_nan0(site):
    assert rp.expected_ranges(site.facts()) == "nr1"  # the operating file runs Standard (plain 0x81)
    _edit_lidar(site, _sensitivity)
    assert rp.expected_ranges(site.facts()) == "nan0"  # Sensitivity's Ultra answer (0x84)


def test_an_answer_outside_the_patch_whitelist_expects_nan0(site):
    """Codex implementation r1 P3: patch 0003 marks only 0x81/0x82/0x83/0x85 nr1; any other answer is nan0."""
    assert rp.NR1_ANS == (0x81, 0x82, 0x83, 0x85)

    def odd(d):
        d["scan_modes"][d["scan_mode"]]["ans_type"] = 0x87
        d["timing"]["applies_to"]["ans_type"] = 0x87
    _edit_lidar(site, odd)
    assert rp.expected_ranges(site.facts()) == "nan0"


def test_the_calibration_policy_hash_is_the_one_gather_binds():
    """Codex implementation r1 P2-5: the before/after comparison a lidar-mount write makes reads the policy as gather
    does; a mount change moves it."""
    f = rp.gather(lidar_path=REAL / "lidar.yaml", imu_path=REAL / "imu.yaml", settings_path=REAL / "autonomy.yaml",
                  s10a_path=REAL / "s10a.yaml", layer_path=REAL / "obstacle_layer_real.yaml",
                  budget_path=REAL / "obstacle_layer.yaml", vehicle_path=REAL / "vehicle.yaml",
                  watch_path=REAL / "safety_watch.yaml")
    data = (REAL / "lidar.yaml").read_bytes()
    sha = rp.no_return_policy_sha256_of(data, REAL / "vehicle.yaml", REAL / "obstacle_layer_real.yaml")
    assert sha is not None and sha == f.no_return_policy_sha256
    assert data.count(b"  xyz: [0.21, 0.0, 1.05]") == 1
    moved = data.replace(b"  xyz: [0.21, 0.0, 1.05]", b"  xyz: [0.30, 0.05, 1.05]")
    assert rp.no_return_policy_sha256_of(moved, REAL / "vehicle.yaml", REAL / "obstacle_layer_real.yaml") != sha
    assert rp.no_return_policy_sha256_of(b"[", REAL / "vehicle.yaml", REAL / "obstacle_layer_real.yaml") is None


@pytest.mark.parametrize("key", ["scan_image_tag", "scan_image", "scan_mode", "scan_ranges",
                                 "no_return_policy_sha256", "kernels"])
def test_an_approval_without_the_scan_binds_is_refused(site, key):
    """A record written before the binds existed is not read as measured with any scan side."""
    def drop(rec):
        del rec["items"]["jetson_load"]["binds"][key]
    assert f"precondition:C14:jetson_load:binds_missing:{key}" in [
        r for r in site.change_record(drop) if r.startswith("precondition:C14:")]


def test_c14_is_matched_against_the_kernels_the_run_computes_with(site, monkeypatch):
    """Hardware-day review item 19: C14 was measured with the numba kernels; an operating run on others (numba not
    installed, FORKLIFT_KERNELS set) computes another load -- warned under C14 like its other binds."""
    assert rp.ITEMS["jetson_load"][1][-1] == "kernels"
    from forklift_core import kernels

    monkeypatch.setattr(kernels, "run_mode", lambda: "numba")

    def numba(rec):
        rec["items"]["jetson_load"]["binds"]["kernels"] = "numba"
    assert not [r for r in site.change_record(numba) if r.startswith("precondition:C14:")]
    monkeypatch.setattr(kernels, "run_mode", lambda: "numpy")
    assert "precondition:C14:jetson_load:kernels" in [r for r in site.change_record(numba)
                                                     if r.startswith("precondition:C14:")]


def test_numba_with_the_jit_off_is_not_c14s_kernels(site, monkeypatch):
    """Codex item 19 r1-r2 P2: numba with its JIT off runs the kernels as plain Python -- recorded as numba-nojit, so
    C14's numba bind is warned (and a load measured so is not numba)."""
    from forklift_core import kernels

    monkeypatch.setattr(kernels, "_fastest", lambda: "numba")
    monkeypatch.setattr(kernels, "_ASKED", "auto")
    monkeypatch.setattr(kernels, "numba_compiles", lambda: False)
    assert kernels.run_mode() == kernels.NUMBA_NOJIT and kernels.recorded("numba") == kernels.NUMBA_NOJIT
    assert kernels.recorded("numpy") == "numpy"

    def numba(rec):
        rec["items"]["jetson_load"]["binds"]["kernels"] = "numba"
    assert "precondition:C14:jetson_load:kernels" in [r for r in site.change_record(numba)
                                                     if r.startswith("precondition:C14:")]


@pytest.mark.parametrize("how", ["env", "config_file", "on"])
def test_numba_compiles_sees_every_way_the_jit_is_off(tmp_path, how):
    """The check asks a kernel itself in a fresh process: NUMBA_DISABLE_JIT and a .numba_config.yaml in the working
    directory both turn it off."""
    pytest.importorskip("numba")
    import os
    import subprocess
    import sys

    env = {k: v for k, v in os.environ.items() if not k.startswith("NUMBA_")}
    env["PYTHONPATH"] = os.pathsep.join([str(REPO / "src"), env.get("PYTHONPATH", "")])
    env["NUMBA_CACHE_DIR"] = str(tmp_path / "cache")
    if how == "env":
        env["NUMBA_DISABLE_JIT"] = "1"
    elif how == "config_file":
        (tmp_path / ".numba_config.yaml").write_text("disable_jit: 1\n")
    out = subprocess.run([sys.executable, "-c", "from forklift_core import kernels; print(kernels.numba_compiles())"],
                         cwd=tmp_path, env=env, capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == ("True" if how == "on" else "False")


def test_an_unreadable_scan_side_never_matches(site, monkeypatch):
    monkeypatch.setattr(rp, "machine_arch", lambda: None)  # no image for this machine
    assert "precondition:C14:jetson_load:scan_image_tag" in _c14(site)


def test_lift_and_pallet_settings_are_bound(site):
    auto = site.root / "config/real/autonomy.yaml"
    d = yaml.safe_load(auto.read_text())
    d["lift_target_m"] = 0.25
    auto.write_text(yaml.safe_dump(d, sort_keys=False))
    out = judged(site.facts())
    assert "precondition:C11:lift:lift_target_m" in out


@pytest.mark.parametrize("change,reason", [
    (lambda r: r["items"].update(port_review=None), "precondition:C4:port_review:unset"),
    (lambda r: r["items"]["port_review"].update(status="approved_limited"), "precondition:C4:port_review:decision_id"),
    (lambda r: r["items"]["port_review"].update(status="maybe"), "precondition:C4:port_review:status"),
    # Codex U3e-2: a blank decision is none; C2's safety measurements take no limited approval
    (lambda r: r["items"]["port_review"].update(status="approved_limited", decision_id="  "),
     "precondition:C4:port_review:decision_id"),
    (lambda r: r["items"]["s5_safety"].update(status="approved_limited", decision_id="D-9"),
     "precondition:C2:s5_safety:status"),
    (lambda r: r["items"]["iwdg_evidence"].update(status="approved_limited", decision_id="D-9"),
     "precondition:C2:iwdg_evidence:status"),
    (lambda r: r["items"]["s5_safety"].update(evidence="docs/missing.md"), "precondition:C2:s5_safety:evidence"),
    (lambda r: r["items"]["s5_safety"].update(evidence="/etc/passwd"), "precondition:C2:s5_safety:evidence"),
    (lambda r: r["items"]["s5_safety"].update(evidence="../outside.md"), "precondition:C2:s5_safety:evidence"),
    (lambda r: r["items"]["s5_safety"].update(date=None), "precondition:C2:s5_safety:date"),
    (lambda r: r["items"]["fault_detection"]["binds"].pop("product"),
     "precondition:C3:fault_detection:binds_missing:product"),
    (lambda r: r["items"]["start_taped"]["binds"].update(start_rear=[1.0, 0.0, 0.0]),
     "precondition:C10:start_taped:start_rear"),
    (lambda r: r["items"]["firmware_build"]["binds"].update(firmware_vehicle_calibration_id="0" * 16),
     "precondition:C12:firmware_build:firmware_vehicle_calibration_id"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_max_speed_mps=0.10),
     "precondition:C9:s10_speed:over_approved"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(tested_speed_mps=0.10),
     "precondition:C9:s10_speed:over_tested"),
    (lambda r: r["items"]["firmware_build"]["binds"].update(board_lift_rate_max_mps=0.01),
     "precondition:C11:lift_rate_over_board"),
    (lambda r: r["items"]["firmware_build"]["binds"].update(board_lift_rate_max_mps=None),
     "precondition:C12:firmware_build:board_lift_rate_max_mps"),
    (lambda r: r["items"]["firmware_build"]["binds"].update(board_lift_rate_max_mps=float("nan")),
     "precondition:C12:firmware_build:board_lift_rate_max_mps"),
    (lambda r: r["items"]["firmware_build"]["binds"].update(readback_sha256=None),
     "precondition:C12:firmware_build:readback_sha256"),
    (lambda r: r["items"]["iwdg_evidence"]["binds"].update(commit="1234567"),
     "precondition:C2:iwdg_evidence:commit"),
    (lambda r: r["items"]["iwdg_evidence"]["binds"].update(commit="abcdef0999999"),
     "precondition:C2:iwdg_evidence:commit"),  # the first seven agree, the rest of the abbreviation does not
    (lambda r: r["items"]["scan_coverage"]["binds"].update(map_id="other"), "precondition:C5:scan_coverage:map_id"),
    (lambda r: r["items"]["scan_coverage"]["binds"].update(inserted_offset_m=0.5),
     "precondition:C5:scan_coverage:inserted_offset_m"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_max_speed_mps=None),
     "precondition:C9:s10_speed:approved_max_speed_mps"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_max_speed_mps=float("nan")),
     "precondition:C9:s10_speed:approved_max_speed_mps"),
    # 10b plan 6 (lead decision (3)): a closed name set -- an unknown name, no A, a repeat or a non-list refuse
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_cases=["A", "D"]),
     "precondition:C9:s10_speed:approved_cases"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_cases=["B", "C"]),
     "precondition:C9:s10_speed:approved_cases"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_cases=["A", "A"]),
     "precondition:C9:s10_speed:approved_cases"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_cases="A"),
     "precondition:C9:s10_speed:approved_cases"),
    (lambda r: r["items"]["s10_speed"]["binds"].update(approved_cases=["A", 1]),
     "precondition:C9:s10_speed:approved_cases"),
    (lambda r: r["items"]["port_review"]["binds"].update(approved_cases=["A", "D"]),
     "precondition:C4:port_review:approved_cases"),  # a pass C4 with the field is held to the same reading
    (lambda r: r["items"]["port_review"]["binds"].update(approved_cases="A"),
     "precondition:C4:port_review:approved_cases"),
    (lambda r: r["items"]["port_review"].update(status="approved_limited", decision_id="D-9",
                                                binds={"approved_max_speed_mps": 0.2, "approved_cases": ["A", "D"]}),
     "precondition:C4:port_review:approved_cases"),
    (lambda r: r["items"]["port_review"].update(status="approved_limited", decision_id="D-9"),
     "precondition:C4:port_review:approved_max_speed_mps"),
    (lambda r: r["items"]["port_review"].update(status="approved_limited", decision_id="D-9",
                                                binds={"approved_max_speed_mps": 0.10, "approved_cases": ["A"]}),
     "precondition:C9:s10_speed:over_approved"),
    (lambda r: r["items"]["port_review"].update(status="approved_limited", decision_id="D-9",
                                                binds={"approved_max_speed_mps": 0.2, "approved_cases": []}),
     "precondition:C4:port_review:approved_cases"),
    (lambda r: r["items"]["lift"]["binds"].update(pallet_mass_kg=None), "precondition:C11:lift:pallet_mass_kg"),
    (lambda r: r["items"]["scan_load"]["binds"].update(scan_image="other"), "precondition:C5:scan_load:scan_image"),
    (lambda r: r["items"]["scan_coverage"]["binds"].update(check_pallet_pose=[3.5, 0.0, 0.0]),
     "precondition:C5:scan_coverage:check_pallet_pose"),
    (lambda r: r["items"]["scan_coverage"]["binds"].update(corridor_half_width_m=0.2),
     "precondition:C5:scan_coverage:corridor_half_width_m"),
    (lambda r: r["items"]["stop_model"]["binds"].update(stop_files=["a"]), "precondition:C13:stop_model:stop_files"),
    (lambda r: r["items"]["lift"].update(origin="x"), None),
])
def test_record_items(site, change, reason):
    out = site.change_record(change)
    if reason is None:  # a malformed nested shape is a structured refusal, never an exception
        assert "precondition:record:origin_shape:lift" in out
    else:
        assert reason in out


EXPANDED = ["A", "B", "C", "C_reverse"]


def _expand(r, *, c4_status="pass"):
    r["items"]["s10_speed"]["binds"]["approved_cases"] = list(EXPANDED)
    if c4_status == "approved_limited":
        r["items"]["port_review"].update(status="approved_limited", decision_id="D-9",
                                         binds={"approved_max_speed_mps": 0.15, "approved_cases": list(EXPANDED)})
    else:
        r["items"]["port_review"]["binds"] = {"approved_cases": list(EXPANDED)}


@pytest.mark.parametrize("c4_status", ["pass", "approved_limited"])
def test_an_expanded_record_opens_case_a_and_nothing_else(site, c4_status):
    """Lead decision (3)-a: B, C and C_reverse are names only. A record listing them assembles as case A, and the
    recognition cases stay closed until their own evidence check (10b-4's recognition item) exists."""
    assert site.change_record(lambda r: _expand(r, c4_status=c4_status)) == []
    assert rp.recognition_cases_approved(site.facts()) is False


def test_todays_case_a_records_read_as_before(site):
    """Lead decision (3)-b, regression: today's ["A"] record and a pass C4 without the field assemble unchanged."""
    assert site.change_record(lambda r: None) == []
    assert "approved_cases" not in site.full_record()["items"]["port_review"]["binds"]  # the pass C4 has no field
    assert site.change_record(lambda r: r["items"]["port_review"].update(
        status="approved_limited", decision_id="D-9",
        binds={"approved_max_speed_mps": 0.15, "approved_cases": ["A"]})) == []
    assert rp.recognition_cases_approved(site.facts()) is False


@pytest.mark.parametrize("v,bad", [
    (["A"], False), (["A", "B", "C", "C_reverse"], False), (["C_reverse", "A"], False),
    ([], True), (None, True), ("A", True), (["a"], True), (["A", "D"], True), (["B"], True), (["A", "A"], True),
    ([["A"]], True), ({"A": 1}, True),
])
def test_the_cases_reading(v, bad):
    assert rp.cases_bad(v) is bad


def _hold(r, rows=None, **kw):
    if rows is not None:
        r["items"]["lift"]["hold"] = rows
    r["items"]["lift"].update(kw)


@pytest.mark.parametrize("change,reason", [
    (lambda r: _hold(r, rows=[{"raised_cm": 8.0, "sag_cm_after_60s": 0.1, "worst": True, "worst_reason": "x"}]),
     "precondition:C11:lift:hold_no_target_height"),
    (lambda r: _hold(r, rows=[{"raised_cm": 20.0, "sag_cm_after_60s": 0.1}]),
     "precondition:C11:lift:hold_no_worst_height"),
    (lambda r: _hold(r, rows=[{"raised_cm": 8.0, "sag_cm_after_60s": 0.1, "worst": True, "worst_reason": " "},
                              {"raised_cm": 20.0, "sag_cm_after_60s": 0.1}]),
     "precondition:C11:lift:hold_no_worst_height"),
    (lambda r: _hold(r, rows=[{"raised_cm": 8.0, "sag_cm_after_60s": 1.5, "worst": True, "worst_reason": "x"},
                              {"raised_cm": 20.0, "sag_cm_after_60s": 0.1}]),
     "precondition:C11:lift:sag_over_limit"),
    (lambda r: _hold(r, sag_limit_decision_id=None), "precondition:C11:lift:sag_limit_decision_id"),
    (lambda r: _hold(r, sag_limit_decision_id=" "), "precondition:C11:lift:sag_limit_decision_id"),  # U3e-2
    (lambda r: _hold(r, rows=[{"raised_cm": 8.0, "sag_cm_after_60s": 0.1, "worst": True, "worst_reason": "x"},
                              {"raised_cm": 60.0, "sag_cm_after_60s": 0.1}]),
     "precondition:C11:lift:hold_no_target_height"),
    (lambda r: _hold(r, rows=[{"raised_cm": 8.0, "sag_cm_after_60s": -0.1, "worst": True, "worst_reason": "x"},
                              {"raised_cm": 20.0, "sag_cm_after_60s": 0.1}]),
     "precondition:C11:lift:hold_values"),
    (lambda r: _hold(r, sag_limit_cm=-1.0), "precondition:C11:lift:hold_values"),
    (lambda r: _hold(r, rows="20"), "precondition:C11:lift:hold_values"),
    (lambda r: r["items"]["lift"]["origin"].update(state_lift_m_at_floor=0.008), "precondition:C11:lift:origin_floor"),
    (lambda r: r["items"]["lift"]["origin"].update(tape_cm_at_target=18.5), "precondition:C11:lift:origin_scale"),
    (lambda r: r["items"]["lift"]["origin"].update(state_lift_m_at_target=0.19, tape_cm_at_target=19.0),
     "precondition:C11:lift:origin_target"),
])
def test_lift_record(site, change, reason):
    assert reason in site.change_record(change)


def test_a_whole_range_self_locking_document_replaces_the_worst_height_row(site):
    def change(r):
        _hold(r, rows=[{"raised_cm": 20.0, "sag_cm_after_60s": 0.1}], self_locking_evidence="docs/evidence.md")

    assert site.change_record(change) == []


def test_an_unmeasured_value_needs_a_lead_exception(site):
    veh = site.root / "config/real/vehicle.yaml"
    d = yaml.safe_load(veh.read_text())
    d["encoder_jump_limit"]["left"]["provenance"]["measured"] = False  # a stop-side value (bundle 2 keeps it)
    veh.write_text(yaml.safe_dump(d, sort_keys=False))
    rec = site.full_record()  # the vehicle hash moved: the record rebuilt on the new stop files
    site.write_record(rec)
    assert "precondition:C12:vehicle:encoder_jump_limit.left:unmeasured" in judged(site.facts())
    rec["config_exceptions"] = [{"file": "vehicle", "key": "encoder_jump_limit.left", "decision_id": "D-3"}]
    site.write_record(rec)
    assert rp.operating_preconditions(site.facts()) == []


@pytest.mark.parametrize("text,why", [
    ("schema: other\nitems: {}\n", "schema"),
    (f"schema: {rp.SCHEMA}\nitems: {{bogus: null}}\n", "items"),
    (f"schema: {rp.SCHEMA}\nitems: {{lift: 3}}\n", "item_shape:lift"),
    (f"schema: {rp.SCHEMA}\nitems: {{}}\nconfig_exceptions: [{{file: vehicle}}]\n", "config_exceptions"),
])
def test_record_shape(site, text, why):
    site.record_path.write_text(text)
    assert f"precondition:record:{why}" in judged(site.facts())


# the items the lead filled by decision alone (docs/validation/2026-11-29-s10-decision-records.md); every other item
# waits for its bring-up step
DECIDED = {"port_review"}
DECIDED_EXCEPTIONS = [{"file": "budget", "key": "overdue_end", "decision_id": "lead-2026-11-29-overdue-end-until-s8"},
                      {"file": "vehicle", "key": "encoder_jump_limit.right",
                       "decision_id": "user-2026-12-02-encoder-limit-right-takes-left"},
                      {"file": "budget", "key": "latency_budget", "decision_id": "lead-2026-12-08-c13-budget"}]


def test_the_shipped_record_is_well_formed_and_unset_but_the_decided():
    rec, why = rp.load_record()
    assert why is None and set(rec["items"]) == set(rp.ITEMS)
    assert all(v is None for k, v in rec["items"].items() if k not in DECIDED)
    pr = rec["items"]["port_review"]
    assert pr["status"] == "approved_limited" and pr["decision_id"] == "lead-2026-11-29-c4-port-review-limited"
    assert pr["binds"] == {"approved_max_speed_mps": 0.15, "approved_cases": ["A"]}
    assert rec["config_exceptions"] == DECIDED_EXCEPTIONS


def _repo_facts(record_path):
    return rp.gather(
        record_path=record_path, lidar_path=REAL / "lidar.yaml", imu_path=REAL / "imu.yaml",
        settings_path=REAL / "autonomy.yaml", s10a_path=REAL / "s10a.yaml",
        layer_path=REAL / "obstacle_layer_real.yaml", budget_path=REAL / "obstacle_layer.yaml",
        vehicle_path=REAL / "vehicle.yaml", watch_path=REAL / "safety_watch.yaml")


def _repo_reasons(record_path) -> list:
    return rp.operating_preconditions(_repo_facts(record_path))


def test_the_lift_section_is_not_judged_item_by_item():
    """Lift multi-turn plan 2.7 / 4: the provisional lift section adds no C12 reason of its own; its gate is
    lift_build_flags (L3 lift_not_operating)."""
    assert not [r for r in _repo_reasons(rp.RECORD_YAML) if ":lift." in r]


def test_the_decisions_remove_exactly_their_reasons(tmp_path):
    """2026-11-29 (lead): the repository's defaults went from 31 reasons to 29 -- exactly C4 port_review unset and C13
    overdue_end unmeasured gone, nothing new (no C4 bind or C9 over_approved reason from the 0.15 m/s cap).
    2026-12-02 (user): the R encoder bound taking L's value is the third decision (32 -> 29). 2026-12-08 (lead): the
    latency budget at 0.10 s by exception is the fourth."""
    rec = yaml.safe_load(rp.RECORD_YAML.read_text())
    before_rec = {**rec, "items": {**rec["items"], "port_review": None}, "config_exceptions": []}
    before_path = tmp_path / "s10_preconditions.yaml"
    before_path.write_text(yaml.safe_dump(before_rec))
    before, after = _repo_reasons(before_path), _repo_reasons(rp.RECORD_YAML)
    assert set(before) - set(after) == {"precondition:C4:port_review:unset",
                                        "precondition:C13:budget:overdue_end:unmeasured",
                                        "precondition:C12:vehicle:encoder_jump_limit.right:unmeasured",
                                        "precondition:C13:budget:latency_budget:unmeasured"}
    assert set(after) <= set(before) and len(before) - len(after) == 4 and len(after) == len(set(after))
    # today's defaults (2026-12-02): 32 -> 29; a later filled item lowers both and updates these two numbers. Refusal
    # bundle 2 (2026-12-07): the mount and the six C12 accuracy keys became warnings, 7 fewer on both sides. The
    # wheel_feedforward field (2026-12-07, kff, unmeasured until the hardware day's floor row) added one. Hardware-day
    # review item 1 (user 2026-12-08): wheel_feedforward and the six record items C5 scan_load / scan_coverage, C9,
    # C10, C12 firmware_build and C14 became warnings, 7 fewer on both sides. wheel_count_sign (lead 2026-12-09): R
    # stayed +1 unmeasured, one more C12 refusal on both sides, until the hand push of 2026-12-21 measured it.
    # The watch thresholds current / wheel (lead 2026-12-12) became warnings, 2 fewer on both sides
    assert not any(":wheel_count_sign." in r for r in after)
    warned = {(w["file"], w["key"]) for w in rp.operating_warnings(_repo_facts(rp.RECORD_YAML))}
    assert ("vehicle", "wheel_feedforward") in warned and not any(":wheel_feedforward:" in r for r in after)
    assert ("vehicle", "fork_spacing") in warned and not any(":fork_spacing:" in r for r in after)
    assert {k for f, k in warned if f == "record"} == set(rp.WARN_ITEMS)
    # lidar.yaml's 13 ms bound (lead 2026-12-22): C5's three refusals became one on both sides, attended_only
    assert (len(before), len(after)) == (15, 11), (len(before), len(after))


@pytest.mark.parametrize("change,reason", [
    (lambda l: l["timing"].update(basis=None), "precondition:C5:lidar:basis"),
    (lambda l: l["timing"].update(applies_to=None), "precondition:C5:lidar:applies_to"),
    (lambda l: l["timing"].update(basis_doc="docs/none.md"), "precondition:C5:lidar:basis_doc"),
    (lambda l: l["timing"].update(decision_id="lead-2026-12-22-attended"), "precondition:C5:lidar:attended_only"),
])
def test_scan_qualification_is_read_from_lidar_yaml(site, change, reason):
    p = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(p.read_text())
    change(d)
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    assert reason in judged(site.facts())


def test_imu_qualification_is_apart_from_the_refusals(site):
    f = site.facts()
    assert rp.imu_qualified(f, opened_profile_fits=True) is False  # imu.yaml unmeasured today
    f2 = copy.deepcopy(f)
    f2.imu["timing"] = {"measured": True, "delay_bound_s": 0.02}
    assert rp.imu_qualified(f2, opened_profile_fits=True) is True
    assert rp.imu_qualified(f2, opened_profile_fits=None) is False
    f2.provenance["watch"] = [(k, {**v, "measured": False}) if k == "imu" else (k, v) for k, v in f2.provenance["watch"]]
    assert rp.imu_qualified(f2, opened_profile_fits=True) is False  # the level reference unmeasured
    assert not any(r.startswith("precondition:C7") for r in judged(f))


def test_evidence_through_a_link_out_of_the_repository_is_refused(site, tmp_path_factory):
    outside = tmp_path_factory.mktemp("outside") / "secret.md"
    outside.write_text("x")
    (site.root / "docs" / "link.md").symlink_to(outside)
    out = site.change_record(lambda r: r["items"]["s5_safety"].update(evidence="docs/link.md"))
    assert "precondition:C2:s5_safety:evidence" in out


def test_a_missing_or_null_provenance_is_not_a_pass(site):
    watch = site.root / "config/real/safety_watch.yaml"
    d = yaml.safe_load(watch.read_text())
    d["current"]["provenance"] = None
    del d["wheel"]["provenance"]
    watch.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())
    out = judged(site.facts())
    assert "precondition:C13:watch:current:unmeasured" in out
    assert "precondition:C13:watch:wheel:provenance_missing" in out


def test_the_imu_watch_provenance_is_c7_not_an_assembly_refusal(site):
    watch = site.root / "config/real/safety_watch.yaml"
    d = yaml.safe_load(watch.read_text())
    d["imu"]["provenance"]["measured"] = False
    watch.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())
    assert rp.operating_preconditions(site.facts()) == []


def test_an_invalid_lidar_file_is_refused_by_its_own_loader(site):
    p = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(p.read_text())
    d["timing"]["first_beam_err_s"] = float("nan")
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    out = judged(site.facts())
    assert any(r.startswith("precondition:C5:lidar:invalid:") for r in out)
    assert "precondition:C5:lidar:first_beam_err_s" in out


@pytest.mark.parametrize("product,abbrev", [
    ("forklift-mcu normal open 1a9afd50ebd4", "1a9afd50ebd4"),
    ("forklift-mcu normal open v1.2-3-gabcdef012345 waiver=0123abcd", "abcdef012345"),
    ("forklift-mcu normal open 1a9afd50ebd4-dirty", None),
    ("forklift-mcu normal open diag-commission-long-1", None),  # an exactly tagged build: refused (safe side)
    ("forklift-mcu normal open release-gabcdef012345", None),  # a tag that looks like an abbreviation
    ("forklift-mcu normal open release-gabcdef012345-0-g1a9afd50ebd4", "1a9afd50ebd4"),
    ("forklift-mcu normal open abcdef0", None),  # shorter than the firmware's 12
    ("forklift-mcu normal open unknown", None),
    ("something else", None),
    (None, None),
])
def test_the_image_commit_is_the_whole_describe_abbreviation(product, abbrev):
    assert rp.image_commit(product) == abbrev


def test_a_changed_pallet_depth_moves_the_corridor_end_and_voids_coverage(site):
    s10 = site.root / "config/real/s10a.yaml"
    rec = site.full_record()
    d = yaml.safe_load(s10.read_text())
    d["pallet"]["depth_m"] = 0.8
    s10.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(rec)
    assert "precondition:C5:scan_coverage:inserted_offset_m" in judged(site.facts())


def test_malformed_settings_and_exceptions_are_structured_refusals(site):
    p = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(p.read_text())
    d["timing"] = "broken"
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    out = judged(site.facts())
    assert "precondition:C5:lidar:basis" in out
    rec = site.full_record()
    rec["config_exceptions"] = [{"file": ["watch"], "key": "current", "decision_id": "D"}]
    site.write_record(rec)
    assert "precondition:record:config_exceptions" in judged(site.facts())


def test_a_corrupt_urdf_is_a_structured_reason(site, monkeypatch):
    import xml.etree.ElementTree as ET

    from forklift_core.live import real_run

    def boom(*a, **k):
        raise ET.ParseError("broken")

    monkeypatch.setattr(real_run, "mission_geometry", boom)
    out = judged(site.facts())
    assert "precondition:C5:scan_coverage:inserted_offset_m" in out  # no corridor end: the coverage cannot pass


def test_an_unreadable_chassis_file_is_a_missing_fact_never_compared_away(site, monkeypatch):
    from pathlib import Path as P

    real = P.read_bytes

    def fake(self):  # the URDF is read once for its hash and its parse (U3e-2): that read fails
        if str(self).endswith("forklift.urdf"):
            raise PermissionError("unreadable")
        return real(self)

    monkeypatch.setattr(P, "read_bytes", fake)
    out = judged(site.facts())
    assert "precondition:facts_missing:chassis_urdf" in out


# --- U3c (plan 2.9): the console's summary and the pallet confirmation's load ---------------------------------------
def test_the_assembly_checks_are_every_precondition_but_the_run_time_ones():
    from_items = {c for c, _ in rp.ITEMS.values()}
    assert set(rp.ASSEMBLY_CHECKS) == from_items | {"C1", "C6"}  # the board and the bundle, judged without a record
    assert "C7" not in rp.ASSEMBLY_CHECKS and "C8" not in rp.ASSEMBLY_CHECKS  # judged at readiness and the submit
    assert len(rp.ASSEMBLY_CHECKS) == 12


def test_the_confirmation_load_is_the_judged_records(site):
    f = site.facts()
    assert rp.operator_load(f) == {"lift_target_m": pytest.approx(float(f.settings["lift_target_m"])),
                                   "test_pallet": f.s10a.pallet_id, "pallet_mass_kg": 4.5}
    site.write_record({"schema": rp.SCHEMA, "items": {}, "config_exceptions": []})
    assert rp.operator_load(site.facts()) is None  # no lift item: nothing to show


def test_the_run_keeps_the_load_of_the_record_it_judged(site, monkeypatch):
    """real_run.real_preconditions keeps operator_load on the prep from the same facts as the judgement."""
    from types import SimpleNamespace

    from forklift_core.live import real_run

    f = site.facts()
    monkeypatch.setattr(rp, "gather", lambda **kw: f)
    prep = SimpleNamespace(paths=SimpleNamespace(preconditions=None, lidar_config=None, imu_config=None,
                                                 settings=None, s10a=None, layer=None, budget=None, vehicle=None,
                                                 lift_timed=None,
                                                 watch=None),
                           geometry=SimpleNamespace(inserted_offset_m=f.inserted_offset_m),
                           vehicle=SimpleNamespace(calibration_id=f.vehicle_calibration_id), hashes={},
                           operator_load=None, lift=None, lift_inputs=None)
    real_run.real_preconditions(prep, None, None)
    assert prep.operator_load == rp.operator_load(f) and prep.operator_load["pallet_mass_kg"] == 4.5



# --- C13 stop model (operating plan 2026-11-26 6.1, U3e-1) ----------------------------------------------------------
LAT, DEC = "permission.stop_model.latency_s", "permission.stop_model.decel_mps2"


def _layer(site, fn):
    path = site.root / "config/real/obstacle_layer_real.yaml"
    d = yaml.safe_load(path.read_text())
    fn(d)
    path.write_text(yaml.safe_dump(d, sort_keys=False))
    rec = site.full_record()  # the layer hash moved: the record rebuilt on the new stop files
    site.write_record(rec)
    return rec


def _prov(d, key):
    return d["permission"]["stop_model"][key]["provenance"]


def test_the_repositorys_stop_model_is_provisional_and_refused():
    d = yaml.safe_load((REAL / "obstacle_layer_real.yaml").read_text())
    assert _prov(d, "latency_s")["measured"] is False and _prov(d, "decel_mps2")["measured"] is False
    f = rp.gather(lidar_path=REAL / "lidar.yaml", imu_path=REAL / "imu.yaml", settings_path=REAL / "autonomy.yaml",
                  s10a_path=REAL / "s10a.yaml", layer_path=REAL / "obstacle_layer_real.yaml",
                  budget_path=REAL / "obstacle_layer.yaml", vehicle_path=REAL / "vehicle.yaml",
                  watch_path=REAL / "safety_watch.yaml")
    out = judged(f)
    assert f"precondition:C13:layer:{LAT}:unmeasured" in out and f"precondition:C13:layer:{DEC}:unmeasured" in out


def test_each_stop_model_value_needs_its_own_measurement_or_exception(site):
    """Codex U3e-1 implementation round 1 P2-5: the latency measured or excepted leaves the deceleration's own state."""
    rec = _layer(site, lambda d: (_prov(d, "latency_s").update(measured=False),
                                  _prov(d, "decel_mps2").update(measured=False)))
    out = judged(site.facts())
    assert f"precondition:C13:layer:{LAT}:unmeasured" in out and f"precondition:C13:layer:{DEC}:unmeasured" in out
    rec["config_exceptions"] = [{"file": "layer", "key": LAT, "decision_id": "D-9"}]
    site.write_record(rec)
    out = judged(site.facts())
    assert f"precondition:C13:layer:{LAT}:unmeasured" not in out and f"precondition:C13:layer:{DEC}:unmeasured" in out
    rec["config_exceptions"].append({"file": "layer", "key": DEC, "decision_id": "D-10"})
    site.write_record(rec)
    assert rp.operating_preconditions(site.facts()) == []


@pytest.mark.parametrize("decision", ["", "   ", None, 7])
def test_a_blank_decision_is_no_exception(site, decision):
    rec = _layer(site, lambda d: _prov(d, "decel_mps2").update(measured=False))
    rec["config_exceptions"] = [{"file": "layer", "key": DEC, "decision_id": decision}]
    site.write_record(rec)
    assert f"precondition:C13:layer:{DEC}:unmeasured" in judged(site.facts())


def test_a_missing_stop_model_provenance_is_not_a_pass(site):
    _layer(site, lambda d: d["permission"]["stop_model"].pop("decel_mps2"))
    assert f"precondition:C13:layer:{DEC}:provenance_missing" in judged(site.facts())


@pytest.mark.parametrize("key, value", [("latency_s", -0.01), ("latency_s", float("nan")), ("latency_s", True),
                                        ("latency_s", None), ("decel_mps2", 0.0), ("decel_mps2", -1.0),
                                        ("decel_mps2", float("inf")), ("decel_mps2", "0.5"),
                                        ("latency_s", 10**400)])  # no float holds it (impl round 2 P3)
@pytest.mark.parametrize("exception", [False, True])
def test_the_stop_models_values_are_checked_whatever_their_provenance(site, key, value, exception):
    """Codex U3e-1 round 3 P1: measured or excepted, a negative latency or a zero deceleration is refused."""
    def change(d):
        d["permission"][key] = value
        for k in ("latency_s", "decel_mps2"):
            _prov(d, k)["measured"] = not exception

    rec = _layer(site, change)
    if exception:
        rec["config_exceptions"] = [{"file": "layer", "key": k, "decision_id": "D-9"} for k in (LAT, DEC)]
        site.write_record(rec)
    out = judged(site.facts())
    assert f"precondition:C13:layer:{key}:invalid" in out
    assert not any(":unmeasured" in r for r in out)


def test_a_zero_latency_is_a_valid_value(site):
    _layer(site, lambda d: d["permission"].update(latency_s=0.0))
    assert rp.operating_preconditions(site.facts()) == []


def test_the_stop_model_approval_is_bound_to_the_lidar_file(site):
    """Codex U3e-1 round 3 P2-1: the run adds lidar.yaml's scan period to the stop latency."""
    lid = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(lid.read_text())
    d["timing"]["scan_period_s"] = float(d["timing"]["scan_period_s"]) * 1.5
    lid.write_text(yaml.safe_dump(d, sort_keys=False))
    assert "precondition:C13:stop_model:lidar_sha256" in judged(site.facts())


@pytest.mark.parametrize("seconds,ok", [(1.0, True), (1, True), (float("nan"), False), (0.0, False), (-1.0, False),
                                        (True, False), ("1.0", False), (None, False), (float("inf"), False)])
def test_the_budget_takes_a_finite_positive_number_as_written(seconds, ok):
    """Codex U3e-2 rounds 1-2: one rule for the judgement and the operating preparation (a bool is not a number)."""
    budget = {"latency_budget": {"seconds": 0.1}, "overdue_end": {"seconds": seconds}}
    assert (rp.budget_reasons(budget) == []) is ok
    if not ok:
        assert rp.budget_reasons(budget) == ["precondition:C13:budget:overdue_end:invalid"]


def test_the_judgement_refuses_a_nan_overdue_end(site):
    site.facts_over = None
    f = site.facts()
    f.budget = {"latency_budget": {"seconds": 0.1}, "overdue_end": {"seconds": float("nan")}}
    assert rp.operating_preconditions(f) == ["precondition:C13:budget:overdue_end:invalid"]


def test_the_judgement_builds_s10a_vehicle_and_lidar_from_the_bytes_it_hashed(site, monkeypatch):
    """U3e-2 (Codex round 3 P2-1/P2-2): no loader re-reads a path after its hash -- C9's speed and C12's calibration
    come from the bytes hashed."""
    from forklift_core.live import real_autonomy as ra_
    from forklift_core.plant import real_vehicle as rv_
    from forklift_core.sensors import lidar_cfg as lc_

    def reread(*a, **k):
        raise AssertionError("a path re-read after its hash")

    monkeypatch.setattr(ra_, "load_s10a", reread)
    monkeypatch.setattr(rv_, "load_real_vehicle", reread)
    monkeypatch.setattr(lc_, "load_lidar_config", reread)
    monkeypatch.setattr(rv_, "chassis_model_path", reread)  # round 4 P2-1: the chassis path from the bytes too
    assert rp.operating_preconditions(site.facts()) == []


def test_the_judgement_reads_the_vehicle_and_its_chassis_files_once_each(site, monkeypatch):
    """U3e-2 (Codex round 5): vehicle.yaml, the chassis parameters and the URDF are each read once -- hashed and
    parsed from that read."""
    from pathlib import Path as P

    counts: dict = {}
    real_bytes, real_text = P.read_bytes, P.read_text

    def note(self):
        name = P(self).name
        if name in ("vehicle.yaml", "parameters.yaml", "forklift.urdf"):
            counts[name] = counts.get(name, 0) + 1

    def read_bytes(self):
        note(self)
        return real_bytes(self)

    def read_text(self, *a, **k):
        note(self)
        return real_text(self, *a, **k)

    monkeypatch.setattr(P, "read_bytes", read_bytes)
    monkeypatch.setattr(P, "read_text", read_text)
    site.facts({**BOARD, "vehicle_calibration": 0})  # one judgement (the site's default board reads the facts first)
    assert counts == {"vehicle.yaml": 1, "parameters.yaml": 1, "forklift.urdf": 1}, counts


# --- refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 1.4): nominal values with warnings ---
ACCURACY_KEYS = ("wheel_counts.left", "wheel_counts.right", "wheel_radius", "steering_map", "wheel_rate_limit",
                 "steering_control")


def _vehicle_unmeasured(site, keys):
    veh = site.root / "config/real/vehicle.yaml"
    d = yaml.safe_load(veh.read_text())
    for key in keys:
        node = d
        for part in key.split("."):
            node = node[part]
        node["provenance"]["measured"] = False
    veh.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())  # the vehicle hash moved: the record rebuilt on the new stop files


def test_the_c12_accuracy_keys_unmeasured_are_warnings_not_refusals(site):
    _vehicle_unmeasured(site, ACCURACY_KEYS)
    f = site.facts()
    assert rp.operating_preconditions(f) == []
    warns = rp.operating_warnings(f)
    assert [(w["precondition"], w["file"], w["key"]) for w in warns] == [("C12", "vehicle", k) for k in ACCURACY_KEYS]
    assert all(w["line"] == f"precondition:C12:vehicle:{w['key']}:unmeasured" for w in warns)


def test_a_lead_exception_leaves_no_warning_either(site):
    _vehicle_unmeasured(site, ["wheel_radius"])
    rec = site.full_record()
    rec["config_exceptions"] = [{"file": "vehicle", "key": "wheel_radius", "decision_id": "D-3"}]
    site.write_record(rec)
    f = site.facts()
    assert rp.operating_preconditions(f) == [] and rp.operating_warnings(f) == []


def test_a_stop_side_vehicle_key_unmeasured_stays_refused(site):
    _vehicle_unmeasured(site, ["encoder_jump_limit.right"])
    f = site.facts()
    assert rp.operating_preconditions(f) == ["precondition:C12:vehicle:encoder_jump_limit.right:unmeasured"]
    assert rp.operating_warnings(f) == []


def test_a_missing_or_null_accuracy_provenance_stays_refused(site):
    """Plan 1.4 (Codex plan round 1 P2-6): only a schema-valid ``measured: false`` is warned."""
    veh = site.root / "config/real/vehicle.yaml"
    d = yaml.safe_load(veh.read_text())
    d["wheel_radius"]["provenance"] = None
    veh.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())
    f = site.facts()
    assert "precondition:C12:vehicle:wheel_radius:unmeasured" in judged(f)
    # the vehicle hash moved under the record: its record items are warned (review item 1), no vehicle key is; the
    # board's calibration no longer matches the edited file -- warned since plan 2026-12-11-fw-minimal-stops row 24
    assert [w for w in rp.operating_warnings(f) if w["file"] != "record"] == [
        {"precondition": "C1", "file": "board", "key": "vehicle_calibration",
         "line": "precondition:C1:board:vehicle_calibration"}]


def test_the_mount_unmeasured_is_a_warning(site):
    p = site.root / "config/real/lidar.yaml"
    d = yaml.safe_load(p.read_text())
    d["mount"]["measured"] = False
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())  # lidar.yaml's hash is bound by the scan items
    f = site.facts()
    assert rp.operating_preconditions(f) == []
    assert rp.operating_warnings(f) == [{"precondition": "C5", "file": "lidar", "key": "mount",
                                         "line": "precondition:C5:lidar:mount_unmeasured"}]


def test_everything_measured_warns_nothing(site):
    assert rp.operating_warnings(site.facts()) == []


def test_the_start_screen_lines_are_read_before_the_board(site):
    """Refusal bundle 2 (plan 2.2 path 2, Codex impl r1 P2-3): the nominal-value lines come from the run's files with
    no board fact, so the CLI prints them before the device is opened; an unreadable file gives none."""
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    _vehicle_unmeasured(site, ["wheel_radius", "wheel_counts.left"])
    pa = site.paths()
    paths = SimpleNamespace(preconditions=pa["record_path"], lidar_config=pa["lidar_path"], imu_config=pa["imu_path"],
                            settings=pa["settings_path"], s10a=pa["s10a_path"], layer=pa["layer_path"],
                            budget=pa["budget_path"], vehicle=pa["vehicle_path"], watch=pa["watch_path"])
    # the record items' warnings are the assembly's, read with the board (review item 1, Codex r1 P3-1)
    assert rr.precondition_warning_lines(SimpleNamespace(paths=paths)) == [
        "precondition_warning:C12:vehicle:wheel_counts.left", "precondition_warning:C12:vehicle:wheel_radius"]
    paths.vehicle = site.root / "missing.yaml"
    assert rr.precondition_warning_lines(SimpleNamespace(paths=paths)) == []
    assert rr.precondition_warning_lines(SimpleNamespace(paths=None)) == []


def test_the_record_items_are_warned_not_refused(site):
    """Hardware-day review item 1 (user decision 2026-12-08): with every warned record item unset the run is not
    refused; each is one warning carrying its reasons. The stop-side items stay refusals."""
    rec = site.full_record()
    for name in rp.WARN_ITEMS:
        rec["items"][name] = None
    site.write_record(rec)
    f = site.facts()
    assert rp.operating_preconditions(f) == []
    warns = rp.operating_warnings(f)
    assert [w["key"] for w in warns] == list(rp.WARN_ITEMS)
    assert all(w["file"] == "record" and w["reasons"] == [w["line"]] and w["line"].endswith(":unset")
               for w in warns)
    assert {w["precondition"] for w in warns} == {"C5", "C9", "C10", "C12", "C14"}
    for name in ("s5_safety", "iwdg_evidence", "fault_detection", "port_review", "lift", "stop_model"):
        rec = site.full_record()
        rec["items"][name] = None
        site.write_record(rec)
        assert f"precondition:{rp.ITEMS[name][0]}:{name}:unset" in rp.operating_preconditions(site.facts()), name


def test_c9s_limit_checks_are_warned_under_s10_speed(site):
    rec = site.full_record()
    rec["items"]["s10_speed"]["binds"]["tested_speed_mps"] = 0.01
    site.write_record(rec)
    f = site.facts()
    assert not [r for r in rp.operating_preconditions(f) if r.startswith("precondition:C9:")]
    (w,) = [w for w in rp.operating_warnings(f) if w["key"] == "s10_speed"]
    assert "precondition:C9:s10_speed:over_tested" in w["reasons"]


@pytest.mark.parametrize("fw", ["unset", "bound"])
def test_the_board_lift_rate_stays_a_refusal_with_or_without_the_build_record(site, fw):
    """C11's board limit is a refusal whether or not the (warned) firmware_build record names it: without the record
    the board's own lift_rate_max (board_config.c) is the limit."""
    rec = site.full_record()
    if fw == "unset":
        rec["items"]["firmware_build"] = None
    site.write_record(rec)
    f = site.facts()
    f.settings["lift_rate_mps"] = rp.BOARD_LIFT_RATE_MAX_MPS * 3  # under the fixture record's 0.10, over the board's
    assert "precondition:C11:lift_rate_over_board" in rp.operating_preconditions(f)
    f.settings["lift_rate_mps"] = rp.BOARD_LIFT_RATE_MAX_MPS
    assert "precondition:C11:lift_rate_over_board" not in rp.operating_preconditions(f)


def test_the_board_lift_rate_constant_is_the_boards():
    """BOARD_LIFT_RATE_MAX_MPS is board_config.c's ``c.lift_rate_max``, and the real autonomy ramp is within it
    (hardware-day review item 3, lead 2026-12-08)."""
    import re

    board = (rp.REPO / "firmware/boards/weact_h743/src/board_config.c").read_text()
    limit = float(re.search(r"c\.lift_rate_max\s*=\s*([0-9.]+)f?;", board).group(1))
    assert rp.BOARD_LIFT_RATE_MAX_MPS == pytest.approx(limit)
    rate = float(yaml.safe_load((REAL / "autonomy.yaml").read_text())["lift_rate_mps"])
    assert 0.0 < rate <= limit + 1e-9, (rate, limit)


def test_the_c4_speed_cap_stays_a_refusal(site):
    """C9's over_approved warns (review item 1); a speed over C4's limited approval is still refused."""
    rec = site.full_record()
    rec["items"]["port_review"] = {**rec["items"]["port_review"], "status": "approved_limited",
                                   "decision_id": "lead-x", "binds": {"approved_max_speed_mps": 0.01,
                                                                       "approved_cases": ["A"]}}
    site.write_record(rec)
    f = site.facts()
    assert "precondition:C4:port_review:over_approved" in rp.operating_preconditions(f)
    (w,) = [w for w in rp.operating_warnings(f) if w["key"] == "s10_speed"]
    assert "precondition:C9:s10_speed:over_approved" in w["reasons"]


@pytest.mark.parametrize("value,why", [([], "item_shape"), ({"binds": []}, "binds_shape")])
def test_a_misshapen_warned_item_warns_and_the_rest_is_judged(site, value, why):
    """Codex item-1 r1 P2-2: a warned item's wrong shape is that item's warning; the record and its refusals stand."""
    rec = site.full_record()
    rec["items"]["s10_speed"] = value
    rec["items"]["fault_detection"] = None
    site.write_record(rec)
    f = site.facts()
    assert rp.operating_preconditions(f) == ["precondition:C3:fault_detection:unset"]
    (w,) = [w for w in rp.operating_warnings(f) if w["key"] == "s10_speed"]
    assert w["reasons"] == [f"precondition:C9:s10_speed:{why}"]


def test_a_misshapen_refused_item_still_refuses_the_record(site):
    rec = site.full_record()
    rec["items"]["fault_detection"] = []
    site.write_record(rec)
    assert rp.operating_preconditions(site.facts()) == ["precondition:record:item_shape:fault_detection"]


def test_the_files_own_shape_key_is_ignored(site):
    """Codex item-1 r2 P2: a top-level key named like the loader's own never reaches the warnings."""
    rec = site.full_record()
    rec[rp.SHAPE_WARNINGS] = True
    site.write_record(rec)
    f = site.facts()
    assert rp.operating_preconditions(f) == [] and rp.operating_warnings(f) == []



def _unmeasure_lift_item(site, key):
    path = site.root / "config/real/vehicle.yaml"
    d = yaml.safe_load(path.read_text())
    d["lift"][key]["provenance"]["measured"] = False
    path.write_text(yaml.safe_dump(d, sort_keys=False))


def test_a_multiturn_lift_binds_c11_to_the_vehicle_calibration(site):
    # lift L2a-1 (plan 2.8): the multi-turn lift's position comes from the measured ratio, so C11's lift
    # measurement holds for the calibration it was taken with (the site's vehicle.yaml is measured: multi-turn)
    f = site.facts()
    assert f.lift_multiturn is True and f.vehicle_calibration_id
    assert "precondition:C11:lift:binds_missing:vehicle_calibration_id" in site.change_record(
        lambda r: r["items"]["lift"]["binds"].pop("vehicle_calibration_id"))
    assert "precondition:C11:lift:vehicle_calibration_id" in site.change_record(
        lambda r: r["items"]["lift"]["binds"].update(vehicle_calibration_id="0" * 12))


@pytest.mark.parametrize("key", ["turns_per_m", "count_sign", "duty_sign", "travel_m"])
def test_a_single_turn_lift_needs_no_calibration_bind(site, key):
    # any of the four unmeasured: the board keeps bc0f97f8's single-turn lift, and C11 reads as before L2a
    _unmeasure_lift_item(site, key)
    assert site.facts().lift_multiturn is False
    site.change_record(lambda r: r["items"]["lift"]["binds"].pop("vehicle_calibration_id"))
    single = PRODUCT.replace(" lift=mt", "")  # a single-turn image (no lift=mt build tag)
    site.change_record(lambda r: [i["binds"].update(product=single) for i in r["items"].values()
                                  if i["binds"].get("product") == PRODUCT])
    assert rp.operating_preconditions(site.facts({**BOARD, "usb_product": single})) == []


def test_an_unreadable_vehicle_asks_for_the_calibration_bind(site, monkeypatch):
    from forklift_core.plant import real_vehicle

    site.change_record(lambda r: r["items"]["lift"]["binds"].pop("vehicle_calibration_id"))

    def broken(*_a, **_k):
        raise ValueError("unreadable")

    monkeypatch.setattr(real_vehicle, "real_vehicle_from_mapping", broken)
    f = site.facts()
    assert f.lift_multiturn is None and f.vehicle_calibration_id is None
    assert "precondition:C11:lift:binds_missing:vehicle_calibration_id" in judged(f)


def _calibration_warned(f) -> bool:
    return any(w["line"] == "precondition:C1:board:vehicle_calibration" for w in rp.operating_warnings(f))


def test_a_multiturn_lift_on_another_calibration_starts_with_a_warning(site):
    # Codex L2a impl r1 P1-3 made it a refusal (the board converts the lift's counts itself); plan
    # 2026-12-11-fw-minimal-stops row 24 makes it a warning the run starts with -- a known mismatch and an unknown id
    f = site.facts()
    assert f.lift_multiturn is True and not _calibration_warned(f)
    want = rp._short_calibration(f.vehicle_calibration_id)
    for other in (want ^ 1, None):
        g = site.facts({**BOARD, "vehicle_calibration": other})
        assert "precondition:C1:board:vehicle_calibration" not in rp.operating_preconditions(g)
        assert _calibration_warned(g)
    # a single-turn lift (today) does not compare it
    _unmeasure_lift_item(site, "count_sign")
    g = site.facts({**BOARD, "vehicle_calibration": 0})
    assert "precondition:C1:board:vehicle_calibration" not in judged(g) and not _calibration_warned(g)


def test_c1_matches_the_boards_lift_mode_both_ways(site):
    # Codex L2a impl r2 P1 / r3 P1: a single-turn image built from the measured yaml reports the same calibration id,
    # and a multi-turn board's origin may not be there yet -- the product string's build tag says the mode
    single = PRODUCT.replace(" lift=mt", "")
    f = site.facts()
    assert f.lift_multiturn is True and "precondition:C1:board:lift_single_turn_board" not in judged(f)
    out = rp.operating_preconditions(site.facts({**BOARD, "usb_product": single}))
    assert "precondition:C1:board:lift_single_turn_board" in out
    _unmeasure_lift_item(site, "count_sign")
    out = judged(site.facts({**BOARD, "usb_product": single}))
    assert "precondition:C1:board:lift_multiturn_board" not in out
    out = judged(site.facts())
    assert "precondition:C1:board:lift_multiturn_board" in out


def _watch_unmeasured(site, keys):
    watch = site.root / "config/real/safety_watch.yaml"
    d = yaml.safe_load(watch.read_text())
    for k in keys:
        d[k]["provenance"]["measured"] = False
    watch.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())  # the watch hash moved: the record rebuilt on the new stop files


def test_the_watch_thresholds_unmeasured_are_warnings_not_refusals(site):
    """Lead 2026-12-12 (truck-day rehearsal): watch current / wheel have no measuring line; the run goes on on the
    written thresholds with a C13 warning (the watch itself stays on), as the user's 2026-12-05 rule says."""
    _watch_unmeasured(site, ["current", "wheel"])
    f = site.facts()
    assert rp.operating_preconditions(f) == []
    assert rp.operating_warnings(f) == [
        {"precondition": "C13", "file": "watch", "key": k, "line": f"precondition:C13:watch:{k}:unmeasured"}
        for k in ("current", "wheel")]


def test_a_lead_exception_on_a_watch_threshold_leaves_no_warning(site):
    _watch_unmeasured(site, ["current"])
    rec = site.full_record()
    rec["config_exceptions"] = [{"file": "watch", "key": "current", "decision_id": "D-4"}]
    site.write_record(rec)
    f = site.facts()
    assert rp.operating_preconditions(f) == [] and rp.operating_warnings(f) == []


def test_the_other_c13_values_unmeasured_stay_refused(site):
    budget = site.root / "config/real/obstacle_layer.yaml"
    d = yaml.safe_load(budget.read_text())
    key, sec = next((k, v) for k, v in d.items() if isinstance(v, dict) and isinstance(v.get("provenance"), dict))
    sec["provenance"]["measured"] = False
    budget.write_text(yaml.safe_dump(d, sort_keys=False))
    site.write_record(site.full_record())
    f = site.facts()
    assert any(r.startswith("precondition:C13:budget:") and r.endswith(":unmeasured")
               for r in rp.operating_preconditions(f))
    assert not [w for w in rp.operating_warnings(f) if w["file"] == "budget"]


def _lift_pallet(site, pallet):
    rec = site.full_record()
    rec["items"]["lift"]["binds"]["test_pallet"] = pallet
    site.write_record(rec)
    return site.facts()


def test_a_lift_test_on_another_pallet_is_a_warning_naming_both(site):
    """User decision 2026-12-12 (via the lead): the lift test is not repeated per pallet -- a C11 record taken on
    another pallet runs with a C11 warning naming the tested pallet and this run's."""
    f = _lift_pallet(site, "P-OTHER")
    assert f.s10a.pallet_id != "P-OTHER"
    assert rp.operating_preconditions(f) == []
    (w,) = [w for w in rp.operating_warnings(f) if w["precondition"] == "C11"]
    assert w == {"precondition": "C11", "file": "record", "key": "lift", "line": "precondition:C11:lift:test_pallet",
                 "reasons": ["precondition:C11:lift:test_pallet"], "tested_pallet": "P-OTHER",
                 "pallet": f.s10a.pallet_id}


def test_the_same_pallet_warns_nothing_for_c11(site):
    assert not [w for w in rp.operating_warnings(site.facts()) if w["precondition"] == "C11"]


@pytest.mark.parametrize("pallet", [None, "", "  "])
def test_a_lift_record_naming_no_pallet_stays_refused(site, pallet):
    assert "precondition:C11:lift:test_pallet" in rp.operating_preconditions(_lift_pallet(site, pallet))


def test_no_lift_record_stays_refused(site):
    out = site.change_record(lambda r: r["items"].update(lift=None))
    assert "precondition:C11:lift:unset" in out


def test_a_refused_lift_record_on_another_pallet_is_not_also_warned(site):
    """Codex C11 r1 P2: the pallet warning only rides a C11 record that passes otherwise."""
    rec = site.full_record()
    rec["items"]["lift"]["binds"].update(test_pallet="P-OTHER", board_serial="WRONG")
    site.write_record(rec)
    f = site.facts()
    assert "precondition:C11:lift:board_serial" in rp.operating_preconditions(f)
    assert not [w for w in rp.operating_warnings(f) if w["precondition"] == "C11"]


def test_the_truck_days_unmeasured_play_compensation_runs_warned(site):
    """Lead 2026-12-17: a day the play could not be measured runs on 0.045 rad, named (the order sheet's fallback)."""
    import argparse
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import play_compensation_entry as pce

    p = site.root / "config/real/vehicle.yaml"
    entry = pce.unmeasured_entry(argparse.Namespace(unmeasured=0.045, mechanism_end=0.529, record="sheet", lead="lead",
                                                    source="seen", vehicle=REAL / "vehicle.yaml"))
    d = yaml.safe_load(p.read_text())
    d["steering_control"]["play_compensation"] = entry
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    f = site.facts()
    key = "steering_control.play_compensation"
    assert not [r for r in judged(f) if key in r]
    assert [w["precondition"] for w in rp.operating_warnings(f) if w["key"] == key] == ["C12"]


def test_a_lift_by_drive_time_needs_no_reading_against_the_tape_and_says_so(site):
    """docs/plans/2026-12-17-lift-by-drive-time.md 4: the sag and the load stay, the origin and the scale go."""
    rec = site.full_record()
    rec["items"]["lift"]["origin"] = {}
    site.write_record(rec)
    board = {**BOARD, "usb_product": PRODUCT + " ol=1", "lift_reads": False}
    import dataclasses

    assert site.facts(board).lift_by_time is True  # the repository's table is the truck's own since 2026-12-21
    f = dataclasses.replace(site.facts(board), lift_by_time=False)
    assert "precondition:C11:lift:origin_values" in rp.operating_preconditions(f)

    from forklift_core.live.teleop_lift import lift_by_time

    g = dataclasses.replace(f, lift_by_time=True)
    assert not [r for r in rp.operating_preconditions(g) if r.startswith("precondition:C11")]
    assert [w["line"] for w in rp.lift_timed_warning(g)] == ["precondition:C11:lift:by_drive_time"]
    assert rp.lift_timed_warning(f) == []
    table = object()
    assert lift_by_time(board, table)
    for other in ({**board, "lift_reads": True}, {**board, "lift_reads": None}, {**board, "usb_product": PRODUCT}):
        assert not lift_by_time(other, table)
    assert not lift_by_time(board, None)


def test_the_speed_table_a_run_moves_by_is_the_one_judged(site, tmp_path):
    """Codex PR 3 round 1 P2: its hash is compared as the other files' are, whether the lift goes by it from the start or only once its encoder is lost (round 2)."""
    import hashlib

    timed = tmp_path / "lift_timed.yaml"
    timed.write_text("schema: lift_timed/1\nmeasured: true\nup_duty: 0.15\ndown_duty: 0.06\nreverse: false\n"
                     "empty: {up_mps: 0.04, down_mps: 0.05}\nloaded: null\nstart_delay_s: 0.1\ntop_m: 0.28\n"
                     "battery_v: null\nsink_m_per_min: null\n")
    site.write_record(site.full_record())
    board = {**BOARD, "usb_product": PRODUCT + " ol=1", "lift_reads": False}
    f = rp.gather(board=board, lift_timed_path=timed, **site.paths())
    assert f.lift_by_time and f.file_hashes["lift_timed"] == hashlib.sha256(timed.read_bytes()).hexdigest()
    g = rp.gather(board={**board, "lift_reads": True}, lift_timed_path=timed, **site.paths())
    assert not g.lift_by_time and g.file_hashes["lift_timed"] == f.file_hashes["lift_timed"]  # for an encoder lost later
    timed.write_text("schema: [")
    broken = rp.gather(board={**board, "lift_reads": True}, lift_timed_path=timed, **site.paths())
    timed.unlink()
    gone = rp.gather(board={**board, "lift_reads": True}, lift_timed_path=timed, **site.paths())
    assert broken.file_hashes["lift_timed"] not in (None, f.file_hashes["lift_timed"])  # round 3: told as a change too
    assert gone.file_hashes["lift_timed"] is None and "lift_timed" in gone.file_hashes


def test_the_run_time_margin_holds_the_presses_of_a_slow_lift():
    from forklift_core.plant.lift_timed import LiftTimedTable

    slow = LiftTimedTable(up_mps=0.02, down_mps=0.006, top_m=0.28, start_delay_s=0.1)
    assert slow.drive_s(0.2, loaded=True) > 0.2 / 0.02 + 1.4 * 0.2 / 0.006
    assert 10.0 < slow.drive_s(0.2, loaded=True, lower=False) < 15.0  # S10 ends with the pallet up (round 2)
