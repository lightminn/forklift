"""The firmware vehicle header is generated from config/real/vehicle.yaml (plan P0-6)."""

import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from forklift_core.plant.real_vehicle import (
    load_real_vehicle,
    real_vehicle_from_mapping,
)

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import real_vehicle_header as gen  # noqa: E402
from test_real_vehicle import CHASSIS, PROV, mapping  # noqa: E402

VEHICLE_YAML = REPO / "config" / "real" / "vehicle.yaml"


def define(text, name):
    m = re.search(rf"^#define {name} (.+)$", text, re.M)
    assert m, name
    return m.group(1)


def test_header_carries_the_rounded_counts_limits_and_calibration_id():
    cfg = load_real_vehicle(VEHICLE_YAML)
    text = gen.render_header(cfg)
    assert define(text, "FW_WHEEL_COUNTS_PER_REV_L") == "409600u"
    assert define(text, "FW_WHEEL_COUNTS_PER_REV_R") == "409600u"
    assert define(text, "FW_MAX_WHEEL_RAD_S") == "8.0f"
    assert define(text, "FW_ENC_JUMP_RAD_S") == "17.01f"  # the 2026-12-02 bench bound at gear ratio 100, apart from the speed limit
    assert define(text, "FW_ENC_GAP_MAX_US") == "14000u"
    assert float(define(text, "FW_STEER_MAX_RAD").rstrip("f")) == pytest.approx(cfg.steering.angle_range[1], abs=1e-9)
    assert float(define(text, "FW_STEER_MIN_RAD").rstrip("f")) == pytest.approx(cfg.steering.angle_range[0], abs=1e-9)
    assert define(text, "FW_VEHICLE_CALIBRATION_ID") == f'"{cfg.calibration_id}"'
    # the firmware's steering command clip [MIN + MARGIN, MAX - MARGIN] is the host's: one source, the same ends
    # (a firmware margin above the host's would leave the host waiting on a target the board never reaches)
    margin = float(define(text, "FW_STEER_COMMAND_MARGIN_RAD").rstrip("f"))
    assert margin == pytest.approx(cfg.steering_control["command_margin_rad"], abs=1e-12) and margin > 0
    lo, hi = cfg.steering.angle_range
    assert cfg.command_curvature_range == (cfg.steering.curvature(lo + margin), cfg.steering.curvature(hi - margin))
    assert define(text, "FW_VEHICLE_CALIBRATION_ID_U32") == f"0x{cfg.calibration_id[:8]}u"
    assert "user_confirmed_2026-12-21" in text and "measured: false" in text
    assert gen.render_header(cfg) == text  # deterministic


def test_header_carries_the_lift_section_and_its_flags():
    """Lift multi-turn plan 2.7: the provisional section, nothing measured, so neither flag is set."""
    text = gen.render_header(load_real_vehicle(VEHICLE_YAML))
    assert define(text, "FW_LIFT_COUNTS_PER_M") == "16384.0f"
    assert define(text, "FW_LIFT_COUNT_SIGN") == "1"
    assert define(text, "FW_LIFT_DUTY_SIGN") == "1"
    assert define(text, "FW_LIFT_MIN_M") == "-0.01f"
    assert define(text, "FW_LIFT_MAX_M") == "0.25f"
    assert define(text, "FW_LIFT_MAX_MOTOR_RPS") == "125.0f"
    assert define(text, "FW_LIFT_MAX_DUTY") == "2000u"
    assert define(text, "FW_LIFT_GAP_US") == "3000u"
    assert define(text, "FW_LIFT_STEP_PER_MS") == "512u"
    assert define(text, "FW_LIFT_ZERO_NEAR") == "512u"
    assert define(text, "FW_LIFT_BUNDLE_MAX_US") == "200u"
    assert define(text, "FW_LIFT_HOME_BOTTOM_MA_MIN") == "300u"
    assert define(text, "FW_LIFT_HOME_PROFILE_COUNT") == "0u"
    assert define(text, "FW_LIFT_PHASE_CHECK") == "0"
    assert "FW_LIFT_FLOOR_PHASE " not in text
    assert define(text, "FW_LIFT_MULTITURN") == "0"  # lift L2a-1: today builds bc0f97f8's single-turn lift
    assert define(text, "FW_LIFT_MEASURED") == "0"
    assert define(text, "FW_LIFT_OPERATING") == "0"


def test_header_lift_profiles_phase_and_flags(tmp_path):
    from forklift_core.plant.real_lift import MEASURED_ITEMS, provisional_section

    sec = provisional_section()
    done = {"source": "rec", "measured": True, "until": "done"}
    for k in MEASURED_ITEMS:
        sec[k]["provenance"] = dict(done)
    sec["home_profiles"]["value"] = [[600, 1500], [600, 400]]
    sec["home_bottom_a_min"]["value"] = 0.3004  # rounds to whole mA
    sec["floor_phase"] = {"value": 2048, "provenance": dict(done)}
    sec["floor_phase_tol"] = {"value": 200, "provenance": dict(done)}
    text = gen.render_header(real_vehicle_from_mapping(mapping(lift=sec), CHASSIS), tmp_path)
    assert define(text, "FW_LIFT_HOME_PROFILE_COUNT") == "2u"
    assert define(text, "FW_LIFT_HOME_PROFILES") == "{{600u, 1500u}, {600u, 400u}}"
    assert define(text, "FW_LIFT_HOME_BOTTOM_MA_MIN") == "300u"
    assert define(text, "FW_LIFT_PHASE_CHECK") == "1"
    assert define(text, "FW_LIFT_FLOOR_PHASE") == "2048u"
    assert define(text, "FW_LIFT_FLOOR_PHASE_TOL") == "200u"
    assert define(text, "FW_LIFT_MEASURED") == "1"
    assert define(text, "FW_LIFT_OPERATING") == "1"


def test_a_named_exception_that_does_not_hold_stops_the_header(tmp_path):
    """Codex lift r19 P2-1: one calibration ID builds one way -- no header rather than OPERATING 0."""
    from forklift_core.plant.real_lift import MEASURED_ITEMS, provisional_section

    sec = provisional_section()
    for k in MEASURED_ITEMS:
        sec[k]["provenance"] = {"source": "rec", "measured": True, "until": "done"}
    sec["operating_exception"] = {"record": "docs/missing.md", "sha256": "0" * 64}
    cfg = real_vehicle_from_mapping(mapping(lift=sec), CHASSIS)
    with pytest.raises(ValueError):
        gen.render_header(cfg, tmp_path)


def test_fractional_counts_are_rounded_with_the_error_stated():
    counts = {side: {"counts_per_wheel_rev": 326041.6, "provenance": PROV} for side in ("left", "right")}
    text = gen.render_header(real_vehicle_from_mapping(mapping(wheel_counts=counts), CHASSIS))
    assert define(text, "FW_WHEEL_COUNTS_PER_REV_L") == "326042u"
    assert "1.23 ppm" in text


@pytest.mark.parametrize("value", [0.4, 2.0**32, 10000.4])  # the last: in range, 4e-5 rounding
def test_counts_outside_uint32_or_too_coarse_are_refused(value):
    counts = {side: {"counts_per_wheel_rev": value, "provenance": PROV} for side in ("left", "right")}
    with pytest.raises(ValueError):
        gen.render_header(real_vehicle_from_mapping(mapping(wheel_counts=counts), CHASSIS))


def test_cli_writes_the_header(tmp_path):
    out = tmp_path / "vehicle_config.h"
    assert gen.main(["--config", str(VEHICLE_YAML), "--out", str(out)]) == 0
    assert out.read_text() == gen.render_header(load_real_vehicle(VEHICLE_YAML))


def test_generated_header_drives_the_core_wheel_encoder(tmp_path):
    """One wheel revolution in 1 s through wheel_enc with the generated counts reads 2*pi rad/s."""
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no C compiler")
    (tmp_path / "vehicle_config.h").write_text(gen.render_header(load_real_vehicle(VEHICLE_YAML)))
    (tmp_path / "main.c").write_text(r"""
#include <math.h>
#include <stdio.h>
#include "fw/wheel_enc.h"
#include "vehicle_config.h"
int main(void) {
    wheel_enc_config c = {FW_WHEEL_COUNTS_PER_REV_L, 10, 1};
    wheel_enc e;
    if (!wheel_enc_init(&e, &c, 0, 0)) return 2;
    uint32_t total = 0; uint16_t hw = 0;
    for (int k = 1; k <= 1000; k++) {           /* 1 kHz for 1 s */
        uint32_t step = (uint32_t)((uint64_t)FW_WHEEL_COUNTS_PER_REV_L * (uint64_t)k / 1000u) - total;
        total += step; hw = (uint16_t)(hw + step);
        wheel_enc_update(&e, &c, hw, (uint32_t)k * 1000u);
    }
    printf("%.6f %u\n", (double)e.rate_rad_s, (unsigned)e.count);
    return fabs((double)e.rate_rad_s - 6.283185307) < 1e-3 && e.count == FW_WHEEL_COUNTS_PER_REV_L ? 0 : 1;
}
""")
    fw = REPO / "firmware" / "core"
    exe = tmp_path / "t"
    build = subprocess.run([cc, "-std=c11", "-Wall", "-Werror", "-I", str(fw / "include"), "-I", str(tmp_path),
                            str(tmp_path / "main.c"), str(fw / "src" / "wheel_enc.c"), "-lm", "-o", str(exe)],
                           capture_output=True, text=True)
    assert build.returncode == 0, build.stderr
    run = subprocess.run([str(exe)], capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr


def test_print_chassis_resolves_relative_quoted_and_absolute_paths(tmp_path, capsys):
    chassis = REPO / "sim" / "models" / "dls08_measured" / "parameters.yaml"
    text = VEHICLE_YAML.read_text()
    for value in ('"../../sim/models/dls08_measured/parameters.yaml"', str(chassis)):
        cfg = tmp_path / "config" / "real" / "vehicle.yaml"
        cfg.parent.mkdir(parents=True, exist_ok=True)
        cfg.write_text(text.replace("chassis_model: ../../sim/models/dls08_measured/parameters.yaml",
                                    f"chassis_model: {value}"))
        if value.startswith('"'):
            (tmp_path / "sim" / "models" / "dls08_measured").mkdir(parents=True, exist_ok=True)
            (tmp_path / "sim" / "models" / "dls08_measured" / "parameters.yaml").write_text(chassis.read_text())
        assert gen.main(["--config", str(cfg), "--print-chassis"]) == 0
        printed = Path(capsys.readouterr().out.strip())
        assert printed.is_absolute() and printed.exists() and printed.name == "parameters.yaml"



# --- the operating build's staged inputs (operating plan 2026-11-26 U3d) -------------------------------------------
def test_the_chassis_given_is_the_one_read(tmp_path):
    """Codex U3d round 7 P3: --chassis replaces the config's chassis path -- a copy with another steering limit
    gives that copy's values and calibration id, whatever the config names."""
    import yaml

    chassis_path = gen.chassis_model_path(VEHICLE_YAML)
    other = yaml.safe_load(chassis_path.read_text(encoding="utf-8"))

    def halve(node):  # the track wherever the model keeps it, halved: it enters the calibration id whatever the
        # steering map is (a measured table no longer reads the chassis steering limit, 2026-12-08)
        if isinstance(node, dict):
            return {k: (v / 2 if k == "wheel_track_m" else halve(v)) for k, v in node.items()}
        return node

    changed = tmp_path / "other.yaml"
    changed.write_text(yaml.safe_dump(halve(other)), encoding="utf-8")
    assert yaml.safe_load(changed.read_text()) != other
    default, given = tmp_path / "a.h", tmp_path / "b.h"
    assert gen.main(["--config", str(VEHICLE_YAML), "--out", str(default)]) == 0
    assert gen.main(["--config", str(VEHICLE_YAML), "--chassis", str(changed), "--out", str(given)]) == 0
    want = real_vehicle_from_mapping(yaml.safe_load(VEHICLE_YAML.read_text(encoding="utf-8")),
                                     yaml.safe_load(changed.read_text(encoding="utf-8")))
    assert define(given.read_text(), "FW_VEHICLE_CALIBRATION_ID") == f'"{want.calibration_id}"'
    assert given.read_text() != default.read_text() and other is not None


@pytest.mark.parametrize("name, code", [("../../sim/models/dls08_measured/parameters.yaml ", 5),
                                        ("../../sim/models/x\ny.yaml", 5), ("/abs/parameters.yaml", 4)])
def test_a_chassis_name_cmake_would_carry_differently_is_refused(tmp_path, name, code, capsys):
    """Codex U3d round 7 P2: the name as written must survive CMake's whitespace stripping unchanged."""
    import yaml

    data = yaml.safe_load(VEHICLE_YAML.read_text(encoding="utf-8"))
    data["chassis_model"] = name
    cfg = tmp_path / "vehicle.yaml"
    cfg.write_text(yaml.safe_dump(data), encoding="utf-8")
    assert gen.main(["--config", str(cfg), "--print-chassis-as-written"]) == code


def test_header_carries_the_wheel_duty_signs():
    cfg = real_vehicle_from_mapping(mapping(wheel_duty_sign={"left": 1, "right": -1, "provenance": PROV}), CHASSIS)
    text = gen.render_header(cfg)
    assert define(text, "FW_WHEEL_DUTY_SIGN_L") == "1"
    assert define(text, "FW_WHEEL_DUTY_SIGN_R") == "(-1)"


def test_the_board_takes_the_wheel_duty_signs_from_the_header():
    src = (REPO / "firmware" / "boards" / "weact_h743" / "src" / "board_config.c").read_text()
    assert "c.duty_sign[DRIVE_CH_L] = FW_WHEEL_DUTY_SIGN_L;" in src
    assert "c.duty_sign[DRIVE_CH_R] = FW_WHEEL_DUTY_SIGN_R;" in src


def test_header_carries_the_wheel_count_signs():
    cfg = real_vehicle_from_mapping(mapping(wheel_count_sign={"left": {"value": -1, "provenance": PROV},
                                                              "right": {"value": 1, "provenance": PROV}}), CHASSIS)
    text = gen.render_header(cfg)
    assert define(text, "FW_WHEEL_COUNT_SIGN_L") == "(-1)"
    assert define(text, "FW_WHEEL_COUNT_SIGN_R") == "1"
    assert define(gen.render_header(real_vehicle_from_mapping(mapping(), CHASSIS)), "FW_WHEEL_COUNT_SIGN_L") == "1"


def test_the_board_and_the_hil_model_take_the_count_signs_from_the_header():
    for rel in ("firmware/boards/weact_h743/src/board_config.c", "firmware/tools/mcu_model.c"):
        src = (REPO / rel).read_text()
        for side in "LR":
            assert f".sign = FW_WHEEL_COUNT_SIGN_{side}}}" in src, (rel, side)


def test_header_carries_the_wheel_feedforward():
    cfg = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.06, "start_duty": 0.06,
                                                                      "provenance": PROV}), CHASSIS)
    assert define(gen.render_header(cfg), "FW_WHEEL_KFF_DUTY_PER_RAD_S") == "0.06f"


def test_the_board_and_the_hil_model_take_the_feedforward_from_the_header():
    for rel in ("firmware/boards/weact_h743/src/board_config.c", "firmware/tools/mcu_model.c"):
        src = (REPO / rel).read_text()
        assert ".kff = FW_WHEEL_KFF_DUTY_PER_RAD_S," in src, rel
        assert "FW_MAX_WHEEL_RAD_S * 1.25f)" not in src.split(".kff")[1][:60], rel


@pytest.mark.parametrize("unmeasured", [None, "turns_per_m", "count_sign", "duty_sign", "travel_m"])
def test_the_multiturn_flag_needs_its_four_items_measured(tmp_path, unmeasured):
    # lift L2a-1 (lead decision 2026-12-08): FW_LIFT_MULTITURN is 1 only with all four measured; the board CMake
    # reads the same rule through --print-lift-multiturn
    from forklift_core.plant.real_lift import MULTITURN_ITEMS, provisional_section

    sec = provisional_section()
    for k in MULTITURN_ITEMS:
        if k != unmeasured:
            sec[k]["provenance"] = {"source": "rec", "measured": True, "until": "done"}
    want = "1" if unmeasured is None else "0"
    text = gen.render_header(real_vehicle_from_mapping(mapping(lift=sec), CHASSIS), tmp_path)
    assert define(text, "FW_LIFT_MULTITURN") == want
    import yaml

    cfg = tmp_path / "vehicle.yaml"
    cfg.write_text(yaml.safe_dump({**mapping(lift=sec)}, sort_keys=False))
    out = subprocess.run([sys.executable, str(REPO / "tools/real_vehicle_header.py"), "--config", str(cfg),
                          "--print-lift-multiturn"], capture_output=True, text=True, check=True,
                         env={"PYTHONPATH": str(REPO / "src"), "PATH": "/usr/bin:/bin"})
    assert out.stdout.strip() == want


def test_the_shipped_yaml_prints_single_turn():
    out = subprocess.run([sys.executable, str(REPO / "tools/real_vehicle_header.py"), "--config", str(VEHICLE_YAML),
                          "--print-lift-multiturn"], capture_output=True, text=True, check=True,
                         env={"PYTHONPATH": str(REPO / "src"), "PATH": "/usr/bin:/bin"})
    assert out.stdout.strip() == "0"
