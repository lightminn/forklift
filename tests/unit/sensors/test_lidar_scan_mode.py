"""2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2): lidar.yaml scan_mode is the A2M12 mode's one
place -- read by the launcher through tools/scan_image.py, switched on the hardware day by one line
(``scan_image.py set-scan-mode Standard``), validated by the LiDAR loader against its scan_modes row."""

import sys
from pathlib import Path

import pytest
import yaml

from forklift_core.sensors.lidar_cfg import APPLIES_KEYS, lidar_config_from

REPO = Path(__file__).resolve().parents[3]
LIDAR = REPO / "config" / "real" / "lidar.yaml"
sys.path.insert(0, str(REPO / "tools"))
import scan_image as si  # noqa: E402


def _raw():
    return yaml.safe_load(LIDAR.read_text(encoding="utf-8"))


def _copy(tmp_path):
    p = tmp_path / "lidar.yaml"
    p.write_bytes(LIDAR.read_bytes())
    return p


# --- the file and its readers ----------------------------------------------------------------------------------------

def test_the_operating_file_runs_sensitivity_with_both_modes_tabled():
    """The lead's decision keeps Sensitivity until the first scan_sdk_info shows an Ultra answer; both rows are the
    public figures (Ultra 0x84 at 63 us, plain 0x81 at 252 us)."""
    raw = _raw()
    assert raw["scan_mode"] == "Sensitivity"
    assert raw["scan_modes"] == {"Sensitivity": {"ans_type": 0x84, "sample_period_us": 63},
                                 "Standard": {"ans_type": 0x81, "sample_period_us": 252}}
    cfg = lidar_config_from(raw)
    assert cfg.scan_mode == "Sensitivity" and dict(cfg.scan_mode_facts) == {"ans_type": 0x84, "sample_period_us": 63}


def test_the_stdlib_reader_reads_what_yaml_reads():
    raw = _raw()
    assert si.scan_mode() == raw["scan_mode"] and si.scan_modes() == list(raw["scan_modes"])


def test_the_switch_changes_that_one_line_only(tmp_path):
    p = _copy(tmp_path)
    before = p.read_bytes().decode("utf-8").splitlines(keepends=True)
    assert si.set_scan_mode("Standard", p) is True
    after = p.read_bytes().decode("utf-8").splitlines(keepends=True)
    changed = [i for i, (a, b) in enumerate(zip(before, after)) if a != b]
    assert len(before) == len(after) and len(changed) == 1
    assert after[changed[0]] == "scan_mode: Standard\n"
    assert si.scan_mode(p) == "Standard" and yaml.safe_load(p.read_text())["scan_mode"] == "Standard"
    assert lidar_config_from(yaml.safe_load(p.read_text())).scan_mode == "Standard"
    assert si.set_scan_mode("Standard", p) is False  # again: the same file
    si.set_scan_mode("Sensitivity", p)
    assert p.read_bytes() == LIDAR.read_bytes()  # and back: byte for byte


def test_the_switch_keeps_a_comment_on_the_line(tmp_path):
    p = _copy(tmp_path)
    p.write_text(p.read_text().replace("scan_mode: Sensitivity\n", "scan_mode: Sensitivity  # day 1\n"))
    si.set_scan_mode("Standard", p)
    assert "scan_mode: Standard  # day 1\n" in p.read_text()


def test_the_switch_refuses_a_mode_not_tabled(tmp_path):
    p = _copy(tmp_path)
    with pytest.raises(ValueError, match="scan_modes"):
        si.set_scan_mode("Boost", p)
    assert p.read_bytes() == LIDAR.read_bytes()


@pytest.mark.parametrize("edit", [
    lambda t: t.replace("scan_mode: Sensitivity\n", "scan_mode: Boost\n"),
    lambda t: t.replace("scan_mode: Sensitivity\n", ""),
    lambda t: t.replace("scan_mode: Sensitivity\n", "scan_mode: Sensitivity\nscan_mode: Standard\n"),
])
def test_the_reader_refuses_a_missing_repeated_or_untabled_mode(tmp_path, edit):
    p = _copy(tmp_path)
    p.write_text(edit(p.read_text()))
    with pytest.raises(ValueError):
        si.scan_mode(p)


def test_the_cli_switch_is_one_line(tmp_path, monkeypatch, capsys):
    p = _copy(tmp_path)
    monkeypatch.setattr(si, "LIDAR_YAML", p)
    monkeypatch.setattr(si.set_scan_mode, "__defaults__", (p,))
    monkeypatch.setattr(si.scan_mode, "__defaults__", (p,))
    assert si.main(["set-scan-mode", "Standard"]) == 0
    assert "scan_mode: Standard" in capsys.readouterr().out and si.scan_mode(p) == "Standard"
    assert si.main(["scan-mode"]) == 0 and capsys.readouterr().out.strip() == "Standard"
    with pytest.raises(SystemExit):
        si.main(["set-scan-mode"])  # no mode
    with pytest.raises(SystemExit):
        si.main(["scan-mode", "--arch", "arm64"])


# --- the loader --------------------------------------------------------------------------------------------------------

def test_the_loader_refuses_a_mode_outside_the_table():
    raw = _raw()
    raw["scan_mode"] = "Express"
    with pytest.raises(ValueError, match="scan_mode must be one of"):
        lidar_config_from(raw)


@pytest.mark.parametrize("row", [{"ans_type": 0x81}, {"ans_type": "0x81", "sample_period_us": 252},
                                 {"ans_type": 0x81, "sample_period_us": 0}, None])
def test_the_loader_refuses_a_malformed_row(row):
    raw = _raw()
    raw["scan_modes"]["Standard"] = row
    with pytest.raises(ValueError, match="scan_modes"):
        lidar_config_from(raw)


def _bound(raw, ans_type):
    raw["timing"].update(first_beam_err_s=0.002, basis="engineering", decision_id="D-1", basis_doc="docs/b.md",
                         applies_to={"image_id": "sha256:" + "a" * 64, "usb": "10c4:ea60:0001", "host": "jetson",
                                     "ans_type": ans_type, "sample_period_us": 252, "baudrate": 256000})
    return raw


def test_a_bound_taken_in_another_mode_is_refused():
    """A Sensitivity-era bound (ans_type 0x84) written while the file runs Standard is a config error -- not left to
    frame_bound, which would only find every frame source_mismatch."""
    raw = _bound(_raw(), 0x84)
    raw["scan_mode"] = "Standard"
    with pytest.raises(ValueError, match="applies_to.ans_type"):
        lidar_config_from(raw)
    raw = _bound(_raw(), 0x81)
    raw["scan_mode"] = "Standard"
    assert dict(lidar_config_from(raw).applies_to)["ans_type"] == 0x81


def test_a_file_without_the_key_loads_without_a_mode():
    """Test fixtures and older copies: no scan_mode, no mode (the launcher refuses such a file)."""
    raw = _raw()
    del raw["scan_mode"], raw["scan_modes"]
    cfg = lidar_config_from(raw)
    assert cfg.scan_mode is None and cfg.scan_mode_facts == ()
    raw = _raw()
    del raw["scan_mode"]
    with pytest.raises(ValueError, match="scan_modes without scan_mode"):
        lidar_config_from(raw)


def test_applies_keys_unchanged():
    assert APPLIES_KEYS == ("image_id", "usb", "host", "ans_type", "sample_period_us", "baudrate")


def test_the_switch_is_refused_while_a_bound_is_written(tmp_path):
    """Codex plan r1 P2-5: a Sensitivity bound left in place would make the loader refuse the switched file; the
    switch says what to clear instead of writing a file nothing can load."""
    p = _copy(tmp_path)
    text = p.read_text()
    assert text.count("  basis: null\n") == 1
    p.write_text(text.replace("  basis: null\n", "  basis: engineering  # D-1\n"))
    assert si.timing_bound_written(p)
    with pytest.raises(ValueError, match="timing bound is written for Sensitivity"):
        si.set_scan_mode("Standard", p)
    assert si.scan_mode(p) == "Sensitivity"
    assert si.set_scan_mode("Sensitivity", p) is False  # the same mode: nothing to refuse
    assert not si.timing_bound_written(LIDAR)  # the shipped file: no bound yet, the switch is open
    (tmp_path / "q").mkdir()
    q = _copy(tmp_path / "q")
    q.write_text(q.read_text().replace("  applies_to: null", "  applies_to:\n    image_id: x"))
    assert si.timing_bound_written(q)  # an applies_to mapping alone is a bound too


# --- the hardware day's verdict (tools/scan_check.py --mode-check) ------------------------------------------------------

import scan_check as sc  # noqa: E402


class _Scan:
    def __init__(self, info):
        self.meta = {"source": {"sdk_info": info}} if info is not None else {}


def _seen(*infos):
    return sc.sdk_info_seen([_Scan(i) for i in infos])


ULTRA = {"ans_type": 0x84, "sample_period_us": 63, "baudrate": 256000, "ranges": "nan0"}
PLAIN = {"ans_type": 0x81, "sample_period_us": 252, "baudrate": 256000, "ranges": "nr1"}


def _lidar(mode="Sensitivity", clear=1.5):
    raw = _raw()
    raw["scan_mode"] = mode
    raw["no_return"]["clear_m"] = clear
    return raw


def test_an_ultra_answer_with_clearing_on_says_the_switch_line():
    check = sc.mode_check(_seen(ULTRA, ULTRA), _lidar())
    assert check["verdict"] == "ultra_no_clearing" and check["switch"] == sc.SWITCH_LINE
    assert sc.SWITCH_LINE == "python3 tools/scan_image.py set-scan-mode Standard"
    assert any(sc.SWITCH_LINE in line for line in sc.mode_lines(check))


def test_standard_with_nr1_is_ok():
    check = sc.mode_check(_seen(PLAIN), _lidar("Standard"))
    assert check["verdict"] == "ok" and "clearing active" in sc.mode_lines(check)[-1]


@pytest.mark.parametrize("info,mode,verdict", [
    (ULTRA, "Standard", "mode_facts_mismatch"),  # lidar.yaml says Standard, the node answered Ultra
    ({**PLAIN, "ranges": "nan0"}, "Standard", "no_nr1"),
    ({**PLAIN, "ranges": None}, "Standard", "no_nr1"),  # an image before patch 0003
])
def test_a_standard_run_that_cannot_clear_is_told(info, mode, verdict):
    assert sc.mode_check(_seen(info), _lidar(mode))["verdict"] == verdict


def test_a_changed_start_inside_the_window_is_told():
    assert sc.mode_check(_seen(PLAIN, {**PLAIN, "ranges": "nan0"}), _lidar("Standard"))["verdict"] == "start_changed"


def test_no_sdk_info_is_its_own_verdict():
    """The raw source (or a driver before patch 0002) says nothing: not read as a mode problem."""
    check = sc.mode_check(_seen(None, None), _lidar())
    assert check["verdict"] == "no_sdk_info" and "FORKLIFT_SCAN_SOURCE=sdk" in sc.mode_lines(check)[0]


def test_ultra_with_clearing_off_is_not_a_switch():
    assert sc.mode_check(_seen(ULTRA), _lidar(clear=0.0))["verdict"] == "ok"


def test_the_mode_script_keeps_the_judged_runs_on_the_raw_source():
    """Codex plan r1 P2-3: the mode check starts its own sdk driver; a2m12_run / probe / permit keep raw."""
    text = (REPO / "tools/hwday/a2m12_mode.sh").read_text()
    assert "FORKLIFT_SCAN_SOURCE=sdk" in text and "--mode-check" in text
    for f in ("a2m12_lib.sh", "a2m12_run.sh", "a2m12_probe.sh", "a2m12_permit.sh"):
        assert "FORKLIFT_SCAN_SOURCE" not in (REPO / "tools/hwday" / f).read_text(), f
