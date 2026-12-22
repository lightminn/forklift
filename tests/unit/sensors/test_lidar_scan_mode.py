"""2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2): lidar.yaml scan_mode is the A2M12 mode's one
place -- read by the launcher through tools/scan_image.py, switched on the hardware day by one line
(``scan_image.py set-scan-mode Standard``), validated by the LiDAR loader against its scan_modes row."""

import os
import re
import subprocess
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


# the switch's starting point on the hardware day: the shipped file with its one scan_mode line on Sensitivity (the
# shipped file runs Standard since 2026-12-07, after the Jetson check's Ultra answer)
# with no timing bound: the one the shipped file has since 2026-12-22 is for Standard and would hold the switch
SENS = re.sub(rb"(?m)^(  (?:first_beam_err_s|basis|decision_id|basis_doc|applies_to): ).*$", rb"\1null",
              LIDAR.read_bytes().replace(b"\nscan_mode: Standard\n", b"\nscan_mode: Sensitivity\n"))


def _copy(tmp_path):
    p = tmp_path / "lidar.yaml"
    p.write_bytes(SENS)
    return p


# --- the file and its readers ----------------------------------------------------------------------------------------

def test_the_operating_file_runs_standard_with_both_modes_tabled():
    """The lead's decision: Sensitivity until the first scan_sdk_info showed an Ultra answer -- the Jetson check of
    2026-12-07 did (ans_type 0x84, 63 us, nan0), so the file runs Standard; both rows are the public figures (Ultra 0x84
    at 63 us, plain 0x81 at 252 us). SENS differs from it in that line and its emptied timing bound only."""
    raw = _raw()
    assert raw["scan_mode"] == "Standard"
    assert raw["scan_modes"] == {"Sensitivity": {"ans_type": 0x84, "sample_period_us": 63},
                                 "Standard": {"ans_type": 0x81, "sample_period_us": 252}}
    cfg = lidar_config_from(raw)
    assert cfg.scan_mode == "Standard" and dict(cfg.scan_mode_facts) == {"ans_type": 0x81, "sample_period_us": 252}
    shipped, sens = LIDAR.read_bytes().splitlines(), SENS.splitlines()
    assert len(shipped) == len(sens)
    assert [a.split(b":")[0].strip() for a, b in zip(shipped, sens, strict=True) if a != b] == [
        b"first_beam_err_s", b"basis", b"decision_id", b"basis_doc", b"applies_to", b"scan_mode"]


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
    assert p.read_bytes() == SENS  # and back: byte for byte


def test_the_switch_keeps_a_comment_on_the_line(tmp_path):
    p = _copy(tmp_path)
    p.write_text(p.read_text().replace("scan_mode: Sensitivity\n", "scan_mode: Sensitivity  # day 1\n"))
    si.set_scan_mode("Standard", p)
    assert "scan_mode: Standard  # day 1\n" in p.read_text()


def test_the_switch_refuses_a_mode_not_tabled(tmp_path):
    p = _copy(tmp_path)
    with pytest.raises(ValueError, match="scan_modes"):
        si.set_scan_mode("Boost", p)
    assert p.read_bytes() == SENS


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
    monkeypatch.setattr(si, "LIDAR_YAML", p)  # main passes the module's path to every reader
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
    assert si.timing_bound_written(LIDAR)  # the shipped file: a bound for Standard, the switch is held
    (tmp_path / "q").mkdir()
    q = _copy(tmp_path / "q")
    q.write_text(q.read_text().replace("  applies_to: null", "  applies_to:\n    image_id: x"))
    assert si.timing_bound_written(q)  # an applies_to mapping alone is a bound too



@pytest.mark.parametrize("old,new", [
    # a flow-mapping timing block the host loader reads: the bound must not be missed
    ("timing:\n", "timing: {basis: engineering, applies_to: {ans_type: 0x84}}\ntiming_old:\n"),
    # the whole timing block at four spaces (valid YAML, the bound in it)
    ("FOUR", None),
])
def test_a_timing_form_the_reader_cannot_follow_is_refused_not_read_as_unbound(tmp_path, old, new):
    """Codex implementation r1 P2-1: `timing: {...}` and other indentation were read as "no bound" and the switch
    went through, leaving a Sensitivity bound the loader then refuses. A form the reader cannot follow is refused and
    the file stays as it was."""
    p = _copy(tmp_path)
    text = p.read_text()
    if old == "FOUR":
        head, rest = text.split("\ntiming:\n", 1)
        lines = rest.split("\n")
        end = next(i for i, line in enumerate(lines) if line and not line[:1].isspace() and not line.startswith("#"))
        block = ["  " + line if line.startswith("  ") else line for line in lines[:end]]
        block = [line.replace("    basis: null", "    basis: engineering") for line in block]
        text = head + "\ntiming:\n" + "\n".join(block + lines[end:])
        assert yaml.safe_load(text)["timing"]["basis"] == "engineering"
    else:
        assert text.count(old) == 1
        text = text.replace(old, new)
    p.write_text(text)
    before = p.read_bytes()
    with pytest.raises(ValueError):
        si.timing_bound_written(p)
    with pytest.raises(ValueError):
        si.set_scan_mode("Standard", p)
    assert p.read_bytes() == before


def test_an_empty_applies_to_followed_by_a_key_is_null_as_yaml_reads_it(tmp_path):
    p = _copy(tmp_path)
    p.write_text(p.read_text().replace("  applies_to: null", "  applies_to:"))
    assert yaml.safe_load(p.read_text())["timing"]["applies_to"] is None
    assert not si.timing_bound_written(p)
    p.write_text(p.read_text().replace("  basis: null\n", "  basis: 'null'\n"))  # a quoted null is a string
    assert si.timing_bound_written(p)


def test_block_style_scan_modes_and_a_glued_comment_are_refused(tmp_path):
    """yaml.safe_dump writes scan_modes in block style, which the launcher's reader does not follow: refused rather
    than read as fewer modes. `Sensitivity#tail` is one YAML value, not Sensitivity and a comment."""
    raw = _raw()
    p = tmp_path / "dumped.yaml"
    p.write_text(yaml.safe_dump(raw, sort_keys=False))
    with pytest.raises(ValueError, match="scan_modes row"):
        si.scan_modes(p)
    q = _copy(tmp_path)
    text = q.read_text()
    assert text.count("scan_mode: Sensitivity\n") == 1
    q.write_text(text.replace("scan_mode: Sensitivity\n", "scan_mode: Sensitivity#tail\n"))
    assert yaml.safe_load(q.read_text())["scan_mode"] == "Sensitivity#tail"
    with pytest.raises(ValueError, match="scan_mode line"):
        si.scan_mode(q)
    before = q.read_bytes()
    with pytest.raises(ValueError):
        si.set_scan_mode("Standard", q)
    assert q.read_bytes() == before


@pytest.mark.parametrize("old,new", [
    ("timing:\n", '"timing":\n'),  # YAML reads the quoted key as timing; the line reader would see no block
    ("scan_modes:\n", 'scan_mode_again: 1\n"scan_mode": Standard\nscan_modes:\n'),  # a second, quoted scan_mode
    ("scan_modes:\n", "scan_modes:\nscan_modes:\n"),  # a repeated key
])
def test_a_top_level_key_the_reader_does_not_follow_is_refused(tmp_path, old, new):
    """Codex implementation r2 P2-1: without PyYAML, `"timing":` hid the bound and a quoted second scan_mode split
    the launcher from the host. Every top-level line is a plain, unrepeated `key:`."""
    p = _copy(tmp_path)
    text = p.read_text()
    assert text.count(old) >= 1
    p.write_text(text.replace(old, new, 1))
    before = p.read_bytes()
    for fn in (si.scan_mode, si.scan_modes, si.timing_bound_written):
        with pytest.raises(ValueError):
            fn(p)
    with pytest.raises(ValueError):
        si.set_scan_mode("Standard", p)
    assert p.read_bytes() == before


def test_the_switch_needs_pyyaml_but_the_launcher_read_does_not(tmp_path, monkeypatch):
    p = _copy(tmp_path)
    monkeypatch.setitem(sys.modules, "yaml", None)  # import yaml -> ImportError
    assert si.scan_mode(p) == "Sensitivity"  # the launcher's python3 may have no yaml
    before = p.read_bytes()
    with pytest.raises(ValueError, match="PyYAML is needed"):
        si.set_scan_mode("Standard", p)
    assert p.read_bytes() == before


def test_the_mode_and_its_sha_come_from_one_read(tmp_path):
    import hashlib

    p = _copy(tmp_path)
    assert si.scan_mode_with_sha(p) == ("Sensitivity", hashlib.sha256(p.read_bytes()).hexdigest())
    r = subprocess.run([sys.executable, str(REPO / "tools/scan_image.py"), "scan-mode", "--sha"],
                       capture_output=True, text=True, check=True)
    assert r.stdout.split() == ["Standard", hashlib.sha256(LIDAR.read_bytes()).hexdigest()]


def test_the_switch_keeps_crlf_and_the_comment(tmp_path):
    p = _copy(tmp_path)
    p.write_bytes(p.read_bytes().replace(b"\n", b"\r\n"))
    p.write_bytes(p.read_bytes().replace(b"scan_mode: Sensitivity\r\n", b"scan_mode: Sensitivity   # here\r\n"))
    assert si.set_scan_mode("Standard", p) is True
    assert b"scan_mode: Standard  # here\r\n" in p.read_bytes()
    assert b"\n" not in p.read_bytes().replace(b"\r\n", b"")
    assert si.scan_mode(p) == "Standard"


# --- the hardware day's verdict (tools/scan_check.py --mode-check) ------------------------------------------------------

import scan_check as sc  # noqa: E402


class _Scan:
    def __init__(self, info, start="S1", recv_s=0.0):
        src = {"run": "R1", "start": start, **({"sdk_info": info} if info is not None else {})}
        self.meta = {"source": src} if start is not None else {}
        self.recv_mono_ns = int(recv_s * 1e9)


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
    assert check["verdict"] == "ok" and "ranges nr1" in sc.mode_lines(check)[-1]


@pytest.mark.parametrize("info,mode,verdict", [
    (ULTRA, "Standard", "mode_facts_mismatch"),  # lidar.yaml says Standard, the node answered Ultra
    ({**PLAIN, "ranges": "nan0"}, "Standard", "no_nr1"),
    ({**PLAIN, "ranges": None}, "Standard", "no_nr1"),  # an image before patch 0003
])
def test_a_standard_run_that_cannot_clear_is_told(info, mode, verdict):
    assert sc.mode_check(_seen(info), _lidar(mode))["verdict"] == verdict


def test_differing_info_inside_the_window_is_told():
    assert sc.mode_check(_seen(PLAIN, {**PLAIN, "ranges": "nan0"}), _lidar("Standard"))["verdict"] == "start_changed"


def test_a_real_restart_with_the_same_info_is_told():
    """Codex implementation r1 P2-3: a second driver start with identical info was read as ok."""
    seen = sc.sdk_info_seen([_Scan(PLAIN, "S1"), _Scan(PLAIN, "S2")])
    assert seen["starts"] == 2 and seen["differing"] == 0
    assert sc.mode_check(seen, _lidar("Standard"))["verdict"] == "start_changed"


def test_a_later_start_without_info_is_not_covered_by_the_first():
    seen = sc.sdk_info_seen([_Scan(PLAIN, "S1"), _Scan(None, "S2"), _Scan(None, "S2")])
    assert seen["starts_without_info"] == 1
    assert sc.mode_check(seen, _lidar("Standard"))["verdict"] == "start_changed"


def test_a_start_that_stops_carrying_info_was_retired():
    """The adapter retires a start whose format changed: its later frames carry no sdk_info."""
    seen = sc.sdk_info_seen([_Scan(PLAIN), _Scan(None), _Scan(None)])
    assert seen["starts"] == 1 and seen["starts_lost_info"] == 1
    assert sc.mode_check(seen, _lidar("Standard"))["verdict"] == "start_changed"


def test_warm_up_frames_before_the_first_info_are_not_a_loss():
    seen = sc.sdk_info_seen([_Scan(None), _Scan(PLAIN), _Scan(PLAIN)])
    assert sc.mode_check(seen, _lidar("Standard"))["verdict"] == "ok"


def test_an_sdk_stream_that_stopped_before_the_window_end_is_no_proof():
    """Codex implementation r4 P2-2: good nr1 frames early, then the sdk adapter stops while raw goes on (the service
    keeps writing running rows): stale sdk is its own verdict, never ok."""
    scans = [_Scan(PLAIN, recv_s=0.0), _Scan(PLAIN, recv_s=1.0), _Scan(None, start=None, recv_s=9.9)]  # last: raw
    assert sc.last_info_age_s(scans, int(10e9)) == pytest.approx(9.0)
    seen = {**sc.sdk_info_seen(scans), "last_info_age_s": 9.0}
    check = sc.mode_check(seen, _lidar("Standard"))
    assert check["verdict"] == "sdk_stalled" and "stopped" in sc.mode_lines(check)[-1]
    fresh = {**sc.sdk_info_seen(scans), "last_info_age_s": 0.1}
    assert sc.mode_check(fresh, _lidar("Standard"))["verdict"] == "ok"
    other_run = [_Scan(PLAIN, recv_s=9.9)]
    other_run[0].meta["source"]["run"] = "R2"
    assert sc.last_info_age_s([_Scan(PLAIN), *other_run], int(10e9)) == pytest.approx(10.0)  # only run R1's
    # r5 P2: a backlog read at the window's end is judged by the adapter's receipt, not by when it was read
    assert sc.last_info_age_s([_Scan(PLAIN, recv_s=0.99)], int(10e9)) == pytest.approx(9.01)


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


def test_the_service_mode_check_restarts_the_installed_service_and_reads_its_own_stream():
    """Codex implementation r1 P2-4: a fresh temporary driver does not show the mode a service started before the
    switch runs. The bench-side check restarts forklift-scan.service, waits for a new run id, reads scan_sdk.sock in
    the service's scan_dir and refuses scans from another run."""
    text = (REPO / "tools/hwday/scan_service_mode.sh").read_text()
    assert "systemctl --user restart forklift-scan" in text
    assert "--print-scan-dir" in text and '"$scan_dir/scan_sdk.sock"' in text and "--mode-check" in text
    assert '"$run" != "$old"' in text and 'if seen != run:' in text
    # Codex impl r2 P2-2 / r3: this checkout (compared in Python), a fresh running row of the same run after the
    # window, the launcher's one-read lidar.yaml hash equal to the judged one, and the verdict printed only after
    assert '[[ "$same" != yes ]]' in text and "os.path.realpath(repo)" in text
    assert 'd["mono"] > since' in text and '"$scan_dir/_scan_launch.json"' in text
    assert 'sha != check.get("lidar_sha256")' in text
    assert text.rindex('cat "$out/mode.txt"') > text.index("_scan_launch.json\" \"$out/summary.json\"")
    assert "LoadState" in text  # a bus failure is not reported as "not installed" (r2 P3)
    laptop = (REPO / "tools/hwday/jetson_scan_mode.sh").read_text()
    assert "jsync" in laptop and "tools/hwday/scan_service_mode.sh" in laptop
    for f in ("scan_service_mode.sh", "jetson_scan_mode.sh", "a2m12_mode.sh"):
        assert os.access(REPO / "tools/hwday" / f, os.X_OK), f
    hw = (REPO / "docs/plans/2026-11-17-hw-day.md").read_text()
    assert "bash tools/hwday/jetson_scan_mode.sh" in hw
    # Codex impl r2 P2-3: the bench driver has the device alone, the service comes back without the diagnostics
    assert "systemctl --user stop forklift-scan" in hw and "systemctl --user start forklift-scan" in hw


def test_a_mode_check_failure_is_its_own_warning_not_a_verdict():
    mode = (REPO / "tools/hwday/a2m12_mode.sh").read_text()
    assert "|| true" not in mode and "the mode check did not run" in mode
    jet = (REPO / "tools/hwday/jetson_a2m12.sh").read_text()
    assert "a2m12_mode.sh jetson\" > \"$HW_OUT/a2m12_mode.txt\" 2>&1 || mrc=$?" in jet
    assert "the Jetson mode check exited $mrc" in jet


def test_the_service_prints_its_scan_dir(tmp_path):
    st = tmp_path / "station.yaml"
    st.write_text(f"lidar_device: /dev/null\nscan_dir: {tmp_path / 'socks'}\n")
    r = subprocess.run([sys.executable, str(REPO / "tools/scan_service.py"), "--station", str(st), "--print-scan-dir"],
                       capture_output=True, text=True, check=True)
    assert r.stdout.strip() == str(tmp_path / "socks")
    st.write_text("lidar_device: /dev/null\n")
    r = subprocess.run([sys.executable, str(REPO / "tools/scan_service.py"), "--station", str(st), "--print-scan-dir"],
                       capture_output=True, text=True, check=True, env={**os.environ, "XDG_RUNTIME_DIR": str(tmp_path)})
    assert r.stdout.strip() == str(tmp_path / "forklift")


def test_scan_check_writes_its_json_before_any_verdict_line(tmp_path):
    """A failed --out write ends the check before a verdict line can be printed (and shown again by a wrapper)."""
    out_dir = tmp_path / "is_a_dir"
    out_dir.mkdir()
    r = subprocess.run([sys.executable, str(REPO / "tools/scan_check.py"), "--socket", str(tmp_path / "s" / "scan.sock"),
                        "--seconds", "0", "--out", str(out_dir), "--mode-check"],
                       capture_output=True, text=True, env={**os.environ, "PYTHONPATH": os.pathsep.join(
                           [str(REPO / "src"), str(REPO), str(REPO / "tools")])})
    assert r.returncode != 0
    assert "scan mode" not in r.stderr and r.stdout == ""


def test_scan_check_records_the_sha_of_the_lidar_bytes_it_judged(tmp_path):
    import hashlib

    lidar = _copy(tmp_path)
    out = tmp_path / "summary.json"
    subprocess.run([sys.executable, str(REPO / "tools/scan_check.py"), "--socket", str(tmp_path / "s" / "scan.sock"),
                    "--seconds", "0", "--out", str(out), "--mode-check", str(lidar)], capture_output=True, text=True,
                   check=True, env={**os.environ, "PYTHONPATH": os.pathsep.join(
                       [str(REPO / "src"), str(REPO), str(REPO / "tools")])})
    import json

    check = json.loads(out.read_text())["mode_check"]
    assert check["lidar_sha256"] == hashlib.sha256(lidar.read_bytes()).hexdigest() and check["verdict"] == "no_sdk_info"
