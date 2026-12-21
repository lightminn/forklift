"""Battery volts from STATE.battery_adc (docs/plans/2026-12-08-battery-voltage.md 3)."""

import pytest

from forklift_core.mcu_link.battery import BATTERY_YAML, BatteryScale, battery_view, battery_volts, load_battery_scale


def test_the_shipped_scale_is_the_schematic_and_not_measured():
    s = load_battery_scale(BATTERY_YAML)
    assert (s.divider_ratio, s.adc_vref_v, s.adc_full_scale, s.measured) == (11.0, 3.3, 65535, False)


def test_volts_at_none_zero_mid_and_full_scale():
    s = BatteryScale(11.0, 3.3, 65535, False)
    assert battery_volts(None, s) is None and battery_volts(0, s) is None
    assert battery_volts(65535, s) == pytest.approx(36.3)
    assert battery_volts(43000, s) == pytest.approx(43000 / 65535 * 36.3)


def test_the_console_view_says_not_measured():
    s = BatteryScale(11.0, 3.3, 65535, False)
    v = battery_view(40000, s)
    assert v["raw"] == 40000 and v["measured"] is False and v["v"] == pytest.approx(40000 / 65535 * 36.3)
    assert battery_view(None, s)["v"] is None and battery_view(5, None)["v"] is None


@pytest.mark.parametrize("text", ["schema: battery/2\n", "schema: battery/1\ndivider_ratio: 0.5\nadc_vref_v: 3.3\n"
                                  "adc_full_scale: 65535\nprovenance: {measured: false}\n",
                                  "schema: battery/1\ndivider_ratio: 11\nadc_vref_v: 3.3\nadc_full_scale: 65535\n"])
def test_a_bad_file_is_refused(tmp_path, text):
    p = tmp_path / "b.yaml"
    p.write_text(text)
    with pytest.raises((ValueError, KeyError)):
        load_battery_scale(p)


@pytest.mark.parametrize("text", [
    "schema: battery/1\ndivider_ratio: [11\n",  # unclosed list: a YAML parser error
    "schema: battery/1\ndivider_ratio: 11\nadc_vref_v: 3.3\nadc_full_scale: .inf\nprovenance: {measured: false}\n",
    "schema: battery/1\ndivider_ratio: .nan\nadc_vref_v: 3.3\nadc_full_scale: 65535\nprovenance: {measured: false}\n",
    "schema: battery/1\ndivider_ratio: 11\nadc_vref_v: 3.3\nadc_full_scale: 65535\nprovenance: measured\n",
    "schema: battery/1\ndivider_ratio: eleven\nadc_vref_v: 3.3\nadc_full_scale: 65535\nprovenance: {measured: false}\n",
    "schema: battery/1\nadc_vref_v: 3.3\nadc_full_scale: 65535\nprovenance: {measured: false}\n",
    "schema: battery/1\ndivider_ratio: !!bool maybe\nadc_vref_v: 3.3\nadc_full_scale: 65535\n",  # Codex r2
    "schema: battery/1\ndivider_ratio: 11\nadc_vref_v: 3.3\nadc_full_scale: 1" + "0" * 309 + "\n",  # overflow
])
def test_a_bad_file_is_one_value_error_so_the_bridge_still_starts(tmp_path, text):
    """Codex r1 P2: a hand correction gone wrong must only blank the volts, never stop teleop."""
    f = tmp_path / "battery.yaml"
    f.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError):
        load_battery_scale(f)


def test_a_conversion_that_is_not_finite_shows_no_volts():
    """Codex r2 P2: a huge ratio that passes the finite check must not put inf into the state message (the console
    encoder drops the whole message)."""
    scale = BatteryScale(divider_ratio=1.0e308, adc_vref_v=3.3, adc_full_scale=65535, measured=False)
    assert battery_volts(40000, scale) is None
    assert battery_view(40000, scale) == {"low_v": None, "v": None, "raw": 40000, "measured": False}


def test_the_low_line_is_optional_and_a_wrong_one_is_refused(tmp_path):
    text = BATTERY_YAML.read_text(encoding="utf-8")
    assert load_battery_scale(BATTERY_YAML).low_v == 11.3 and battery_view(40000, load_battery_scale())["low_v"] == 11.3
    p = tmp_path / "battery.yaml"
    p.write_text(text.replace("low_v: 11.3", "low_v: null"), encoding="utf-8")
    assert load_battery_scale(p).low_v is None
    for bad in ("true", "-1", ".nan", "low"):
        p.write_text(text.replace("low_v: 11.3", f"low_v: {bad}"), encoding="utf-8")
        with pytest.raises(ValueError, match="low_v"):
            load_battery_scale(p)
