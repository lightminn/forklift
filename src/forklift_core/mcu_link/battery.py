"""Battery voltage from STATE's ``battery_adc`` (docs/plans/2026-12-08-battery-voltage.md 3).

The board sends PC5's averaged 16-bit ADC counts. The divider and the reference live in ``config/real/battery.yaml``
(board constants, not measured until a multimeter check), outside every file a binding hashes, so correcting them
invalidates nothing and needs no reflash. Display only: no threshold, no warning (the battery's specification is not
known)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

BATTERY_YAML = Path(__file__).resolve().parents[3] / "config" / "real" / "battery.yaml"


@dataclass(frozen=True)
class BatteryScale:
    divider_ratio: float  # battery volts per PC5 volt (VCC/11 -> 11)
    adc_vref_v: float
    adc_full_scale: int
    measured: bool


def load_battery_scale(path: Path | str = BATTERY_YAML) -> BatteryScale:
    """The scale, or ValueError for anything wrong with the file (unreadable YAML, a missing or non-finite number, a
    malformed provenance): the bridge then shows no volts and starts anyway (Codex r1 P2)."""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ValueError(f"{path}: not readable YAML ({error})") from error
    if not isinstance(data, dict) or data.get("schema") != "battery/1":
        raise ValueError(f"{path}: not a battery/1 file")
    try:
        ratio, vref, full_f = (float(data[k]) for k in ("divider_ratio", "adc_vref_v", "adc_full_scale"))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{path}: divider_ratio, adc_vref_v and adc_full_scale must be numbers ({error!r})") from error
    if not all(math.isfinite(x) for x in (ratio, vref, full_f)) or full_f != int(full_f):
        raise ValueError(f"{path}: finite numbers and a whole adc_full_scale are required")
    full = int(full_f)
    if not (ratio >= 1.0 and vref > 0.0 and full > 0):
        raise ValueError(f"{path}: divider_ratio >= 1, adc_vref_v > 0 and adc_full_scale > 0 are required")
    provenance = data.get("provenance")
    measured = provenance.get("measured") if isinstance(provenance, dict) else None
    if not isinstance(measured, bool):
        raise ValueError(f"{path}: provenance.measured must be true or false")
    return BatteryScale(ratio, vref, full, measured)


def battery_volts(raw: int | None, scale: BatteryScale) -> float | None:
    """Volts at the battery, or None when the board gave no reading (a 109-byte STATE, or 0: no average yet)."""
    if raw is None or raw <= 0:
        return None
    return raw / scale.adc_full_scale * scale.adc_vref_v * scale.divider_ratio


def battery_view(raw: int | None, scale: BatteryScale | None) -> dict:
    """The console's ``battery`` field: volts (None: no value) and whether the scale was measured."""
    return {"v": None if scale is None else battery_volts(raw, scale), "raw": raw,
            "measured": bool(scale.measured) if scale is not None else False}
