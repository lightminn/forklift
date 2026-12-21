"""Battery voltage from STATE's ``battery_adc`` (docs/plans/2026-12-08-battery-voltage.md 3).

The board sends PC5's averaged 16-bit ADC counts. The divider and the reference live in ``config/real/battery.yaml``
(board constants, not measured until a multimeter check), outside every file a binding hashes, so correcting them
invalidates nothing and needs no reflash. Display only: ``low_v`` colours the console's chip and stops nothing."""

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
    low_v: float | None = None  # below it the console's battery chip turns red; nothing stops


def load_battery_scale(path: Path | str = BATTERY_YAML) -> BatteryScale:
    """The scale, or ValueError for anything wrong with the file's content (OSError when it cannot be read): the bridge
    then shows no volts and starts anyway (Codex r1-r2 P2). Display only, so every content fault is one error."""
    text = Path(path).read_text(encoding="utf-8")
    try:
        return _parse(text, path)
    except ValueError:
        raise
    except Exception as error:  # a YAML constructor's KeyError, an int too large for a float, ...
        raise ValueError(f"{path}: {type(error).__name__}: {error}") from error


def _parse(text: str, path) -> BatteryScale:
    data = yaml.safe_load(text)
    if not isinstance(data, dict) or data.get("schema") != "battery/1":
        raise ValueError(f"{path}: not a battery/1 file")
    ratio, vref, full_f = (float(data[k]) for k in ("divider_ratio", "adc_vref_v", "adc_full_scale"))
    if not all(math.isfinite(x) for x in (ratio, vref, full_f)) or full_f != int(full_f):
        raise ValueError(f"{path}: finite numbers and a whole adc_full_scale are required")
    full = int(full_f)
    if not (ratio >= 1.0 and vref > 0.0 and full > 0):
        raise ValueError(f"{path}: divider_ratio >= 1, adc_vref_v > 0 and adc_full_scale > 0 are required")
    provenance = data.get("provenance")
    measured = provenance.get("measured") if isinstance(provenance, dict) else None
    if not isinstance(measured, bool):
        raise ValueError(f"{path}: provenance.measured must be true or false")
    low = data.get("low_v")
    if low is not None and not (isinstance(low, (int, float)) and not isinstance(low, bool) and math.isfinite(low)
                                and low > 0.0):
        raise ValueError(f"{path}: low_v must be a number of volts or null")
    return BatteryScale(ratio, vref, full, measured, None if low is None else float(low))


def battery_volts(raw: int | None, scale: BatteryScale) -> float | None:
    """Volts at the battery, or None when the board gave no reading (a 109-byte STATE, or 0: no average yet)."""
    if raw is None or raw <= 0:
        return None
    volts = raw / scale.adc_full_scale * scale.adc_vref_v * scale.divider_ratio
    return volts if math.isfinite(volts) else None  # Codex r2 P2: inf would drop the whole console message


def battery_view(raw: int | None, scale: BatteryScale | None) -> dict:
    """The console's ``battery`` field: volts (None: no value), whether the scale was measured, and the low line."""
    return {"low_v": None if scale is None else scale.low_v, "v": None if scale is None else battery_volts(raw, scale), "raw": raw,
            "measured": bool(scale.measured) if scale is not None else False}
