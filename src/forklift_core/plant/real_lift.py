"""The ``lift`` section of config/real/vehicle.yaml (lift multi-turn plan 2.7).

The section feeds the firmware's generated header (``FW_LIFT_*``) and the vehicle calibration ID. A missing or null
section is the provisional one below with nothing measured, so every config hashes a normalised section (plan 2.7:
every existing calibration ID changes once). ``lift_build_flags`` is the one rule both the header generator and the
host use for ``FW_LIFT_MEASURED`` / ``FW_LIFT_OPERATING`` -- the host never reads those back from the board.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

KTH_COUNTS = 4096
STEP_WINDOW_COUNTS = 2048  # half a turn: the unwrap's own limit
STEP_BUDGET_COUNTS = 1536  # plan 2.3: the movement a gap may hold, 2048 less the judging margin 512
FLOOR_PHASE_TOL_MAX = 512
HOME_PROFILES_MAX = 4
HOME_CAP_MAX_E4 = 800  # home_cap_max 0.08 (plan 3.3)
HOME_ILIM_MAX_MA = 1500  # home_ilim_max_ma (plan 3.3)
# the items FW_LIFT_MEASURED needs measured (plan 2.7)
MEASURED_ITEMS = ("turns_per_m", "count_sign", "duty_sign", "travel_m", "max_motor_rps", "home_current_separation")
# the items the multi-turn lift position and PI need measured (lift L2a-1, lead decision 2026-12-08): the firmware
# compiles it in only then (FW_LIFT_MULTITURN), every other image keeps the single-turn lift byte for byte
MULTITURN_ITEMS = ("turns_per_m", "count_sign", "duty_sign", "travel_m")
EXCEPTION_DECISION = "skip_floor_phase_check"
_EXCEPTION_KEYS = {"decision", "lift_fingerprint", "residual_risk_accepted", "approved_by"}

_PROV_KEYS = {"source", "measured", "until"}
_PROVISIONAL = {"source": "lift_plan_2026_12_03_provisional", "measured": False, "until": "S3"}
_VALUE_ITEMS = ("turns_per_m", "count_sign", "duty_sign", "travel_m", "max_motor_rps", "max_duty_e4", "gap_us",
                "step_per_ms", "zero_near", "bundle_max_us", "home_bottom_a_min", "home_profiles")
BUNDLE_MAX_LIMIT_US = 499  # two reads leave a positive lower bound of a 1 kHz interval (plan 2.2, Codex lift r23)
_ITEMS = (*_VALUE_ITEMS, "home_current_separation", "floor_phase", "floor_phase_tol", "calibration_id",
          "operating_exception")
# plan 2.7's provisional values (FW_LIFT_COUNTS_PER_M takes turns_per_m 4, the HIL model's figure)
PROVISIONAL_VALUES = {
    "turns_per_m": 4.0,
    "count_sign": 1,
    "duty_sign": 1,
    "travel_m": [-0.01, 0.25],
    "max_motor_rps": 125.0,
    "max_duty_e4": 2000,
    "gap_us": 3000,
    "step_per_ms": 512,
    "zero_near": 512,
    "bundle_max_us": 200,
    "home_bottom_a_min": 0.3,
    "home_profiles": [],
}


def _prov(entry, name: str) -> dict:
    prov = entry.get("provenance") if isinstance(entry, dict) else None
    if not isinstance(prov, dict) or set(prov) != _PROV_KEYS or not isinstance(prov["measured"], bool) \
            or not isinstance(prov["source"], str) or not prov["source"]:
        raise ValueError(f"lift.{name} needs provenance with exactly {sorted(_PROV_KEYS)}")
    return dict(prov)


def _int(value, name: str, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not lo <= value <= hi:
        raise ValueError(f"lift.{name} must be an integer in [{lo}, {hi}]")
    return value


def _real(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"lift.{name} must be a positive number")
    return float(value)


def _sign(value, name: str) -> int:
    if isinstance(value, bool) or value not in (1, -1):
        raise ValueError(f"lift.{name} must be 1 or -1")
    return int(value)


def _check_value(name: str, v):
    if name == "turns_per_m":
        return _real(v, name)
    if name in ("count_sign", "duty_sign"):
        return _sign(v, name)
    if name == "travel_m":
        if not isinstance(v, list) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float))
                                                         or not math.isfinite(x) for x in v) or not v[0] < v[1]:
            raise ValueError("lift.travel_m must be [min, max] with min < max")
        return [float(v[0]), float(v[1])]
    if name == "max_motor_rps":
        return _real(v, name)
    if name == "max_duty_e4":
        return _int(v, name, 1, 10000)
    if name == "gap_us":
        return _int(v, name, 1, 65535)
    if name == "step_per_ms":
        return _int(v, name, 1, 65535)
    if name == "zero_near":
        return _int(v, name, 0, STEP_WINDOW_COUNTS - 1)
    if name == "bundle_max_us":
        return _int(v, name, 1, BUNDLE_MAX_LIMIT_US)
    if name == "home_bottom_a_min":
        return _real(v, name)
    if name == "home_profiles":
        if not isinstance(v, list) or len(v) > HOME_PROFILES_MAX:
            raise ValueError(f"lift.home_profiles must be a list of at most {HOME_PROFILES_MAX} [cap_e4, ilim_ma]")
        out = []
        for i, p in enumerate(v):
            if not isinstance(p, list) or len(p) != 2:
                raise ValueError(f"lift.home_profiles[{i}] must be [cap_e4, ilim_ma]")
            pair = [_int(p[0], f"home_profiles[{i}].cap_e4", 1, HOME_CAP_MAX_E4),
                    _int(p[1], f"home_profiles[{i}].ilim_ma", 1, HOME_ILIM_MAX_MA)]
            if pair in out:
                raise ValueError(f"lift.home_profiles[{i}] repeats an earlier pair")
            out.append(pair)
        return out
    raise AssertionError(name)


@dataclass(frozen=True)
class LiftConfig:
    """The normalised section: ``section`` is what the calibration ID hashes (plain JSON types only)."""

    section: dict

    def value(self, name: str):
        return self.section[name]["value"]

    def measured(self, name: str) -> bool:
        return self.section[name]["provenance"]["measured"]

    @property
    def counts_per_m(self) -> float:
        return KTH_COUNTS * self.value("turns_per_m")

    def height_counts_per_m(self) -> float | None:
        """Lift L2a-1 (plan 2.8): STATE counts per metre of fork rise, signed by ``count_sign`` -- what the 4b and
        inside-FREE gates divide a modular count difference by (``inside_free_gate.count_height_m``); None while
        ``turns_per_m`` is unmeasured (the gates then refuse, as before)."""
        if not self.measured("turns_per_m"):
            return None
        return float(self.counts_per_m) * (1.0 if int(self.value("count_sign")) >= 0 else -1.0)

    @property
    def fingerprint(self) -> str:
        """lift_fingerprint (plan 2.7): the normalised section without operating_exception, full SHA-256."""
        rest = {k: v for k, v in self.section.items() if k != "operating_exception"}
        return hashlib.sha256(_canonical(rest).encode()).hexdigest()


def _canonical(obj) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False, ensure_ascii=False)


def provisional_section() -> dict:
    sec: dict = {k: {"value": v if not isinstance(v, list) else list(v), "provenance": dict(_PROVISIONAL)}
                 for k, v in PROVISIONAL_VALUES.items()}
    sec["home_current_separation"] = {"provenance": dict(_PROVISIONAL)}
    sec["floor_phase"] = {"value": None, "provenance": dict(_PROVISIONAL)}
    sec["floor_phase_tol"] = {"value": None, "provenance": dict(_PROVISIONAL)}
    sec["calibration_id"] = None
    sec["operating_exception"] = None
    return sec


def lift_from_mapping(data) -> LiftConfig:
    """vehicle.yaml's ``lift`` (absent or None: the provisional section)."""
    if data is None:
        return LiftConfig(provisional_section())
    if not isinstance(data, dict) or set(data) != set(_ITEMS):
        raise ValueError(f"lift must hold exactly {sorted(_ITEMS)} (or be null)")
    sec: dict = {}
    for name in _VALUE_ITEMS:
        e = data[name]
        if not isinstance(e, dict) or set(e) != {"value", "provenance"}:
            raise ValueError(f"lift.{name} must hold value and provenance")
        sec[name] = {"value": _check_value(name, e["value"]), "provenance": _prov(e, name)}
    e = data["home_current_separation"]
    if not isinstance(e, dict) or set(e) != {"provenance"}:
        raise ValueError("lift.home_current_separation must hold provenance (the record it points at)")
    sec["home_current_separation"] = {"provenance": _prov(e, "home_current_separation")}
    for name, hi in (("floor_phase", KTH_COUNTS - 1), ("floor_phase_tol", FLOOR_PHASE_TOL_MAX)):
        e = data[name]
        if not isinstance(e, dict) or set(e) != {"value", "provenance"}:
            raise ValueError(f"lift.{name} must hold value and provenance")
        v = None if e["value"] is None else _int(e["value"], name, 0, hi)
        sec[name] = {"value": v, "provenance": _prov(e, name)}
    cid = data["calibration_id"]
    if cid is not None and (not isinstance(cid, str) or not cid):
        raise ValueError("lift.calibration_id must be a non-empty string or null")
    sec["calibration_id"] = cid
    ex = data["operating_exception"]
    if ex is not None:
        if not isinstance(ex, dict) or set(ex) != {"record", "sha256"} or not isinstance(ex["record"], str) \
                or not isinstance(ex["sha256"], str) or not re.fullmatch(r"[0-9a-f]{64}", ex["sha256"]):
            raise ValueError("lift.operating_exception must be null or {record: <path>, sha256: <64 hex>}")
        rec = Path(ex["record"])
        if rec.is_absolute() or ".." in rec.parts or not ex["record"]:
            raise ValueError("lift.operating_exception.record must be a path inside the repository")
        ex = {"record": ex["record"], "sha256": ex["sha256"]}
    sec["operating_exception"] = ex
    cfg = LiftConfig(sec)
    _check_bounds(cfg)
    if lift_multiturn(cfg):
        lo, hi = cfg.value("travel_m")
        if not (lo <= 0.0 < hi):
            # the multi-turn lift's 0 m is the forks at power-on, the floor: a range not holding it faults the first
            # trusted count on the board (drive_config_valid refuses it too; Codex L2a impl r4 P2-1)
            raise ValueError("lift.travel_m must hold 0 m (min <= 0 < max) on a multi-turn lift: 0 m is the forks "
                             "at power-on")
    return cfg


def _check_bounds(cfg: LiftConfig) -> None:
    """The counter's budget (plan 2.3): a step inside the gap stays within 1536 counts, and within half a turn less
    the zero band where that is narrower (Codex lift r18 P2-3)."""
    window = min(STEP_BUDGET_COUNTS, STEP_WINDOW_COUNTS - cfg.value("zero_near"))
    gap_ms = cfg.value("gap_us") / 1000.0
    if cfg.value("step_per_ms") * gap_ms > window:
        raise ValueError(f"lift: step_per_ms x gap_us/1000 must stay within {window} counts")
    if cfg.value("max_motor_rps") * KTH_COUNTS * cfg.value("gap_us") / 1e6 > window:
        raise ValueError(f"lift: max_motor_rps x gap_us x 4096 must stay within {window} counts")
    if 2 * cfg.value("bundle_max_us") >= cfg.value("gap_us"):
        raise ValueError("lift: two reads of bundle_max_us must leave a positive part of gap_us")


def _circular(a: int, b: int) -> int:
    d = (a - b) % KTH_COUNTS
    return min(d, KTH_COUNTS - d)


def phase_ok(cfg: LiftConfig) -> bool:
    phase, tol = cfg.value("floor_phase"), cfg.value("floor_phase_tol")
    if phase is None or tol is None or not cfg.measured("floor_phase") or not cfg.measured("floor_phase_tol"):
        return False
    return tol <= FLOOR_PHASE_TOL_MAX and _circular(phase, 0) > tol + cfg.value("zero_near")


class LiftBuildFlags(NamedTuple):
    measured: bool  # FW_LIFT_MEASURED: homing opens (C11-a measurement)
    operating: bool  # FW_LIFT_OPERATING: the operating image
    phase_check: bool  # FW_LIFT_PHASE_CHECK: homing's check 4 (floor phase) runs -- apart from the values' presence


def _front_matter(text: str):
    """The record's leading YAML block between two '---' lines, or None. A key written twice in any mapping is an
    error: safe_load keeps the last value, so a forbidding line followed by an approving one would approve (Codex lift
    r20 P1)."""
    import yaml

    class _Unique(yaml.SafeLoader):
        pass

    def _mapping(loader, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = loader.construct_object(key_node, deep=True)
            try:
                if key in seen:
                    raise ValueError(f"lift.operating_exception: the record's front matter repeats {key!r}")
                seen.add(key)
            except TypeError:
                raise ValueError("lift.operating_exception: the record's front matter has an unhashable key") from None
        return loader.construct_mapping(node, deep=deep)

    _Unique.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)
    lines = text.splitlines()
    if not lines or lines[0].strip() != "---":
        return None
    try:
        end = next(i for i in range(1, len(lines)) if lines[i].strip() == "---")
    except StopIteration:
        return None
    try:
        return yaml.load("\n".join(lines[1:end]), Loader=_Unique)  # noqa: S506 -- a SafeLoader subclass
    except yaml.YAMLError:
        return None


def phase_exception(cfg: LiftConfig, repo_root: Path) -> bool:
    """False with no exception named; True when the named record approves skipping the phase check for exactly this
    section. A named record that does not (missing, edited after its hash, another section, any other decision) is
    an error, never a quiet False -- so one calibration ID can only build one way (Codex lift r19 P1, P2-1).

    The approval is the record's front matter, read as fields, never phrases in its prose:
    ---
    lift_operating_exception:
      decision: skip_floor_phase_check
      lift_fingerprint: <this section's lift_fingerprint>
      residual_risk_accepted: true
      approved_by: <who>
    ---
    """
    ex = cfg.section["operating_exception"]
    if ex is None:
        return False
    root = Path(repo_root).resolve()
    path = (root / ex["record"]).resolve()
    if root not in path.parents or not path.is_file():
        raise ValueError(f"lift.operating_exception: no record {ex['record']} in the repository")
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != ex["sha256"]:
        raise ValueError(f"lift.operating_exception: {ex['record']} does not hash to the sha256 written")
    meta = _front_matter(raw.decode("utf-8", errors="replace"))
    rec = meta.get("lift_operating_exception") if isinstance(meta, dict) else None
    if not isinstance(rec, dict) or set(rec) != _EXCEPTION_KEYS:
        raise ValueError(f"lift.operating_exception: {ex['record']} needs front matter lift_operating_exception with "
                         f"exactly {sorted(_EXCEPTION_KEYS)}")
    if rec["decision"] != EXCEPTION_DECISION:
        raise ValueError(f"lift.operating_exception: the record decides {rec['decision']!r}, not "
                         f"{EXCEPTION_DECISION!r}")
    if rec["lift_fingerprint"] != cfg.fingerprint:
        raise ValueError("lift.operating_exception: the record names another lift section (lift_fingerprint)")
    if rec["residual_risk_accepted"] is not True:
        raise ValueError("lift.operating_exception: the record must accept the residual risk (plan 3.3)")
    if not isinstance(rec["approved_by"], str) or not rec["approved_by"].strip():
        raise ValueError("lift.operating_exception: the record must name who approved it")
    return True


def lift_build_flags(cfg: LiftConfig, repo_root: Path) -> LiftBuildFlags:
    """Plan 2.7: MEASURED, OPERATING and whether homing's phase check runs. Raises when a named exception does not
    hold (see phase_exception) -- the header generator then refuses to build and the host refuses the config."""
    measured = all(cfg.measured(k) for k in MEASURED_ITEMS)
    checked = phase_ok(cfg)
    excepted = phase_exception(cfg, repo_root)
    return LiftBuildFlags(measured, measured and (checked or excepted), checked)


def lift_multiturn(cfg: LiftConfig) -> bool:
    """Lift L2a-1: FW_LIFT_MULTITURN -- turns_per_m, count_sign, duty_sign and travel_m all measured. The board build
    compiles the multi-turn lift in only then; the host reads the same rule (C11's calibration binding, the teleop's
    DEGRADE lowering)."""
    return all(cfg.measured(k) for k in MULTITURN_ITEMS)
