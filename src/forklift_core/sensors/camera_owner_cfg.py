"""``config/real/camera_owner.yaml`` and the frame ring's per-stream bounds (P3 design 2.2, 2.5; 5b-1).

``profile_sha256(facts)`` is the opened capture's fingerprint (design 2.1): what was actually opened, after the start
-- every stream's profile, the device's serial, firmware, USB and backend, every sensor option as read back,
librealsense, the host machine and the container image -- as canonical JSON. One option read back differently is
another fingerprint.

The ring gets a bound only for the capture it was approved on: ``depth_bound_ns`` needs ``depth.yaml timing``'s
bound with its six ``applies_to`` keys equal to the opened depth capture **and** this file's
``concurrent_applies_to`` naming both the opened fingerprint and the very depth timing block it was reviewed with
(``depth_timing_sha256``); ``color_bound_ns`` needs this file's colour bound with ``applies_to.profile_sha256`` equal
to the opened fingerprint. Otherwise None: the stream is diagnostic only. ``depth.yaml``'s own rules are unchanged."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import yaml

CAMERA_OWNER_YAML = Path(__file__).resolve().parents[3] / "config" / "real" / "camera_owner.yaml"
SCHEMA = "camera_owner/1"
TOP_KEYS = frozenset({"schema", "color", "concurrent_applies_to", "color_pair_max_s", "ring_capacity", "queue_max"})
COLOR_KEYS = frozenset({"width", "height", "fps", "format", "timing"})
COLOR_OPTIONAL = frozenset({"enabled"})  # 5b-2a; absent (a 5b-1 file) means off
TIMING_KEYS = frozenset({"delay_bound_s", "measured", "basis", "decision_id", "basis_doc", "applies_to"})
BASES = ("measured", "engineering")
FACT_KEYS = frozenset({"streams", "device", "options", "librealsense", "host", "image"})
DEPTH_APPLIES = ("serial", "firmware", "usb", "backend", "profile", "settings_sha256")


@dataclass(frozen=True)
class CameraOwnerConfig:
    color: dict  # width, height, fps, format
    color_timing: dict  # delay_bound_s, measured, basis, decision_id, basis_doc, applies_to
    concurrent_applies_to: dict | None  # {profile_sha256, depth_timing_sha256}
    color_pair_max_s: float
    ring_capacity: int
    queue_max: int
    color_enabled: bool = False  # both owner entry points open colour from this (5b-2a)


def _pos_int(v, name):
    if isinstance(v, bool) or not isinstance(v, int) or v <= 0:
        raise ValueError(f"camera owner config: {name}")
    return v


def _pos(v, name, *, allow_none=False):
    if v is None and allow_none:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or v <= 0:
        raise ValueError(f"camera owner config: {name}")
    return float(v)


def _hex64(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v)


def camera_owner_from(raw) -> CameraOwnerConfig:
    if not isinstance(raw, dict) or raw.get("schema") != SCHEMA:
        raise ValueError("camera owner config: schema")
    if set(raw) != TOP_KEYS:
        raise ValueError(f"camera owner config: keys must be exactly {sorted(TOP_KEYS)}")
    c = raw["color"]
    if not isinstance(c, dict) or not COLOR_KEYS <= set(c) <= COLOR_KEYS | COLOR_OPTIONAL:
        raise ValueError(f"camera owner config: color keys must be exactly {sorted(COLOR_KEYS)} "
                         f"(optionally {sorted(COLOR_OPTIONAL)})")
    enabled = c.get("enabled", False)
    if not isinstance(enabled, bool):
        raise ValueError("camera owner config: color.enabled must be true or false")
    color = {k: _pos_int(c[k], f"color.{k}") for k in ("width", "height", "fps")}
    if not isinstance(c["format"], str) or not c["format"]:
        raise ValueError("camera owner config: color.format")
    color["format"] = c["format"]
    t = c["timing"]
    if not isinstance(t, dict) or set(t) != TIMING_KEYS:
        raise ValueError(f"camera owner config: color.timing keys must be exactly {sorted(TIMING_KEYS)}")
    bound = _pos(t["delay_bound_s"], "color.timing.delay_bound_s", allow_none=True)
    basis = t["basis"]
    if basis is not None and basis not in BASES:
        raise ValueError(f"camera owner config: color.timing.basis must be one of {BASES} or null")
    if (basis is None) != (bound is None):
        raise ValueError("camera owner config: color.timing.delay_bound_s and basis go together")
    if t["measured"] is True and basis != "measured":
        raise ValueError("camera owner config: color.timing.measured needs basis measured")
    if basis is not None:
        if basis == "engineering" and not (t["decision_id"] and t["basis_doc"]):
            raise ValueError("camera owner config: an engineering basis needs color.timing.decision_id and basis_doc")
        a = t["applies_to"]
        if not isinstance(a, dict) or set(a) != {"profile_sha256"} or not _hex64(a["profile_sha256"]):
            raise ValueError("camera owner config: color.timing.applies_to must be exactly {profile_sha256}")
    conc = raw["concurrent_applies_to"]
    if conc is not None and not (isinstance(conc, dict) and set(conc) == {"profile_sha256", "depth_timing_sha256"}
                                 and all(_hex64(v) for v in conc.values())):
        raise ValueError("camera owner config: concurrent_applies_to must be null or exactly "
                         "{profile_sha256, depth_timing_sha256} as sha256 hex")
    pair = raw["color_pair_max_s"]
    if isinstance(pair, bool) or not isinstance(pair, (int, float)) or not math.isfinite(float(pair)) or pair <= 0:
        raise ValueError("camera owner config: color_pair_max_s")
    return CameraOwnerConfig(color=color, color_timing=dict(t, delay_bound_s=bound),
                             concurrent_applies_to=None if conc is None else dict(conc),
                             color_pair_max_s=float(pair), ring_capacity=_pos_int(raw["ring_capacity"], "ring_capacity"),
                             queue_max=_pos_int(raw["queue_max"], "queue_max"), color_enabled=enabled)


def load_camera_owner(path: str | Path = CAMERA_OWNER_YAML) -> CameraOwnerConfig | None:
    """The file's config, or None when it does not exist (an older checkout: the ring stays diagnostic)."""
    p = Path(path)
    if not p.exists():
        return None
    return camera_owner_from(yaml.safe_load(p.read_text(encoding="utf-8")))


def _canon(doc) -> str:
    return json.dumps(doc, sort_keys=True, separators=(",", ":"), allow_nan=False)


def profile_sha256(facts: dict) -> str:
    missing = FACT_KEYS - set(facts or {})
    if missing:
        raise ValueError(f"camera owner: the capture's fingerprint needs {sorted(missing)}")
    return hashlib.sha256(_canon({k: facts[k] for k in sorted(FACT_KEYS)}).encode("utf-8")).hexdigest()


def depth_timing_sha256(depth_cfg) -> str:
    """The depth.yaml timing block a concurrent approval was reviewed with: bound, measured, basis, decision,
    document and applies_to."""
    doc = {"delay_bound_s": depth_cfg.delay_bound_s, "measured": bool(depth_cfg.measured),
           "basis": depth_cfg.timing_basis, "decision_id": depth_cfg.timing_decision,
           "basis_doc": depth_cfg.timing_doc, "applies_to": [list(x) for x in depth_cfg.applies_to]}
    return hashlib.sha256(_canon(doc).encode("utf-8")).hexdigest()


def depth_bound_ns(depth_cfg, owner: CameraOwnerConfig | None, capture: dict, profile: str) -> int | None:
    """The ring's depth bound for the opened capture (``capture``: the six depth.yaml applies_to facts), or None."""
    if owner is None or owner.concurrent_applies_to is None or depth_cfg.delay_bound_s is None:
        return None
    if depth_cfg.timing_basis is None or dict(depth_cfg.applies_to) != {k: capture.get(k) for k in DEPTH_APPLIES}:
        return None
    conc = owner.concurrent_applies_to
    if conc["profile_sha256"] != profile or conc["depth_timing_sha256"] != depth_timing_sha256(depth_cfg):
        return None
    return int(round(depth_cfg.delay_bound_s * 1e9))


def color_bound_ns(owner: CameraOwnerConfig | None, profile: str) -> int | None:
    if owner is None or owner.color_timing["delay_bound_s"] is None:
        return None
    if (owner.color_timing.get("applies_to") or {}).get("profile_sha256") != profile:
        return None
    return int(round(owner.color_timing["delay_bound_s"] * 1e9))


__all__ = ["CAMERA_OWNER_YAML", "CameraOwnerConfig", "DEPTH_APPLIES", "FACT_KEYS", "camera_owner_from",
           "color_bound_ns", "depth_bound_ns", "depth_timing_sha256", "load_camera_owner", "profile_sha256"]
