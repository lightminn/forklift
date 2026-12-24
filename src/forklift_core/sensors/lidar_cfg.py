"""The real A2M12's one source for mount, self mask and timing bounds, and its scan -> layer conversion (PR 7 design
4, 7a-1; config/real/lidar.yaml).

``to_layer_scan`` turns a ``scan_feed.RealScan`` into the obstacle layer's ``real_layer.RealScan`` only when the
scan's acquisition can be bounded: the SDK's first-sample time (on the host monotonic clock, carried by the adapter
as ``first_beam_mono_ns``) with an error bound ``frame_bound`` allows for this very frame. Without both the scan stays
diagnostic -- the driver stamp is taken before a buffered scan is fetched and is not an acquisition time (2026-11-12
design 1.1).

``frame_bound`` (7a-3, plan 2026-11-26 3 and 9) is the one judgement the layer and the SLAM path share: the bound
applies to a frame only when the frame is stamped at the SDK's byte arrival (``sdk_first_sample_rx``, patch 0002),
``lidar.yaml``'s ``timing.basis`` is ``measured`` or ``engineering`` with its decision id and basis document (never
called measured: the lead's 2026-11-26 decision), and the facts of the source that actually ran -- carried by the
adapter in the frame itself -- equal ``timing.applies_to``. With the bound:

- first beam ``[Flo, Fhi]`` and last beam ``[Elo, Ehi]`` (the beam spacing ``time_increment``);
- the layer gets ``first_s = Flo`` (pose and FREE age, conservative), ``last_s = Ehi`` (the odometry history must
  reach it) and ``deadline_last_s = Elo`` (the layer deadline ``+ B``);
- a scan with ``Ehi - Flo`` over the nominal period is refused for the layer: the stop model counts
  ``scan_period_s + B`` from the first beam (Codex PR 7 design round 4 P2-1);
- an invalid range (NaN: the driver's zero, out of range) is never free (``valid`` False) -- the HIL rule that a
  no-return is a valid far reading does not apply here (Codex round 1 P2-6).
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

__all__ = ["APPLIES_KEYS", "BASES", "FRAME_DEFECTS", "LidarConfig", "LIDAR_YAML", "NO_RETURN_RULE", "NoReturnPolicy",
           "RX_STAMP", "band_limit_m", "frame_bound", "load_lidar_config", "no_return_binding_refusal",
           "no_return_promotion", "nominal_body_outline", "policy_head", "run_no_return_policy", "self_hit_mask",
           "source_facts", "to_layer_scan", "with_no_return_policy"]

LIDAR_YAML = Path(__file__).resolve().parents[3] / "config" / "real" / "lidar.yaml"

# bundle 5a (Codex plan r1-r3): the reasons that are a defect of this one frame of a stream still bound to its source and
# clock -- real_sources drops that frame alone (no boundary, no feed generation). Every other reason is a boundary.
FRAME_DEFECTS = frozenset({"no_acquisition_time", "no_beam_timing", "scan_too_long"})

RX_STAMP = "sdk_first_sample_rx"  # patch 0002: the SDK's sample times from the receive thread's byte arrival
BASES = ("measured", "engineering")  # timing.basis: what the bound rests on (null: no bound)
# the source facts a bound is tied to (plan 3): the image that ran (its ID, not its tag), the USB adapter (udev
# vendor:product:serial), the host, and what the SDK chose (scan_sdk_info: answer type, sample period, baud rate)
APPLIES_KEYS = ("image_id", "usb", "host", "ans_type", "sample_period_us", "baudrate")

# bundle 5b (docs/plans/2026-12-06-scan-intake-5b-no-return.md 3-5): the rule a no-return beam is cleared by, named so a
# record binds it and a replay of another rule refuses
NO_RETURN_RULE = "nr1-sector20-edge1-pad1-v2"  # v2: a beam at a sector's edge is cleared when both sides are open


@dataclass(frozen=True)
class NoReturnPolicy:
    """When a real no-return beam (``scan_feed.RealScan.no_return``) is cleared, and how far (plan 3-4).

    ``clear_m``: the clear length (sensor origin); ``ring_m``: the mount ring (A2M12 minimum range + margin) whose
    segment must lie in the nominal body outline ``body`` = (x_min, x_max, half width), rear-axle frame, for a direction
    to clear at all; ``mount_xy_yaw``: the LiDAR mount (rear-axle frame, yaw rad); ``sector_deg`` from
    ``sector_base_deg``: the guard's sectors (vehicle bearing) -- a sector opens when this scan holds a finite return
    at or past ``range_min_m`` in it, outside the widened self mask and more than ``edge_deg`` + one slot from its
    edges; ``mask_pad_deg`` + one slot: the self mask's widening (the driver duplicates a sample over one degree)."""

    clear_m: float
    ring_m: float
    range_min_m: float
    body: tuple
    mount_xy_yaw: tuple
    sector_deg: float = 20.0
    sector_base_deg: float = -180.0
    edge_deg: float = 1.0
    mask_pad_deg: float = 1.0
    mount_measured: bool = False
    rule: str = NO_RETURN_RULE

    def __post_init__(self):
        for name in ("clear_m", "ring_m", "range_min_m", "edge_deg", "mask_pad_deg"):
            v = float(getattr(self, name))
            if not math.isfinite(v) or v < 0:
                raise ValueError(f"no-return policy: {name} must be finite and >= 0, got {v!r}")
        w = float(self.sector_deg)
        if not (math.isfinite(w) and w > 0 and abs(360.0 / w - round(360.0 / w)) < 1e-9):
            raise ValueError(f"no-return policy: sector_deg must divide 360, got {w!r}")
        x0, x1, hw = (float(v) for v in self.body)
        if not all(math.isfinite(v) for v in (x0, x1, hw)) or x1 <= x0 or hw <= 0:
            raise ValueError(f"no-return policy: body must be (x_min < x_max, half width > 0), got {self.body!r}")
        if len(self.mount_xy_yaw) != 3 or not all(math.isfinite(float(v)) for v in self.mount_xy_yaw):
            raise ValueError(f"no-return policy: mount_xy_yaw must be three finite numbers, got {self.mount_xy_yaw!r}")

    def ring_ok(self, angles) -> np.ndarray:
        """Per sensor-frame angle: the mount ring's segment in that direction lies inside the body outline (the mount
        itself inside it); the outline is convex, so the segment's end decides."""
        x, y, yaw = (float(v) for v in self.mount_xy_yaw)
        x0, x1, hw = (float(v) for v in self.body)
        th = np.asarray(angles, dtype=float) + yaw
        ex, ey = x + self.ring_m * np.cos(th), y + self.ring_m * np.sin(th)
        inside = x0 <= x <= x1 and abs(y) <= hw
        return inside & (ex >= x0) & (ex <= x1) & (np.abs(ey) <= hw)

    def describe(self) -> dict:
        """What a run record binds (plan 5): every number the promotion reads, and the rule's name."""
        return {"rule": self.rule, "clear_m": float(self.clear_m), "ring_m": float(self.ring_m),
                "range_min_m": float(self.range_min_m), "body": [float(v) for v in self.body],
                "mount_xy_yaw": [float(v) for v in self.mount_xy_yaw], "sector_deg": float(self.sector_deg),
                "sector_base_deg": float(self.sector_base_deg), "edge_deg": float(self.edge_deg),
                "mask_pad_deg": float(self.mask_pad_deg), "mount_measured": bool(self.mount_measured)}


@dataclass(frozen=True)
class LidarConfig:
    mount: tuple[float, float, float, float]  # x, y, z (m, rear-axle frame), yaw (rad)
    mount_measured: bool
    mask_rad: tuple[tuple[float, float], ...]  # sensor-frame intervals the truck's body hides
    limit_m: float  # per-beam height-band range limit (band_half_m / sin(max_tilt))
    scan_period_s: float
    first_beam_err_s: float | None  # None: no bound yet -> every scan diagnostic
    timing_basis: str | None = None  # None, "measured" or "engineering" (never written as measured: lead 2026-11-26)
    timing_decision: str | None = None  # engineering: the lead's exception decision id
    timing_doc: str | None = None  # engineering: the document that states the assumptions
    applies_to: tuple = ()  # ((key, value), ...) sorted: the source facts the bound was taken on
    # bundle 5b: lidar.yaml no_return (clear length, ring margin; 0: no clearing), and the policy the run assembly
    # builds from them with the body outline and the layer's minimum range (``with_no_return_policy``); None: none
    no_return_clear_m: float = 0.0
    no_return_ring_margin_m: float = 0.0
    no_return: NoReturnPolicy | None = None
    # 2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md): lidar.yaml scan_mode -- the sllidar_node mode
    # the launcher runs -- and what that mode's scan_sdk_info should show (scan_modes: ans_type, sample_period_us;
    # public figures, not our device's). None: a file without the key (test fixtures; the launcher refuses it)
    scan_mode: str | None = None
    scan_mode_facts: tuple = ()  # ((key, value), ...) sorted, like applies_to

    @property
    def bound_usable(self) -> bool:
        """The bound exists and rests on a measurement, or on an engineering estimate with its decision id and basis
        document; and it names the source it holds for."""
        if self.first_beam_err_s is None or self.timing_basis not in BASES:
            return False
        if self.timing_basis == "engineering" and not (str(self.timing_decision or "").strip()
                                                       and str(self.timing_doc or "").strip()):
            return False
        return {k for k, _ in self.applies_to} == set(APPLIES_KEYS)


def band_limit_m(max_tilt_deg: float, band_half_m: float) -> float:
    """The range within which a beam tilted at most ``max_tilt_deg`` stays inside +-``band_half_m`` of the mount
    height (the teleop bridge's rule)."""
    tilt = math.radians(float(max_tilt_deg))
    return float(band_half_m) / math.sin(tilt) if tilt > 0 else math.inf


def self_hit_mask(angles: np.ndarray, mask_rad) -> np.ndarray:
    """Beams whose (wrapped) angle falls in any masked interval -- the truck's own returns."""
    a = np.asarray(angles, dtype=float)
    hit = np.zeros(a.shape, dtype=bool)
    wrapped = np.arctan2(np.sin(a), np.cos(a))
    for lo, hi in mask_rad:
        hit |= (wrapped >= lo) & (wrapped <= hi)
    return hit


def _finite(v, name):
    f = float(v)
    if not math.isfinite(f):
        raise ValueError(f"lidar config: {name} must be finite")
    return f


# the LiDAR's USB adapter as tools/ros2_dev.sh names it (④a Task 2): vendor:product:serial, or
# vendor:product:path=<udev ID_PATH> for an adapter without a serial or one named by its /dev/serial/by-path link
USB_FACT = re.compile(r"^[0-9a-f]{4}:[0-9a-f]{4}:(path=[A-Za-z0-9._:+-]+|[A-Za-z0-9._-]+)$")


def _fact_ok(key: str, v) -> bool:
    if key == "usb":
        return isinstance(v, str) and USB_FACT.fullmatch(v) is not None
    if key in ("ans_type", "baudrate"):
        return isinstance(v, int) and not isinstance(v, bool) and v > 0
    if key == "sample_period_us":
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)) and v > 0
    return isinstance(v, str) and bool(v)


def _timing_basis(t: dict, err) -> dict:
    """``timing.basis`` and what it needs (lead 2026-11-26): no bound without a basis, no basis without a bound; an
    engineering basis names its decision and its document; every basis names the source facts it holds for. The old
    ``timing.measured`` is refused, never read as a basis."""
    if "measured" in t:
        raise ValueError("lidar config: timing.measured is replaced by timing.basis (measured | engineering)")
    basis = t.get("basis")
    if basis is None:
        if err is not None:
            raise ValueError("lidar config: timing.first_beam_err_s needs timing.basis")
        return {"timing_basis": None}
    if basis not in BASES:
        raise ValueError(f"lidar config: timing.basis must be one of {BASES} or null")
    if err is None:
        raise ValueError("lidar config: timing.basis needs timing.first_beam_err_s")
    decision, doc = t.get("decision_id"), t.get("basis_doc")
    if basis == "engineering" and not (isinstance(decision, str) and decision.strip() and isinstance(doc, str)
                                       and doc.strip()):  # a blank decision is none (Codex U3e-2 round 2 P2-3)
        raise ValueError("lidar config: an engineering basis needs timing.decision_id and timing.basis_doc")
    applies = t.get("applies_to")
    if not isinstance(applies, dict) or set(applies) != set(APPLIES_KEYS):
        raise ValueError(f"lidar config: timing.applies_to must give exactly {APPLIES_KEYS}")
    for k, v in applies.items():
        if not _fact_ok(k, v):
            raise ValueError(f"lidar config: timing.applies_to.{k} is malformed")
    return {"timing_basis": basis, "timing_decision": decision if isinstance(decision, str) else None,
            "timing_doc": doc if isinstance(doc, str) else None, "applies_to": tuple(sorted(applies.items()))}


def _scan_mode(raw: dict, timing: dict) -> dict:
    """lidar.yaml ``scan_mode`` and its ``scan_modes`` row (2026-12-07 plan 2-4): the mode must be a row, each row an
    answer type and a sample period; a bound's ``applies_to.ans_type`` must be the mode's (a bound taken in one mode is
    never written for another -- frame_bound would only find every frame ``source_mismatch``)."""
    if "scan_mode" not in raw:
        if "scan_modes" in raw:
            raise ValueError("lidar config: scan_modes without scan_mode")
        return {}
    mode, rows = raw["scan_mode"], raw.get("scan_modes")
    if not isinstance(rows, dict) or not rows:
        raise ValueError("lidar config: scan_mode needs a scan_modes table")
    for name, row in rows.items():
        if not (isinstance(name, str) and isinstance(row, dict) and set(row) == {"ans_type", "sample_period_us"}
                and _fact_ok("ans_type", row["ans_type"]) and _fact_ok("sample_period_us", row["sample_period_us"])):
            raise ValueError(f"lidar config: scan_modes.{name} must give ans_type and sample_period_us")
    if not isinstance(mode, str) or mode not in rows:
        raise ValueError(f"lidar config: scan_mode must be one of {sorted(rows)}")
    applies = timing.get("applies_to")
    if isinstance(applies, dict) and "ans_type" in applies and applies["ans_type"] != rows[mode]["ans_type"]:
        raise ValueError(f"lidar config: timing.applies_to.ans_type {applies['ans_type']:#x} is not scan_mode "
                         f"{mode}'s {rows[mode]['ans_type']:#x}" if isinstance(applies["ans_type"], int)
                         else "lidar config: timing.applies_to.ans_type is not the scan_mode's")
    return {"scan_mode": mode, "scan_mode_facts": tuple(sorted(rows[mode].items()))}


def load_lidar_config(path: str | Path = LIDAR_YAML) -> LidarConfig:
    return lidar_config_from(yaml.safe_load(Path(path).read_text(encoding="utf-8")))


def lidar_config_from(raw) -> LidarConfig:
    """The parsed ``lidar.yaml`` (a caller that hashed the bytes it parsed: the judged bytes are the used bytes)."""
    m = raw["mount"]
    xyz = [_finite(v, "mount.xyz") for v in m["xyz"]]
    if len(xyz) != 3:
        raise ValueError("lidar config: mount.xyz takes three numbers")
    mask = []
    for pair in raw.get("self_mask_deg") or []:
        a, b = (_finite(v, "self_mask_deg") for v in pair)
        if not -180.0 <= a <= b <= 180.0:
            raise ValueError("lidar config: self_mask_deg intervals are [a, b] with -180 <= a <= b <= 180")
        mask.append((math.radians(a), math.radians(b)))
    band = raw["height_band"]
    t = raw["timing"]
    err = t.get("first_beam_err_s")
    if err is not None:
        err = _finite(err, "timing.first_beam_err_s")
        if err < 0:
            raise ValueError("lidar config: timing.first_beam_err_s must be >= 0")
    period = _finite(t["scan_period_s"], "timing.scan_period_s")
    if period <= 0:
        raise ValueError("lidar config: timing.scan_period_s must be > 0")
    nr = raw.get("no_return") or {}
    clear = _finite(nr.get("clear_m", 0.0), "no_return.clear_m")
    margin = _finite(nr.get("ring_margin_m", 0.0), "no_return.ring_margin_m")
    if clear < 0 or margin < 0:
        raise ValueError("lidar config: no_return.clear_m and ring_margin_m must be >= 0")
    return LidarConfig(
        no_return_clear_m=clear, no_return_ring_margin_m=margin,
        mount=(xyz[0], xyz[1], xyz[2], math.radians(_finite(m["yaw_deg"], "mount.yaw_deg"))),
        mount_measured=bool(m.get("measured", False)),
        mask_rad=tuple(mask),
        limit_m=band_limit_m(_finite(band["max_tilt_deg"], "max_tilt_deg"), _finite(band["band_half_m"], "band_half_m")),
        scan_period_s=period,
        first_beam_err_s=err,
        **_timing_basis(t, err),
        **_scan_mode(raw, t),
    )


def with_no_return_policy(cfg: LidarConfig, *, body, range_min_m: float) -> LidarConfig:
    """``cfg`` with its no-return policy (plan 4-5): the ring is the layer's minimum range plus lidar.yaml's margin, the
    body the chassis model's nominal outline (x_min, x_max, half width; rear-axle frame). No clear length: none."""
    from dataclasses import replace

    if cfg.no_return_clear_m <= 0:
        return replace(cfg, no_return=None)
    pol = NoReturnPolicy(clear_m=cfg.no_return_clear_m, ring_m=float(range_min_m) + cfg.no_return_ring_margin_m,
                         range_min_m=float(range_min_m), body=tuple(float(v) for v in body),
                         mount_xy_yaw=(cfg.mount[0], cfg.mount[1], cfg.mount[3]), mount_measured=cfg.mount_measured)
    return replace(cfg, no_return=pol)


def nominal_body_outline(chassis: dict) -> tuple:
    """The chassis model's nominal plan outline (x_min, x_max, half width) in the rear-axle frame, forks left out
    (plan 4): rear extent and body front from ``dimensions``, the catalogue's overall width."""
    d, c = chassis["dimensions"], chassis["catalogue"]
    ra = float(d["rear_axle_x_m"])
    return (float(d["rear_extent_x_m"]) - ra, float(d["body_front_x_m"]) - ra, float(c["overall_width_m"]) / 2.0)


def run_no_return_policy(cfg: LidarConfig, *, chassis: dict, layer_cfg: dict) -> LidarConfig:
    """The one rule a run's no-return policy is built by (plan 5): the operating assembly, the observe record's header,
    the real replay and the survey's L4 all call this, with the chassis model's parameters and the layer file."""
    return with_no_return_policy(cfg, body=nominal_body_outline(chassis), range_min_m=float(layer_cfg["range_min_m"]))


def policy_head(cfg: LidarConfig) -> dict:
    """What a record's header binds: the policy's values and rule, with the lidar file's two inputs the promotion also
    reads -- the self mask (sensor-frame intervals, rad) and the height-band limit the clear length is capped by (Codex
    5b impl r1 P2-1); a run with clearing off binds that too (``disabled``), so a key that is absent (an older record)
    is never read as clearing turned off."""
    if cfg.no_return is None:
        return {"rule": NO_RETURN_RULE, "disabled": True}
    return {**cfg.no_return.describe(), "self_mask_rad": [[float(lo), float(hi)] for lo, hi in cfg.mask_rad],
            "band_limit_m": float(cfg.limit_m)}


def no_return_binding_refusal(head, cfg: LidarConfig, *, nr1_frames: int) -> str | None:
    """A replay against the policy its record was made with (plan 5): the record's header policy -- clearing off
    included -- must equal this tree's (``no_return_policy_mismatch``); a record with nr1 frames and no header policy
    is refused (``no_return_policy_missing``); an old record -- no policy, no nr1 frame -- replays with nothing
    promoted."""
    if head is None:
        return "no_return_policy_missing" if nr1_frames > 0 else None
    return None if head == policy_head(cfg) else "no_return_policy_mismatch"


def _widened_mask(angles: np.ndarray, mask_rad, pad: float) -> np.ndarray:
    """``self_hit_mask`` with every interval widened by ``pad`` on both sides, around the +-pi seam as well."""
    widened = []
    for lo, hi in mask_rad:
        for k in (-2 * math.pi, 0.0, 2 * math.pi):
            widened.append((lo - pad + k, hi + pad + k))
    return self_hit_mask(angles, widened)


def no_return_promotion(scan, cfg: LidarConfig) -> tuple[np.ndarray | None, tuple]:
    """(the beams cleared as no-return, the guard's closed sectors that held one) for a real scan (plan 3): a no-return
    beam whose direction the ring allows, outside the widened self mask, in a sector some finite return of this scan
    opens -- and beside a sector edge only when the sector over the edge is open too (the driver may have given the
    beam the slot of its neighbour). (None, ()) without a policy or an nr1 frame."""
    return _no_return_parts(scan, cfg)[:2]


def _no_return_parts(scan, cfg: LidarConfig) -> tuple:
    """``no_return_promotion``'s two, then the vehicle bearing (rad) of every beam without a value that the ring allows
    outside the widened self mask (NaN: any other beam), then every sector no return of this scan opens."""
    pol, nr = cfg.no_return, getattr(scan, "no_return", None)
    if pol is None or nr is None:
        return None, (), None, ()
    a = np.asarray(scan.angles, dtype=float)
    nr = np.asarray(nr, dtype=bool)
    if nr.shape != a.shape:
        return None, (), None, ()
    slot = float(np.median(np.abs(np.diff(a)))) if a.size > 1 else 0.0
    wmask = _widened_mask(a, cfg.mask_rad, math.radians(pol.mask_pad_deg) + slot)
    w, base = math.radians(pol.sector_deg), math.radians(pol.sector_base_deg)
    u = np.mod(a + float(pol.mount_xy_yaw[2]) - base, 2 * math.pi)
    sector = np.minimum(np.floor(u / w).astype(int), int(round(2 * math.pi / w)) - 1)
    edge = np.minimum(u - sector * w, (sector + 1) * w - u)
    away = edge > math.radians(pol.edge_deg) + slot
    r = np.asarray(scan.ranges, dtype=float)
    with np.errstate(invalid="ignore"):
        opener = np.isfinite(r) & (r >= pol.range_min_m) & ~wmask & away
    open_ = np.isin(sector, np.unique(sector[opener]))
    count = int(round(2 * math.pi / w))
    over = np.where(away, sector, np.where(u - sector * w < 0.5 * w, sector - 1, sector + 1) % count)
    open_over = np.isin(over, np.unique(sector[opener]))
    usable = ~wmask & pol.ring_ok(a)
    may = nr & usable
    promote = may & open_ & open_over
    closed = tuple(int(v) for v in np.unique(sector[nr & ~open_]))
    opened = set(np.unique(sector[opener]).tolist())
    shut = tuple(k for k in range(count) if k not in opened)
    return promote, closed, np.where(usable & ~np.isfinite(r), a + float(pol.mount_xy_yaw[2]), np.nan), shut


def source_facts(meta: dict) -> dict | None:
    """The facts of the source a frame came from, flat (the adapter's ``source`` head: launcher facts and, when the
    node's scan_sdk_info for this very start was received, its ``sdk_info``); None without the SDK's part."""
    src = meta.get("source")
    if not isinstance(src, dict) or not isinstance(src.get("sdk_info"), dict):
        return None
    facts = {k: src.get(k) for k in ("image_id", "usb", "host")}
    facts.update({k: src["sdk_info"].get(k) for k in ("ans_type", "sample_period_us", "baudrate")})
    return facts


TAKEN_SOURCE = "taken_source:"


def taken_source_key(scan) -> str:
    """C14 (docs/plans/2026-12-07-c14-jetson-load-check.md): the counter a scan source keeps per frame the layer took --
    ``taken_source:<image_id>|<ans_type>|<ranges>`` from the frame's own source head -- so a run's record says which
    image ran and which range format it gave (the binds ``scan_image`` and ``scan_ranges``), not what was configured."""
    meta = scan.meta if isinstance(getattr(scan, "meta", None), dict) else {}
    src = meta.get("source") if isinstance(meta.get("source"), dict) else {}
    info = src.get("sdk_info") if isinstance(src.get("sdk_info"), dict) else {}
    return f"{TAKEN_SOURCE}{src.get('image_id')}|{info.get('ans_type')}|{info.get('ranges') or 'none'}"


def frame_bound(scan, cfg: LidarConfig) -> tuple[float | None, str | None]:
    """``(first_beam_err_s, None)`` when ``cfg``'s bound holds for this frame, else ``(None, why)``: ``no_time_bound``
    (no usable bound in the config), ``not_arrival_stamped`` (not a patch-0002 frame), ``no_source_facts`` (the frame
    does not say what ran, or not with its run, start and producer generation), ``source_mismatch`` (it ran on something the bound was not taken on). The layer and the
    SLAM path both ask this (plan 3, Codex P2-1)."""
    if not cfg.bound_usable:
        return None, "no_time_bound"
    if scan.meta.get("stamp_kind") != RX_STAMP:
        return None, "not_arrival_stamped"
    facts = source_facts(scan.meta)
    src = scan.meta.get("source")
    if facts is None or any(facts.get(k) is None for k in APPLIES_KEYS):
        return None, "no_source_facts"
    if not (isinstance(src.get("run"), str) and isinstance(src.get("start"), str)
            and getattr(scan, "producer_gen", None) is not None):
        return None, "no_source_facts"  # a bound needs the frame's whole identity: run, start, generation (round 1 P3-2)
    if any(facts[k] != v for k, v in cfg.applies_to):
        return None, "source_mismatch"
    return cfg.first_beam_err_s, None


def _ranges_mode(scan, cfg: LidarConfig) -> str | None:
    """With a policy: the frame's range format -- "nr1" (no-return marked), "nan0" (the driver could not mark it: an
    Ultra response, no clearing) or "none" (an image before patch 0003); None without a policy (nothing to warn)."""
    if cfg.no_return is None:
        return None
    info = (scan.meta.get("source") or {}).get("sdk_info") if isinstance(scan.meta, dict) else None
    return str((info or {}).get("ranges") or "none")


def to_layer_scan(scan, cfg: LidarConfig, start_ns: int, *, sensor: str = "lidar", origin: str | None = None):
    """``(real_layer.RealScan, None)`` or ``(None, why)`` -- why one of ``no_acquisition_time``, ``frame_bound``'s
    reasons, ``no_beam_timing``, ``scan_too_long``, ``after_receipt`` (the last beam's earliest time after the adapter
    received the scan: impossible, the time is wrong). Core seconds are ``(ns - start_ns) / 1e9``. ``origin``: the layer
    scan's origin when the caller knows it (a replay says ``replayed``, PR 7 7r); else from the frame's own mark."""
    from forklift_core.live.real_layer import RealScan as LayerScan

    # bundle 5a order (Codex plan r2-r3): the binding first -- a frame of another source or format is a boundary even
    # when it has no acquisition time; then the time contradiction while the last beam is readable; then the defects
    # of this one frame (FRAME_DEFECTS)
    bound, why = frame_bound(scan, cfg)
    if why is not None:
        return None, why  # no bound for this frame keeps it diagnostic (Codex 7a-1 P2-3, 7a-3 plan 3)
    err_ns = int(round(bound * 1e9))
    end = scan.meta.get("last_beam_mono_ns")
    readable = isinstance(end, int) and not isinstance(end, bool)
    if readable and end - err_ns > int(scan.recv_mono_ns):
        return None, "after_receipt"
    first = scan.meta.get("first_beam_mono_ns")
    if not isinstance(first, int) or isinstance(first, bool):
        return None, "no_acquisition_time"
    n = len(scan.ranges)
    if not readable or end <= first or n < 2:
        # the last sample of the scan's own buffer (forklift patch 0001): never derived from a period or a beam step
        # (Codex 7a-2 P1-1: the previous rotation's length is not this scan's end)
        return None, "no_beam_timing"
    flo, elo, ehi = first - err_ns, end - err_ns, end + err_ns
    if (ehi - flo) > cfg.scan_period_s * 1e9:
        return None, "scan_too_long"
    ranges = np.asarray(scan.ranges, dtype=float)
    finite = np.isfinite(ranges)
    valid, limit = finite, np.full(n, cfg.limit_m)
    promote, closed, silent, shut = _no_return_parts(scan, cfg)
    if promote is not None:
        # bundle 5b: a promoted no-return beam is a valid +inf reading cleared to the policy's length, never marked
        valid = finite | promote
        limit = np.where(promote, min(cfg.limit_m, cfg.no_return.clear_m), limit)
    out = LayerScan(sensor=sensor, first_s=(flo - start_ns) / 1e9, last_s=(ehi - start_ns) / 1e9,
                    angles_rad=np.asarray(scan.angles, dtype=float), ranges_m=np.where(finite, ranges, np.inf),
                    valid=valid, self_hit=self_hit_mask(scan.angles, cfg.mask_rad),
                    limit_m=limit, deadline_last_s=(elo - start_ns) / 1e9,
                    origin=origin if origin is not None else ("synthetic" if scan.meta.get("synthetic") else "real"),
                    no_return=promote, no_return_closed=closed, no_return_mode=_ranges_mode(scan, cfg),
                    silent_rad=silent, shut_sectors=shut,
                    no_return_limit_m=None if promote is None else min(cfg.limit_m, cfg.no_return.clear_m),
                    recv_s=(int(scan.recv_mono_ns) - start_ns) / 1e9)
    return out, None
