"""D435i IMU record rows and their device clock (docs/design/2026-11-14-imu-record-and-mount.md 3-4, G2 and G7).

A record (``tools/imu_record.py``) is JSON lines: one header (``schema: imu_record/1``, ``host_boot_id``), ``imu`` rows
``{"t": "imu", "s": "g"|"a", "dev_us", "ts_ms", "dom", "host_ns", "x", "y", "z"}``, ``temp`` rows and a footer.
``dev_us`` is the frame's hardware timestamp metadata, a 32-bit µs counter that wraps every 4,295 s; ``host_ns`` is the
host monotonic time at the callback. ``imu_clock_fits`` maps one stream's unwrapped device time to the host clock with
``clock_map.fit_clock`` per continuous segment -- the same fit as the MCU's (G7), with the same limits.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from forklift_core.plant.clock_map import ClockFit, fit_clock

SCHEMA = "imu_record/1"
WRAP_US = 1 << 32
STREAMS = ("g", "a")
MAX_MISMATCH_S = 0.5  # device and host intervals differing more than this break continuity (a delay jump or a gap)
RESTART_BACK_US = 20_000  # the device time going back more than this (8 gyro periods) is a restart, not a late sample


def unwrap_u32_us(values) -> list[int]:
    """Unwrap a 32-bit µs counter: each value becomes the ``v + k * 2**32`` nearest to the previous unwrapped value.
    A late sample from before a wrap therefore lands before it (no second turn), and a small step back stays a step
    back (``clean_points`` drops it as ``device_back``). A device restart looks like a wrap -- ``continuous_segments``
    splits on the host clock."""
    out: list[int] = []
    prev = None
    for v in values:
        v = int(v)
        if prev is not None:
            k = round((prev - v) / WRAP_US)
            v += k * WRAP_US
        out.append(v)
        prev = v
    return out


def continuous_segments(dev_us, host_ns, *, max_mismatch_s: float = MAX_MISMATCH_S,
                        restart_back_us: int = RESTART_BACK_US) -> list[tuple[int, int]]:
    """``[start, end)`` index ranges over which the unwrapped device clock and the host clock advance together. A new
    range starts where the device time goes back more than ``restart_back_us`` (a restart) or the device and host
    intervals differ by more than ``max_mismatch_s`` (a gap the unwrap cannot resolve, a delay jump). Not every restart
    is detectable: one whose new device time, once unwrapped, lands less than ``restart_back_us`` behind the old one
    or ahead of it by less than ``max_mismatch_s`` (a restart to 0 just before a wrap reads as a short step forward)
    stays inside a range, and its fit carries that step."""
    n = len(dev_us)
    if n == 0:
        return []
    cuts = [0]
    for i in range(1, n):
        step_us = int(dev_us[i]) - int(dev_us[i - 1])
        dh = int(host_ns[i]) - int(host_ns[i - 1])
        if step_us < -restart_back_us or abs(dh - step_us * 1e3) > max_mismatch_s * 1e9:
            cuts.append(i)
    cuts.append(n)
    return [(a, b) for a, b in zip(cuts[:-1], cuts[1:], strict=True)]


def rows_from_static_chunk(gyro, accel, *, source: str) -> tuple[dict, list[dict]]:
    """The 2026-10-23 desk capture (``chunk_*.npz``: rows of ``get_timestamp`` ms, ``frame_timestamp`` µs,
    ``time.time()`` s, x, y, z) as record rows. Its host time is the wall clock, not the monotonic one, and its time
    domain was not recorded -- the header says so. Rows are in host-time order."""
    rows: list[dict] = []
    for stream, arr in (("g", gyro), ("a", accel)):
        arr = np.asarray(arr, float)
        if arr.ndim != 2 or arr.shape[1] != 6:
            raise ValueError(f"{stream}: expected N x 6 columns (ts_ms, dev_us, wall_s, x, y, z), got {arr.shape}")
        for ts_ms, dev_us, wall_s, x, y, z in arr:
            rows.append({"t": "imu", "s": stream, "dev_us": int(dev_us), "ts_ms": float(ts_ms), "dom": None,
                         "host_ns": int(round(wall_s * 1e9)), "x": float(x), "y": float(y), "z": float(z)})
    rows.sort(key=lambda r: r["host_ns"])
    header = {"t": "header", "schema": SCHEMA, "source": source, "host_clock": "wall", "host_boot_id": None,
              "note": "converted from the 2026-10-23 desk capture: host time is time.time(), time domain unrecorded"}
    return header, rows


@dataclass(frozen=True)
class ImuStream:
    dev_us: np.ndarray  # unwrapped device µs of the samples that have one
    host_ns: np.ndarray
    xyz: np.ndarray  # N x 3
    host_boot: str | None
    host_clock: str | None  # "monotonic" for this recorder; "wall" for the converted 2026-10-23 capture
    domains: set
    missing_dev: int  # samples with no (or an out-of-range) device time, left out


def imu_stream(rows, *, stream: str = "g") -> ImuStream:
    """One stream of a record, in record order. A file whose headers name two host boots (or two host clocks) is
    refused: its host times are not one clock."""
    if stream not in STREAMS:
        raise ValueError(f"stream must be one of {STREAMS}, got {stream!r}")
    boots: set = set()
    clocks: set = set()
    dev, host, xyz = [], [], []
    domains: set = set()
    missing = 0
    for r in rows:
        t = r.get("t")
        if t == "header":
            boots.add(r.get("host_boot_id"))
            clocks.add(r.get("host_clock"))
        elif t == "imu" and r.get("s") == stream:
            d = r.get("dev_us")
            if d is None or not (0 <= int(d) < WRAP_US):
                missing += 1
                continue
            domains.add(r.get("dom"))
            dev.append(d)
            host.append(r["host_ns"])
            xyz.append((r["x"], r["y"], r["z"]))
    if len(boots) > 1:
        raise ValueError(f"more than one host boot in one record: {sorted(map(str, boots))}")
    if len(clocks) > 1:
        raise ValueError(f"more than one host clock in one record: {sorted(map(str, clocks))}")
    return ImuStream(np.asarray(unwrap_u32_us(dev), dtype=np.int64), np.asarray(host, dtype=np.int64),
                     np.asarray(xyz, float).reshape(-1, 3), next(iter(boots), None), next(iter(clocks), None),
                     domains, missing)


def imu_clock_fits(rows, *, stream: str = "g", allow_wall: bool = False) -> list[ClockFit]:
    """One G7 fit per continuous segment of a stream. A record whose host clock is not monotonic is refused;
    ``allow_wall`` is for the format regression on the 2026-10-23 capture only -- its drift is against the wall clock
    and is no evidence of monotonic alignment."""
    st = imu_stream(rows, stream=stream)
    if st.host_clock != "monotonic" and not allow_wall:
        raise ValueError(f"host clock is {st.host_clock!r}, not monotonic: not a clock to align to")
    return [fit_clock(st.dev_us[a:b].tolist(), st.host_ns[a:b].tolist(), host_boot=st.host_boot)
            for a, b in continuous_segments(st.dev_us, st.host_ns)]


TIME_DOMAINS_DEVICE = ("hardware_clock",)  # ts_ms in this domain is the device's clock (global time off)


@dataclass(frozen=True)
class ImuArrays:
    """A whole record on one device-time axis (s from the first gyro sample) for the gyro model fit (gyro plan v5)."""

    header: dict
    profile: dict | None
    footer: dict | None
    gyro_t_s: np.ndarray
    gyro: np.ndarray  # N x 3, rad/s, SDK axes (x right, y down, z forward)
    accel_t_s: np.ndarray
    accel: np.ndarray  # M x 3, m/s^2
    temp_t_s: np.ndarray  # temperature rows, mapped from host to device time
    temps: dict  # name -> array aligned with temp_t_s (NaN where a row lacks it)
    time_source: dict  # stream -> "dev_us" | "ts_ms:hardware_clock" | None (no samples)
    repeats: dict  # stream -> samples dropped as a repeated device time
    segments: dict = field(default_factory=dict)  # stream -> continuous device/host ranges (1 = one clean clock)
    max_gap_s: dict = field(default_factory=dict)  # stream -> the longest step between device times after sorting
    rows_after_footer: int = 0  # rows of any kind after the footer (two records in one file, or an append)


def _device_us(dev: list, ts_ms: list, doms: list, stream: str) -> tuple[np.ndarray, str]:
    """One stream's device µs: ``dev_us`` if every sample has it, else ``ts_ms`` if every sample is in a device clock
    domain (the Jetson's librealsense build gives no frame metadata, data/jetson_check/2026-11-22). Anything else is
    refused: a host-clock timestamp carries the USB delay, and a stream that switches source has two clocks."""
    if all(d is not None for d in dev):
        return np.asarray(unwrap_u32_us(dev), dtype=np.int64), "dev_us"
    if all(d is None for d in dev) and all(dom in TIME_DOMAINS_DEVICE for dom in doms):
        us = [int(round(float(t) * 1000.0)) for t in ts_ms]
        return np.asarray(unwrap_u32_us(us), dtype=np.int64), f"ts_ms:{doms[0]}"
    raise ValueError(f"stream {stream!r}: no single device time (dev_us on {sum(d is not None for d in dev)} of "
                     f"{len(dev)} samples, domains {sorted(map(str, set(doms)))})")


def _sorted_unique(us: np.ndarray, xyz: np.ndarray, stream: str) -> tuple[np.ndarray, np.ndarray, int]:
    """Samples in device-time order (a late sample goes back to its place), a repeated device time dropped. A step back
    of more than ``RESTART_BACK_US`` in record order is a device restart: one fit needs one continuous clock."""
    back = np.diff(us) < -RESTART_BACK_US
    if back.any():
        i = int(np.argmax(back)) + 1
        raise ValueError(f"stream {stream!r}: device restart at sample {i} ({int(us[i - 1])} -> {int(us[i])} us)")
    order = np.argsort(us, kind="stable")
    us, xyz = us[order], xyz[order]
    keep = np.concatenate(([True], np.diff(us) != 0))
    return us[keep], xyz[keep], int((~keep).sum())


def load_imu_arrays(path) -> ImuArrays:
    """Read an ``imu_record/1`` file line by line into arrays. A file naming two host boots, or without gyro samples,
    is refused, as is an accel stream whose host - device offset is not the gyro's (after aligning its wrap turn).
    Temperature rows (host time only) go onto the device axis through the median host - device offset of the gyro
    samples (a minute-scale temperature needs no better). ``segments`` and ``max_gap_s`` are reported, not refused:
    the fit's record check (``fit_gyro_static.check_record``) decides what a G4 record may carry."""
    import json

    head = profile = footer = None
    boots: set = set()
    cols = {s: {"dev": [], "ts": [], "dom": [], "host": [], "xyz": []} for s in STREAMS}
    temp_rows = []
    after_footer = 0
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if not line.strip():
                continue
            r = json.loads(line)
            t = r.get("t")
            if footer is not None:  # any row after the footer (an append, or a profile overwriting the started one)
                after_footer += 1
            if t == "imu":
                c = cols.get(r.get("s"))
                if c is None:
                    continue
                d = r.get("dev_us")
                c["dev"].append(None if d is None or not (0 <= int(d) < WRAP_US) else int(d))
                c["ts"].append(r.get("ts_ms"))
                c["dom"].append(r.get("dom"))
                c["host"].append(int(r["host_ns"]))
                c["xyz"].append((float(r["x"]), float(r["y"]), float(r["z"])))
            elif t == "header":
                boots.add(r.get("host_boot_id"))
                head = head or r
            elif t == "profile":
                profile = r
            elif t == "temp":
                temp_rows.append(r)
            elif t == "footer":
                footer = r
    if len(boots) > 1:
        raise ValueError(f"more than one host boot in one record: {sorted(map(str, boots))}")
    if not cols["g"]["dev"]:
        raise ValueError(f"{path}: no gyro samples")
    out, source, repeats, segments, gaps, host_minus_dev = {}, {}, {}, {}, {}, 0.0
    for s in STREAMS:
        c = cols[s]
        if not c["dev"]:
            out[s], source[s], repeats[s], segments[s], gaps[s] = (np.zeros(0, np.int64), np.zeros((0, 3))), None, 0, 0, None
            continue
        us, source[s] = _device_us(c["dev"], c["ts"], c["dom"], s)
        host = np.asarray(c["host"], np.int64)
        offset = float(np.median(host * 1e-3 - us))  # µs
        if s == "g":
            host_minus_dev = offset
        else:
            # each stream is unwrapped on its own: an accel sample just before a wrap starts that stream one turn
            # (4,295 s) away from the gyro. The host clock says which turn: same clock, offsets within a second.
            k = round((offset - host_minus_dev) / WRAP_US)
            us = us + k * WRAP_US
            if abs(offset - k * WRAP_US - host_minus_dev) > 1e6:
                raise ValueError(f"stream {s!r}: its host - device offset is "
                                 f"{(offset - k * WRAP_US - host_minus_dev) * 1e-6:.3f} s from the gyro's: not one clock")
        segments[s] = len(continuous_segments(us, host))  # in record order, before late samples are sorted back
        us, xyz, repeats[s] = _sorted_unique(us, np.asarray(c["xyz"], float), s)
        gaps[s] = float(np.max(np.diff(us)) * 1e-6) if len(us) > 1 else 0.0
        out[s] = (us, xyz)
    if source["a"] is not None and source["a"] != source["g"]:
        raise ValueError(f"gyro time from {source['g']}, accel from {source['a']}: not one clock")
    t0 = int(out["g"][0][0])
    names = sorted({k for r in temp_rows for k in r if k not in ("t", "host_ns")})
    temp_t = np.asarray([(int(r["host_ns"]) * 1e-3 - host_minus_dev - t0) * 1e-6 for r in temp_rows], float)
    temps = {n: np.asarray([float(r[n]) if r.get(n) is not None else np.nan for r in temp_rows], float) for n in names}
    return ImuArrays(head or {}, profile, footer, (out["g"][0] - t0) * 1e-6, out["g"][1], (out["a"][0] - t0) * 1e-6,
                     out["a"][1], temp_t, temps, source, repeats, segments, gaps, after_footer)
