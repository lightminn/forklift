"""Gyro heading for the wheel odometry (gyro-heading plan docs/plans/2026-10-21-gyro-heading-odometry.md, G2 design (A)
docs/plans/2026-10-21-gyro-g2-runtime-safety.md D1, D2, D5).

Two parts:

- ``GyroSampler`` -- the simulated D435i gyro (a setup service: it holds the RNG): the body's angular velocity rotated into
  the IMU axes by the *true* mount (the camera's mount, then an injected mount error), and on each axis (1 + scale) x rate
  + initial bias + temperature ramp + bias random walk + white noise, quantised. ``sample`` returns ``(stamp_s, w_imu,
  seq)``.
- the heading state -- plain values in a dict (``new_heading_state``; a gyro run's boundary record is refused by name for
  now, tools/boundary_replay.py UNREPLAYABLE_ON -- the sampler holds its RNG): the algorithm rotates the sample back to the body by the *known* mount (the camera's only), takes the
  vertical rate, keeps a standstill bias from non-overlapping blocks (both rear wheel counts unchanged, the applied
  command zero, the block's variance at most k N^2/dt), and gives the heading increment (raw - bias) dt once a bias exists.
  A sample gap past the model's deadline, a NaN or a rate beyond the range on any of the three sensor axes, or a stamp
  that does not advance is a fault (``GyroFault``): the run ends its session (design D5). Each bias update is kept in
  ``history`` as [block end s, bias rad/s] (design D7's heading record).

Gyro plan v5 (section 9.3, A1-A3) adds four optional model fields; a file without them gives the samples and the heading
it always did:

- ``rate_source``: ``reported`` (the body's angular velocity the simulator reports, rotated from the world frame) or
  ``pose_delta`` (the body-frame rotation between consecutive attitudes, q_rel = q_prev^-1 q_k, as a rotation vector over
  the stamp step; the first sample has no previous attitude and reads 0, counted in ``first_pose_ticks``).
- ``warm_up``: absent (each axis its own linear ramp, the old model), ``exponential`` (s A (e^(-t_on/tau) -
  e^(-(t+t_on)/tau))) or ``linear`` (s A t / tau), on the vertical only: the IMU-frame vector s A f(t) u, u the known
  mount's up in the IMU axes, so the vertical projection the algorithm reads carries the A the fit measured on the
  vertical; s = +-1 drawn once per run. ``warm_up_powered_s`` is t_on, the camera's powered time before the run.
- ``bias_estimator``: E0 (each accepted block's mean replaces the bias, as before), E1 (E0, a block accepted only when
  the measured steering did not change over it and the ``STEER_SETTLE_S`` before it), E2 (an approximate 1-D Kalman
  mean: each block mean a measurement of variance N^2 / zupt_s at the block's middle, the bias' variance growing by
  sigma_rw^2 dt + (A/tau dt)^2 between them), E3 (E2 with E1's steering condition).
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

FORMAT = "gyro_model/1"
FIRST_BIAS_LIMIT_S = 60.0  # design D2: no first bias by this sim second ends the session (gyro_first_bias_timeout)
D2R = math.pi / 180.0
STEER_SETTLE_S = 0.5  # E1/E3: the measured steering unchanged this long before the block (gyro plan v5 9.3 A3)
RATE_SOURCES = ("reported", "pose_delta")
WARM_UPS = (None, "exponential", "linear")
ESTIMATORS = ("E0", "E1", "E2", "E3")
# the optional fields and their defaults: a file without them is the old model, and its record() is the old one
OPTIONAL = {"rate_source": "reported", "warm_up": None, "warm_up_powered_s": 0.0, "bias_estimator": "E0"}


class GyroFault(RuntimeError):
    """The gyro cannot be read as it must (design D5); the message starts with ``slam_gyro_fault``."""


@dataclass(frozen=True)
class GyroModel:
    """A ``gyro_model/1`` file, the datasheet's units (deg, s)."""

    scale: float
    initial_bias_dps: float  # each axis' b0 from U(-x, x)
    temperature_dps: float  # a linear ramp reaching this over temperature_s, sign drawn per axis
    temperature_s: float
    random_walk_dps_rts: float  # deg/s/sqrt(s)
    noise_dps_rthz: float
    lsb_dps: float
    range_dps: float
    mount_error_deg: float  # about the vehicle's y axis (left), unknown to the algorithm
    zupt_s: float
    zupt_k: float
    gap_s: float  # a sample later than this after the last is a fault
    rate_source: str = "reported"
    warm_up: str | None = None
    warm_up_powered_s: float = 0.0
    bias_estimator: str = "E0"

    @classmethod
    def load(cls, path: Path) -> tuple["GyroModel", str]:
        import yaml

        text = Path(path).read_text()
        data = yaml.safe_load(text)
        if not isinstance(data, dict) or data.get("format") != FORMAT:
            raise ValueError(f"{path}: not a {FORMAT} file")
        fields = {k: float(data[k]) for k in cls.__dataclass_fields__ if k not in OPTIONAL}
        for k, default in OPTIONAL.items():
            v = data.get(k, default)
            fields[k] = float(v) if k == "warm_up_powered_s" else v
        model = cls(**fields)
        if model.zupt_s <= 0 or model.gap_s <= 0 or model.noise_dps_rthz < 0 or model.lsb_dps <= 0 or model.range_dps <= 0:
            raise ValueError(f"{path}: non-positive zupt_s, gap_s, lsb_dps or range_dps, or negative noise")
        model.check()
        return model, hashlib.sha256(text.encode()).hexdigest()

    def check(self) -> None:
        numbers = {k: v for k, v in asdict(self).items() if isinstance(v, float)}
        bad = [k for k, v in numbers.items() if not math.isfinite(v)]
        if bad:
            raise ValueError(f"not finite: {', '.join(bad)}")
        if self.temperature_s <= 0:  # the old ramp divides by it as the new shapes do
            raise ValueError("temperature_s must be positive")
        if self.rate_source not in RATE_SOURCES:
            raise ValueError(f"rate_source {self.rate_source!r} is not one of {RATE_SOURCES}")
        if self.warm_up not in WARM_UPS:
            raise ValueError(f"warm_up {self.warm_up!r} is not one of {WARM_UPS}")
        if self.bias_estimator not in ESTIMATORS:
            raise ValueError(f"bias_estimator {self.bias_estimator!r} is not one of {ESTIMATORS}")
        if self.warm_up_powered_s < 0:
            raise ValueError("a negative warm_up_powered_s")

    def record(self) -> dict:
        """The model as run; an optional field at its default is left out (an old model records what it always did)."""
        return {"format": FORMAT, **{k: v for k, v in asdict(self).items() if k not in OPTIONAL or v != OPTIONAL[k]}}


def quat_matrix(wxyz) -> np.ndarray:
    w, x, y, z = (float(v) for v in wxyz)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_rate(prev_wxyz, wxyz, dt: float) -> np.ndarray:
    """The body-frame angular velocity between two attitudes (world <- body, w x y z): the rotation vector of
    q_rel = q_prev^-1 q over ``dt``, the sign taken so that w >= 0 (q and -q are one attitude)."""
    a = np.asarray(prev_wxyz, float)
    b = np.asarray(wxyz, float)
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    aw, av = a[0], -a[1:]  # the conjugate of a
    bw, bv = b[0], b[1:]
    w = aw * bw - float(av @ bv)
    v = aw * bv + bw * av + np.cross(av, bv)
    if w < 0:
        w, v = -w, -v
    n = float(np.linalg.norm(v))
    vec = 2.0 * v / w if n < 1e-12 else 2.0 * math.atan2(n, w) * v / n
    return vec / dt


def rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


class GyroSampler:
    """The simulated gyro. ``mount_rotation``: vehicle (base_link) <- IMU, 3x3 -- the run's camera optical frame (the
    D435i IMU axes are the depth axes). ``fault_at_s``: from this stamp on every sample is NaN (design D5's injection)."""

    def __init__(self, model: GyroModel, mount_rotation, seed: int, *, fault_at_s: float | None = None):
        self.model = model
        self.known = np.asarray(mount_rotation, float).reshape(3, 3)
        self.true = rot_y(model.mount_error_deg * D2R) @ self.known
        rng = np.random.default_rng([int(seed), 11])
        self.rng = rng
        self.b0 = rng.uniform(-model.initial_bias_dps, model.initial_bias_dps, 3) * D2R
        self.temperature_sign = rng.choice((-1.0, 1.0), 3)
        # v5's vertical warm-up: one sign per run, drawn after the old draws so an old model's stream is unchanged
        self.warm_sign = float(rng.choice((-1.0, 1.0))) if model.warm_up is not None else None
        self.up_imu = self.known.T @ np.array([0.0, 0.0, 1.0])
        self.prev_q = None
        self.first_pose_ticks = 0
        self.walk = np.zeros(3)
        self.seq = 0
        self.last_stamp: float | None = None
        self.fault_at_s = fault_at_s

    def sample(self, stamp_s: float, w_world, body_wxyz) -> tuple[float, list, int]:
        m = self.model
        stamp = float(stamp_s)
        dt = 1.0 / 120.0 if self.last_stamp is None else max(stamp - self.last_stamp, 1e-9)
        self.last_stamp = stamp
        if m.rate_source == "pose_delta":
            q = np.asarray(body_wxyz, float)
            if self.prev_q is None:  # no previous attitude: the first sample reads no rotation
                w_body = np.zeros(3)
                self.first_pose_ticks += 1
            else:
                w_body = quat_rate(self.prev_q, q, dt)
            self.prev_q = q
        else:
            w_body = quat_matrix(body_wxyz).T @ np.asarray(w_world, float)
        w_imu = self.true.T @ w_body
        self.walk = self.walk + self.rng.normal(0, m.random_walk_dps_rts * D2R, 3) * math.sqrt(dt)
        t = max(stamp, 0.0)
        if m.warm_up is None:
            temperature = self.temperature_sign * m.temperature_dps * D2R * t / m.temperature_s  # as V-G0: linear
        else:
            if m.warm_up == "exponential":
                shape = math.exp(-m.warm_up_powered_s / m.temperature_s) - math.exp(
                    -(t + m.warm_up_powered_s) / m.temperature_s)
            else:  # linear: the straight line the fit took out (A / tau a second)
                shape = t / m.temperature_s
            temperature = self.warm_sign * m.temperature_dps * D2R * shape * self.up_imu
        white = self.rng.normal(0, 1, 3) * (m.noise_dps_rthz * D2R / math.sqrt(dt))
        measured = (1 + m.scale) * w_imu + self.b0 + temperature + self.walk + white
        lsb = m.lsb_dps * D2R
        measured = np.round(measured / lsb) * lsb
        if self.fault_at_s is not None and stamp >= self.fault_at_s:
            measured = np.full(3, np.nan)
        self.seq += 1
        return stamp, [float(v) for v in measured], self.seq

    def record(self) -> dict:
        out = {"b0_rad_s": self.b0.tolist(), "temperature_sign": self.temperature_sign.tolist(),
               "mount_error_deg": self.model.mount_error_deg, "fault_at_s": self.fault_at_s}
        if self.warm_sign is not None:
            out["warm_up_sign"] = self.warm_sign
        return out


def new_heading_state() -> dict:
    """The heading's plain state (watched by the boundary replay)."""
    return {"bias": None, "bias_end_s": None, "updates": 0, "block": [], "last_stamp": None, "last_seq": None,
            "history": [], "block_start": None, "steer": None, "steer_since": None, "p": None, "blocks_tried": 0,
            "first_bias_s": None, "first_command_s": None, "prewarm": None}


def heading_summary(state: dict) -> dict:
    """The run's heading record (design D7): the updates, the last bias and every [block end s, bias rad/s]; the
    blocks tried (full blocks, accepted or not), the first bias' stamp, the first drive command's stamp after it, and
    ``prewarm`` -- the blocks tried and accepted on the tick the warm-up ended (the tracker out of warming up and a
    first bias, ``mark_prewarm``), the same on the batch and the live path (gyro plan v5 A3)."""
    return {"updates": state["updates"], "bias_rad_s": state["bias"], "bias_end_s": state["bias_end_s"],
            "blocks_tried": state.get("blocks_tried", 0), "first_bias_s": state.get("first_bias_s"),
            "first_command_s": state.get("first_command_s"), "prewarm": state.get("prewarm"),
            "history": [list(h) for h in state["history"]]}


def mark_prewarm(state: dict, stamp_s: float, *, tracker_ready: bool) -> bool:
    """On the first tick with both the tracker out of its warm-up and a first bias, keep the blocks tried and accepted
    so far and that stamp in ``state["prewarm"]``; True on that tick."""
    if state.get("prewarm") is not None or state["bias"] is None or not tracker_ready:
        return False
    state["prewarm"] = {"blocks_tried": state.get("blocks_tried", 0), "blocks_accepted": state["updates"],
                        "first_bias_s": state.get("first_bias_s"), "ready_s": float(stamp_s)}
    return True


def first_bias_late(state: dict, stamp_s: float) -> bool:
    """Design D2 / gyro plan v5 A3: past ``FIRST_BIAS_LIMIT_S`` with no bias, or with a first bias taken after it, the
    session ends (gyro_first_bias_timeout); the runner, batch and live, and the age table tool all ask this after
    the tick's heading_step."""
    if stamp_s <= FIRST_BIAS_LIMIT_S:
        return False
    first = state.get("first_bias_s")
    if state["bias"] is None:
        return True
    return first is not None and first > FIRST_BIAS_LIMIT_S


def vertical_rate(known_mount_rotation, w_imu) -> float:
    """The body-vertical rate of an IMU sample, through the mount (vehicle <- IMU, 3x3) the algorithm knows."""
    return float((np.asarray(known_mount_rotation, float).reshape(3, 3) @ np.asarray(w_imu, float))[2])


def _accept_block(state: dict, model: GyroModel, mean: float, *, start_s: float, end_s: float) -> None:
    """A block that passed its checks updates the bias: E0/E1 replace it, E2/E3 take the approximate Kalman mean."""
    if model.bias_estimator in ("E2", "E3"):
        r = (model.noise_dps_rthz * D2R) ** 2 / model.zupt_s  # the block mean's white-noise variance
        middle = 0.5 * (start_s + end_s)
        if state["bias"] is None:
            state["bias"], state["p"] = mean, r
        else:
            gap = max(middle - state["p_s"], 0.0)
            slope = model.temperature_dps * D2R / model.temperature_s if model.temperature_s > 0 else 0.0
            p = state["p"] + (model.random_walk_dps_rts * D2R) ** 2 * gap + (slope * gap) ** 2
            k = 1.0 if p + r == 0.0 else p / (p + r)
            state["bias"] = state["bias"] + k * (mean - state["bias"])
            state["p"] = (1.0 - k) * p
        state["p_s"] = middle
    else:
        state["bias"] = mean
    state["bias_end_s"] = float(end_s)
    state["updates"] += 1
    if state.get("first_bias_s") is None:
        state["first_bias_s"] = float(end_s)
    state["history"].append([float(end_s), state["bias"]])


def heading_step(state: dict, model: GyroModel, *, stamp_s: float, seq: int, raw_rate: float, wheels_still: bool,
                 command_zero: bool, dt: float, w_imu=None, steering: float | None = None) -> float | None:
    """One physics tick: fault checks, the standstill block, and the heading increment (None while no bias exists).
    ``w_imu``: the sample's three sensor axes, each range-checked before the projection hides one (Codex G2 (A) P2).
    ``steering``: the tick's measured steering, one angle or the logged pair (E1/E3 need it; any change restarts the
    settle)."""
    max_rate = model.range_dps * D2R
    if w_imu is not None:
        axes = np.asarray(w_imu, float)
        if axes.shape != (3,) or not np.isfinite(axes).all() or np.any(np.abs(axes) > max_rate):
            raise GyroFault(f"slam_gyro_fault: sample {seq} axes {axes.tolist()!r}")
    if not math.isfinite(raw_rate) or abs(raw_rate) > max_rate:
        raise GyroFault(f"slam_gyro_fault: sample {seq} rate {raw_rate!r}")
    if state["last_stamp"] is not None:
        if not stamp_s > state["last_stamp"] or seq == state["last_seq"]:
            raise GyroFault(f"slam_gyro_fault: sample {seq} at {stamp_s} does not advance on {state['last_stamp']}")
        if stamp_s - state["last_stamp"] > model.gap_s:
            raise GyroFault(f"slam_gyro_fault: {stamp_s - state['last_stamp']:.3f} s without a sample")
    state["last_stamp"], state["last_seq"] = float(stamp_s), int(seq)
    steer_rule = model.bias_estimator in ("E1", "E3")
    if steer_rule:
        if steering is None:
            raise ValueError(f"bias_estimator {model.bias_estimator} needs the measured steering")
        steer = [float(v) for v in np.atleast_1d(np.asarray(steering, float))]  # one angle or the wheel pair
        if state.get("steer") is None or steer != state["steer"]:
            state["steer"], state["steer_since"] = steer, float(stamp_s)
    if wheels_still and command_zero:
        if not state["block"]:
            state["block_start"] = float(stamp_s)
        state["block"].append(float(raw_rate))
        block = max(1, int(round(model.zupt_s / dt)))
        if len(state["block"]) >= block:
            window = np.asarray(state["block"][:block])
            white_var = (model.noise_dps_rthz * D2R) ** 2 / dt
            state["blocks_tried"] = state.get("blocks_tried", 0) + 1
            settled = (not steer_rule
                       or state["steer_since"] <= state["block_start"] - STEER_SETTLE_S + 1e-9)
            # about the first sample: a constant block is exactly 0 whatever its size (a noiseless model's limit is 0)
            if float(np.var(window - window[0])) <= model.zupt_k * white_var and settled:
                _accept_block(state, model, float(window.mean()), start_s=state["block_start"], end_s=stamp_s)
            state["block"] = []  # non-overlapping: the next block starts afresh
    else:
        state["block"] = []
        if state["bias"] is not None and state.get("first_command_s") is None and not command_zero:
            state["first_command_s"] = float(stamp_s)  # the first drive command after the first bias
    if state["bias"] is None:
        return None
    return (raw_rate - state["bias"]) * dt


def launcher_record(root, model, layer) -> dict:
    """A launcher's record of a gyro run's inputs (gyro plan v5 A5), paths relative to the run's working directory
    ``root``: the model by the hash the runner records (``GyroModel.load``), the obstacle layer and the age table it
    names (read as the runner reads it) by their bytes. ValueError when the model does not load or the layer names no
    age table file."""
    import yaml

    root = Path(root)
    _, model_sha = GyroModel.load(root / model)
    layer_path = root / layer
    age = (yaml.safe_load(layer_path.read_text()) or {}).get("odometry_age")
    if not age or not (root / str(age)).is_file():
        raise ValueError(f"{layer}: no odometry_age table file ({age})")

    def digest(path: Path) -> str:
        return hashlib.sha256(path.read_bytes()).hexdigest()

    return {"GYRO_MODEL": str(model), "GYRO_MODEL_SHA256": model_sha, "GYRO_LAYER": str(layer),
            "GYRO_LAYER_SHA256": digest(layer_path), "GYRO_AGE": str(age), "GYRO_AGE_SHA256": digest(root / str(age))}


__all__ = ["ESTIMATORS", "FIRST_BIAS_LIMIT_S", "FORMAT", "first_bias_late", "launcher_record", "mark_prewarm", "GyroFault", "GyroModel", "GyroSampler", "OPTIONAL",
           "RATE_SOURCES", "STEER_SETTLE_S", "WARM_UPS", "heading_step", "heading_summary", "new_heading_state",
           "quat_matrix", "quat_rate", "rot_y", "vertical_rate"]
