"""mcu-link/3 messages: encode/decode and a stream decoder that stamps host time.

Contract: ``docs/interfaces/2026-10-22-mcu-link-contract.md`` sections 2-4. Units are
SI except where the contract fixes raw fields (``current_ma``, ``duty_e4``); the
``current_a`` and ``duty`` properties give the SI views.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from enum import IntEnum, IntFlag

from forklift_core.hostclock import mcu_span_ms

from .framing import BODY_MAX, FrameDecoder, cobs_encode, crc16_ccitt_false

VERSION = 4
U32_MAX = 2**32 - 1
U64_MAX = 2**64 - 1

_HEADER = struct.Struct("<BBH")
_DRIVE = struct.Struct("<ffffHBHIQ")
_ARM = struct.Struct("<IQ")
_ARM13 = struct.Struct("<IQB")  # teleop degraded-parts plan 1.1: the ARM with its teleop_flags byte
_CLEAR = struct.Struct("<I")
_STATE = struct.Struct("<QIHHBBIiiffff4h4h4BHHBB6HiiHBHHIHHH")  # v3: the KTH counters; v4: the lift multi-turn tail
# version 4 battery tail (docs/plans/2026-12-08-battery-voltage.md 1): the same 109 bytes, then battery_adc u16. A
# receiver takes either length; a 109-byte STATE has no battery reading (None, never 0).
_STATE_BATTERY = struct.Struct(_STATE.format + "H")
_COMMISSION = struct.Struct("<BhHHIQ")
# Bench extension (contract section 8, wire generation bench7): the bench image only; the operating v3 messages above
# are unchanged. BENCH_SET: boot_id, echo, run_id, mode, axis, source, count_sign, bypass, duty_max_e4[4], time_ms[4],
# stop_counts. BENCH_ARM: boot_id, echo, run_id. BENCH_HOLD (bench7): boot_id, arm_gen, echo, valid_after_echo_ms,
# run_id, axis, source, target_kind, target_value, cpr, kp, ki, kd, deadband_counts, duty_max_e4, min_duty_e4, sign.
# BENCH_STATE: 51 bytes (bench7), the order of the contract's table.
_BENCH_SET = struct.Struct("<IQIBBBbI4H4IiBH")  # bench14: drv_cfg (52 -> 53); bench16: current_limit_ma (55)
_BENCH_ARM = struct.Struct("<IQI")
_BENCH_HOLD = struct.Struct("<IHQHIBBBiHfffHHHbHH")  # bench15: current_limit_ma appended (bench12: 50 bytes)
_BENCH_STATE = struct.Struct("<HIIBBBBHiiiiBBHHHHBBBBBBHB")

TYPE_DRIVE = 0x01
TYPE_ARM = 0x02
# ARM teleop_flags (13-byte ARM, teleop degraded-parts plan 1.1)
ARM_DEGRADE = 1 << 0  # parts may be missing: wheels open-loop, a missing axis cut instead of refused
ARM_STEER_OFF = 1 << 1  # the operator turned steering off
ARM_LIFT_OFF = 1 << 2  # the operator turned the lift off
ARM_FLAGS_DEFINED = ARM_DEGRADE | ARM_STEER_OFF | ARM_LIFT_OFF
TYPE_DISARM = 0x03
TYPE_CLEAR_FAULTS = 0x04
TYPE_COMMISSION = 0x05
TYPE_BENCH_SET = 0x06  # bench extension (contract 8): the bench image only, unknown to every other image
TYPE_BENCH_HOLD = 0x07  # bench7: a hold run's command (plan 4.3 A1b-2)
TYPE_BENCH_ARM = 0x08  # bench extension: ARM with the run id of the BENCH_SET it consumes
TYPE_STATE = 0x81
TYPE_BENCH_STATE = 0x82  # bench extension: sent by the bench image right after each STATE, as one pair

BENCH_TIME_MAX_MS = 0x7FFFFFFF // 1000  # the firmware's validator ceiling for a per-axis time limit

_LIFT_HOLD = 0x01
_LIFT_LOWER = 0x02  # lift L2a-2 (plan 3): lower open loop while held; only with the lift cut by its sensor
_LIFT_RAISE = 0x04  # lift by drive time (plan 2026-12-17): raise the same way; never with the other two


class LinkError(ValueError):
    """A frame body that is not a valid mcu-link/2 message."""


class Mode(IntEnum):
    BOOT = 0
    DISARMED = 1
    ARMED = 2
    STOPPING = 3
    FAULT = 4
    ESTOP = 5


class RejectReason(IntEnum):
    NONE = 0
    BAD_VALUE = 1
    NOT_ARMED = 2
    LATCHED = 3
    ESTOP_ACTIVE = 4
    DRIVER_NOT_READY = 5
    STALE_SEQ = 6
    ZERO_FIRST = 7
    BOOT_MISMATCH = 8
    ARM_GEN_MISMATCH = 9
    STALE_ECHO = 10
    STOPPING = 11
    NOT_DISARMED = 12
    SENSOR_INVALID = 13
    WRONG_BUILD = 14  # v2: a COMMISSION to a normal build, a DRIVE to the commissioning build
    ESTOP_UNWIRED = 15  # v2: a normal build with no e-stop pin refuses ARM


class FaultFlag(IntFlag):
    ESTOP_INPUT = 1 << 0
    COMMAND_TIMEOUT = 1 << 1
    DRIVER_FAULT_L = 1 << 2
    DRIVER_FAULT_R = 1 << 3
    DRIVER_FAULT_M = 1 << 4
    DRIVER_FAULT_H = 1 << 5
    STEER_SENSOR_INVALID = 1 << 6
    LIFT_SENSOR_INVALID = 1 << 7
    OVERCURRENT_L = 1 << 8
    OVERCURRENT_R = 1 << 9
    OVERCURRENT_M = 1 << 10
    OVERCURRENT_H = 1 << 11
    DRIVER_NOT_READY = 1 << 12
    STEER_OUT_OF_RANGE = 1 << 13
    LIFT_OUT_OF_RANGE = 1 << 14
    CYCLE_OVERRUN = 1 << 15
    CURRENT_SENSE_INVALID = 1 << 16
    # v2: the rear wheels' encoder checks (gap shared: both encoders are read in the same cycle)
    ENCODER_GAP = 1 << 17
    ENCODER_STUCK_L = 1 << 18
    ENCODER_STUCK_R = 1 << 19
    ENCODER_POLARITY_L = 1 << 20
    ENCODER_POLARITY_R = 1 << 21
    ENCODER_JUMP_L = 1 << 22
    ENCODER_JUMP_R = 1 << 23
    COMMISSION_TIME_LIMIT = 1 << 24  # v2: a nonzero commissioning duty held past its limit (kept until ARM)


# Teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 1.2): the latched bits a DEGRADE ARM may take
# a FAULT with (drive.h DRIVE_PART_FAULTS, checked by the contract test), and the stop class -- any of them latched and
# the host sends no DEGRADE ARM (overcurrent, nFAULT, e-stop, cycle overrun, current sense, command expiry).
# hardware-day review item 8 (lead 2026-12-08): a steering or lift KTH latched invalid is a part fault too (the DEGRADE
# ARM cuts that axis while its KTH stays invalid); the range bits are not
PART_FAULTS = (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R
               | FaultFlag.STEER_SENSOR_INVALID | FaultFlag.LIFT_SENSOR_INVALID)
STOP_FAULTS = (FaultFlag.OVERCURRENT_L | FaultFlag.OVERCURRENT_R | FaultFlag.OVERCURRENT_M | FaultFlag.OVERCURRENT_H
               | FaultFlag.DRIVER_FAULT_L | FaultFlag.DRIVER_FAULT_R | FaultFlag.DRIVER_FAULT_M
               | FaultFlag.DRIVER_FAULT_H | FaultFlag.ESTOP_INPUT | FaultFlag.CYCLE_OVERRUN
               | FaultFlag.CURRENT_SENSE_INVALID | FaultFlag.COMMAND_TIMEOUT)
# The five protections the firmware stops the truck for by itself (user 2026-12-11, docs/plans/
# 2026-12-11-fw-minimal-stops.md): command expiry, overcurrent / driver fault / driver not ready, the steering past its
# end, the e-stop and the cycle overrun. On an image built after that plan every other bit only reports a part switched
# off (an axis cut, a wheel open loop, the current watch paused); on an older one those bits came with FAULT, which the
# host reads from the mode. STOP_FAULTS above stays the DEGRADE ARM's rule for the older image.
FW_STOP_FAULTS = (FaultFlag.ESTOP_INPUT | FaultFlag.COMMAND_TIMEOUT | FaultFlag.DRIVER_FAULT_L
                  | FaultFlag.DRIVER_FAULT_R | FaultFlag.DRIVER_FAULT_M | FaultFlag.DRIVER_FAULT_H
                  | FaultFlag.OVERCURRENT_L | FaultFlag.OVERCURRENT_R | FaultFlag.OVERCURRENT_M
                  | FaultFlag.OVERCURRENT_H | FaultFlag.DRIVER_NOT_READY | FaultFlag.STEER_OUT_OF_RANGE
                  | FaultFlag.CYCLE_OVERRUN)


class LiftStatus(IntFlag):
    """v4: STATE.lift_status bits 0-5 (lift multi-turn plan 2.6); bits 6-7 are :class:`LiftLossCause`."""

    HOMED = 0x01  # an origin is set (always 0 in L1)
    COUNT_VALID = 0x02  # a trusted count exists and is not lost
    COUNT_TENTATIVE = 0x04  # the last consumed frame was 0x0000
    CURRENT_FRESH = 0x08  # the H current is a new ADC sample this tick
    HOMING = 0x10  # a homing run is open (L2)
    CURRENT_LIMITED = 0x20  # the run current limit held the H output this tick (L2)


_LIFT_STATUS_FLAGS = 0x3F


class LiftLossCause(IntEnum):
    """v4: the cause of the lift counter's last loss (STATE.lift_status bits 6-7)."""

    NONE = 0
    STEP = 1  # a step over the bound
    GAP = 2  # no countable frame for longer than the gap, or a frame consumed too late
    ZERO = 3  # only 0x0000 frames for longer than the gap


class StateFlag(IntFlag):
    LIMITED = 1 << 0
    COMMAND_FRESH = 1 << 1
    ZERO_SEEN = 1 << 2
    DRIVERS_READY = 1 << 3
    COMMISSION_BUILD = 1 << 4  # v2: FW_COMMISSION -- an executor never connects
    HIL_PLANT = 1 << 5  # v2: FW_HIL_PLANT (outputs locked, a model fills the inputs)
    OUTPUTS_LOCKED = 1 << 6  # v2: motor outputs refused by the build -- no teleop or autonomy
    ESTOP_UNWIRED = 1 << 7  # v2: no e-stop pin -- no teleop or autonomy (a normal build refuses ARM)


class ResetCause(IntEnum):
    """v2: why the MCU last started (the same value in every STATE of a boot)."""

    POWER = 0  # power-on or brown-out
    PIN = 1
    IWDG = 2
    SOFTWARE = 3
    OTHER = 4


class BenchMode(IntEnum):
    """Bench extension: the run's drive mode, fixed by its BENCH_SET (contract 8)."""

    DUTY = 1
    HOLD = 2  # A1b-2


class BenchSource(IntEnum):
    """Bench extension: the run's measurement source (contract 8, plan 0.1)."""

    NONE = 0
    KTH = 1  # bench6: M and H
    MT = 2  # A1c


class BenchBypass(IntFlag):
    """Bench extension: the checks a BENCH_SET may turn off for one run. The stopping side has no bit."""

    STEER_RANGE = 1 << 0  # M: the steering joint range (KTH validity stays)
    LIFT_RANGE = 1 << 1  # H: the lift joint range (KTH validity stays)
    KTH_INVALID = 1 << 2  # bench9: M or H, the run axis's KTH validity -- a source-none duty run only (plan 4.6 A2)
    PROGRESS_WATCH = 1 << 3  # bench10: a hold or distance run never ends no_progress, any axis (user 2026-11-30)
    KTH_ZERO = 1 << 4  # bench10: a KTH 0x0000 frame is read as the value 0 (no tentative count, no zero-suspect)
    DRIVER_FAULT = 1 << 5  # bench11: a driver's nFAULT reported, never latched (the chip retries after TSD)
    WHEEL_JUMP = 1 << 6  # bench15: the run wheel's MT step never judged a jump (fast motor runs)


BENCH_BYPASS_KNOWN = int(BenchBypass.STEER_RANGE | BenchBypass.LIFT_RANGE | BenchBypass.KTH_INVALID
                         | BenchBypass.PROGRESS_WATCH | BenchBypass.KTH_ZERO | BenchBypass.DRIVER_FAULT
                         | BenchBypass.WHEEL_JUMP)


class BenchDriveState(IntEnum):
    """Bench extension: where the consumed run is (contract 8)."""

    NONE = 0  # no run consumed since boot
    PREP = 1  # armed, no accepted non-zero COMMISSION yet
    DRIVING = 2
    ENDED = 3


class BenchStop(IntEnum):
    """Bench extension: the first cause that ended a run that drove (the result's stop reason)."""

    NONE = 0
    END_ZERO = 1  # an accepted zero COMMISSION after driving
    COMMAND_TIMEOUT = 2
    TIME_LIMIT = 3
    DISARM = 4
    FAULT = 5
    ESTOP = 6
    LINK_BOUNDARY = 7
    DISTANCE_REACHED = 8  # bench6
    DISTANCE_PROVISIONAL = 9  # bench6: crossed on a 0x0000 frame; see distance_confirm
    NO_PROGRESS = 10  # bench6: the progress watch, or the wrong way
    KTH_ZERO_SUSPECT = 11  # bench6: 0x0000 only while driven (MISO stuck low?)
    KTH_LOST = 12  # bench6
    TSD_LATCHED = 13  # bench14: the run axis's driver latched an overheat (the run asked TSD latch)
    OCP_LATCHED = 14  # bench14: the run axis's driver latched an overcurrent (OCP latch, the default)


class BenchCountState(IntEnum):
    """bench6: the run axis's KTH count (contract 8.5)."""

    NONE_YET = 0
    VALID = 1
    LOST = 2


class BenchConfirm(IntEnum):
    """bench6: a provisional cut's confirmation (0 also while waiting)."""

    NONE = 0
    REACHED = 1
    HELD = 2


class BenchRunFlag(IntFlag):
    """bench6: BENCH_STATE.run_flags (plan 4.2 A1b-1 decision 5)."""

    UNCLEAN = 1 << 0  # live: this run not valid at its drive start, or lost since its ARM (until the next ARM)
    RES_UNCLEAN = 1 << 1  # the result: the above at the end
    RES_LOSS = 1 << 2  # the result: the provisional confirmation ended by a loss
    RES_TENTATIVE = 1 << 3  # the result: the last counted frame at the end was 0x0000
    RES_NO_REF = 1 << 4  # the result: no fresh non-zero frame at the drive start
    RES_HOLD = 1 << 5  # bench7: the result run was a hold run
    RES_DISTANCE = 1 << 6  # bench7: the result run was a distance run
    RES_KTH_INVALID_SEEN = 1 << 7  # bench9: the KTH-invalid bypass applied and the run axis was invalid (plan 4.6)


class BenchHoldTarget(IntEnum):
    """bench7: how the first accepted BENCH_HOLD fixes its target (plan 4.3 A1b-2 decision 4)."""

    ZERO = 0  # the sensor's zero, the shortest way
    ABS = 1  # a raw angle 0..4095, the shortest way
    HERE = 2  # where the axis is
    REL = 3  # a signed count from where the axis is


_FAULT_MASK = (1 << 25) - 1
_STATE_FLAG_MASK = (1 << 8) - 1


def _check_range(name: str, value: int, low: int, high: int) -> None:
    if not isinstance(value, int) or not low <= value <= high:
        raise ValueError(f"{name} must be an integer in {low}..{high}")


def _check_finite(**values: float) -> None:
    for name, value in values.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")


@dataclass(frozen=True)
class Drive:
    """Wheel rates (rad/s, vehicle-forward rolling +), steering (rad), lift (m)."""

    left_wheel_rad_s: float
    right_wheel_rad_s: float
    steering_rad: float
    lift_m: float
    valid_after_echo_ms: int
    lift_hold: bool
    arm_gen: int
    boot_id: int
    echo_mcu_time_us: int
    lift_lower: bool = False  # flags bit1 (lift L2a-2, plan 3); never with lift_hold
    lift_raise: bool = False  # flags bit2 (lift by drive time); alone

    def __post_init__(self) -> None:
        _check_finite(
            left_wheel_rad_s=self.left_wheel_rad_s,
            right_wheel_rad_s=self.right_wheel_rad_s,
            steering_rad=self.steering_rad,
            lift_m=self.lift_m,
        )
        if bool(self.lift_hold) + bool(self.lift_lower) + bool(self.lift_raise) > 1:
            raise ValueError("a DRIVE holds, lowers or raises the lift: one of them")
        _check_range("valid_after_echo_ms", self.valid_after_echo_ms, 1, 0xFFFF)
        _check_range("arm_gen", self.arm_gen, 1, 0xFFFF)
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)


@dataclass(frozen=True)
class Commission:
    """v2 commissioning command (FW_COMMISSION builds only): one axis's duty, the others stopped. Axis 0 L, 1 R,
    2 M (steering), 3 H (lift); ``duty_e4`` -10000..10000. Freshness as ``Drive``."""

    axis: int
    duty_e4: int
    valid_after_echo_ms: int
    arm_gen: int
    boot_id: int
    echo_mcu_time_us: int

    def __post_init__(self) -> None:
        _check_range("axis", self.axis, 0, 3)
        _check_range("duty_e4", self.duty_e4, -10000, 10000)
        _check_range("valid_after_echo_ms", self.valid_after_echo_ms, 1, 0xFFFF)
        _check_range("arm_gen", self.arm_gen, 1, 0xFFFF)
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)


@dataclass(frozen=True)
class Arm:
    boot_id: int
    echo_mcu_time_us: int
    # teleop degraded-parts plan 1.1: None is the 12-byte ARM (no flags, read as 0); a byte is the 13-byte ARM.
    # Bits: ARM_DEGRADE, ARM_STEER_OFF, ARM_LIFT_OFF; any other bit is the firmware's BAD_VALUE, not a codec error.
    teleop_flags: int | None = None

    def __post_init__(self) -> None:
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)
        if self.teleop_flags is not None:
            _check_range("teleop_flags", self.teleop_flags, 0, 0xFF)


@dataclass(frozen=True)
class Disarm:
    pass


@dataclass(frozen=True)
class ClearFaults:
    boot_id: int

    def __post_init__(self) -> None:
        _check_range("boot_id", self.boot_id, 1, U32_MAX)


@dataclass(frozen=True)
class McuState:
    """One STATE report. ``mcu_time_us`` is the MCU clock: never mix it with host time.

    ``wheel_count_*`` are 32-bit modular; difference them with
    :func:`wheel_count_delta`. Invalid positions are NaN.
    """

    mcu_time_us: int
    boot_id: int
    arm_gen: int
    last_rx_seq: int
    mode: Mode
    reject_reason: RejectReason
    fault_flags: FaultFlag
    wheel_count_left: int
    wheel_count_right: int
    wheel_rate_left_rad_s: float
    wheel_rate_right_rad_s: float
    steering_rad: float
    lift_m: float
    current_ma: tuple[int, int, int, int]
    duty_e4: tuple[int, int, int, int]
    driver_status: tuple[int, int, int, int]
    rx_errors: int
    cycle_overruns: int
    flags: StateFlag
    reset_cause: ResetCause = ResetCause.POWER
    # v3 (contract 3.3): per axis (M steering, H lift), 16-bit modular -- difference adjacent STATEs of one boot with
    # :func:`kth_counter_delta`. Fresh frames, those failing the configured CRC variant, those that would fail the other
    kth_frames: tuple[int, int] = (0, 0)
    kth_crc_errors: tuple[int, int] = (0, 0)
    kth_alt_crc_errors: tuple[int, int] = (0, 0)
    # v4 (contract 3.4, lift multi-turn plan 2.6): the lift's multi-turn count in raw sensor direction (32-bit
    # modular, congruent to the last trusted raw angle mod 4096 while usable), its origin (L1: the first trusted
    # count), the loss epoch, lift_status (LiftStatus bits 0-5, the last loss cause in bits 6-7), the counted 0x0000
    # frames (16-bit modular), the peak counted step (counts/ms, saturated), the short calibration id, the scheduled
    # report slot (16-bit modular), the longest acquisition interval (µs, saturated) and the reported count's
    # acquisition age at mcu_time_us (µs, saturated; 0xFFFF before the first trusted sample -- the host tells a new
    # trusted sample from a repeated one by mcu_time_us - lift_count_age_us, Codex r17 L3 P1). Difference the modular
    # counters of adjacent STATEs of one boot with :func:`kth_counter_delta`.
    lift_count: int = 0
    lift_origin_count: int = 0
    lift_epoch: int = 0
    lift_status: int = 0
    lift_zero_frames: int = 0
    lift_peak_step: int = 0
    vehicle_calibration: int = 0
    state_slot: int = 0
    lift_interval_max_us: int = 0
    lift_count_age_us: int = 0xFFFF
    # version 4 battery tail (battery plan 1): PC5's averaged 16-bit ADC counts (0: no average yet, no ADC2, or a model
    # without the input); None: a 109-byte STATE (a board without the tail). Volts: forklift_core.mcu_link.battery.
    battery_adc: int | None = None

    def __post_init__(self) -> None:
        if self.battery_adc is not None:
            _check_range("battery_adc", self.battery_adc, 0, 0xFFFF)
        _check_range("lift_count", self.lift_count, -(2**31), 2**31 - 1)
        _check_range("lift_origin_count", self.lift_origin_count, -(2**31), 2**31 - 1)
        _check_range("lift_status", self.lift_status, 0, 0xFF)
        _check_range("vehicle_calibration", self.vehicle_calibration, 0, U32_MAX)
        for name in ("lift_epoch", "lift_zero_frames", "lift_peak_step", "state_slot", "lift_interval_max_us",
                     "lift_count_age_us"):
            _check_range(name, getattr(self, name), 0, 0xFFFF)

    @property
    def lift_flags(self) -> "LiftStatus":
        return LiftStatus(self.lift_status & _LIFT_STATUS_FLAGS)

    @property
    def lift_loss_cause(self) -> "LiftLossCause":
        return LiftLossCause(self.lift_status >> 6)

    @property
    def lift_homed(self) -> bool:
        return bool(self.lift_status & LiftStatus.HOMED)

    @property
    def lift_count_valid(self) -> bool:
        return bool(self.lift_status & LiftStatus.COUNT_VALID)

    @property
    def lift_count_tentative(self) -> bool:
        return bool(self.lift_status & LiftStatus.COUNT_TENTATIVE)

    @property
    def lift_current_fresh(self) -> bool:
        return bool(self.lift_status & LiftStatus.CURRENT_FRESH)

    @property
    def current_a(self) -> tuple[float, ...]:
        """Motor currents L, R, M, H in amperes."""
        return tuple(value / 1000 for value in self.current_ma)

    @property
    def duty(self) -> tuple[float, ...]:
        """Applied duties L, R, M, H in -1..1."""
        return tuple(value / 10000 for value in self.duty_e4)


@dataclass(frozen=True)
class BenchSet:
    """Bench extension (contract 8): one run's settings, taken in DISARMED only and consumed once by the BENCH_ARM
    carrying the same ``run_id``. ``count_sign`` is the duty sign that raises the source's count (+1 or -1)."""

    boot_id: int
    echo_mcu_time_us: int
    run_id: int
    mode: int
    axis: int
    source: int
    count_sign: int
    bypass: int
    duty_max_e4: tuple
    time_ms: tuple
    stop_counts: int
    drv_cfg: int = 0  # bench14: bit0 TSD latch, bit1 OCP retry (0: TSD retries, OCP latches)
    current_limit_ma: int = 0  # bench16: a duty run's own current limit, mA (0: none; a hold's is BENCH_HOLD's)

    def __post_init__(self) -> None:
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)
        _check_range("run_id", self.run_id, 1, U32_MAX)
        _check_range("mode", self.mode, 0, 0xFF)
        _check_range("axis", self.axis, 0, 0xFF)
        _check_range("source", self.source, 0, 0xFF)
        _check_range("count_sign", self.count_sign, -128, 127)
        _check_range("bypass", self.bypass, 0, U32_MAX)
        if len(self.duty_max_e4) != 4 or len(self.time_ms) != 4:
            raise ValueError("duty_max_e4 and time_ms carry four axes (L, R, M, H)")
        for i in range(4):
            _check_range("duty_max_e4", self.duty_max_e4[i], 0, 0xFFFF)
            _check_range("time_ms", self.time_ms[i], 0, U32_MAX)
        _check_range("stop_counts", self.stop_counts, -(2**31), 2**31 - 1)
        _check_range("drv_cfg", self.drv_cfg, 0, 0xFF)
        _check_range("current_limit_ma", self.current_limit_ma, 0, 0xFFFF)


@dataclass(frozen=True)
class BenchHold:
    """bench7 (plan 4.3 A1b-2 decision 2): a hold run's command. The run's first accepted one fixes the target and the
    settings; the later ones must be identical and only extend the deadline. Gains are duty per rad, per rad*s and
    per rad/s; ``sign`` must equal the run's ``count_sign``."""

    boot_id: int
    arm_gen: int
    echo_mcu_time_us: int
    valid_after_echo_ms: int
    run_id: int
    axis: int
    source: int
    target_kind: int
    target_value: int
    cpr: int
    kp: float
    ki: float
    kd: float
    deadband_counts: int
    duty_max_e4: int
    min_duty_e4: int
    sign: int
    slew_e4_per_s: int = 0  # bench12: the most the hold's output changes a second, duty e4/s (0: no limit)
    current_limit_ma: int = 0  # bench15: the hold's own current limit, mA (0: none)

    def __post_init__(self) -> None:
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("arm_gen", self.arm_gen, 0, 0xFFFF)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)
        _check_range("valid_after_echo_ms", self.valid_after_echo_ms, 0, 0xFFFF)
        _check_range("slew_e4_per_s", self.slew_e4_per_s, 0, 0xFFFF)
        _check_range("current_limit_ma", self.current_limit_ma, 0, 0xFFFF)
        _check_range("run_id", self.run_id, 1, U32_MAX)
        _check_range("axis", self.axis, 0, 0xFF)
        _check_range("source", self.source, 0, 0xFF)
        _check_range("target_kind", self.target_kind, 0, 0xFF)
        _check_range("target_value", self.target_value, -(2**31), 2**31 - 1)
        _check_range("cpr", self.cpr, 0, 0xFFFF)
        for name in ("kp", "ki", "kd"):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                raise ValueError(f"{name} must be a number")
        _check_range("deadband_counts", self.deadband_counts, 0, 0xFFFF)
        _check_range("duty_max_e4", self.duty_max_e4, 0, 0xFFFF)
        _check_range("min_duty_e4", self.min_duty_e4, 0, 0xFFFF)
        _check_range("sign", self.sign, -128, 127)


@dataclass(frozen=True)
class BenchArm:
    """Bench extension (contract 8): ARM for the bench image, naming the run whose BENCH_SET it consumes."""

    boot_id: int
    echo_mcu_time_us: int
    run_id: int

    def __post_init__(self) -> None:
        _check_range("boot_id", self.boot_id, 1, U32_MAX)
        _check_range("echo_mcu_time_us", self.echo_mcu_time_us, 0, U64_MAX)
        _check_range("run_id", self.run_id, 1, U32_MAX)


@dataclass(frozen=True)
class BenchState:
    """Bench extension (contract 8): the bench image's run state, sent with the STATE whose header seq is
    ``pair_seq``. Ages are milliseconds, 0xFFFF = none yet (saturating)."""

    pair_seq: int
    run_id: int
    result_run_id: int
    axis: int
    source: int
    count_state: int
    kth_lost: int
    raw_angle: int
    cumulative: int
    target: int
    distance_ref: int
    cut_position: int
    stop_reason: int
    distance_confirm: int
    blocked: int
    dropped_pairs: int
    evidence_age_ms: int
    end_evidence_age_ms: int
    mcu_bypass: int
    drive: int  # bits 0-1 BenchDriveState, bits 4-5 BenchMode, bit 6 the current limit holding the output (bench16)
    conn_gen: int
    run_flags: int  # BenchRunFlag (bench6)
    result_axis: int
    result_source: int
    deadband_entries: int = 0  # bench7: a hold run's deadband entries (out -> in), mod 65536, until the next ARM
    result_bypass: int = 0  # bench7: the result run's bypass bits, fixed at its end

    @property
    def drive_state(self) -> BenchDriveState:
        return BenchDriveState(self.drive & 0x03)

    @property
    def mode(self) -> int:
        return (self.drive >> 4) & 0x03

    @property
    def current_limited(self) -> bool:
        """bench16: the run's current limit held the run axis's output below what was asked on the last tick."""
        return bool(self.drive & 0x40)


Message = Drive | Commission | Arm | Disarm | ClearFaults | McuState | BenchSet | BenchHold | BenchArm | BenchState


def _kth(message: McuState) -> tuple[int, ...]:
    out = []
    for name in ("kth_frames", "kth_crc_errors", "kth_alt_crc_errors"):
        pair = tuple(getattr(message, name))
        if len(pair) != 2:
            raise LinkError(f"{name} holds two counters (M, H)")
        for v in pair:
            _check_range(name, v, 0, 0xFFFF)
        out += pair
    return tuple(out)


def kth_counter_delta(new: int, old: int) -> int:
    """How much a v3 KTH counter rose between two adjacent STATEs of one boot: unsigned modulo 2^16 (contract 3.3).
    Never :func:`wheel_count_delta`'s signed half-range reading -- these counters only rise."""
    return (int(new) - int(old)) & 0xFFFF


def _payload(message: Message) -> tuple[int, bytes]:
    if isinstance(message, Drive):
        return TYPE_DRIVE, _DRIVE.pack(
            message.left_wheel_rad_s,
            message.right_wheel_rad_s,
            message.steering_rad,
            message.lift_m,
            message.valid_after_echo_ms,
            (_LIFT_HOLD if message.lift_hold else 0) | (_LIFT_LOWER if message.lift_lower else 0)
            | (_LIFT_RAISE if message.lift_raise else 0),
            message.arm_gen,
            message.boot_id,
            message.echo_mcu_time_us,
        )
    if isinstance(message, Commission):
        return TYPE_COMMISSION, _COMMISSION.pack(
            message.axis, message.duty_e4, message.valid_after_echo_ms, message.arm_gen, message.boot_id,
            message.echo_mcu_time_us)
    if isinstance(message, BenchSet):
        return TYPE_BENCH_SET, _BENCH_SET.pack(
            message.boot_id, message.echo_mcu_time_us, message.run_id, message.mode, message.axis, message.source,
            message.count_sign, message.bypass, *message.duty_max_e4, *message.time_ms, message.stop_counts,
            message.drv_cfg, message.current_limit_ma)
    if isinstance(message, BenchHold):
        return TYPE_BENCH_HOLD, _BENCH_HOLD.pack(
            message.boot_id, message.arm_gen, message.echo_mcu_time_us, message.valid_after_echo_ms, message.run_id,
            message.axis, message.source, message.target_kind, message.target_value, message.cpr, message.kp,
            message.ki, message.kd, message.deadband_counts, message.duty_max_e4, message.min_duty_e4, message.sign,
            message.slew_e4_per_s, message.current_limit_ma)
    if isinstance(message, BenchArm):
        return TYPE_BENCH_ARM, _BENCH_ARM.pack(message.boot_id, message.echo_mcu_time_us, message.run_id)
    if isinstance(message, BenchState):
        return TYPE_BENCH_STATE, _BENCH_STATE.pack(
            message.pair_seq, message.run_id, message.result_run_id, message.axis, message.source,
            message.count_state, message.kth_lost, message.raw_angle, message.cumulative, message.target,
            message.distance_ref, message.cut_position, message.stop_reason, message.distance_confirm,
            message.blocked, message.dropped_pairs, message.evidence_age_ms, message.end_evidence_age_ms,
            message.mcu_bypass, message.drive, message.conn_gen, message.run_flags, message.result_axis,
            message.result_source, message.deadband_entries, message.result_bypass)
    if isinstance(message, Arm):
        if message.teleop_flags is not None:
            return TYPE_ARM, _ARM13.pack(message.boot_id, message.echo_mcu_time_us, message.teleop_flags)
        return TYPE_ARM, _ARM.pack(message.boot_id, message.echo_mcu_time_us)
    if isinstance(message, Disarm):
        return TYPE_DISARM, b""
    if isinstance(message, ClearFaults):
        return TYPE_CLEAR_FAULTS, _CLEAR.pack(message.boot_id)
    if isinstance(message, McuState):
        if message.battery_adc is not None:
            return TYPE_STATE, _STATE_BATTERY.pack(*_state_fields(message), message.battery_adc)
        return TYPE_STATE, _STATE.pack(*_state_fields(message))
    raise TypeError(f"not an mcu-link message: {message!r}")


def _state_fields(message: McuState) -> tuple:
    return (
        message.mcu_time_us,
        message.boot_id,
        message.arm_gen,
        message.last_rx_seq,
        int(message.mode),
        int(message.reject_reason),
        int(message.fault_flags),
        message.wheel_count_left,
        message.wheel_count_right,
        message.wheel_rate_left_rad_s,
        message.wheel_rate_right_rad_s,
        message.steering_rad,
        message.lift_m,
        *message.current_ma,
        *message.duty_e4,
        *message.driver_status,
        message.rx_errors,
        message.cycle_overruns,
        int(message.flags),
        int(message.reset_cause),
        *_kth(message),
        message.lift_count,
        message.lift_origin_count,
        message.lift_epoch,
        message.lift_status,
        message.lift_zero_frames,
        message.lift_peak_step,
        message.vehicle_calibration,
        message.state_slot,
        message.lift_interval_max_us,
        message.lift_count_age_us,
    )


def encode(message: Message, seq: int) -> bytes:
    """Wire bytes of ``message`` (COBS-encoded, with the 0x00 delimiter)."""
    _check_range("seq", seq, 0, 0xFFFF)
    type_, payload = _payload(message)
    body = _HEADER.pack(VERSION, type_, seq) + payload
    body += crc16_ccitt_false(body).to_bytes(2, "little")
    if len(body) > BODY_MAX:
        raise ValueError("message exceeds the frame size")
    return cobs_encode(body) + b"\x00"


def _state(fields: tuple, battery: int | None = None) -> McuState:
    mode, reject, faults, flags, cause = fields[4], fields[5], fields[6], fields[27], fields[28]
    if mode > max(Mode) or reject > max(RejectReason) or cause > max(ResetCause):
        raise LinkError("mode, reject reason or reset cause out of range")
    if faults & ~_FAULT_MASK or flags & ~_STATE_FLAG_MASK:
        raise LinkError("undefined fault or state flag bit set")
    return McuState(
        mcu_time_us=fields[0],
        boot_id=fields[1],
        arm_gen=fields[2],
        last_rx_seq=fields[3],
        mode=Mode(mode),
        reject_reason=RejectReason(reject),
        fault_flags=FaultFlag(faults),
        wheel_count_left=fields[7],
        wheel_count_right=fields[8],
        wheel_rate_left_rad_s=fields[9],
        wheel_rate_right_rad_s=fields[10],
        steering_rad=fields[11],
        lift_m=fields[12],
        current_ma=tuple(fields[13:17]),
        duty_e4=tuple(fields[17:21]),
        driver_status=tuple(fields[21:25]),
        rx_errors=fields[25],
        cycle_overruns=fields[26],
        flags=StateFlag(flags),
        reset_cause=ResetCause(cause),
        kth_frames=tuple(fields[29:31]),
        kth_crc_errors=tuple(fields[31:33]),
        kth_alt_crc_errors=tuple(fields[33:35]),
        lift_count=fields[35],
        lift_origin_count=fields[36],
        lift_epoch=fields[37],
        lift_status=fields[38],
        lift_zero_frames=fields[39],
        lift_peak_step=fields[40],
        vehicle_calibration=fields[41],
        state_slot=fields[42],
        lift_interval_max_us=fields[43],
        lift_count_age_us=fields[44],
        battery_adc=battery,
    )


def decode(body: bytes) -> tuple[int, Message]:
    """Decode a CRC-checked body without its CRC (as :class:`FrameDecoder` returns)."""
    if len(body) < _HEADER.size:
        raise LinkError("body too short")
    version, type_, seq = _HEADER.unpack_from(body)
    if version != VERSION:
        raise LinkError(f"unsupported version {version}")
    payload = body[_HEADER.size :]
    layouts = {
        TYPE_DRIVE: _DRIVE,
        TYPE_ARM: _ARM,
        TYPE_CLEAR_FAULTS: _CLEAR,
        TYPE_STATE: _STATE,
        TYPE_COMMISSION: _COMMISSION,
        TYPE_BENCH_SET: _BENCH_SET,
        TYPE_BENCH_HOLD: _BENCH_HOLD,
        TYPE_BENCH_ARM: _BENCH_ARM,
        TYPE_BENCH_STATE: _BENCH_STATE,
    }
    if type_ == TYPE_DISARM:
        if payload:
            raise LinkError("DISARM carries no payload")
        return seq, Disarm()
    layout = layouts.get(type_)
    if layout is None:
        raise LinkError(f"unknown message type 0x{type_:02x}")
    if type_ == TYPE_ARM and len(payload) == _ARM13.size:
        return seq, Arm(*_ARM13.unpack(payload))
    battery = None
    if type_ == TYPE_STATE and len(payload) == _STATE_BATTERY.size:
        battery = _STATE_BATTERY.unpack(payload)[-1]
        payload = payload[: _STATE.size]
    if len(payload) != layout.size:
        raise LinkError(f"type 0x{type_:02x} needs {layout.size} payload bytes")
    fields = layout.unpack(payload)
    try:
        if type_ == TYPE_DRIVE:
            if fields[5] & ~(_LIFT_HOLD | _LIFT_LOWER | _LIFT_RAISE):
                raise LinkError("undefined DRIVE flag bit set")
            message: Message = Drive(
                *fields[:5], bool(fields[5] & _LIFT_HOLD), *fields[6:], lift_lower=bool(fields[5] & _LIFT_LOWER),
                lift_raise=bool(fields[5] & _LIFT_RAISE),
            )
        elif type_ == TYPE_ARM:
            message = Arm(*fields)
        elif type_ == TYPE_CLEAR_FAULTS:
            message = ClearFaults(*fields)
        elif type_ == TYPE_COMMISSION:
            message = Commission(*fields)
        elif type_ == TYPE_BENCH_SET:
            message = BenchSet(*fields[:8], tuple(fields[8:12]), tuple(fields[12:16]), fields[16], fields[17], fields[18])
        elif type_ == TYPE_BENCH_HOLD:
            message = BenchHold(*fields)
        elif type_ == TYPE_BENCH_ARM:
            message = BenchArm(*fields)
        elif type_ == TYPE_BENCH_STATE:
            message = BenchState(*fields)
        else:
            message = _state(fields, battery)
    except LinkError:
        raise
    except ValueError as error:
        raise LinkError(str(error)) from error
    return seq, message


@dataclass(frozen=True)
class Received:
    """A decoded message and the host ``time.monotonic_ns()`` its bytes were read at (the link's clock: a
    ``hostclock.PairClock`` in live use, which also keeps the stamp's RAW twin)."""

    seq: int
    message: Message
    received_ns: int


class LinkDecoder:
    """Byte stream -> :class:`Received` messages; framing and message errors counted."""

    def __init__(self) -> None:
        self._frames = FrameDecoder()
        self._message_errors = 0

    @property
    def errors(self) -> int:
        return self._frames.errors + self._message_errors

    def discard_partial(self) -> None:
        """A new connection starts clean: a half frame of the old one is dropped, the error counts kept."""
        self._frames.discard()

    def feed(self, data: bytes, received_ns: int) -> list[Received]:
        received = []
        for body in self._frames.feed(data):
            try:
                seq, message = decode(body)
            except LinkError:
                self._message_errors += 1
                continue
            received.append(Received(seq, message, received_ns))
        return received


def valid_after_echo_ms(expires_ns: int, state_received_ns: int) -> int:
    """DRIVE validity counted from the echoed STATE (contract section 2).

    Both times are host ``time.monotonic_ns()``; ``state_received_ns`` is when the
    STATE whose ``mcu_time_us`` is echoed was read. The MONOTONIC span is turned into
    the MCU milliseconds it surely covers (``hostclock.mcu_span_ms``: a slewed host
    clock and a fast MCU clock, so the board never runs past the host's expiry).
    Rounds down and clamps to the field; raises ``ValueError`` when less than 1 ms is left.
    """
    remaining_ms = mcu_span_ms(expires_ns - state_received_ns)
    if remaining_ms < 1:
        raise ValueError("the command has less than 1 ms left")
    return min(remaining_ms, 0xFFFF)


def wheel_count_delta(newer: int, older: int) -> int:
    """Difference of two 32-bit modular wheel counts, in -2**31 .. 2**31 - 1."""
    return (newer - older + 2**31) % 2**32 - 2**31
