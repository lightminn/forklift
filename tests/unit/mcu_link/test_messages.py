import math
import struct

import pytest

from forklift_core.mcu_link.framing import BODY_MAX, cobs_decode, cobs_encode, crc16_ccitt_false
from forklift_core.mcu_link.messages import (
    Arm,
    ClearFaults,
    Commission,
    Disarm,
    Drive,
    FaultFlag,
    LinkDecoder,
    LinkError,
    McuState,
    Mode,
    RejectReason,
    ResetCause,
    StateFlag,
    decode,
    encode,
    valid_after_echo_ms,
    wheel_count_delta,
)

# mcu-link/4 contract section 6 golden vectors (v4: every vector remade, the version is in every CRC; STATE grows the
# lift multi-turn tail, zero in 0102/0103).
ARM_1234 = "0e04023412efbeadde0403020105010103806d00"
# teleop degraded-parts plan 1.1: the 13-byte ARM, teleop_flags 0x07 (DEGRADE, steering off, lift off)
ARM_FLAGS_1235 = "0e04023512efbeadde04030201050101040710e300"
DRIVE_0007 = (
    "04040107010103c03f010310c00101073e9a99993e960b010302efbeaddeefcdab0201"
    "0101038cab00"
)
# lift L2a-2 (plan 3): DRIVE flags bit1 lift_lower
DRIVE_LIFT_LOWER_000B = "0404010b0101010101010101010101010101010102960b020302efbeaddeefcdab0201010103c5c100"
# lift by drive time (plan 2026-12-17): flags bit2 lift_raise
DRIVE_LIFT_RAISE_000C = "0404010c0101010101010101010101010101010102960b040302efbeaddeefcdab0201010103043200"
CLEAR_0008 = "0404040807efbeaddebc0600"
DISARM_0009 = "0404030903f9ad00"
COMMISSION_000A = "0404050a050224fa960a0302efbeaddeefcdab02010101036f6e00"
STATE_0102 = (
    "0a04810201443322110201010eefbeadde03020201020701800108c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "02110202020b063412ffff030101010301070101010101010101010101010101010101"
    "0101010101010101032f1900"
)
STATE_0103 = (
    "0a04810301443322110201010befbeadde030202010207010a4a01c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "0211020203d90203800104ffff02020503ff7f01010101010101010101010101010101"
    "010101010101010103734500"
)
# v4: the lift multi-turn tail (lift multi-turn plan 2.6): 0104 count_valid (+ current_fresh, last loss gap),
# 0105 count_tentative with every modular counter at its top (last loss zero), 0106 a skipped and wrapped state_slot.
STATE_0104 = (
    "0a04810401443322110201010eefbeadde03020201020701800108c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "02110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a010c9001d4"
    "c3b2a10401e803fa03466b00"
)
STATE_0105 = (
    "0a04810501443322110201010eefbeadde03020201020701800108c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "02110202020b063412ffff0301010103010705ffffffff01010114ffffc6ffffffffd4"
    "c3b2a10501ffffffff061300"
)
STATE_0106 = (
    "0a04810601443322110201010eefbeadde03020201020701800108c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "02110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a01089001d4"
    "c3b2a10104e803fa03bd0500"
)
# version 4 battery tail (battery plan 1): state_0104 with state_slot 0x0107 and battery_adc 0x5A5A, 111 bytes
STATE_0107 = (
    "0a04810701443322110201010eefbeadde03020201020701800108c01dfefff1fb0901"
    "0103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e0"
    "02110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a010c9001d4"
    "c3b2a10701e803fa055a5aa5e800"
)

DRIVE = Drive(
    left_wheel_rad_s=1.5,
    right_wheel_rad_s=-2.25,
    steering_rad=0.125,
    lift_m=struct.unpack("<f", struct.pack("<f", 0.3))[0],
    valid_after_echo_ms=150,
    lift_hold=True,
    arm_gen=0x0203,
    boot_id=0xDEADBEEF,
    echo_mcu_time_us=0x00000001_00ABCDEF,
)
STATE = McuState(
    mcu_time_us=0x00000002_11223344,
    boot_id=0xDEADBEEF,
    arm_gen=0x0203,
    last_rx_seq=0x0102,
    mode=Mode.ARMED,
    reject_reason=RejectReason.ZERO_FIRST,
    fault_flags=FaultFlag.ESTOP_INPUT
    | FaultFlag.CYCLE_OVERRUN
    | FaultFlag.CURRENT_SENSE_INVALID,
    wheel_count_left=-123456,
    wheel_count_right=654321,
    wheel_rate_left_rad_s=1.25,
    wheel_rate_right_rad_s=-0.5,
    steering_rad=0.0625,
    lift_m=0.75,
    current_ma=(1500, -200, 30, 4000),
    duty_e4=(5000, -10000, 2500, 0),
    driver_status=(0xC0, 0xC4, 0xE0, 0x00),
    rx_errors=17,
    cycle_overruns=2,
    flags=StateFlag.LIMITED | StateFlag.COMMAND_FRESH | StateFlag.DRIVERS_READY,
    kth_frames=(0x1234, 0xFFFF),
    kth_crc_errors=(3, 0),
    kth_alt_crc_errors=(0x0100, 7),
    lift_count_age_us=0,
)
# v2: one axis's commissioning duty, and the new fault and build bits with a reset cause (every flag bit is defined)
COMMISSION = Commission(axis=2, duty_e4=-1500, valid_after_echo_ms=150, arm_gen=0x0203, boot_id=0xDEADBEEF,
                        echo_mcu_time_us=0x00000001_00ABCDEF)
STATE_V2_BITS = McuState(
    **{**STATE.__dict__,
       "fault_flags": FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_JUMP_L
       | FaultFlag.COMMISSION_TIME_LIMIT,
       "flags": StateFlag.LIMITED | StateFlag.DRIVERS_READY | StateFlag.COMMISSION_BUILD | StateFlag.OUTPUTS_LOCKED
       | StateFlag.ESTOP_UNWIRED,
       "reset_cause": ResetCause.IWDG,
       "kth_frames": (0x8000, 1), "kth_crc_errors": (0xFFFF, 2), "kth_alt_crc_errors": (5, 0x7FFF)},
)

LIFT_0104 = dict(lift_count=0x7FFFF123, lift_origin_count=-5, lift_epoch=1, lift_status=0x8A, lift_zero_frames=0,
                 lift_peak_step=400, vehicle_calibration=0xA1B2C3D4, state_slot=0x0104, lift_interval_max_us=1000,
                 lift_count_age_us=250)
STATE_V4_VALID = McuState(**{**STATE.__dict__, **LIFT_0104})
STATE_V4_TENTATIVE = McuState(**{**STATE.__dict__, "lift_count": -1, "lift_origin_count": 0, "lift_epoch": 0xFFFF,
                                 "lift_status": 0xC6, "lift_zero_frames": 0xFFFF, "lift_peak_step": 0xFFFF,
                                 "vehicle_calibration": 0xA1B2C3D4, "state_slot": 0x0105,
                                 "lift_interval_max_us": 0xFFFF, "lift_count_age_us": 0xFFFF})
STATE_V4_SLOT = McuState(**{**STATE.__dict__, **LIFT_0104, "state_slot": 0x0001})

GOLDEN = [
    (Arm(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000005_01020304), 0x1234, ARM_1234),
    (Arm(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000005_01020304, teleop_flags=0x07), 0x1235, ARM_FLAGS_1235),
    (DRIVE, 7, DRIVE_0007),
    (Drive(0.0, 0.0, 0.0, 0.0, 150, False, 0x0203, 0xDEADBEEF, 0x00000001_00ABCDEF, lift_lower=True), 0x000B,
     DRIVE_LIFT_LOWER_000B),
    (Drive(0.0, 0.0, 0.0, 0.0, 150, False, 0x0203, 0xDEADBEEF, 0x00000001_00ABCDEF, lift_raise=True), 0x000C,
     DRIVE_LIFT_RAISE_000C),
    (ClearFaults(boot_id=0xDEADBEEF), 8, CLEAR_0008),
    (Disarm(), 9, DISARM_0009),
    (STATE, 0x0102, STATE_0102),
    (COMMISSION, 0x000A, COMMISSION_000A),
    (STATE_V2_BITS, 0x0103, STATE_0103),
    (STATE_V4_VALID, 0x0104, STATE_0104),
    (STATE_V4_TENTATIVE, 0x0105, STATE_0105),
    (STATE_V4_SLOT, 0x0106, STATE_0106),
]


def body_of(wire_hex: str) -> bytes:
    raw = cobs_decode(bytes.fromhex(wire_hex)[:-1])
    return raw[:-2]


@pytest.mark.parametrize(("message", "seq", "wire"), GOLDEN)
def test_golden_vectors_encode(message, seq, wire):
    assert encode(message, seq).hex() == wire


@pytest.mark.parametrize(("message", "seq", "wire"), GOLDEN)
def test_golden_vectors_decode(message, seq, wire):
    assert decode(body_of(wire)) == (seq, message)


def test_state_si_views():
    assert STATE.current_a == (1.5, -0.2, 0.03, 4.0)
    assert STATE.duty == (0.5, -1.0, 0.25, 0.0)


def test_drive_rejects_bad_values():
    with pytest.raises(ValueError):
        Drive(math.nan, 0, 0, 0, 100, False, 1, 1, 0)
    with pytest.raises(ValueError):
        Drive(0, 0, math.inf, 0, 100, False, 1, 1, 0)
    for bad in ({"valid_after_echo_ms": 0}, {"arm_gen": 0}, {"boot_id": 0}):
        kwargs = dict(
            left_wheel_rad_s=0,
            right_wheel_rad_s=0,
            steering_rad=0,
            lift_m=0,
            valid_after_echo_ms=100,
            lift_hold=False,
            arm_gen=1,
            boot_id=1,
            echo_mcu_time_us=0,
        )
        kwargs.update(bad)
        with pytest.raises(ValueError):
            Drive(**kwargs)
    with pytest.raises(ValueError):
        Arm(boot_id=0, echo_mcu_time_us=0)
    with pytest.raises(ValueError):
        Arm(boot_id=1, echo_mcu_time_us=0, teleop_flags=256)
    with pytest.raises(ValueError):
        ClearFaults(boot_id=2**32)


def _body(type_: int, payload: bytes) -> bytes:
    return struct.pack("<BBH", 4, type_, 5) + payload


STATE_FORMAT = "<QIHHBBIiiffff4h4h4BHHBB6HiiHBHHIHHH"  # v4


@pytest.mark.parametrize(
    ("index", "value"),
    [
        (4, 6),  # mode beyond ESTOP
        (5, 16),  # reject reason beyond estop_unwired
        (6, 1 << 25),  # undefined fault bit
        (28, 5),  # reset cause beyond OTHER
    ],
)
def test_decode_rejects_undefined_bits_and_enums(index, value):
    fields = list(struct.unpack(STATE_FORMAT, body_of(STATE_0102)[4:]))
    fields[index] = value
    with pytest.raises(LinkError):
        decode(_body(0x81, struct.pack(STATE_FORMAT, *fields)))


def test_decode_rejects_bad_framing_fields():
    with pytest.raises(LinkError):
        decode(struct.pack("<BBH", 1, 0x03, 0))  # version 1 (mcu-link/1)
    with pytest.raises(LinkError):
        decode(struct.pack("<BBH", 2, 0x7F, 0))  # unknown type
    with pytest.raises(LinkError):
        decode(struct.pack("<BBH", 2, 0x02, 0) + bytes(11))  # ARM payload 11 bytes
    with pytest.raises(LinkError):
        decode(struct.pack("<BBH", 2, 0x05, 0) + bytes(18))  # COMMISSION payload 18 bytes


def test_link_decoder_keeps_host_receive_time():
    decoder = LinkDecoder()
    wire = bytes.fromhex(STATE_0102) + b"\x55\x00" + bytes.fromhex(DISARM_0009)
    received = decoder.feed(wire, received_ns=123_456_789)
    assert [r.seq for r in received] == [0x0102, 9]
    assert received[0].message == STATE
    assert all(r.received_ns == 123_456_789 for r in received)
    assert decoder.errors == 1



def test_the_hil_cut_poison_closes_any_head_of_a_state():
    """The HIL model's cut recovery (mcu_model.c POISON_LEN = LINK_WIRE_MAX): LINK_WIRE_MAX - 1 bytes of 0x01 and a
    delimiter after any head of a v4 STATE leave no frame -- the head and the poison overflow together, and the next
    whole STATE decodes alone (Codex lift r18 P2-2: the v3 poison of 96 let a 20-byte head of seq 0x8354 through)."""
    poison = b"\x01" * (BODY_MAX + 2) + b"\x00"  # LINK_WIRE_MAX - 1 = 117 before the delimiter
    old = b"\x01" * 96 + b"\x00"
    head = encode(STATE_V4_VALID, 0x8354)[:20]
    assert [r.seq for r in LinkDecoder().feed(head + old, received_ns=0)] == [0x8354]  # the v3 poison's hole
    for msg in (STATE, STATE_V4_VALID, STATE_V4_TENTATIVE):
        for seq in range(0, 0x10000, 0x0101):
            wire = encode(msg, seq)
            for cut in range(1, len(wire)):  # every head, the one missing only its delimiter included
                decoder = LinkDecoder()
                got = decoder.feed(wire[:cut] + poison + wire, received_ns=0)
                assert [r.seq for r in got] == [seq], (seq, cut)
                assert decoder.errors == 1

def test_link_decoder_counts_message_level_errors():
    body = struct.pack("<BBH", 1, 0x7F, 0)
    raw = body + crc16_ccitt_false(body).to_bytes(2, "little")
    decoder = LinkDecoder()
    assert decoder.feed(cobs_encode(raw) + b"\x00", received_ns=0) == []
    assert decoder.errors == 1


def test_valid_after_echo_ms():
    # the MCU milliseconds a MONOTONIC span surely covers: x (1 - 0.001) / (1 + 0.1255), rounded down (hostclock v3)
    assert valid_after_echo_ms(1_150_000_000, 1_000_000_000) == 133
    assert valid_after_echo_ms(1_150_999_999, 1_000_000_000) == 134  # 134.4, rounded down
    assert valid_after_echo_ms(1_002_000_000, 1_000_000_000) == 1
    assert valid_after_echo_ms(10**12, 0) == 65535  # clamped to the field
    for expires in (1_000_000_000, 1_000_999_999, 1_001_100_000, 999_000_000):  # nothing left to send
        with pytest.raises(ValueError):
            valid_after_echo_ms(expires, 1_000_000_000)


def test_wheel_count_delta_is_modular():
    assert wheel_count_delta(-(2**31), 2**31 - 1) == 1
    assert wheel_count_delta(5, 10) == -5


def test_the_golden_vectors_are_the_contract_formats_with_the_standard_crc():
    """Independent of the module: struct formats of the contract and binascii's CRC-16/CCITT-FALSE."""
    import binascii

    body = struct.pack("<BBH", 4, 0x05, 0x000A) + struct.pack("<BhHHIQ", 2, -1500, 150, 0x0203, 0xDEADBEEF,
                                                               0x00000001_00ABCDEF)
    body += binascii.crc_hqx(body, 0xFFFF).to_bytes(2, "little")
    assert cobs_encode(body) + b"\x00" == bytes.fromhex(COMMISSION_000A)
    fields = (0x00000002_11223344, 0xDEADBEEF, 0x0203, 0x0102, 2, 7, (1 << 17) | (1 << 19) | (1 << 22) | (1 << 24),
              -123456, 654321, 1.25, -0.5, 0.0625, 0.75, 1500, -200, 30, 4000, 5000, -10000, 2500, 0,
              0xC0, 0xC4, 0xE0, 0x00, 17, 2, 0x01 | 0x08 | 0x10 | 0x40 | 0x80, 2,
              0x8000, 1, 0xFFFF, 2, 5, 0x7FFF,  # v3: kth_frames, kth_crc_errors, kth_alt_crc_errors (M, H)
              0, 0, 0, 0, 0, 0, 0, 0, 0, 0)  # v4: the lift tail, zero
    body = struct.pack("<BBH", 4, 0x81, 0x0103) + struct.pack("<QIHHBBIiiffff4h4h4BHHBB6HiiHBHHIHHH", *fields)
    body += binascii.crc_hqx(body, 0xFFFF).to_bytes(2, "little")
    assert cobs_encode(body) + b"\x00" == bytes.fromhex(STATE_0103)
    v4 = struct.pack("<iiHBHHIHHH", 0x7FFFF123, -5, 1, 0x8A, 0, 400, 0xA1B2C3D4, 0x0104, 1000, 250)
    raw = cobs_decode(bytes.fromhex(STATE_0104)[:-1])
    assert raw[0] == 4 and raw[-2 - len(v4):-2] == v4
    assert binascii.crc_hqx(raw[:-2], 0xFFFF).to_bytes(2, "little") == raw[-2:]


@pytest.mark.parametrize("kw", [dict(axis=4), dict(axis=-1), dict(duty_e4=10001), dict(duty_e4=-10001),
                                dict(valid_after_echo_ms=0), dict(arm_gen=0), dict(boot_id=0)])
def test_commission_rejects_out_of_range_values(kw):
    base = dict(axis=0, duty_e4=0, valid_after_echo_ms=150, arm_gen=1, boot_id=1, echo_mcu_time_us=0)
    with pytest.raises(ValueError):
        Commission(**{**base, **kw})


# --- v3: the KTH counters (contract 3.3) ---------------------------------------------------------------------------

@pytest.mark.parametrize("version", [2, 3])
def test_older_version_frames_are_refused(version):
    body = struct.pack("<BBH", version, 0x03, 9)
    with pytest.raises(LinkError, match="version"):
        decode(body)


def test_the_kth_counters_round_trip_at_their_bounds():
    for vals in ((0, 0, 0, 0, 0, 0), (0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF), (1, 2, 3, 4, 5, 6)):
        st = McuState(**{**STATE.__dict__, "kth_frames": vals[0:2], "kth_crc_errors": vals[2:4],
                         "kth_alt_crc_errors": vals[4:6]})
        _seq, back = decode(body_of(encode(st, 1).hex()))
        assert (back.kth_frames, back.kth_crc_errors, back.kth_alt_crc_errors) == (vals[0:2], vals[2:4], vals[4:6])


@pytest.mark.parametrize("field, bad", [("kth_frames", (0x10000, 0)), ("kth_crc_errors", (0, -1)),
                                        ("kth_alt_crc_errors", (1,))])
def test_a_kth_counter_out_of_range_is_not_encoded(field, bad):
    with pytest.raises((LinkError, ValueError, struct.error)):
        encode(McuState(**{**STATE.__dict__, field: bad}), 1)


def test_the_kth_counter_delta_is_unsigned_modular():
    from forklift_core.mcu_link.messages import kth_counter_delta

    assert kth_counter_delta(5, 0xFFFE) == 7
    assert kth_counter_delta(0x8000, 0) == 0x8000  # never the signed half-range reading
    assert kth_counter_delta(3, 3) == 0


def test_a_v4_state_fills_the_largest_body():

    assert len(body_of(STATE_0102)) + 2 == 115  # body_of drops the CRC; the battery tail adds 2 (BODY_MAX 117)
    assert max(len(bytes.fromhex(w)) for w in (STATE_0102, STATE_0104, STATE_0105, STATE_0106)) == 117  # wire


# --- v4: the lift multi-turn tail (lift multi-turn plan 2.6) -------------------------------------------------------

def test_the_lift_status_views():
    from forklift_core.mcu_link.messages import LiftLossCause, LiftStatus

    assert STATE_V4_VALID.lift_count_valid and STATE_V4_VALID.lift_current_fresh
    assert not STATE_V4_VALID.lift_count_tentative and not STATE_V4_VALID.lift_homed
    assert STATE_V4_VALID.lift_loss_cause is LiftLossCause.GAP
    assert STATE_V4_TENTATIVE.lift_flags == LiftStatus.COUNT_VALID | LiftStatus.COUNT_TENTATIVE
    assert STATE_V4_TENTATIVE.lift_loss_cause is LiftLossCause.ZERO
    assert STATE.lift_loss_cause is LiftLossCause.NONE and not STATE.lift_count_valid


@pytest.mark.parametrize("field, bad", [("lift_count", 2**31), ("lift_origin_count", -(2**31) - 1),
                                        ("lift_epoch", 0x10000), ("lift_status", 0x100), ("lift_zero_frames", -1),
                                        ("lift_peak_step", 0x10000), ("vehicle_calibration", 2**32),
                                        ("state_slot", -1), ("lift_interval_max_us", 0x10000),
                                        ("lift_count_age_us", 0x10000)])
def test_a_lift_tail_value_out_of_range_is_refused(field, bad):
    with pytest.raises(ValueError):
        McuState(**{**STATE.__dict__, field: bad})


def test_the_lift_tail_round_trips_at_its_bounds():
    for tail in (dict(lift_count=-(2**31), lift_origin_count=2**31 - 1, lift_epoch=0, lift_status=0xFF,
                      lift_zero_frames=0, lift_peak_step=0, vehicle_calibration=0, state_slot=0xFFFF,
                      lift_interval_max_us=0, lift_count_age_us=0),
                 dict(lift_count=2**31 - 1, lift_origin_count=-(2**31), lift_epoch=0xFFFF, lift_status=0,
                      lift_zero_frames=0xFFFF, lift_peak_step=0xFFFF, vehicle_calibration=2**32 - 1,
                      state_slot=0, lift_interval_max_us=0xFFFF, lift_count_age_us=0xFFFF)):
        st = McuState(**{**STATE.__dict__, **tail})
        assert decode(body_of(encode(st, 1).hex())) == (1, st)


def test_the_twelve_byte_arm_has_no_teleop_flags_and_the_thirteen_byte_one_carries_any_byte():
    # teleop degraded-parts plan 1.1: 12 B decodes with no flags (None, i.e. 0); 13 B carries the byte as sent --
    # unknown bits are the firmware's BAD_VALUE, not a codec error
    from forklift_core.mcu_link.messages import LinkDecoder

    (frame,) = LinkDecoder().feed(bytes.fromhex(ARM_1234), received_ns=0)
    assert frame.message.teleop_flags is None
    (frame,) = LinkDecoder().feed(bytes.fromhex(ARM_FLAGS_1235), received_ns=0)
    assert frame.message.teleop_flags == 0x07
    body = _body(0x02, struct.pack("<IQB", 1, 0, 0xF8))
    assert decode(body)[1].teleop_flags == 0xF8
    with pytest.raises(LinkError):
        decode(_body(0x02, struct.pack("<IQH", 1, 0, 0)))  # 14 bytes


# --- version 4 battery tail (docs/plans/2026-12-08-battery-voltage.md 1) ------------------------------------------

STATE_V4_BATTERY = McuState(**{**STATE_V4_VALID.__dict__, "battery_adc": 0x5A5A, "state_slot": 0x0107})


def _battery_wire(state_hex_0104_fields_seq: int) -> bytes:
    """The 111-byte STATE built field by field, independently of the codec: state_0104's payload, its state_slot
    0x0107, then battery_adc 0x5A5A (u16 little endian)."""
    import binascii

    raw = cobs_decode(bytes.fromhex(STATE_0104)[:-1])[:-2]
    head, payload = bytearray(raw[:4]), bytearray(raw[4:])
    head[2:4] = state_hex_0104_fields_seq.to_bytes(2, "little")
    payload[103:105] = (0x0107).to_bytes(2, "little")  # state_slot: after the 103 bytes before it
    body = bytes(head) + bytes(payload) + (0x5A5A).to_bytes(2, "little")
    body += binascii.crc_hqx(body, 0xFFFF).to_bytes(2, "little")
    return cobs_encode(body) + b"\x00"


def test_the_battery_state_is_111_bytes_and_matches_the_vector():
    assert len(body_of(STATE_0107)) == 4 + 111
    assert bytes.fromhex(STATE_0107) == _battery_wire(0x0107)
    assert encode(STATE_V4_BATTERY, 0x0107) == bytes.fromhex(STATE_0107)
    seq, back = decode(body_of(STATE_0107))
    assert seq == 0x0107 and back == STATE_V4_BATTERY and back.battery_adc == 0x5A5A


def test_a_109_byte_state_reads_battery_none_not_zero():
    _seq, back = decode(body_of(STATE_0104))
    assert back.battery_adc is None
    assert encode(STATE_V4_VALID, 0x0104) == bytes.fromhex(STATE_0104)  # None encodes the 109-byte form


def test_a_battery_of_zero_is_sent_as_zero():
    st = McuState(**{**STATE.__dict__, "battery_adc": 0})
    _seq, back = decode(body_of(encode(st, 1).hex()))
    assert back.battery_adc == 0 and len(body_of(encode(st, 1).hex())) == 4 + 111


@pytest.mark.parametrize("extra", [1, 3, 4])
def test_other_state_lengths_are_refused(extra):
    body = body_of(STATE_0104) + b"\x00" * extra
    with pytest.raises(LinkError, match="payload bytes"):
        decode(body)


@pytest.mark.parametrize("bad", [-1, 0x10000])
def test_a_battery_reading_out_of_range_is_refused(bad):
    with pytest.raises(ValueError):
        McuState(**{**STATE.__dict__, "battery_adc": bad})


def test_the_battery_state_fills_the_largest_body_and_frames():
    assert len(body_of(STATE_0107)) + 2 == BODY_MAX == 117
    assert len(LinkDecoder().feed(bytes.fromhex(STATE_0107), received_ns=0)) == 1
