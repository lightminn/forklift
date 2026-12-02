"""Bench extension of mcu-link (contract section 8, wire generation bench7): BENCH_SET, BENCH_HOLD, BENCH_ARM,
BENCH_STATE.

The golden vectors are shared with the firmware's test_link.c; the operating v3 vectors stay in test_messages.py."""

import binascii
import struct

import pytest

from forklift_core.mcu_link.framing import BODY_MAX, cobs_decode, cobs_encode
from forklift_core.mcu_link.messages import (
    TYPE_BENCH_ARM,
    TYPE_BENCH_HOLD,
    TYPE_BENCH_SET,
    TYPE_BENCH_STATE,
    BenchArm,
    BenchDriveState,
    BenchHold,
    BenchHoldTarget,
    BenchRunFlag,
    BenchSet,
    BenchState,
    LinkError,
    decode,
    encode,
)

BENCH_SET_000B = (
    "0403060b08efbeaddeefcdab020101010778563412010203010101010c10271027c409dc059bc420049bc4200330750103d0070101010101"
    "01010103e7d900"
)
BENCH_ARM_000C = "0403080c08efbeaddeefcdab0201010107785634124c7300"
BENCH_STATE_0103 = (
    "1003820301020178563412443322110201010abc0ac01dfefff1fb0906f9ffffff08010102010203020404fffffa04011305020201010103"
    "760900"
)

SET = BenchSet(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000001_00ABCDEF, run_id=0x12345678, mode=1, axis=2, source=0,
               count_sign=1, bypass=1, duty_max_e4=(10000, 10000, 2500, 1500), time_ms=(2147483, 2147483, 30000, 2000),
               stop_counts=0)
ARM = BenchArm(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000001_00ABCDEF, run_id=0x12345678)
STATE = BenchState(pair_seq=0x0102, run_id=0x12345678, result_run_id=0x11223344, axis=2, source=0, count_state=0,
                   kth_lost=0, raw_angle=0x0ABC, cumulative=-123456, target=654321, distance_ref=-7, cut_position=8,
                   stop_reason=1, distance_confirm=0, blocked=3, dropped_pairs=4, evidence_age_ms=0xFFFF,
                   end_evidence_age_ms=250, mcu_bypass=1, drive=0x13, conn_gen=5, run_flags=0, result_axis=2,
                   result_source=0)

# bench6 meaning (plan 4.2 A1b-1): an H KTH run stopping at -4096 with count_sign -1, and a provisional cut
# waiting for its confirmation (stop 9, confirm 0), H lost, run flags UNCLEAN | RES_UNCLEAN | RES_TENTATIVE, the
# live evidence age saturated (0xFFFE) and the end age 3 ms.
BENCH_SET_000D = "0403060d08efbeaddeefcdab020101010a0df0ad0b010301ff0201010c10271027dc05d0079bc420049bc42003d00701038813010104f0ffff010103df6f00"
BENCH_STATE_0202 = (
    "190382020201020df0ad0b0df0ad0b03010102230178ecffff0101010a78fcffff78ecffff090202010104feff03070213070b030101"
    "01031c7f00"
)
SET6 = BenchSet(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000001_00ABCDEF, run_id=0x0BADF00D, mode=1, axis=3, source=1,
                count_sign=-1, bypass=2, duty_max_e4=(10000, 10000, 1500, 2000), time_ms=(2147483, 2147483, 2000, 5000),
                stop_counts=-4096)
STATE6 = BenchState(pair_seq=0x0201, run_id=0x0BADF00D, result_run_id=0x0BADF00D, axis=3, source=1, count_state=1,
                    kth_lost=2, raw_angle=0x0123, cumulative=-5000, target=0, distance_ref=-904, cut_position=-5000,
                    stop_reason=9, distance_confirm=0, blocked=2, dropped_pairs=0, evidence_age_ms=0xFFFE,
                    end_evidence_age_ms=3, mcu_bypass=2, drive=0x13, conn_gen=7, run_flags=0x0B, result_axis=3,
                    result_source=1)

# bench7 meaning (plan 4.3 A1b-2): an H hold run's command (rel -4096, kp 0.5, kd 0.02, deadband 12, cap 0.15,
# min 0.12, count_sign -1), and its result: ended by the host's zero (stop 1) 4 counts off the target, the deadband
# entry count about to wrap (0xFFFE), the result's bypass LIFT_RANGE, run flags RES_HOLD.
BENCH_HOLD_0010 = "040307100aefbeadde0201efcdab02010101026404eeffc00403010304f0ffff02100101023f010101060ad7a33c0c0cdc05b004ff1027a00fc50700"
BENCH_STATE_0303 = (
    "0a038203030203eeffc004eeffc0040301010bff0fcccfffffc7cfffff01010106cbcfffff010101010102070205010b2309200301feff02"
    "f34400"
)
HOLD7 = BenchHold(boot_id=0xDEADBEEF, arm_gen=0x0102, echo_mcu_time_us=0x00000001_00ABCDEF, valid_after_echo_ms=100,
                  run_id=0x00C0FFEE, axis=3, source=1, target_kind=int(BenchHoldTarget.REL), target_value=-4096,
                  cpr=4096, kp=0.5, ki=0.0, kd=struct.unpack("<f", struct.pack("<f", 0.02))[0], deadband_counts=12,
                  duty_max_e4=1500, min_duty_e4=1200, sign=-1, slew_e4_per_s=10000,  # bench12: 1.0 duty/s
                  current_limit_ma=4000)  # bench15: a 4 A hold current limit
STATE7 = BenchState(pair_seq=0x0302, run_id=0x00C0FFEE, result_run_id=0x00C0FFEE, axis=3, source=1, count_state=1,
                    kth_lost=0, raw_angle=0x0FFF, cumulative=-12340, target=-12345, distance_ref=0,
                    cut_position=-12341, stop_reason=1, distance_confirm=0, blocked=0, dropped_pairs=0,
                    evidence_age_ms=7, end_evidence_age_ms=5, mcu_bypass=0, drive=0x23, conn_gen=9,
                    run_flags=int(BenchRunFlag.RES_HOLD), result_axis=3, result_source=1, deadband_entries=0xFFFE,
                    result_bypass=2)

# bench8 meaning (plan 4.5 A1c): an L MT distance run (count_sign -1, stop -4096), an R MT hold (rel 200, motor shaft
# CPR 8192), and the L run's result: reached at 70000 from 74096, the MT sample age (raw_angle) 3 ms, H's KTH lost
# while the L MT run goes on (kth_lost keeps M/H's bits whatever the source), run flags RES_DISTANCE.
BENCH_SET_0011 = "0403061108efbeaddeefcdab0201010104b8b8b802010302ff0101010bdc051027dc05dc05d00701049bc42003d0070103d007010104f0ffff01010392f500"
BENCH_HOLD_0012 = "040307120aefbeadde0302efcdab02010101026404b9b8b805010203c801010102200101023f01010101010101020c06dc05b0040101010103ab8c00"
BENCH_STATE_0404 = "0a038204040304b8b8b804b8b8b801050201020304701101010101010470210104701101020802010101020401010104130b400202010103af5200"
SET8 = BenchSet(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000001_00ABCDEF, run_id=0x00B8B8B8, mode=1, axis=0, source=2,
                count_sign=-1, bypass=0, duty_max_e4=(1500, 10000, 1500, 1500), time_ms=(2000, 2147483, 2000, 2000),
                stop_counts=-4096)
HOLD8 = BenchHold(boot_id=0xDEADBEEF, arm_gen=0x0203, echo_mcu_time_us=0x00000001_00ABCDEF, valid_after_echo_ms=100,
                  run_id=0x00B8B8B9, axis=1, source=2, target_kind=int(BenchHoldTarget.REL), target_value=200,
                  cpr=8192, kp=0.5, ki=0.0, kd=0.0, deadband_counts=12, duty_max_e4=1500, min_duty_e4=1200, sign=1)
STATE8 = BenchState(pair_seq=0x0403, run_id=0x00B8B8B8, result_run_id=0x00B8B8B8, axis=0, source=2, count_state=1,
                    kth_lost=2, raw_angle=3, cumulative=70000, target=0, distance_ref=74096, cut_position=70000,
                    stop_reason=8, distance_confirm=0, blocked=1, dropped_pairs=0, evidence_age_ms=4,
                    end_evidence_age_ms=0, mcu_bypass=0, drive=0x13, conn_gen=11,
                    run_flags=int(BenchRunFlag.RES_DISTANCE), result_axis=0, result_source=2, deadband_entries=0,
                    result_bypass=0)

# bench9 meaning (plan 4.6 A2): an M source-none duty run with the KTH-invalid and steering range bits (0x05), and its
# result: ended by the host's zero, result_bypass KTH_INVALID (0x04) and run_flags RES_KTH_INVALID_SEEN (0x80) apart.
BENCH_SET_0013 = "0403061308efbeaddeefcdab0201010104b9b9b903010203010501010bdc05dc05dc05dc05d0070103d0070103d0070103d00701010101010603dc05926100"
BENCH_STATE_0505 = "0a038205050405b9b9b904b9b9b90202010201010101010101010101010101010101010102010101010105ffffffff05130c800201010304d40100"
SET9 = BenchSet(boot_id=0xDEADBEEF, echo_mcu_time_us=0x00000001_00ABCDEF, run_id=0x00B9B9B9, mode=1, axis=2, source=0,
                count_sign=1, bypass=0x05, duty_max_e4=(1500, 1500, 1500, 1500), time_ms=(2000, 2000, 2000, 2000),
                stop_counts=0, drv_cfg=0x03, current_limit_ma=1500)  # bench14: TSD latch, OCP retry; bench16: 1.5 A
STATE9 = BenchState(pair_seq=0x0504, run_id=0x00B9B9B9, result_run_id=0x00B9B9B9, axis=2, source=0, count_state=0,
                    kth_lost=1, raw_angle=0, cumulative=0, target=0, distance_ref=0, cut_position=0, stop_reason=1,
                    distance_confirm=0, blocked=0, dropped_pairs=0, evidence_age_ms=0xFFFF, end_evidence_age_ms=0xFFFF,
                    mcu_bypass=0, drive=0x13, conn_gen=12, run_flags=int(BenchRunFlag.RES_KTH_INVALID_SEEN),
                    result_axis=2, result_source=0, deadband_entries=0, result_bypass=0x04)

GOLDEN = [(SET, 0x000B, BENCH_SET_000B), (ARM, 0x000C, BENCH_ARM_000C), (STATE, 0x0103, BENCH_STATE_0103),
          (SET6, 0x000D, BENCH_SET_000D), (STATE6, 0x0202, BENCH_STATE_0202), (HOLD7, 0x0010, BENCH_HOLD_0010),
          (STATE7, 0x0303, BENCH_STATE_0303), (SET8, 0x0011, BENCH_SET_0011), (HOLD8, 0x0012, BENCH_HOLD_0012),
          (STATE8, 0x0404, BENCH_STATE_0404), (SET9, 0x0013, BENCH_SET_0013), (STATE9, 0x0505, BENCH_STATE_0505)]


def body_of(wire_hex: str) -> bytes:
    return cobs_decode(bytes.fromhex(wire_hex)[:-1])[:-2]


@pytest.mark.parametrize(("message", "seq", "wire"), GOLDEN)
def test_bench_golden_vectors_encode(message, seq, wire):
    assert encode(message, seq).hex() == wire


@pytest.mark.parametrize(("message", "seq", "wire"), GOLDEN)
def test_bench_golden_vectors_decode(message, seq, wire):
    assert decode(body_of(wire)) == (seq, message)


def test_the_bench_vectors_are_the_contract_layouts_with_the_standard_crc():
    def wire(type_, seq, payload):
        body = struct.pack("<BBH", 3, type_, seq) + payload
        body += binascii.crc_hqx(body, 0xFFFF).to_bytes(2, "little")
        return (cobs_encode(body) + b"\x00").hex()

    payload = struct.pack("<IQIBBBbI", 0xDEADBEEF, 0x00000001_00ABCDEF, 0x12345678, 1, 2, 0, 1, 1)
    payload += struct.pack("<4H", 10000, 10000, 2500, 1500) + struct.pack("<4I", 2147483, 2147483, 30000, 2000)
    payload += struct.pack("<iBH", 0, 0, 0)  # bench14: + drv_cfg; bench16: + current_limit_ma
    assert len(payload) == 55 and wire(TYPE_BENCH_SET, 0x000B, payload) == BENCH_SET_000B
    payload = struct.pack("<IQI", 0xDEADBEEF, 0x00000001_00ABCDEF, 0x12345678)
    assert len(payload) == 16 and wire(TYPE_BENCH_ARM, 0x000C, payload) == BENCH_ARM_000C
    payload = struct.pack("<HII", 0x0102, 0x12345678, 0x11223344) + bytes([2, 0, 0, 0])
    payload += struct.pack("<Hiiii", 0x0ABC, -123456, 654321, -7, 8) + bytes([1, 0])
    payload += struct.pack("<HHHH", 3, 4, 0xFFFF, 250) + bytes([1, 0x13, 5, 0, 2, 0]) + struct.pack("<HB", 0, 0)
    assert len(payload) == 51 and wire(TYPE_BENCH_STATE, 0x0103, payload) == BENCH_STATE_0103
    payload = struct.pack("<IHQHI", 0xDEADBEEF, 0x0102, 0x00000001_00ABCDEF, 100, 0x00C0FFEE) + bytes([3, 1, 3])
    payload += struct.pack("<iHfffHHHbHH", -4096, 4096, 0.5, 0.0, 0.02, 12, 1500, 1200, -1, 10000, 4000)  # + ilim
    assert len(payload) == 52 and wire(TYPE_BENCH_HOLD, 0x0010, payload) == BENCH_HOLD_0010


def test_every_bench_message_fits_the_v3_body():
    assert all(len(body_of(w)) + 2 <= BODY_MAX for _, _, w in GOLDEN)


def test_the_drive_byte_reads_state_and_mode():
    assert STATE.drive_state is BenchDriveState.ENDED and STATE.mode == 1


@pytest.mark.parametrize("kw", [{"boot_id": 0}, {"run_id": 0}, {"count_sign": 128}, {"stop_counts": 2**31},
                                {"drv_cfg": 256}, {"drv_cfg": -1},
                                {"duty_max_e4": (1, 2, 3)}, {"time_ms": (1, 2, 3, 2**32)}])
def test_bench_set_refuses_what_cannot_be_encoded(kw):
    with pytest.raises(ValueError):
        BenchSet(**{**SET.__dict__, **kw})


def test_bench_state_keeps_the_bench6_fields_and_defaults_the_new_ones():
    assert STATE.deadband_entries == 0 and STATE.result_bypass == 0
    assert int(BenchRunFlag.RES_HOLD) == 0x20 and int(BenchRunFlag.RES_DISTANCE) == 0x40


@pytest.mark.parametrize("kw", [{"boot_id": 0}, {"run_id": 0}, {"sign": 128}, {"target_value": 2**31},
                                {"kp": "0.5"}, {"deadband_counts": 0x10000}])
def test_bench_hold_refuses_what_cannot_be_encoded(kw):
    with pytest.raises(ValueError):
        BenchHold(**{**HOLD7.__dict__, **kw})


def test_bench_arm_needs_a_run_id():
    with pytest.raises(ValueError):
        BenchArm(boot_id=1, echo_mcu_time_us=0, run_id=0)


def test_a_bench_message_of_the_wrong_length_is_refused():
    body = body_of(BENCH_ARM_000C)
    with pytest.raises(LinkError):
        decode(body + b"\x00")


def test_bench14_drv_cfg_rides_last_and_round_trips():
    """bench14: BENCH_SET.drv_cfg is the appended byte (bit 0 TSD latch, bit 1 OCP retry); SET9 carries 0x03."""
    from forklift_core.mcu_link.messages import decode
    assert SET.drv_cfg == 0 and SET9.drv_cfg == 0x03
    assert bytes.fromhex(BENCH_SET_0013)  # the vector decodes back to drv_cfg 3
    from forklift_core.mcu_link.messages import LinkDecoder
    dec = LinkDecoder()
    got = dec.feed(bytes.fromhex(BENCH_SET_0013), 0)
    assert got and got[-1].message.drv_cfg == 0x03
