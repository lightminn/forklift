# Jetson ↔ MCU 링크 계약 (mcu-link/4)

작성일: 2026-10-22 · 개정: 2026-11-11(version 2), 2026-11-12(version 3, 7절), 2026-12-04(version 4, 7절) · 상태: **초안, 실기기 미검증** · 구현: `firmware/core/`(C), `src/forklift_core/mcu_link/`(Python)

상위 제어(Jetson)와 하위 제어 MCU 사이의 바이트 프레임과 메시지 의미를 정한다. 전송로(USB CDC 또는 UART)는 아직 정하지 않았으므로([핀맵 검토](../design/2026-10-22-h743-pinmap-draft-review.md) 4절) 이 계약은 **순서가 보장되는 바이트 스트림**만 가정한다. 펌웨어 구조는 [MCU 펌웨어 코어 설계](../design/2026-10-22-mcu-firmware-core.md)를 따른다.

## 1. 프레임

```
wire  = COBS(body) 0x00
body  = version:u8  type:u8  seq:u16  payload:N  crc:u16
```

- 모든 다바이트 정수와 실수는 **little-endian**. 실수는 IEEE 754 binary32.
- `version` = 4. 다른 값은 버린다(version 1–3 프레임 포함).
- `crc` = CRC-16/CCITT-FALSE(다항식 0x1021, 초기값 0xFFFF, 반사 없음, 최종 XOR 0) 를 `version` 부터 `payload` 끝까지 계산. 검사값: ASCII `123456789` → `0x29B1`.
- COBS(Consistent Overhead Byte Stuffing)로 0x00 을 없앤 뒤 구분자 0x00 하나를 붙인다. 받는 쪽은 0x00 까지 모아 디코드하고, 깨진 프레임은 버리고 다음 0x00 부터 다시 맞춘다. 빈 프레임(연속 0x00)은 오류가 아니다.
- `body` 최대 **117 바이트**(v4, 배터리 꼬리가 붙은 `STATE`). 넘으면 버린다. COBS 를 거친 프레임은 최대 118 바이트, 구분자 포함 119 바이트다(구현의 송수신 버퍼 상한 `LINK_WIRE_MAX` 는 여유 1 바이트를 둔 120).
- `seq` 는 보낸 쪽이 메시지마다 1 씩 올린다(0xFFFF 다음 0). 양방향이 각자 센다.
- 버린 프레임(COBS·CRC·버전·형식·길이·크기 오류)은 받는 쪽의 `rx_errors` 에 센다.
- 보내는 쪽은 **프레임을 통째로만** 송신 버퍼에 넣는다. 자리가 모자라면 그 프레임 전체를 버린다(앞부분만 보내면 뒤 프레임까지 깨진다).

## 2. 신선도: 부팅 ID · 무장 세대 · 시각 되돌려받기

MCU 는 받은 시각만으로 명령의 나이를 알 수 없다. 전송로에 오래 묶여 있던 명령, MCU 재부팅 전에 보낸 명령 묶음이 늦게 도착해도 "방금 받은 명령"으로 보이기 때문이다. 그래서 움직임을 여는 메시지(`ARM`, `DRIVE`)는 MCU 가 발급한 값을 되돌려 보내고, **유효 시간도 MCU 가 발급한 시각을 기준으로** 적는다.

| 값 | MCU 가 정하는 법 | 막는 것 |
|---|---|---|
| `boot_id` (u32) | 켤 때마다 하드웨어 난수로 새로 뽑는다(0 은 쓰지 않음) | MCU 재부팅 전에 보낸 명령 |
| `arm_gen` (u16) | `ARM` 을 받아들일 때마다 1 오른다(0xFFFF 다음 1, 0 은 "무장한 적 없음") | 이전 무장 구간의 명령 |
| `echo_mcu_time_us` (u64) | 호스트가 받은 **가장 최근 `STATE.mcu_time_us`** | 전송 지연·재생 |

- `mcu_time_us` 는 **64비트** 단조 시계다. 32비트였다면 약 71.6 분마다 같은 값이 돌아와, 같은 부팅·같은 무장 구간에서도 그만큼 지난 명령이 echo 나이 검사를 통과할 수 있다(64비트는 사실상 넘어가지 않는다).
- 명령의 마감은 **`deadline = echo_mcu_time_us + min(valid_after_echo_ms, command_timeout_ms)`**(MCU 시계). 호스트는 `valid_after_echo_ms` 를 "자기 쪽 만료 시각 − 그 `STATE` 를 받은 호스트 시각"의 **밀리초 내림**으로 채우고, 1 ms 미만이면 보내지 않는다. `STATE` 가 MCU 를 떠나 호스트에 닿기까지 걸린 시간만큼 MCU 쪽 마감이 이르게 잡히므로 **언제나 보수적**이다(늦어지는 일이 없다).
- MCU 는 `echo ≤ now ≤ deadline` 일 때만 `DRIVE` 를 받아들인다. `ARM` 은 `echo ≤ now ≤ echo + command_timeout_ms`.
- 남는 위험(밝혀 둠): MCU 가 재부팅된 뒤 새 `boot_id` 가 우연히 이전 값과 같을 때(2⁻³²)만 재부팅 전 명령이 통과할 수 있다. 그 경우에도 echo 가 새 부팅의 시각 범위 안이어야 한다.

## 3. 메시지

| type | 이름 | 방향 | payload |
|---|---|---|---|
| 0x01 | `DRIVE` | 호스트 → MCU | 33 바이트 `<ffffHBHIQ` |
| 0x02 | `ARM` | 호스트 → MCU | 12 바이트 `<IQ`: `boot_id`, `echo_mcu_time_us`, 또는 13 바이트 `<IQB`: 그 뒤에 `teleop_flags`(bit0 `DEGRADE`, bit1 조향 끔, bit2 승강 끔, 나머지 비트는 `BAD_VALUE` 거부; 12 바이트는 플래그 0). 원격조종 부품 축소 계획 `docs/plans/2026-12-04-teleop-degraded-parts.md` 1.1 — 옛 MCU 는 13 바이트를 길이 오류로 버린다 |
| 0x03 | `DISARM` | 호스트 → MCU | 없음(언제나 받아들인다 — 멈추는 쪽이라 신선도 검사를 하지 않는다) |
| 0x04 | `CLEAR_FAULTS` | 호스트 → MCU | 4 바이트 `<I`: `boot_id` |
| 0x05 | `COMMISSION` | 호스트 → MCU | 19 바이트 `<BhHHIQ` (3.4, `FW_COMMISSION` 빌드만) |
| 0x81 | `STATE` | MCU → 호스트 | 109 바이트 `<QIHHBBIiiffff4h4h4BHHBB6HiiHBHHIHHH`, 또는 111 바이트 `<…IHHHH`: 그 뒤에 `battery_adc`(3.3). 받는 쪽은 둘 다 받는다. 109 바이트는 배터리 값이 **없음**(호스트 `None`, 0 과 다르다) — 배터리 계획 `docs/plans/2026-12-08-battery-voltage.md` 1 |

길이가 표와 다른 메시지와 모르는 `type` 은 버린다(`rx_errors`).

### 3.1 `DRIVE`

| 필드 | 형 | 단위·의미 |
|---|---|---|
| `left_wheel_rad_s` | f32 | 왼쪽 뒤 바퀴 목표 각속도, 차량 전진 방향 구름이 + |
| `right_wheel_rad_s` | f32 | 오른쪽 뒤 바퀴 목표 각속도 |
| `steering_rad` | f32 | 조향 목표각(KTH7801 축을 보정해 얻은 조향 기구 각, + = 왼쪽) |
| `lift_m` | f32 | 승강 목표 위치. `flags.lift_hold` 이면 무시. `lift_lower`·`lift_raise` 가 켜지면 높이가 아니라 그 누름의 duty 크기(`flags` 설명) |
| `valid_after_echo_ms` | u16 | 2절. 1…65535 |
| `flags` | u8 | bit0 `lift_hold`(승강은 현재 목표 유지). bit1 `lift_lower`(승강 L2a-2, `docs/plans/2026-12-08-lift-l2a-multiturn-control.md` 3 절: 센서 무효로 승강이 끊긴 무장 중에만, 이 `DRIVE` 의 마감까지 포크를 열린 루프로 내린다 — 누를 때 연속 3 s 상한, 하단 전류·멈춘 카운트에서 정지, 놓을 때까지 다시 안 내림. 그 밖의 상태·이미지, `lift_hold` 와 같이 켬은 `BAD_VALUE`). bit2 `lift_raise`(2026-12-17, `docs/plans/2026-12-17-lift-by-drive-time.md` 2 절: 같은 조건에서 같은 방법으로 올린다 — 마감·연속 3 s 상한은 같고 전류로는 끊지 않는다. bit0·bit1 과 같이 켬은 `BAD_VALUE`). bit1·bit2 가 켜진 프레임의 `lift_m` 은 높이가 아니라 **그 누름의 duty 크기**다: 0 은 보드 기본값(올림 0.15, 내림 0.06), 양수는 그 값(보드 상한 0.5 에서 자르고 `limited`), 음수는 `BAD_VALUE`. duty 를 준 내리기는 바닥 전류로 끊지 않는다(호스트가 끊는다). 2026-12-17 전의 이미지는 bit1 을 다회전 승강에서만 받는다. bit2 와 duty 는 USB 제품 문자열에 `ol=1` 이 있는 이미지만 받는다(그 전 이미지는 bit2 를 `BAD_VALUE` 로 거부한다). 나머지 비트는 0 |
| `arm_gen` | u16 | 지금 무장 세대 |
| `boot_id` | u32 | 지금 부팅 ID |
| `echo_mcu_time_us` | u64 | 2절 |

받아들이는 조건(이 순서로 검사, 처음 걸린 이유를 `reject_reason` 에 남김): 형식(유한한 실수, `valid_after_echo_ms ≥ 1`, 정의된 플래그만; `bad_value`) → `boot_id` 일치(`boot_mismatch`) → 모드 `ARMED`(`STOPPING` 이면 `stopping`, 그 밖은 `not_armed`) → `arm_gen` 일치(`arm_gen_mismatch`) → 마감 전(2절; `stale_echo`) → `seq` 가 마지막으로 받아들인 `DRIVE` 보다 새것(`(int16)(seq − last) > 0`; 무장 직후 첫 `DRIVE` 는 검사 안 함; `stale_seq`) → 무장 직후 두 바퀴 0 조건(`zero_first`, 3.2).

받아들이면 그 명령의 마감은 2절 식. 조향·승강 목표는 MCU 설정 한계로 자르고 설정된 최대 변화율로 따라간다. 자르면 `STATE.flags.limited`.

### 3.2 `ARM`, `DISARM`, `CLEAR_FAULTS`

`ARM` 거부 이유는 이 순서로 정한다: `boot_id` 다름 → `boot_mismatch`, 신선도 실패 → `stale_echo`, 모드가 `BOOT` → `driver_not_ready`, `STOPPING` → `stopping`, `ARMED` → `not_disarmed`, `FAULT`·`ESTOP` → `latched`, 비상정지 입력 → `estop_active`, 비상정지 핀이 없는 출력 잠금 아닌 정상 빌드 → `estop_unwired`(v2), 조향·승강 측정이 무효이거나 범위 밖이거나 전류 측정이 무효 → `sensor_invalid`(시운전 빌드는 3.4 의 예외).

- `ARM`: 위 검사를 모두 통과하면 `arm_gen` 을 올리고, 바퀴 목표 0, **조향·승강 목표 = 지금 측정값**, 적분 초기화, 마감 = `echo + command_timeout_ms`(뒤따르는 `DRIVE` 가 없으면 `STOPPING` 을 거쳐 `DISARMED`)로 `ARMED` 가 된다. 그 뒤 **두 바퀴 목표가 모두 0 인 `DRIVE` 를 먼저 받아야** 0 이 아닌 바퀴 목표를 받아들인다(`zero_first`).
- `DISARM`: `ARMED`·`STOPPING` 이면 바로 `DISARMED`(출력은 채널별 정지 상태). 다른 모드에서는 아무 것도 바꾸지 않는다(`FAULT`·`ESTOP` 래치는 그대로 남는다).
- `CLEAR_FAULTS`: `FAULT`·`ESTOP` 에서, `boot_id` 가 같고 비상정지 입력이 풀려 있고 전류 측정이 유효하며 유효한 조향·승강 값이 범위 안이면(v2: 시운전 빌드는 `ARM` 과 같이 **전류 측정 유효만** 요구한다) 래치를 지우고 `BOOT` 로 가 드라이버를 다시 초기화한다. **과전류와 드라이버 결함은 해제 조건에 넣지 않는다** — 드라이버 결함은 `CLR_FLT` 전까지 nFAULT 가 low 로 남고, 고압측 과전류 뒤에는 출력이 꺼져도 IPROPI 가 클램프 전압에 붙어 있어 "지금 전류"가 높게 읽히기 때문이다(SLVSG24C 8.3.4.1). 다시 초기화는 모든 DRVOFF 를 세운 다음에 `CLR_FLT` 를 보낸다(`CLR_FLT` 가 출력을 다시 켜기 때문). 초기화가 끝나고 nFAULT 가 정상이면 `DISARMED`, 아니면 `FAULT`(`driver_not_ready`). 주행 재개에는 그 뒤 `ARM` 이 또 필요하다. 조향·승강 KTH 가 **무효**인 것은 해제를 막지 않는다(2026-12-08, 총괄): DEGRADE 무장이 끊는 축(부품 결함)이라, 승강 KTH 를 연결하지 않은 DEGRADE 에서 과전류가 래치되면 해제할 길이 없었다. 그 축은 해제 뒤 다음 `ARM` 이 판정한다 — 일반 `ARM` 은 `sensor_invalid` 로 거부하고 DEGRADE `ARM` 은 그 축을 끊는다. 유효한 값이 범위 밖이면 전과 같이 `sensor_invalid` 로 거부하고, 범위 결함(`steer_out_of_range`·`lift_out_of_range`)이 래치된 축은 KTH 가 끊겨도 범위 안 값을 다시 보일 때까지 거부한다.

### 3.4 `COMMISSION` (version 2)

S3 축별 개루프 시운전 전용이다(계획 `docs/plans/2026-11-11-sim-to-real-bringup.md` 3.4). `FW_COMMISSION` 빌드만 받고, 정상 빌드는 `wrong_build` 로 거부한다. 거꾸로 `FW_COMMISSION` 빌드는 `DRIVE` 를 `wrong_build` 로 거부한다. 단위가 다른 명령을 섞어 해석하지 않기 위해서다.

| 필드 | 형 | 의미 |
|---|---|---|
| `axis` | u8 | 0 L, 1 R, 2 M(조향), 3 H(승강). 그 밖은 `bad_value` |
| `duty_e4` | i16 | 그 축의 듀티 ×10000(−10000…10000). 그 축의 빌드 시운전 한계(아래 표)를 넘으면 `bad_value`(자르지 않는다, 정수 비교) |
| `valid_after_echo_ms` | u16 | 2절. 1…65535 |
| `arm_gen` | u16 | 지금 무장 세대 |
| `boot_id` | u32 | 지금 부팅 ID |
| `echo_mcu_time_us` | u64 | 2절 |

- 받아들이는 순서: 프레임 검사(version·길이·CRC) 뒤 **맨 앞에 `wrong_build`**(정상 빌드의 `COMMISSION`, 시운전 빌드의 `DRIVE` 는 내용과 무관하게 14). 그다음은 `DRIVE` 와 같다(형식 → `boot_id` → 모드 → `arm_gen` → 마감 → `seq` → 무장 직후 첫 명령은 듀티 0 `zero_first`). M·H 를 고른 명령은 그 축 측정이 무효면 13 `sensor_invalid` 로 거부한다.
- 한 번에 한 축만 움직이고, 나머지 축은 정지 상태다.
- **축별 시운전 한계**(2026-11-25, `docs/design/2026-11-25-bench-commission-limits.md` 1.1, 필드·version 무변경). 빌드 상수이고 메시지로 바뀌지 않는다.

  | | 잠긴 시운전 빌드 | 열린 시운전 빌드(`FW_MOTOR_OUTPUT=1`) |
  |---|---|---|
  | L·R 듀티 상한 | 0.15 | 1.0 |
  | L·R 연속 출력 시간 상한 | 2 s | 2 147 483 ms(검증기 ms 상한, 약 35.8 분) |
  | M·H 듀티·시간 상한 | 0.15·2 s | 0.15·2 s |

  - 열린 시운전 이미지는 정체 문자열 끝에 ` lim=lr1` 을 붙인다. 실제로 얼마나 세게·오래 돌릴지는 bring-up 도구의 인자가 정한다(도구 쪽 확인 규칙은 설계 1.2).
  - **출력 구간 하나에는 축 하나**: 시간 상한은 출력 구간의 첫 비영 출력 때 축으로 정한다. 그래서 출력 구간(`cm_on`)이 열린 동안 다른 축을 고른 `COMMISSION` 은 11 `stopping` 으로 거부한다. 이 거부는 지금 명령·마감·마지막 수락 seq 를 바꾸지 않는다. 축을 바꾸려면 지금 축에 0 을 보내고, 네 듀티가 모두 0 인 `STATE` 를 본 다음에 보낸다.
  - 거부 순서는 형식(축·듀티 한계·`valid_after_echo_ms`) → `boot_id` → 모드 → `arm_gen` → 마감 → `seq` → `zero_first` → 축 충돌 11 → 고른 M·H 축의 측정 13 이다.
- 시간 상한으로 들어간 `STOPPING` 에서도 `DISARM` 은 언제나 받아들여 바로 `DISARMED`(채널별 정지 상태)로 간다(3.2 와 같다. 정지 명령에는 예외를 두지 않는다). `FAULT`·`ESTOP` 래치는 그대로 남는다. 이때 네 축 전기 제동이 끝나고, `safe_brake=false` 채널은 코스트가 된다.
  - 줄일 수 없는 것은 **재무장 금지**다. 상한이 걸린 때부터 `stop_grace_ms` 가 끝날 때까지 `ARM` 은 `stopping` 으로 거부된다. `DISARM`·`CLEAR_FAULTS`·결함은 이 보류의 만료 시각을 앞당기거나 지우지 못한다.
  - 보류 시간은 **구동 재개 금지만** 보장한다. 전기 제동 유지나 실제 바퀴 정지를 뜻하지 않는다. 상한과 `DISARM` 이 같은 주기에 오면 전기 제동이 한 주기도 걸리지 않을 수 있다(`safe_brake=false` 면 바로 코스트).
  - 제동 상태를 끝까지 보려는 도구는 `STOPPING` 이 끝날 때까지 `DISARM` 을 보내지 않는다(시운전 도구가 그렇게 한다).
- `CLEAR_FAULTS` 는 `commission_time_limit`(24)을 지우지 않는다. 다음 `ARM` 이 지운다. 상한 뒤 `stop_grace_ms` 동안의 `ARM` 거부는 그 사이에 결함·`CLEAR_FAULTS` 가 끼어도 유지된다.
- **시운전 빌드의 `STOPPING`** 은 고르지 않은 축까지 **네 축 모두** 듀티 0·DRVOFF low(전기 제동)다. 단 그 채널에 드라이버 결함이 있거나 드라이버가 준비되지 않았으면 끊는다.
- **시간 상한은 실제 적용 출력으로 잰다**(`ARM`·`DISARM` 으로 지워지지 않는다. 한 주기에 `DISARM`→`ARM`→`COMMISSION`(0)→`COMMISSION`(비영)을 받아도 실제 출력이 0 인 주기가 없으면 시계가 이어진다): 네 축의 적용 듀티 가운데 하나라도 0 이 아닌 주기가 이어지는 동안 시계가 돌고, 모두 0 인 주기가 한 번 지나야 지워진다(같은 주기에 `COMMISSION`(0)→`COMMISSION`(비영)을 보내도 지워지지 않는다). 시계가 그 구간 축의 상한(위 표)을 넘으면 `STOPPING` → `DISARMED` 로 가고 `fault_flags.commission_time_limit` 을 켠다. 이 비트는 다음 `ARM` 까지 남는다.
- **시운전 빌드의 판정 예외**(S3 는 극성·범위를 처음 찾는 단계다):
  - `encoder_stuck_*`·`encoder_polarity_*`(18–21)는 비트만 래치하고 `FAULT` 로 가지 않는다. 다음 `ARM` 에서 지운다. 그래서 이 비트가 켜진 채 `ARMED` 일 수 있다(시운전 도구가 표시한다).
  - 고르지 않은 조향·승강 축의 측정 무효·범위 밖은 표시만 하고 `ARM` 을 막지 않는다(승강 KTH 가 없어도 바퀴 시운전이 된다). 고른 축이 출력 중 무효·범위 밖이 되면 결함이다.
  - 전류·nFAULT·과전류·비상정지·`encoder_gap`·`encoder_jump_*`·주기 지연은 정상 빌드와 같다.
- **단일 축 시운전 이미지 `fw-single`**(2026-11-25, `docs/plans/2026-11-25-bench-partial-parts.md` PR-B, 필드·코드·version·시험 벡터 무변경). 열린 시운전 빌드에 빌드 옵션을 더한 것이고, 정체 문자열 끝이 정확히 ` lim=lr1 sa1` 이다. 다른 이미지는 이 동작을 컴파일하지 않는다. 이 이미지에서만 위 규칙이 이렇게 바뀐다.
  - **무장의 축 고정**: 무장 뒤 처음 받아들인 `COMMISSION`(`zero_first` 때문에 듀티 0)이 그 무장의 축을 **그 무장이 끝날 때까지**(`DISARM`, 또는 만료·상한의 `STOPPING` 이 끝나 `DISARMED` 로 갈 때) 정한다. 다른 축의 `COMMISSION` 은 0 이든 아니든 11 `stopping` 으로 거부한다. 거부 순서는 위와 같은 자리(`zero_first` 뒤, 축 충돌 11)이고 지금 명령·마감·마지막 수락 seq 를 바꾸지 않는다.
  - **다른 축으로 바꾸기**: 축이 정해지기 전이라도, 마지막으로 적용된 주기에 DRVOFF 가 low 였던 채널과 다른 축은 네 DRVOFF 가 모두 high 로 적용된 주기가 한 번 지나기 전까지 11 `stopping` 이다(HAL 이 L→R→M→H 순서로 쓰므로, H 제동 중 한 주기에 `DISARM`→`ARM`→M(0) 이 오면 H 를 올리기 전에 M 을 내리게 된다). 무장 직후 축이 정해지기 전 주기는 네 채널 모두 high 다.
  - **시험하지 않는 채널은 잠금**: 고정 축이 아닌 세 채널의 DRVOFF 는 `STOPPING` 을 포함한 모든 모드에서 high 다. `STOPPING` 의 전기 제동은 고정 축만 받는다. `DISARM` 뒤에는 마지막으로 고정됐던 축만 자기 정지 상태(`safe_brake`)를 지키고 나머지는 high 다.
  - **M·H 의 센서**: M·H 를 고른 명령에 13 `sensor_invalid` 거부가 없고, 출력 중 조향·승강의 무효·범위 밖도 결함이 아니라 `STATE` 표시만이다. M·H 듀티·시간 상한(0.15·2 s), 과전류, 명령 만료, `DISARM`, DRVOFF 는 그대로다. 링크가 물리적으로 끊기면 호스트는 권한과 송신 큐를 버리고, MCU 는 마지막 명령의 만료로 `STOPPING` 에 들어간다. `DISARM` 은 연결이 살아 있거나 돌아온 뒤에 간다.
  - 호스트의 무장 0 명령은 이 이미지를 정체 문자열로 확인한 경로에서만 그 실행의 축으로 보낸다. 다른 경로는 지금처럼 L(0) 이다.

### 3.3 `STATE` (MCU 가 `state_period_ms` 마다 보냄)

| 필드 | 형 | 의미 |
|---|---|---|
| `mcu_time_us` | u64 | MCU 단조 시계(마이크로초, 켤 때 0 부터). 호스트 시계와 섞지 않는다 |
| `boot_id` | u32 | 2절 |
| `arm_gen` | u16 | 2절(무장한 적 없으면 0) |
| `last_rx_seq` | u16 | 마지막으로 **받아들인** 호스트 메시지의 `seq` |
| `mode` | u8 | 0 `BOOT`, 1 `DISARMED`, 2 `ARMED`, 3 `STOPPING`, 4 `FAULT`, 5 `ESTOP` |
| `reject_reason` | u8 | 마지막 거부 이유: 0 없음, 1 `bad_value`, 2 `not_armed`, 3 `latched`, 4 `estop_active`, 5 `driver_not_ready`, 6 `stale_seq`, 7 `zero_first`, 8 `boot_mismatch`, 9 `arm_gen_mismatch`, 10 `stale_echo`, 11 `stopping`, 12 `not_disarmed`, 13 `sensor_invalid`, 14 `wrong_build`(v2, 3.4), 15 `estop_unwired`(v2: 비상정지 핀이 없고 **출력이 잠기지 않은** 정상 빌드가 `ARM` 을 거부. `outputs_locked` 빌드와 `FW_COMMISSION` 빌드는 허용) |
| `fault_flags` | u32 | 결함 비트(아래) |
| `wheel_count_left` | i32 | 왼쪽 바퀴 누적 엔코더 카운트(4체배). **32비트 모듈러** — 차이는 2³² 를 법으로 구한다 |
| `wheel_count_right` | i32 | 오른쪽 |
| `wheel_rate_left_rad_s` | f32 | 추정 각속도 |
| `wheel_rate_right_rad_s` | f32 | |
| `steering_rad` | f32 | 측정 조향각. 무효면 NaN |
| `lift_m` | f32 | 측정 승강 위치. 무효면 NaN |
| `current_ma` | 4 × i16 | L, R, M, H 모터 전류, 단위 mA(IPROPI 환산, ±32,767 로 포화) |
| `duty_e4` | 4 × i16 | 적용한 듀티 ×10000(−10000…10000), L, R, M, H. v2: `flags.outputs_locked` 이면 코어가 **계산한** 듀티이고 물리 출력은 0 이다(HIL 모형이 이 값으로 돈다) |
| `driver_status` | 4 × u8 | 각 DRV8244 의 최근 SPI 응답 상태 바이트: 상위 2비트는 항상 `11`(아니면 SPI 배선·통신 이상), 하위 6비트는 `FAULT VMOV VMUV OCP TSD SPI_ERR`(SLVSG24C 표 8-21). 응답을 아직 못 받았으면 0 |
| `rx_errors` | u16 | 받기 오류 누적(포화) |
| `cycle_overruns` | u16 | 제어 주기 지연 누적(포화) |
| `flags` | u8 | bit0 `limited`, bit1 `command_fresh`(마감 전 명령이 있음), bit2 `zero_seen`, bit3 `drivers_ready`, bit4 `commission_build`(v2), bit5 `hil_plant`(v2), bit6 `outputs_locked`(v2), bit7 `estop_unwired`(v2) |
| `reset_cause` | u8 | v2: 마지막 시작 원인. 0 전원·BOR, 1 리셋 핀, 2 IWDG, 3 소프트웨어, 4 그 밖. 한 부팅 동안 모든 `STATE` 에 같은 값 |
| `kth_frames` | 2 × u16 | v3: 축별(M 조향, H 승강) 받은 **신선한** KTH7801 프레임 수. 16비트 모듈러 |
| `kth_crc_errors` | 2 × u16 | v3: 그중 **설정된 CRC 변형**으로 CRC 가 틀린 프레임 수. 16비트 모듈러 |
| `kth_alt_crc_errors` | 2 × u16 | v3: 그중 **다른 CRC 변형**이었다면 CRC 가 틀렸을 프레임 수. 진단 전용 — 위치·유효성 판단에 쓰지 않는다. 16비트 모듈러 |
| `lift_count` | i32 | v4: 승강 KTH 다회전 카운트(4096 = 한 바퀴, 32비트 모듈러). `count_valid` 이고 잠정이 아닌 동안 `≡ raw (mod 4096)`; 그 밖에는 마지막으로 보고한 값을 그대로 둔다(아래 승강 꼬리) |
| `lift_origin_count` | i32 | v4: 원점 카운트. L1 은 첫 신뢰 표본의 `lift_count`, 호밍(L2) 뒤에는 원점 판정 값. 높이 환산은 `lift_count − lift_origin_count` 의 모듈러 차 |
| `lift_epoch` | u16 | v4: 카운트 상실 횟수(부팅 뒤, 16비트 모듈러). 바뀌면 앞뒤 카운트를 잇지 않는다 |
| `lift_status` | u8 | v4: bit0 `homed`, bit1 `count_valid`, bit2 `count_tentative`, bit3 `current_fresh`, bit4 `homing`, bit5 `current_limited`, bit6–7 마지막 상실 원인(0 없음, 1 걸음 상한, 2 간격·늦은 프레임, 3 0x0000 만 간격 초과) |
| `lift_zero_frames` | u16 | v4: 잠정으로 센 0x0000 프레임 수(부팅 뒤, 16비트 모듈러, 틱당 많아야 1) |
| `lift_peak_step` | u16 | v4: 센 걸음의 최대 속도(카운트/ms, 내림, 포화) — 걸음을 간격의 하한(이 프레임 묶음 시작 − 앞 표본 SPI 완료)으로 나눈 값. 진단 전용 — 이 계수기 자신이 잰 값이라 속도 전제의 증거가 아니다 |
| `vehicle_calibration` | u32 | v4: 보드에 구운 차량 보정 ID. 호스트의 보정 기록과 다르면 승강 환산을 쓰지 않는다 |
| `state_slot` | u16 | v4: 이 보고의 **예정 주기 번호** = ⌊`mcu_time_us` ÷ 보고 주기⌋ mod 2¹⁶. 송신은 부팅 기준 절대 격자를 따르고 한 주기에 한 번만 시도한다. 큐 실패·틱 정체로 빠진 주기만큼 번호가 뛴다 |
| `lift_interval_max_us` | u16 | v4: 최대 취득 간격(µs, 포화) — 센 간격, 상실을 일으킨 간격, 간격 초과 상실 때의 경과, 늦은 프레임 포함. 간격은 앞 표본의 묶음 시작부터 이 프레임의 SPI 완료까지(래치 간격의 상한). 진단 전용 |
| `lift_count_age_us` | u16 | v4: 보고한 `lift_count` 가 기대는 신뢰 표본의 취득 시각부터 이 `STATE` 의 `mcu_time_us` 까지(µs, 0xFFFF 포화). 신뢰 표본 전 0xFFFF. 취득 시각은 그 프레임이 든 **SPI 묶음의 시작 시각**(첫 CS 하강 전 — 각 래치의 하한)이라 이 값은 나이의 상한이다. 만료 뒤 관측은 읽기가 만료 뒤에 시작된 표본뿐이다. 0xFFFF 는 정확한 취득 시각으로 복원하지 않는다 |
| `battery_adc` | u16 | v4 배터리 꼬리(111 바이트 `STATE` 에만): PC5(`ADC12_INP8`, 회로도 V1.0 3쪽 `ADC_BAT = VCC/11`)를 ADC2 로 10 ms 마다 한 번 읽어 16 개를 평균한 16 비트 원시값(0–65535). 0 은 아직 평균이 없거나 ADC2 가 켜지지 않았거나 입력이 없는 모형(HIL·plant)이다. 볼트 환산은 호스트 설정(`config/real/battery.yaml`, 분압비·기준 전압, `measured: false`)으로 한다. 무장·해제·결함 판정에 쓰지 않는다 |

`fault_flags` 비트: 0 `estop_input`, 1 `command_timeout`, 2 `driver_fault_l`, 3 `driver_fault_r`, 4 `driver_fault_m`, 5 `driver_fault_h`, 6 `steer_sensor_invalid`, 7 `lift_sensor_invalid`, 8 `overcurrent_l`, 9 `overcurrent_r`, 10 `overcurrent_m`, 11 `overcurrent_h`, 12 `driver_not_ready`, 13 `steer_out_of_range`, 14 `lift_out_of_range`, 15 `cycle_overrun`, 16 `current_sense_invalid`, 17 `encoder_gap`(v2, 두 바퀴 공통: 같은 주기에 읽는다), 18 `encoder_stuck_l`, 19 `encoder_stuck_r`, 20 `encoder_polarity_l`, 21 `encoder_polarity_r`, 22 `encoder_jump_l`, 23 `encoder_jump_r`, 24 `commission_time_limit`(v2, 3.4). 엔코더 비트 18–23 은 뒤 바퀴 L·R 에만 적용하고, 조향·승강(KTH 절대각)은 6·7·13·14 를 쓴다. 나머지(25–31)는 0 이어야 하며, 켜진 미정의 비트는 받는 쪽이 오류로 처리한다.

**KTH CRC 계수(v3)** — S2 의 CRC 변형 확정용(계획 S2, 도착일 절차서). 두 변형(`KTH_CRC_G704_BYTES`, `KTH_CRC_REFLECTED_MSB_FIRST`)은 4096 개 각도 중 256 개(0x000·데이터시트 예 0x0FF 포함)에서 CRC 가 같다. 그래서 설정 변형의 오류 0 만으로는 증거가 되지 않고, 다른 변형이 틀렸을 프레임(`kth_alt_crc_errors`)을 실제로 지났다는 것이 함께 있어야 한다.
- 세 계수는 같은 신선 프레임 집합에서 같은 주기에 갱신한다. 신선한 프레임 하나에 `kth_frames` 가 1 오르고, 그 프레임이 설정 변형으로 틀리면 `kth_crc_errors`, 다른 변형으로 틀리면 `kth_alt_crc_errors` 가 1 오른다. 신선하지 않은(받지 못한) 프레임은 어느 계수도 올리지 않는다.
- 축마다 제어 주기당 많아야 1 오르고, 제어 주기는 1 ms 이상이다 — 축당 초당 1000 이하.
- **부팅 때만** 0 으로 초기화한다. `ARM`·`DISARM`·`CLEAR_FAULTS`·재연결에는 그대로 둔다.
- 호스트는 같은 부팅 안의 **인접** `STATE` 사이 차분 `(new − old) mod 2¹⁶`(부호 없는 차분, `wheel_count_delta` 의 반범위 부호 차분이 아님)을 정수로 더해 읽는다. 첫 `STATE` 와 마지막 `STATE` 만 빼면 랩을 놓친다. 인접 `STATE` 간격(`mcu_time_us`)이 30 s 를 넘거나(1000/s × 30 s < 2¹⁶), MCU 시각이 되돌아가거나, `boot_id` 가 바뀐 구간은 복원할 수 없어 그 판정을 무효로 한다. 짧은 `STATE` 누락은 누적 계수라서 복원된다. 합하기 **전에 구간마다** `Δerrors ≤ Δframes`, `Δalt ≤ Δframes` 이고 `Δframes ≤ ⌈Δt × 1000⌉ + 1` 이어야 한다. 아니면(같은 부팅 안의 초기화, 간격이 숨긴 랩, 구간 안의 모순) 무효다. 기록 행에 세 계수 중 하나라도 없거나 형식이 틀리면 0 으로 채우지 않고 무효다.
- `flags.hil_plant` 인 빌드의 계수는 모형이 만든 프레임의 것이다 — 합성 진단으로만 보고 실물 S2 확정에 쓰지 않는다.
- 판정 도구: `tools/bringup.py kth --record run.jsonl --configured-m V --configured-h V --image ID`(`src/forklift_core/plant/kth_check.py`). 축마다 `configured_ok`(frames ≥ 1000, errors = 0, alt ≥ 100, 마지막 `STATE` 에서 축이 유효하고 범위 안), `other_variant`(frames ≥ 1000, alt = 0, errors ≥ 100), 그 밖은 `undecided`(이유와 함께). 문턱은 작업용 값이고 검증된 신뢰수준이 아니다. alt 증거는 두 변형을 가르는 프레임을 지났다는 뜻이지 범위 전체를 지났다는 뜻이 아니다 — 범위는 S2 가 따로 본다. 판정 결과에 설정 변형과 이미지 식별자가 함께 남는다.

**승강 꼬리(v4, 계획 `docs/plans/2026-12-03-lift-multiturn-homing.md` 2.1·2.4·2.6)**:
- 승강 KTH 12비트 각도를 프레임마다 펼쳐 32비트 모듈러 카운트로 센다. 걸음은 직전 신뢰 표본(0 이 아닌 프레임)에서 취득 시각 간격으로 판정하고, 걸음 상한·간격 상한을 넘거나 취득 뒤 늦게 소비한 프레임이 오면 카운트를 잃는다(`lift_epoch` +1, `count_valid` 0). 잃은 뒤에는 0 이 아닌 프레임 둘 사이의 걸음이 상한 안이면 되찾고, 그때 `lift_count` 는 원시 각도와 위상이 맞게 최단 보정만 받는다 — 잃는 동안 돈 바퀴 수는 알 수 없으므로 `homed` 는 L2 에서 다시 호밍해야 켜진다.
- 0x0000 프레임은 CRC 를 통과하지만 MISO 가 낮게 붙은 경우와 같다. 센서 0 근처에서만 **잠정**으로 세고(`count_tentative` 1, `lift_zero_frames` +1), 다음 0 이 아닌 프레임이 마지막 신뢰 표본부터 다시 판정한다. 잠정인 동안 `lift_count` 는 마지막 신뢰값이다. 0x0000 만 간격 상한을 넘게 이어지면 그 틱에 잃는다(원인 3).
- 호스트는 **승강 취득 시각 = `mcu_time_us − lift_count_age_us`** 로 새 신뢰 표본과 반복을 가른다. 같은 취득 시각이 다시 오면 새 관측이 아니다.
- **`STATE` 누락:** 헤더 `seq` 는 보드 큐 적재 실패 때 오르지 않으므로 근거가 아니다. 같은 부팅의 인접 `STATE` 는 `state_slot` 차(모듈러) = 1 이고 0 < `mcu_time_us` 차 ≤ 15 ms 여야 이어진다.
- L1(관측) 이미지는 `homed` 를 늘 0 으로 보내고 승강 제어·`lift_m` 은 version 3 과 같다.

**호스트의 결함 해석(v2)**:
- 비트 17·22·23 이 켜져 있는 동안은 그 바퀴(17 은 두 바퀴) 카운트의 연속성이 끊긴 것으로 본다. 펌웨어는 그 표본의 차분만 버리고 누적 카운트는 이어 간다. 끊긴 횟수는 알 수 없다.
- 초기화 뒤 첫 주기가 gap 상한보다 늦으면 결함으로 보지 않지만 그 차분은 버린다. 그래서 부팅 뒤 첫 `STATE` 의 카운트가 0 이 아닐 수 있다. 호스트는 누적값이 아니라 같은 부팅 안의 차분만 쓴다.
- 출력이 잠긴 HIL 아닌 빌드는 stuck·polarity 를 판정하지 않는다(바퀴가 안 도는 것이 정상).
- 세션 중 `boot_id` 가 바뀌면 `reset_cause` 가 0(전원·BOR)이어도 모터 기동 브라운아웃일 수 있으니 경고로 다룬다.

**빌드 비트를 읽는 호스트 규칙(v2)**:
- 실행기(텔레옵·자율)는 `commission_build` 면 연결하지 않는다.
- **양방향 차단(총괄 조건 2026-11-11)**: 실차 실행기는 `hil_plant` 보드에 연결하지 않는다. HIL 실행기는 `hil_plant` 가 아닌 보드에 연결하지 않는다.
- HIL 실행기는 `hil_plant` 보드에서 `outputs_locked`·`estop_unwired` 가 함께 켜져 있어도 텔레옵·자율을 연다. HIL 빌드는 PWM 을 초기화하지 않고 DRVOFF 를 high 로 고정해, 바퀴가 물리적으로 돌 수 없다. 코어 보드만으로 돌아 비상정지 핀도 없다.
- 실차 실행기는 `outputs_locked`·`estop_unwired` 가 하나라도 켜져 있으면 텔레옵·자율을 거부한다.
- 구현과 시험: `src/forklift_core/mcu_link/build_policy.py`(`connect_refusal`, `drive_refusal`, `commission_allowed`), `tests/unit/mcu_link/test_build_policy.py`.
- 송신 경로: `McuLinkHost(client=...)` 가 `ARM` 요청과 `DRIVE` 송신 전에 빌드 비트를 검사한다(`build_refusal`). 무장 중 금지 빌드의 `STATE` 를 받으면 권한을 철회하고 `DISARM` 을 보낸다. 실행기는 `drive_refusal` 을 따른다. bring-up 도구(`Client.BRINGUP`)는 시운전 빌드에 `DRIVE` 를 보내지 않고, 출력 잠금 보드에는 모형·HIL 용 허용(`allow_locked`)이 있을 때만 보낸다.
- bring-up 도구(STATE 기록·시운전·안전 시나리오)는 실행기가 아니다. 이 비트들을 기록·표시하되 연결은 막지 않는다. 시운전 도구는 `commission_build` 가 아니면 `COMMISSION` 을 보내지 않는다.

## 4. 시간과 만료

- `ARMED` 에서 마감이 지나면 `STOPPING`: 바퀴 목표 0·조향과 승강은 그 순간 측정값 유지로 `stop_grace_ms` 동안 **출력을 켠 채** 제어해 세운 뒤 `DISARMED`(출력은 채널별 정지 상태). `command_timeout` 비트는 다음 `ARM` 까지 남는다. `STOPPING` 중 `DRIVE`·`ARM` 은 `stopping` 으로 거부한다 — 늦게 온 명령이 정지를 취소하지 못한다. `STOPPING` 중 비상정지·결함이 생기면 그쪽이 즉시 이긴다.
- MCU 는 주기마다 **메시지를 처리하기 전에** 마감을 먼저 판정한다. 마감 시각과 같은 시각은 아직 유효하다.
- v2: **시운전 빌드의 `STOPPING`**(만료·시운전 시간 상한)은 정상 빌드의 속도 0 제어가 아니다. 그 주기에 모든 축 듀티를 0 으로 두는 전기 제동이고, 출력은 켠 채 `stop_grace_ms` 동안 유지한다. 바퀴 듀티 변화율 제한은 크기가 커지는 쪽에만 걸리고, 줄어드는 쪽은 즉시다(정지 예산 보호).
- 호스트는 `STATE` 를 받은 **호스트 단조 시각**으로 신선도를 판단한다(`mcu_time_us` 와 빼지 않는다). 다만 `valid_after_echo_ms` 계산에는 그 `STATE` 를 받은 호스트 시각을 쓴다.

## 5. 전송량

`STATE` 는 body 117 바이트, COBS·구분자 포함 최대 119 바이트다(v4 배터리 꼬리). 10 ms 마다 보내면 11.9 kB/s(UART 8N1 기준 119 kbit/s)라 115,200 bps 를 넘고, 460,800 bps 에서는 링크의 약 25 % 를 쓴다. UART 라면 460,800 bps 이상이나 USB CDC 를 쓰고, 그러지 못하면 `state_period_ms` 를 늘린다. MCU 는 송신을 막고 기다리지 않는다 — 보낼 자리가 없으면 그 `STATE` 를 통째로 버린다. `STATE` 를 못 받으면 호스트의 echo 가 오래돼 명령이 거부되는데, 그것은 정상적인 정지 동작이다.

## 6. 고정 시험 벡터

C·Python 시험은 아래 바이트와 같아야 한다(형식 시험용 값이라 상태 의미는 따지지 않는다). v4: `version` 이 모든 메시지의 CRC 에 들어가므로 모든 벡터를 version 4 로 다시 만들었다. 3절 형식 문자열과 Python 표준 라이브러리(`struct`, `binascii.crc_hqx(body, 0xFFFF)`)로 한 번 만들어 고정했다. 실수 0.3 은 binary32 로 반올림된 값이다.

- `arm_1234` — `ARM`, seq 0x1234, boot_id 0xDEADBEEF, echo 0x0000000501020304:
  `0e04023412efbeadde0403020105010103806d00`
- `arm_flags_1235` — 13 바이트 `ARM`, seq 0x1235, boot_id 0xDEADBEEF, echo 0x0000000501020304, teleop_flags 0x07:
  `0e04023512efbeadde04030201050101040710e300`
- `drive_0007` — `DRIVE`, seq 7, left 1.5, right −2.25, steer 0.125, lift 0.3, valid_after_echo_ms 150, flags 1, arm_gen 0x0203, boot_id 0xDEADBEEF, echo 0x0000000100ABCDEF:
  `04040107010103c03f010310c00101073e9a99993e960b010302efbeaddeefcdab02010101038cab00`
- `drive_lift_lower_000b` — `DRIVE`, seq 0x000B, 바퀴·조향·승강 0, valid_after_echo_ms 150, flags 2(`lift_lower`), arm_gen 0x0203, boot_id 0xDEADBEEF, echo 0x0000000100ABCDEF:
  `0404010b0101010101010101010101010101010102960b020302efbeaddeefcdab0201010103c5c100`
- `drive_lift_raise_000c` — `DRIVE`, seq 0x000C, flags 4(`lift_raise`), 나머지는 `drive_lift_lower_000b` 와 같다:
  `0404010c0101010101010101010101010101010102960b040302efbeaddeefcdab0201010103043200`
- `clear_0008` — `CLEAR_FAULTS`, seq 8, boot_id 0xDEADBEEF: `0404040807efbeaddebc0600`
- `disarm_0009` — `DISARM`, seq 9: `0404030903f9ad00`
- `commission_000a` — `COMMISSION`, seq 0x000A, axis 2, duty_e4 −1500, valid_after_echo_ms 150, arm_gen 0x0203, boot_id 0xDEADBEEF, echo 0x0000000100ABCDEF:
  `0404050a050224fa960a0302efbeaddeefcdab02010101036f6e00`
- `state_0102` — `STATE`, seq 0x0102, 필드 순서대로 `0x0000000211223344, 0xDEADBEEF, 0x0203, 0x0102, 2, 7, 0x00018001, −123456, 654321, 1.25, −0.5, 0.0625, 0.75, (1500, −200, 30, 4000), (5000, −10000, 2500, 0), (0xC0, 0xC4, 0xE0, 0x00), 17, 2, 0x0B, 0, kth_frames (0x1234, 0xFFFF), kth_crc_errors (3, 0), kth_alt_crc_errors (0x0100, 7)`, 승강 꼬리는 모두 0(`lift_count_age_us` 도 0):
  `0a04810201443322110201010eefbeadde03020201020701800108c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e002110202020b063412ffff0301010103010701010101010101010101010101010101010101010101010101032f1900`
- `state_0103` — `STATE`, seq 0x0103, `state_0102` 과 같되 `fault_flags` = bit 17·19·22·24(`0x014A0000`), `flags` = bit 0·3·4·6·7(`0xD9`), `reset_cause` = 2, kth_frames (0x8000, 1), kth_crc_errors (0xFFFF, 2), kth_alt_crc_errors (5, 0x7FFF):
  `0a04810301443322110201010befbeadde030202010207010a4a01c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e00211020203d90203800104ffff02020503ff7f01010101010101010101010101010101010101010101010103734500`
- `state_0104` — `STATE`, seq 0x0104, `state_0102` 과 같되 승강 꼬리 `lift_count` 0x7FFFF123, `lift_origin_count` −5, `lift_epoch` 1, `lift_status` 0x8A(`count_valid`·`current_fresh`, 원인 2), `lift_zero_frames` 0, `lift_peak_step` 400, `vehicle_calibration` 0xA1B2C3D4, `state_slot` 0x0104, `lift_interval_max_us` 1000, `lift_count_age_us` 250:
  `0a04810401443322110201010eefbeadde03020201020701800108c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e002110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a010c9001d4c3b2a10401e803fa03466b00`
- `state_0105` — `STATE`, seq 0x0105, `state_0102` 과 같되 `lift_count` −1, `lift_origin_count` 0, `lift_epoch` 0xFFFF, `lift_status` 0xC6(`count_valid`·`count_tentative`, 원인 3), `lift_zero_frames`·`lift_peak_step` 0xFFFF, `vehicle_calibration` 0xA1B2C3D4, `state_slot` 0x0105, `lift_interval_max_us`·`lift_count_age_us` 0xFFFF:
  `0a04810501443322110201010eefbeadde03020201020701800108c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e002110202020b063412ffff0301010103010705ffffffff01010114ffffc6ffffffffd4c3b2a10501ffffffff061300`
- `state_0106` — `STATE`, seq 0x0106, `state_0104` 와 같되 `state_slot` 0x0001(건너뛰고 랩한 번호):
  `0a04810601443322110201010eefbeadde03020201020701800108c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e002110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a01089001d4c3b2a10104e803fa03bd0500`
- `state_0107` — `STATE`(111 바이트, 배터리 꼬리), seq 0x0107, `state_0104` 와 같되 `state_slot` 0x0107, 그 뒤 `battery_adc` 0x5A5A:
  `0a04810701443322110201010eefbeadde03020201020701800108c01dfefff1fb09010103a03f010102bf0103803d0108403fdc0538ff1e09a00f8813f0d8c4090104c0c4e002110202020b063412ffff030101010301070a23f1ff7ffbffffff01028a010c9001d4c3b2a10701e803fa055a5aa5e800`

## 7. 버전 관리

- **version 4 배터리 꼬리 (2026-12-08, 배터리 계획 1, 계약 주인 콘솔-실차자율 동의, 총괄 배정)**: `STATE` 끝에 `battery_adc` u16 을 붙인 111 바이트 형식을 더했다. `version` 은 4 그대로이고 받는 쪽은 109·111 바이트를 둘 다 받는다(`ARM` 12/13 바이트와 같은 방식). 보드는 늘 111 바이트를 보낸다. body 상한 115 → 117, `LINK_WIRE_MAX` 118 → 120. 옛 호스트는 111 바이트 `STATE` 를 길이 오류로 모두 버리므로 **호스트를 먼저 동기화한 뒤 보드를 굽는다**. 고정 벡터 `state_0107` 을 더했다. 벤치 짝은 2 바이트 늘고 세대 토큰은 그대로다.
- **version 4 (2026-12-04, 승강 다회전 계획 2.6, 계약 주인 콘솔, 총괄 배정)**:
  - `STATE` 끝에 승강 꼬리(`lift_count`, `lift_origin_count`, `lift_epoch`, `lift_status`, `lift_zero_frames`, `lift_peak_step`, `vehicle_calibration`, `state_slot`, `lift_interval_max_us`, `lift_count_age_us`)를 붙였다(3.3).
  - `STATE` payload 84 → 109 바이트, body 상한 90 → 115 바이트.
  - 보드의 `STATE` 송신은 부팅 기준 절대 격자를 따른다(`state_slot`). 긴 정체 뒤 '지금 + 주기' 로 다시 잡던 규칙을 바꿨다.
  - 모든 고정 벡터를 version 4 로 다시 만들고 `state_0104`–`0106` 을 더했다.
  - 받는 쪽은 version 4 만 받는다. 벤치 세대 토큰(8 절)은 그대로다.
- **벤치 확장(8 절, 2026-11-27, bench console plan A1a)**: 운영 `version` 3 은 그대로이고, 벤치 이미지 전용 메시지 셋(0x06·0x08·0x82)을 더했다. 그 세대는 제품 토큰 `bench5` 로 정한다. 다른 이미지는 이 type 을 모른다.
- **벤치 확장 `bench6`(8 절, 2026-11-28, bench console plan 4.2 A1b-1)**: `source=kth`(M·H)·`stop_counts` 를 받고, `bench5` 가 비워 두던 `BENCH_STATE` 의 카운트·거리·증거 필드와 정지 사유 8–12 의 뜻을 채웠다. 예약 바이트는 `run_flags` 가 됐다. 메시지 길이와 배치는 같다.
- **벤치 확장 `bench12`(8 절, 2026-11-30, 사용자 결정)**: `BENCH_HOLD` 끝에 `slew_e4_per_s`(u16)를 붙여 48 → 50 바이트가 됐다(8.12). 위치 유지 출력이 1 초에 바뀔 수 있는 양(듀티 e4/s, 0 은 제한 없음)이다. 고정 벡터 `bench_hold_0010`·`0012` 를 다시 만들었다. `bench11` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench13`(8 절, 2026-11-30, 총괄 결정)**: 메시지는 바뀌지 않는다. 벤치 이미지는 드라이버 초기화 때 DRV8244 CONFIG3 에 리셋값 0x40(S_SR 000b, 1.2 V/µs) 대신 0x50(S_SR 100b, 17 V/µs)을 써 넣고 되읽는다. 가장 느린 슬루율에서는 20 kHz 스위칭 손실이 2 A 에 약 4.8 W 로 계산되어, 구속 몇 초 만의 TSD 원인으로 보았다. 다른 이미지는 보드 설정값 그대로다. `bench12` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench15`(8 절, 2026-12-02, 총괄 요청)**: 바이트 배치는 `bench14` 그대로이고 `BENCH_SET.bypass` bit6 `wheel_jump` 가 생겼다(8.14). 호스트 기본은 L·R 실행에서 이 비트를 켠다. `bench14` 호스트·이미지는 서로 거부한다. 같은 세대에 `BENCH_HOLD` 끝 `current_limit_ma`(u16, mA, 0 없음)가 붙어 50 → 52 바이트가 됐다(8.15). 고정 벡터 `bench_hold_0010`(4000 mA)·`0012` 를 다시 만들었다. 위치 유지의 기울기·적분·전류 제한 동작은 8.15·8.16.
- **벤치 확장 `bench16`(8 절, 2026-12-02, 총괄 요청)**: `BENCH_SET` 끝에 `current_limit_ma`(u16, mA, 0 없음, 20000 넘으면 `bad_value`)가 붙어 53 → 55 바이트가 됐다(8.17). 위치 유지가 아닌 실행(듀티·속도)의 보드 전류 제한이다. 위치 유지에 0 이 아닌 값은 `bad_value` 다(위치 유지는 `BENCH_HOLD` 의 것을 쓴다). 고정 벡터 `bench_set_000b`·`000d`·`0011`·`0013`(1500 mA) 을 다시 만들었다. `bench15` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench14`(8 절, 2026-11-30, 사용자 요청·총괄 결정)**: `BENCH_SET` 끝에 `drv_cfg`(u8)를 붙여 52 → 53 바이트가 됐다(8.13). 실행마다 드라이버의 과열(TSD) 자동 재시도/래치, 과전류(OCP) 래치/자동 재시도, 출력 슬루율(17·1.2·6.7·11.4 V/µs)을 고른다. 정지 사유 13 `tsd_latched`·14 `ocp_latched` 가 생겼다. 고정 벡터 `bench_set_000b`·`000d`·`0011`·`0013` 을 다시 만들었다. `bench13` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench11`(8 절, 2026-11-30, 사용자 결정)**: 바이트 배치는 `bench10` 그대로이고 뜻이 하나 늘었다. `BENCH_SET.bypass` bit5 `driver_fault`(모든 축 — 8.11)를 받고, 벤치 이미지는 초기화 때 DRV8244 CONFIG1 에 TSD_RETRY 를 쓴다. `bench10` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench10`(8 절, 2026-11-30, 사용자 결정)**: 바이트 배치는 `bench9` 그대로이고 뜻이 둘 늘었다. `BENCH_SET.bypass` bit3 `progress_watch`(모든 축·원천)와 bit4 `kth_zero`(KTH 0x0000 을 값 0 으로 읽음)를 받는다(8.10). `bench9` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench9`(8 절, 2026-11-29, bench console plan 4.6 A2)**: 바이트 배치는 `bench8` 그대로이고 뜻이 둘 늘었다. `BENCH_SET.bypass` bit2 `kth_invalid`(M·H, 원천 없음의 듀티 실행만 — 8.9)를 받고, `BENCH_STATE.run_flags` bit7 `res_kth_invalid_seen` 을 싣는다. `bench8` 호스트·이미지는 서로 거부한다.
- **벤치 확장 `bench8`(8 절, 2026-11-28, bench console plan 4.5 A1c)**: 바이트 배치는 `bench7` 그대로이고 뜻만 늘었다. `source` 2 `mt`(L·R 바퀴의 증분 카운트, 상대)를 `BENCH_SET`·`BENCH_HOLD` 에서 받고, MT 실행의 `BENCH_STATE.raw_angle` 은 마지막으로 받아들인 MT 표본의 나이(ms)다. 벤치 이미지에서 바퀴 `gap`·`jump` 는 그 바퀴를 MT 로 측정하는 실행에서만 고장이고 그 밖에는 보고만 한다. `bench7` 호스트·이미지는 서로 거부한다(세대 토큰 정확 일치).
- **벤치 확장 `bench7`(8 절, 2026-11-28, bench console plan 4.3 A1b-2)**: `BENCH_SET.mode` 2 `hold` 와 `BENCH_HOLD`(0x07, 48 바이트)를 더했다. `BENCH_STATE` 끝에 `deadband_entries`(u16)·`result_bypass`(u8)를 붙여 48 → 51 바이트가 됐고, `target` 을 채우며 `run_flags` bit5·bit6 에 결과 실행의 종류를 싣는다. `bench6` 호스트·이미지는 서로 거부한다.

필드를 바꾸면 `version` 을 올린다. 한 버전 안에서 필드 의미를 바꾸지 않는다.

- 2026-11-25 정정(필드·version 무변경, 총괄 결정 — 설계 `2026-11-25-bench-commission-limits`): 3.4 의 시운전 한계가 축별·빌드별 상수가 됐다. 열린 시운전 빌드의 L·R 은 1.0 과 검증기 ms 상한이다. 출력 구간 안의 축 변경은 11 이고, 듀티 한계는 정수로 비교한다.
- **version 3 (2026-11-12, 콘솔·펌웨어-H743 합의, 계약 주인 콘솔, 총괄 배정)**:
  - `STATE` 끝에 축별 KTH 계수 셋(`kth_frames`, `kth_crc_errors`, `kth_alt_crc_errors`, 각 2 × u16 모듈러)을 붙였다(3.3). 도착일 S2 의 CRC 변형 확정이 목적이다.
  - `STATE` payload 72 → 84 바이트, body 상한 80 → 90 바이트.
  - 모든 고정 벡터를 version 3 으로 다시 만들었다.
  - 받는 쪽은 version 3 만 받는다(version 2 장비 배포 없음).
- **version 2 (2026-11-11, 콘솔·펌웨어-H743 합의, 계약 주인 콘솔)**:
  - 엔코더 결함 비트 17–23 을 더했다.
  - `COMMISSION`(0x05)과 `commission_time_limit`(24)을 더했다.
  - 거부 이유 14 `wrong_build`, 15 `estop_unwired` 를 더했다.
  - `STATE.flags` 의 bit4–7 로 빌드 종류를 알린다.
  - `STATE` 끝에 `reset_cause` 를 붙였다.
  - 승강 원점 비트는 승강 방식 결정(계획 3.5) 뒤 version 3 으로 미룬다.
  - 2026-11-12 정정(필드·코어 동작 무변경, 펌웨어-H743 권고): 3.2·3.4 의 시간 상한 `STOPPING` 과 `DISARM` 문구를 코어 동작에 맞췄다(래치 유지, 보류 만료 시각 고정, 보류는 구동 재개 금지일 뿐 제동·정지가 아님 — Codex 동의). 이전 문구('`DISARM` 으로 줄일 수 없다')는 재무장 금지만 뜻하는 것으로 읽는다.

## 8. 벤치 확장 (wire 세대 `bench16`)

벤치 이미지 전용 메시지다(계획 `docs/plans/2026-11-27-bench-console.md` 1 절). 운영 메시지·필드·고정 벡터(3–6 절)는 바꾸지 않는다. 프레임(1 절)과 `version`(지금 4)은 운영과 같다 — version 4 에서 운영 `STATE` 가 109 바이트가 되어 벤치 짝(`STATE` + `BENCH_STATE`)은 wire 176 바이트였고, 배터리 꼬리(111 바이트, 2026-12-08)로 178 바이트다. 세대 토큰은 그대로 `bench16` 이고, 옛 `version` 3 이미지는 버전 검사가 먼저 거부한다. 벤치 확장의 세대는 USB 제품 문자열 끝 토큰 `bench16` 으로 정한다. 이전 세대 `bench5`(A1a)·`bench6`(A1b-1, hold 없음)·`bench7`(A1b-2, MT 원천 없음)·`bench8`(A1c, KTH 무효 우회 없음)·`bench9`(진행 감시 우회 없음)·`bench10`(드라이버 고장 보고만 없음)·`bench11`(`BENCH_HOLD` 48 바이트)·`bench12`(드라이버 슬루율 1.2 V/µs)·`bench13`(`BENCH_SET` 52 바이트, `drv_cfg` 없음)·`bench14`(바퀴 점프 비트 없음)·`bench15`(`BENCH_SET` 53 바이트, 실행 전류 제한 없음)는 `bench16` 호스트가 거부한다. `bench13` 은 바이트 배치가 `bench12` 와 같다. 세대 토큰은 payload 에 없다. `bench7` 은 `BENCH_STATE` 길이를 바꿨으므로 그 이전 세대와 바이트가 다르다. `bench8` 은 바이트 배치가 `bench7` 과 같고 뜻(MT 원천, 아래 8.8)이 늘었다 — 기능 판별을 위해 세대를 올렸다(`bench7` 보드는 `source` 2 를 `bad_value` 로 거부한다). MCU 모형(`mcu_model --bench 1`)은 자기 제품 문자열을 첫 stdout 줄(`product: …`)로 말하고, 호스트는 그것을 2 s 마감 안에 읽어 게이트에 넣는다.

- **벤치 이미지**: `FW_BUILD=commission`, `FW_MOTOR_OUTPUT=1`, `FW_LINK=usb`, `FW_BENCH=1` 이고 fw-single 이 아니다. 제품 문자열은 `… lim=lr1 bench16` 으로 끝난다. 다른 조합은 configure 가 거부한다.
- **다른 이미지**: 0x06·0x07·0x08·0x82 를 모르는 `type` 으로 버린다(`rx_errors`). 코어를 `FW_CORE_BENCH` 없이 컴파일하기 때문이다. 받아 들이지도, 보내지도 않는다.
- **벤치 이미지는 운영 `ARM` 을 `wrong_build` 로 거부한다.** 무장은 `BENCH_ARM` 으로만 한다.

| type | 이름 | 방향 | payload |
|---|---|---|---|
| 0x06 | `BENCH_SET` | 호스트 → MCU | 55 바이트 `<IQIBBBbI4H4IiBH` (bench16; bench14–15 는 53 바이트, 끝의 `current_limit_ma` 없음; bench5–13 은 52 바이트, `drv_cfg` 없음) |
| 0x07 | `BENCH_HOLD` | 호스트 → MCU | 52 바이트 `<IHQHIBBBiHfffHHHbHH` (bench15: 끝에 `current_limit_ma`; bench12–14 는 50 바이트; bench7–11 은 48 바이트, 끝의 `slew_e4_per_s` 없음) |
| 0x08 | `BENCH_ARM` | 호스트 → MCU | 16 바이트 `<IQI` |
| 0x82 | `BENCH_STATE` | MCU → 호스트 | 51 바이트 `<HIIBBBBHiiiiBBHHHHBBBBBBHB` (bench7) |

### 8.1 `BENCH_SET`

한 실행의 설정이다. `DISARMED` 이고 시운전 출력 구간이 닫혀 있을 때만 받는다. 같은 `run_id` 의 `BENCH_ARM` 이 **한 번** 소비한다.

| 필드 | 형 | 뜻 |
|---|---|---|
| `boot_id` | u32 | 지금 부팅 ID |
| `echo_mcu_time_us` | u64 | 받은 `STATE` 의 시각. `command_timeout_ms` 안이고, 마지막 연결 변경(8.4) 이후여야 한다 |
| `run_id` | u32 | 호스트가 실행마다 새로 뽑는 값, 0 아님 |
| `mode` | u8 | 1 `duty`(시간 상한 듀티 구동, 거리 정지 가능), 2 `hold`(위치 유지, `source` `kth`·`mt` 이고 `stop_counts` 0 일 때만, 8.7) |
| `axis` | u8 | 0 L, 1 R, 2 M, 3 H — 이 실행에서 0 이 아닌 출력을 낼 수 있는 유일한 축 |
| `source` | u8 | 0 없음, 1 `kth`(축 M·H 만: 그 축의 KTH 이동량 카운트, 8.3), 2 `mt`(bench8, 축 L·R 만: 그 바퀴의 증분 카운트, 8.8) |
| `count_sign` | i8 | ±1, 듀티 부호와 카운트 증가 방향의 관계. 거리 실행의 목표 부호는 `count_sign` × 듀티 부호여야 한다 |
| `bypass` | u32 | bit0 `steer_range`(M 범위 검사 끔, KTH 유효 검사는 유지), bit1 `lift_range`(H), bit2 `kth_invalid`(bench9, 8.9: 실행 축 M·H 의 KTH 유효 검사 끔, `source` 0 일 때만), bit3 `progress_watch`(bench10, 8.10: `no_progress` 끝 없음, 모든 축·원천), bit4 `kth_zero`(bench10, 8.10: KTH 0x0000 을 값 0 으로 읽음), bit5 `driver_fault`(bench11, 8.11: 드라이버 nFAULT 를 보고만, FAULT 래치 없음), bit6 `wheel_jump`(bench15, 8.14: 실행 바퀴의 MT 한 걸음을 점프로 판정하지 않음). 나머지 비트는 0. 멈추는 쪽(과전류·전류센서·드라이버 SPI 결함·STOP/DISARM·명령 만료·IWDG·사이클 초과)은 비트가 없다. 드라이버 칩 자체의 과열·과전류 차단은 칩이 그대로 하고, bit5 는 그 nFAULT 를 FAULT 로 래치할지만 정한다 |
| `duty_max_e4[4]` | u16 ×4 | 축별 듀티 상한, 1…10000 |
| `time_ms[4]` | u32 ×4 | 축별 연속 출력 시간 상한, 1…2147483 |
| `stop_counts` | i32 | 거리 정지: 측정 축 카운트의 부호 있는 상대값, 0 = 없음. `source` `kth`·`mt` 일 때만, −2³¹ 은 받지 않음 |

거부 이유(처음 걸린 것): 벤치 이미지 아님 → `wrong_build`, `DISARMED` 아님·출력 구간 열림 → `not_disarmed`, `boot_id` → `boot_mismatch`, echo → `stale_echo`, 값 → `bad_value`(`mode` 1·2 밖, 원천 없는 `hold`·거리 있는 `hold`, L·R 의 `kth`, M·H 의 `mt`, 원천 없는 `stop_counts`, −2³¹ 포함). 받아들이면 그 설정을 대기시키고 `last_rx_seq` 를 올린다. 대기 설정은 1 s 뒤 만료되고, `DISARM`·결함·연결 변경에서 버려진다.

### 8.2 `BENCH_ARM`

`ARM` 과 같은 검사(3.2: `boot_id`, 신선도, 모드, 시간 상한 보류, 전류 측정)에 더해, echo 가 마지막 연결 변경 이후여야 하고(`stale_echo`), 대기 중인 `BENCH_SET` 이 같은 연결에서 왔고 만료되지 않았으며 `run_id` 가 같아야 한다(`bad_value`). 거리 실행(`stop_counts≠0`)과 hold 실행은 그 SET 의 측정 축 카운트가 `valid`(8.3)이고 그 축에 `kth_zero_suspect` 복구 대기가 없어야 한다(`sensor_invalid`). 받아들이면 `ARM` 처럼 무장하고 그 설정을 소비한다. 우회 비트와 축별 상한은 **이 무장 동안만** 쓰이고, 모드가 `ARMED`·`STOPPING` 을 벗어나면 빌드 기본값으로 돌아간다. 이전 실행의 결과(8.3)는 이때 비워진다.

### 8.3 실행과 결과

- **준비**: 무장 뒤 첫 `COMMISSION` 은 0 이어야 한다(3.4 `zero_first`). 듀티 실행에서는 실행 축이 아닌 축의 0(무장 직후 L(0) 등)도 준비로 받는다. 실행 축이 아닌 축의 0 이 아닌 듀티는 `bad_value`. hold 실행은 실행 축의 0 만 받고(다른 축의 0 은 `bad_value`, 그러면 `ZERO_SEEN` 도 서지 않는다), 0 이 아닌 `COMMISSION` 은 모두 `bad_value` 다.
- **구동 시작**: 실행 축의 0 이 아닌 `COMMISSION`(듀티 실행) 또는 첫 `BENCH_HOLD`(hold 실행, 출력이 0 이어도)를 처음 받아들인 때.
- **끝 전이**(처음 일어난 것이 결과의 정지 사유): 구동 시작 뒤 받아들인 0 `COMMISSION`(1 `end_zero`), 명령 만료(2), 시간 상한(3), `DISARM`(4), 결함(5), 비상정지(6), 연결 변경(7). `end_zero` 와 연결 변경에서는 MCU 가 스스로 `STOPPING` 의 전기제동을 거쳐 `DISARMED` 로 가며, 이때 `command_timeout` 비트는 서지 않는다. 결함·비상정지는 결과만 남기고 출력과 래치는 3.2 그대로다. 끝난 뒤 `stopping`·`not_armed` 로 거부된 구동 요청만 결과의 `blocked` 에 센다(다른 축·다른 부팅 등 다른 이유의 거부는 세지 않음).
- **`STOPPING` 중 `DISARM`(벤치 이미지만, 3.2 의 예외)**: 받아들이되(`last_rx_seq`) 제동을 줄이지 않는다. `stop_grace_ms` 가 끝나야 `DISARMED` 가 된다. 연결 변경 뒤 늦게 도착한 이전 호스트의 `DISARM` 이 제동을 끊지 못하게 하기 위해서다. `ARMED` 에서의 `DISARM` 은 3.2 그대로 바로 `DISARMED`(정지 사유 4).
- **출력 구간의 시간 상한**은 구간이 열릴 때의 상한(실행 중이면 그 실행의 상한)을 구간이 닫힐 때까지 쓴다. 실행이 끝난 직후에도 빌드 기본값으로 다시 재지 않는다.
- **결과**: 구동한 실행만 결과를 남긴다(`result_run_id`, 정지 사유, 결과의 축·원천, 차단한 요청 수). 최초 원인은 덮어쓰지 않으며, 다음 `BENCH_ARM` 이 새 설정을 소비할 때까지 남는다. 구동 없이 끝난 실행은 결과가 없다(`result_run_id` 가 그 실행이 아님).

**bench6 — KTH 카운트와 거리 정지** (근거와 반례: 계획 `docs/plans/2026-11-27-bench-console.md` 4.2 A1b-1)

- **카운트**: M·H 각각, 매 제어 주기. 프레임 시각은 보드의 SPI 완료 시각(취득 시각, 64 비트로 확장)이다. 그 주기의 시각보다 뒤에 게시된 프레임은 다음 주기에 소비한다.
  - 마지막으로 센 비영 프레임이 '신뢰 표본'이다. 다음 비영 프레임은 신뢰 표본에서 최단 걸음으로 풀고, 취득 간격 3,000 µs 이하·걸음 512 카운트/ms 이하일 때만 센다.
  - 0x0000 은 직전에 센 원시각이 0 에서 ±512 안일 때만 잠정으로 센다. 다음 비영 프레임이 신뢰 표본에서 다시 맞춘다.
  - 손실: 위 조건을 어긴 걸음, 3,000 µs 넘게 셀 프레임이 없음, 소비 때 나이가 3,000 µs 넘는 프레임. 손실을 검출한 비영 프레임은 다음 비교 기준이 되고, 그 기준에서 정상인 다음 걸음이 복구다.
  - 걸음 상한 512 카운트/ms 는 검출 문턱이다. 실제 축 속도가 어느 3 ms 이하 구간에서도 그보다 느리다는 것은 받아들인 전제다(계획 4.2, 총괄 2026-11-28).
- **거리 실행의 구동**: 첫 비영 `COMMISSION` 은 ARM 뒤 그 축의 손실이 없고, 그 주기에 새로 센 비영 프레임이 있을 때만 받는다(아니면 `sensor_invalid`). 그 누적값이 기준(`distance_ref`)이다. 목표 부호가 `count_sign` × 듀티 부호가 아니거나, 실행 중 반대 부호이면 `bad_value` 다.
- **끝 전이(8–12)**: 기존 결함 판정 다음, 그 주기의 명령 처리 앞에서 본다. MCU 가 스스로 `STOPPING` 을 거쳐 `DISARMED` 로 간다.
  - 12 `kth_lost`: 측정 축 손실.
  - 13 `tsd_latched`(bench14): 이 실행이 TSD 래치를 골랐고, 실행 축 드라이버가 nFAULT 이면서 상태 바이트에 TSD 가 있다(8.13).
  - 14 `ocp_latched`(bench14): 이 실행이 OCP 래치(기본)이고, 실행 축 드라이버가 nFAULT 이면서 상태 바이트에 OCP 가 있다(8.13).
  - 8 `distance_reached`·9 `distance_provisional`: 기준에서의 부호 있는 이동이 목표 이상. 그때 마지막으로 센 프레임이 0x0000 이면 9 다.
  - 10 `no_progress`: 기준에서 반대 방향 128 카운트, 또는 출력이 0 아닌 시간 300 ms 동안 신뢰 표본으로 2 카운트 진행이 없음.
  - 11 `kth_zero_suspect`: 출력이 0 아닌 동안 0x0000 만 센 구간이 4 ms 를 넘거나, 300 ms 창이 0x0000 뿐. 그 축의 거리 실행은 다음 비영 프레임을 셀 때까지 거부된다.
- **잠정 확인** `distance_confirm`: 9 의 결과는 0(대기)으로 시작한다. 다음 `BENCH_ARM` 전에 그 축에서 처음 센 신뢰 표본이 목표 너머면 1, 아니면 2 다. 그 전에 손실되면 2 이고 `run_flags` bit2 가 선다. 한 번만 바뀐다.
- **증거 나이**: 측정 축의 마지막 신뢰 표본(ARM 이후)의 취득 시각부터의 ms 다. 0xFFFF 는 아직 없음, 0xFFFE 는 포화다. 끝 전이에서 `end_evidence_age_ms` 로 고정한다.
- **끝 위치**: KTH 실행은 끝 전이의 누적값을 `cut_position` 에 고정한다(거리 차단이면 차단 위치).

**bench7 — 출력 보고와 출력 구간** (계획 4.3 결정 6)

- 보드 HAL 은 매 `read_inputs` 에 채널마다 지금 활성인 출력(`applied_e4`, TIM1 의 갱신 이벤트 전이면 이전 값), 지난 읽기 이후 비영이 활성이었을 수 있음(`applied_any`), 실제로 쓴 비교값이 같은 부호 비영으로 끊김 없이 이어진 구간과 그 첫 쓰기 시각(`run_valid`·`run_since_us`·`run_sign`), 그리고 KTH 프레임마다 그 묶음의 시작 시각(취득 시각의 하한)을 넘긴다. 모를 때는 멈추는 쪽(비영이 활성)으로 보고하고, UIF 를 읽은 뒤에 보고 시각을 찍는다(둘 사이의 갱신은 없던 것으로 읽힘). 이 값은 TIM1 PWM 상태까지이고 DRV8244 브리지 출력의 증거가 아니다. wire 에는 실리지 않는다: `STATE.duty_e4` 는 bench7 에서도 코어가 요청한 듀티(물리 부호)이고, 반전 제동 틱처럼 HAL 이 실제로 쓴 값과 다를 수 있다. 보고가 없는 코어(시험 HAL)는 진행 자격(8.7)을 주지 않는다.
- 벤치 이미지는 무장 중 출력 구간(시간 상한)을 요청 0 이 아니라 그 보고로 닫는다: 주기 첫머리에 그 축의 `applied_e4` 0 이고 `applied_any` 거짓일 때. 다른 이미지의 시간 상한 동작은 그대로다.

### 8.4 연결 변경 (USB)

- **변화의 시작**: 버스 리셋은 그것을 처리한 OTG 인터럽트가 센다 — 처리 전에 정해져 있던 장치 주소가 처리 뒤 0 이면(TinyUSB 가 리셋 처리에서 0 으로 만듦) 그 인터럽트 끝에서 센다. TinyUSB 사건 큐가 넘쳐도 빠지지 않는다. 제어 주기는 OTG 인터럽트가 도는 중(제어 주기가 그것을 선점함)이거나 `USBRST` 가 아직 처리되지 않았으면 그 주기에 한 바이트도 읽지 않는다. OTG 인터럽트는 들어올 때 `USBRST` 가 서 있으면 TinyUSB 가 그것을 지우기 전에 센다. 제어 주기는 주기 첫머리에 처리되지 않은 `USBRST` 를 보거나, OTG 인터럽트가 두 주기 연속 도는 중인 것(TinyUSB 의 리셋 FIFO 비우기에 묶임 등)을 보면 그것도 변화로 센다 — 그 주기의 `drive_begin` 에서 무장이 끝난다. 각 문맥은 자기 계수와 시작 시각만 쓰고, 제어 주기는 대기 중인 것들 가운데 가장 이른 시작을 쓴다. 경계의 해상도는 한 주기다 — 제어 주기가 확인한 직후(같은 주기 안) 시작된 리셋보다 먼저 MCU 가 수신을 마친 프레임은 리셋 전의 것으로 처리된다. USB 클록을 켜기 전에도 읽지 않는다. 분리·suspend 는 OTG 인터럽트(TinyUSB 사건 훅)가 사건을 낼 때 세고, 그 밖의 변화(mount·umount·resume·DTR 값의 바뀜 — RTS 만 바뀌거나 같은 DTR 을 다시 쓴 요청은 아님)는 주 루프의 생명주기 콜백이 센다. 시작 시각(HAL 시계)은 앞선 변화를 제어 주기가 본 뒤의 첫 시작만 남긴다. 변화가 끝나지 않은 동안 연결은 '바뀌는 중'이다.
- **확정**: 주 루프가 OTG 인터럽트를 잠시 끈 채 TinyUSB 수신 FIFO 를 비우고 세대를 확정한다. 송신 FIFO 는 비우지 않는다(보드 설계 5.1).
- **제어 주기**는 바뀌는 중에는 한 바이트도 읽지 않는다. 그 주기의 `drive_begin` 이 그 주기의 시각으로 변화를 적용한다(전기제동의 `stop_grace_ms` 는 이 시각부터 온전히). `ARMED` 면 무장을 끝내는데, 명령 마감이나 출력 구간의 시간 상한이 변화 시작보다 먼저 지났으면 그것이 최초 원인이다(실제 순서). 확정을 본 주기는 수신 링에 남은 이전 연결의 바이트와 반쪽 프레임을 버리고, 다음을 한다.

- 대기 중인 `BENCH_SET` 을 버린다. (무장은 위에서 이미 끝났다 — 무장은 연결을 넘지 못한다.)
- **남는 틈(받아들임, Codex A1a 3·4·6 회차)**: ① 리셋이 진행되는 동안 주 루프의 `tud_cdc_read` 가 OUT 을 다시 거는 TinyUSB 경로는 모든 USB 이미지에 공통이고 이번 변경으로 바뀌지 않는다. ② 이전 호스트의 `CLEAR_FAULTS`(echo 없음)가 FIFO 비우기 뒤 늦게 들어오면 같은 부팅의 래치를 지울 수 있다. 해제는 출력이 꺼진 채 드라이버를 다시 초기화할 뿐이고, 구동은 새 연결의 STATE 를 echo 한 `BENCH_ARM` 이 있어야 다시 시작된다. 그 해제의 사유는 이전 세션의 호스트 기록(A1a-2)에만 있다 — 같은 부팅에서 그 뒤 새로 래치된 결함도 함께 지워졌을 수 있으므로, 새 호스트는 연결 직후의 결함 비트를 기록한다.
- 벤치 명령(`BENCH_SET`·`BENCH_ARM`·`BENCH_HOLD`)은 **확정을 적용한 주기 이후에 보낸** `STATE` 를 echo 해야 받는다(경계 시각 = 그 주기의 시각, 이전에 보낸 모든 `STATE` 는 그보다 이르다). 그 주기 끝에 보낸 `STATE` 부터 쓸 수 있다. `BENCH_ARM` 은 3.2 의 `ARM` 검사(모드·보류 등)에서 먼저 걸리면 그 이유를 낸다. 경계 echo 검사는 그 다음이다.

### 8.5 `BENCH_STATE`

벤치 이미지는 `STATE` 마다 바로 뒤에 `BENCH_STATE` 를 붙여 **한 번에** 송신 버퍼에 넣는다. 자리가 모자라면 둘 다 버리고 `dropped_pairs` 를 올린다. `BENCH_STATE` 의 헤더 seq 는 공통 송신 seq 를 이어 받는다(짝 `STATE` + 1). 송신 seq 는 넣기에 성공할 때만 오르므로, 넣지 못한 짝은 seq 공백 없이 `mcu_time_us` 만 건너뛴다(`dropped_pairs` 는 이 넣기 실패만 센다). 이미 넣은 짝이 연결 변경 때 송신 링에서 버려지거나 송신 FIFO 꼬리가 잘리면 seq 공백이나 한쪽만 도착이 생길 수 있다 — 호스트는 짝 seq 로 맞지 않는 표본을 버린다.

| 필드 | 형 | 뜻 |
|---|---|---|
| `pair_seq` | u16 | 짝 `STATE` 의 헤더 seq |
| `run_id` | u32 | 마지막으로 소비한 실행(없으면 0) |
| `result_run_id` | u32 | 결과가 있는 실행(없으면 0) |
| `axis`, `source` | u8, u8 | 마지막 실행의 축·원천 |
| `count_state` | u8 | 측정 축 카운트: 0 `none_yet`, 1 `valid`, 2 `lost`(`mt` 는 그 바퀴가 손실 중·첫 성공 전). 원천 없음이면 0 |
| `kth_lost` | u8 | 지금 손실 중인 KTH 축: bit0 M, bit1 H(원천과 상관없이; MT 손실은 싣지 않음) |
| `raw_angle` | u16 | `kth`: 측정 축에서 마지막으로 센 원시각. `mt`(bench8): 마지막으로 받아들인 MT 표본의 나이 ms — 0 은 이 짝의 틱에 받아들인 표본만(읽기 표식으로 정함), 이전 틱 표본은 최소 1, 0xFFFE 포화, 0xFFFF 없음 |
| `cumulative`, `target`, `distance_ref`, `cut_position` | i32 ×4 | 측정 축 누적값(모듈러, 차는 32 비트 모듈러로 읽음), hold 목표(첫 `BENCH_HOLD` 가 고정, 다음 ARM 까지; hold 아니면 0), 거리 기준(구동 중이면 그 실행, 아니면 결과), 결과의 끝 위치 |
| `stop_reason` | u8 | 8.3 의 정지 사유(0 없음, 1–14) |
| `distance_confirm` | u8 | 0 없음·대기, 1 도달, 2 보류(8.3 잠정 확인) |
| `blocked` | u16 | 끝난 뒤 차단한 구동 요청 수(포화) |
| `dropped_pairs` | u16 | 버린 짝 수(포화) |
| `evidence_age_ms`, `end_evidence_age_ms` | u16, u16 | 증거 나이와 끝 전이 때의 나이(0xFFFE 포화, 0xFFFF 아직 없음) |
| `mcu_bypass` | u8 | 지금 무장에서 쓰이는 우회 비트(8.1) |
| `drive` | u8 | bit0–1 실행 상태(0 없음, 1 준비, 2 구동, 3 끝), bit4–5 모드 |
| `conn_gen` | u8 | 연결 변경 수(mod 256) |
| `run_flags` | u8 | bit0 이 실행의 측정이 끊김(구동 시작 때 `valid` 아님 또는 ARM 뒤 손실, 다음 ARM 까지 실시간), bit1 결과의 bit0(끝에서 고정), bit2 잠정 확인이 손실로 끝남, bit3 끝에서 마지막으로 센 프레임이 0x0000(`mt`: 끝 위치가 그 틱에 받아들인 표본이 아님 — 읽기 실패이거나 결과 고정이 그 틱 바퀴 처리 전), bit4 구동 시작 틱에 새 비영 프레임이 없었음(`mt`: 그 틱 읽기 실패; 측정 전용), bit5 결과 실행이 hold, bit6 결과 실행이 거리 실행(bit5·6 은 bench7, 끝에서 고정), bit7 `res_kth_invalid_seen`(bench9, 8.9: KTH 무효 우회가 적용된 실행에서 첫 비영부터 결과 고정까지 실행 축 무효를 봄) |
| `result_axis`, `result_source` | u8, u8 | 결과의 축·원천 |
| `deadband_entries` | u16 | bench7: hold 실행에서 신뢰 표본이 데드밴드 밖 → 안으로 들어온 횟수(1 kHz, mod 65536 으로 돎, ARM 때 0, 다음 ARM 까지) |
| `result_bypass` | u8 | bench7: 결과 실행의 우회 비트(끝 전이에서 고정). 결과가 없으면 0 |

운영 `STATE.fault_flags` 의 bit 25–31 은 벤치 이미지에서도 0 이다. 우회 표식은 지금 무장의 것이 `mcu_bypass`, 결과 실행의 것이 `result_bypass`(bench7)에 있다.

### 8.6 고정 시험 벡터

`tests/unit/mcu_link/test_bench_messages.py` 와 `firmware/core/test/test_bench_link.c` 가 함께 쓴다. version 4 로 다시 만들었다(`version` 이 CRC 에 들어감, 7 절) — 이 문서의 바이트는 `tests/unit/mcu_link/test_contract_vectors.py` 가 코드 시험의 벡터와 대조한다.

- `bench_set_000b`(bench16 배치, drv_cfg 0, current_limit_ma 0) — seq 0x000B, boot 0xDEADBEEF, echo 0x0000000100ABCDEF, run 0x12345678, mode 1, axis 2, source 0, count_sign 1, bypass 1, duty (10000, 10000, 2500, 1500), time (2147483, 2147483, 30000, 2000), stop 0:
  `0404060b08efbeaddeefcdab020101010778563412010203010101010c10271027c409dc059bc420049bc4200330750103d0070101010101010101031e9300`
- `bench_arm_000c` — seq 0x000C, boot 0xDEADBEEF, echo 0x0000000100ABCDEF, run 0x12345678:
  `0404080c08efbeaddeefcdab02010101077856341255fb00`
- `bench_state_0103` — seq 0x0103, 필드 순서대로 `0x0102, 0x12345678, 0x11223344, 2, 0, 0, 0, 0x0ABC, −123456, 654321, −7, 8, 1, 0, 3, 4, 0xFFFF, 250, 1, 0x13, 5, 0, 2, 0, 0, 0`:
  `1004820301020178563412443322110201010abc0ac01dfefff1fb0906f9ffffff08010102010203020404fffffa04011305020201010103fdf200`
- `bench_set_000d`(bench6 의미, bench16 배치·drv_cfg 0·current_limit_ma 0) — seq 0x000D, boot 0xDEADBEEF, echo 0x0000000100ABCDEF, run 0x0BADF00D, mode 1, axis 3, source 1, count_sign −1, bypass 2, duty (10000, 10000, 1500, 2000), time (2147483, 2147483, 2000, 5000), stop −4096:
  `0404060d08efbeaddeefcdab020101010a0df0ad0b010301ff0201010c10271027dc05d0079bc420049bc42003d00701038813010104f0ffff010103262500`
- `bench_state_0202`(bench6 의미) — seq 0x0202, 필드 순서대로 `0x0201, 0x0BADF00D, 0x0BADF00D, 3, 1, 1, 2, 0x0123, −5000, 0, −904, −5000, 9, 0, 2, 0, 0xFFFE, 3, 2, 0x13, 7, 0x0B, 3, 1, 0, 0`:
  `190482020201020df0ad0b0df0ad0b03010102230178ecffff0101010a78fcffff78ecffff090202010104feff03070213070b0301010103978400`
- `bench_hold_0010`(bench15 배치; 뜻은 bench7) — seq 0x0010, boot 0xDEADBEEF, arm_gen 0x0102, echo 0x0000000100ABCDEF, valid 100, run 0x00C0FFEE, axis 3, source 1, target_kind 3 (`rel`), target −4096, cpr 4096, kp 0.5, ki 0, kd 0.02(f32), deadband 12, duty_max 1500, min_duty 1200, sign −1:
  `040407100aefbeadde0201efcdab02010101026404eeffc00403010304f0ffff02100101023f010101060ad7a33c0c0cdc05b004ff1027a00fb1d200` (끝에 slew_e4_per_s · current_limit_ma 10000 · 4000)
- `bench_state_0303`(bench7) — seq 0x0303, 필드 순서대로 `0x0302, 0x00C0FFEE, 0x00C0FFEE, 3, 1, 1, 0, 0x0FFF, −12340, −12345, 0, −12341, 1, 0, 0, 0, 7, 5, 0, 0x23, 9, 0x20, 3, 1, 0xFFFE, 2`:
  `0a048203030203eeffc004eeffc0040301010bff0fcccfffffc7cfffff01010106cbcfffff010101010102070205010b2309200301feff0278bf00`

- `bench_set_0011`(bench8, bench16 배치·drv_cfg 0·current_limit_ma 0) — seq 0x0011, boot 0xDEADBEEF, echo 0x0000000100ABCDEF, run 0x00B8B8B8, mode 1, axis 0, source 2, count_sign −1, bypass 0, duty (1500, 10000, 1500, 1500), time (2000, 2147483, 2000, 2000), stop −4096:
  `0404061108efbeaddeefcdab0201010104b8b8b802010302ff0101010bdc051027dc05dc05d00701049bc42003d0070103d007010104f0ffff0101036bbf00`
- `bench_hold_0012`(bench15 배치; 뜻은 bench8) — seq 0x0012, boot 0xDEADBEEF, arm_gen 0x0203, echo 0x0000000100ABCDEF, valid 100, run 0x00B8B8B9, axis 1, source 2, target_kind 3 (`rel`), target 200, cpr 8192, kp 0.5, ki 0, kd 0, deadband 12, duty_max 1500, min_duty 1200, sign 1:
  `040407120aefbeadde0302efcdab02010101026404b9b8b805010203c801010102200101023f01010101010101020c06dc05b0040101010103df5900` (끝에 slew_e4_per_s · current_limit_ma 0 · 0)
- `bench_state_0404`(bench8) — seq 0x0404, 필드 순서대로 `0x0403, 0x00B8B8B8, 0x00B8B8B8, 0, 2, 1, 2, 3, 70000, 0, 74096, 70000, 8, 0, 1, 0, 4, 0, 0, 0x13, 11, 0x40, 0, 2, 0, 0`(H 손실 중 L·MT 결과, MT 표본 나이 3 ms):
  `0a048204040304b8b8b804b8b8b801050201020304701101010101010470210104701101020802010101020401010104130b40020201010324a900`

### 8.7 `BENCH_HOLD` (bench7)

hold 실행의 명령이다(계획 4.3 결정 2–8, 근거와 반례는 계획에). 첫 수락이 목표와 설정을 고정하고, 뒤따르는 것은 같은 설정일 때만 마감을 늘린다.

| 필드 | 형 | 뜻 |
|---|---|---|
| `boot_id`, `arm_gen`, `echo_mcu_time_us`, `valid_after_echo_ms` | u32, u16, u64, u16 | 명령 공통(3.4) |
| `run_id` | u32 | 그 무장의 실행 |
| `axis`, `source` | u8, u8 | 실행의 축(M·H)·원천(1 `kth`) |
| `target_kind`, `target_value` | u8, i32 | 0 `zero`(원시 0, 최단), 1 `abs`(원시 0–4095, 최단), 2 `here`, 3 `rel`(±카운트, \|N\| < 2³⁰). `zero`·`here` 는 0 |
| `cpr` | u16 | 4096 |
| `kp`, `ki`, `kd` | f32 ×3 | 듀티/rad, 듀티/(rad·s), 듀티/(rad/s). 유한, 0 < kp ≤ 100, 0 ≤ ki ≤ 1000, 0 ≤ kd ≤ 10 |
| `deadband_counts` | u16 | ≤ 512. \|e\| ≤ 데드밴드면 출력 0 |
| `duty_max_e4`, `min_duty_e4` | u16, u16 | 1 ≤ 상한 ≤ 그 실행 축의 상한, 최소 ≤ 상한 |
| `sign` | i8 | 실행의 `count_sign` 과 같아야 함 |

- **검사(처음 걸린 것)**: 벤치 이미지 아님 → `wrong_build`. 축 4 이상·`valid_after_echo_ms` 0 → `bad_value`. 명령 공통 검사(3.4: `boot_id`, 모드, `arm_gen`, 신선도, seq, 준비 0 이 먼저 → `zero_first`). echo 가 마지막 연결 변경 이전 → `stale_echo`. hold 실행이 아니거나 `run_id`·축·원천·부호가 다름, 값 → `bad_value`. 다른 축의 출력 구간이 열림 → `stopping`. 실행 축 범위(우회 없으면)·유효 → `sensor_invalid`. 첫 HOLD 는 ARM 뒤 그 축의 손실이 없고 그 주기에 새로 센 비영 프레임이 있어야 한다(`sensor_invalid`). 구동 중의 HOLD 는 첫 것과 설정이 하나라도 다르면 `bad_value`(구동은 그대로).
- **첫 수락**: 구동 시작. 그 주기의 원시각·누적값으로 목표를 한 번 해석해 고정하고(32 비트 모듈러), 실행 축이 시운전 축(`cm_axis`)이 된다 — 축별 결함·범위 검사와 시간 상한이 그 축에 걸린다.
- **제어**: 오차 = 목표 − 마지막으로 센 비영 프레임의 누적값. 마지막으로 센 프레임이 0x0000 이거나 카운트가 `valid` 가 아니면 출력 0. 데드밴드 안 0(적분은 쌓지 않고 보존). 밖에서는 PI − kd × 속도(신뢰 표본 두 개의 취득 시각 차로 계산, 10 ms 1 차 저역), 최소 듀티는 출력이 오차 방향일 때만 올리고, 마지막에 상한. 출력 = `sign` × 그 값.
- **진행 감시**: 시간은 구간(HAL 읽기 사이)마다 `applied_any` 이거나 오차(0x0000 이면 잠정 누적)가 데드밴드 밖이면 더한다. 기준 r 하나: 신뢰 표본이 데드밴드 안이면 타이머 0·r = \|e\|, 진행 자격이 없으면 r = min(r, \|e\|), 자격이 있으면 \|e\| ≤ r − 2 에서 타이머 0, \|e\| ≥ r + 4 에서 r 을 다시 잡는다. 진행 자격은 HAL 이 쓴 같은 방향 비교값 구간이 이어지고(목표 쪽으로 미는 방향), 이 표본의 묶음 시작이 그 구간 첫 쓰기 + 200 µs 이후이며, 바로 앞 신뢰 표본도 그 구간 안(첫 쓰기 이후)일 때다. 300 ms 에 10 `no_progress`(그 창에 신뢰 표본이 없으면 11). 구동 중 0x0000 만 4 ms 넘게 세면 11. 손실은 12. 역방향 128 정지는 hold 에 없다.
- **끝**: 듀티 실행과 같다(8.3). 끝난 뒤 `stopping`·`not_armed` 로 거부한 HOLD 는 `run_id`·축·원천이 결과 실행과 같을 때만 `blocked` 에 센다.

### 8.8 MT 원천 (bench8, 계획 4.5)

- 짝: `mt` 는 축 L·R 만, `kth` 는 M·H 만(`BENCH_SET`·`BENCH_HOLD`). MT 카운트는 그 바퀴의 `STATE.wheel_count_left/right` 와 같은 값(엔코더 부호 적용 뒤, 모듈러 32 비트)이고 상대 원천이다 — `BENCH_HOLD` 의 목표는 `here`·`rel` 만, `cpr` 은 호스트가 싣는 모터축 값(1–65535, KTH 는 4096 만).
- 표본: 보드 HAL 은 바퀴마다 LPTIM 안정 읽기의 성공과 읽기 직전 시각을 넘기고(벤치 이미지만), 코어는 실패 틱을 표본으로 쓰지 않는다(바퀴 누적기도 갱신하지 않아 기존 `gap`·`jump` 가 마지막 성공 표본 기준이 됨). 실패 틱의 MT hold 출력은 0 이다.
- 손실: 바퀴 `gap`·`jump` 는 그 바퀴를 MT 로 측정하는 실행(ARMED·STOPPING)에서만 고장이고, 그 밖에는 `fault_flags` 에 보고만 하며 다음 ARM 이 지운다. 그 바퀴가 손실 중(성공 표본으로 재기준 전)이면 그 바퀴의 MT `BENCH_ARM` 은 `sensor_invalid`. 손실이 고장이 된 실행의 결과는 `run_flags` bit1, 결과 고정이 이번 틱 바퀴 처리 전이면(SPI 응답 오류 등) bit3 과, 같은 틱 그 결과 바퀴의 손실을 bit1 로 늦게 붙인다.
- 거리: 첫 비영 명령은 그 틱에 받아들인 표본으로만 기준을 잡는다(없으면 `sensor_invalid`). 진행 감시는 HAL 이 보고한 적용 출력 구간에 귀속하고 구간마다 기준점을 새로 잡는다. 잠정 확인(`distance_provisional`)은 없다.
- 증거: MT 의 증거 시각은 자격 있는 진행(거리: 기대 방향 R=2, hold: 오차 R=2 개선 또는 움직임으로 데드밴드 진입)의 표본 시각이다. 같은 틱 표본의 나이는 0.
- 극성: 그 바퀴의 MT 실행에서는 시운전 빌드의 극성 판단도 `count_sign × 듀티` 를 기대 방향으로 쓴다. 읽기 실패 틱은 고착·극성 판단을 멈추고(출력 문턱 아래면 에피소드는 끝남), 걸음을 버린 재기준은 감시도 새로 시작한다.

### 8.9 KTH 무효 우회 (bench9, 계획 4.6)

- `BENCH_SET.bypass` bit2 `kth_invalid` 는 축 M·H 이고 `source` 0 일 때만 받는다. 축 L·R 이거나 `source` ≠ 0(KTH 원천의 hold·거리·측정)이면 `bad_value`. KTH 로 재는 실행은 이 비트와 함께 시작하지 않는다(기능 요건).
- 효과(벤치 이미지, 이 무장 동안, 실행 축만): 받은 `COMMISSION` 의 축이 실행 축이고 그 절대축이 무효면 받는다(무효일 때 남은 범위 밖 표시는 보지 않음). 유효한데 범위 밖이면 범위 비트(bit0·bit1)로만 받는다. 출력 축이 실행 축일 때 그 축의 `*_sensor_invalid` 는 `FAULT` 를 만들지 않고 `STATE.fault_flags` 에 보고만 된다.
- 바뀌지 않는 것: 전류센서(변환 표본) 무효, 과전류, 드라이버 결함, 범위 밖(범위 비트 없이), 다른 축의 센서 무효(지금처럼 보고만), 명령 만료, 연속 출력 상한, STOP·DISARM·ESTOP·링크 경계.
- `run_flags` bit7 `res_kth_invalid_seen`: 이 비트가 적용된 실행에서 첫 비영 수락부터 결과가 고정되는 틱까지 실행 축의 절대축이 한 틱이라도 무효였으면 결과에 세운다. 0 은 '그 구간에 무효를 보지 못함'이지 유효의 증명이 아니다. 다음 `BENCH_ARM` 에서 지운다.
- 고정 벡터 — `bench_set_0013`(bench9, bench16 배치에서 `drv_cfg` 0x03·`current_limit_ma` 1500): M, `source` 0, `bypass` 0x05; `bench_state_0505`(bench9): 결과 `result_bypass` 0x04·`run_flags` 0x80 이 서로 독립으로 실림. 바이트는 `firmware/core/test/test_bench_link.c`·`tests/unit/mcu_link/test_bench_messages.py` 에 있고, 비벤치 디코더는 `bench_set_0013` 을 모르는 `type` 으로 버린다(`test_link_nobench`).

### 8.10 진행 감시 우회 (bench10, 2026-11-30 사용자 결정)

- `BENCH_SET.bypass` bit3 `progress_watch` 는 모든 축·원천에서 받는다(원천 없음이면 뜻이 없을 뿐 거부하지 않는다).
- 켜진 실행은 정지 사유 10 `no_progress` 로 끝나지 않는다. 위치 유지의 진행 감시, KTH·MT 거리 실행의 진행 감시와 역방향 정지(`DRIVE_BENCH_REVERSE_COUNTS`)가 모두 빠진다.
- 그대로인 것: `kth_lost`, `kth_zero_suspect`(신뢰 표본 없이 감시 시간이 지난 경우 포함), 거리 도달·잠정, 시간 상한, 멈추는 쪽 전부(과전류·전류센서·드라이버 결함·STOP/DISARM·명령 만료·IWDG·사이클 초과).
- `BENCH_SET.bypass` bit4 `kth_zero`: KTH 0x0000 프레임을 다른 값과 똑같이 값 0 으로 읽는다. 잠정 카운트·`kth_zero_suspect`·첫 표본과 복구의 0x0000 예외가 모두 없다. ARM 전에는 그 SET 의 비트를 따른다(무장의 첫 표본). 진짜 손실 — `BENCH_KTH_GAP_US` 동안 셀 수 있는 프레임 없음, 속도 상한을 넘는 걸음 — 은 그대로 카운트를 잃는다.
- 호스트 기본(벤치 콘솔·`bringup.py` 벤치 경로): 우회 목록을 따로 주지 않은 실행은 그 축의 소프트 감시를 모두 끈다(M·H: 범위·`progress_watch`·`kth_zero`, 원천 없음이면 `kth_invalid` 도 / L·R: `progress_watch` 와 호스트의 엔코더 조기 정지). 다시 켜는 것만 고른다(`--checks-on`, 화면 '고급'). 실행 축의 `duty_max`·`time_ms` 는 그 실행의 듀티(위치 유지면 상한)와 시간으로 채운다.
- `mcu_bypass`·`result_bypass` 에 bit3·bit4 가 그대로 실린다. 새 고정 벡터는 없다: 바이트 배치가 바뀌지 않았고, 비트값은 `bypass` u32 의 기존 인코딩을 따른다.


### 8.11 드라이버 고장 보고만 · TSD 재시도 (bench11, 2026-11-30 사용자 결정)

- 벤치 이미지는 DRV8244 초기화 때 CONFIG3·CONFIG4 다음에 CONFIG1 = `0x14`(SSC_DIS 리셋값 1 + TSD_RETRY)를 쓰고 되읽어 확인한다(TI SLVSG24C 8.6.1.7). 과열 때 칩이 출력을 스스로 끄고, 30 °C 식으면 다시 켠다. 비벤치 이미지는 CONFIG1 을 건드리지 않는다.
- `BENCH_SET.bypass` bit5 `driver_fault`: 이 실행의 ARM 부터 다음 ARM 까지 드라이버 nFAULT 를 `fault_flags` 의 `DRIVER_FAULT_*` 로 보고만 하고 FAULT 로 래치하지 않는다. 실행은 계속된다. 드라이버 SPI 고장(유효한 응답 없음)은 그대로 래치한다.
- 호스트 기본은 모든 축에서 이 비트를 켠다(8.10 의 호스트 기본과 같은 방식, 다시 켜기는 `--checks-on driver_fault`).

### 8.12 위치 유지 출력 변화 속도 (bench12, 2026-11-30 사용자 결정)

- `BENCH_HOLD.slew_e4_per_s`(u16, 끝에 붙음): 위치 유지 제어의 출력(듀티)이 1 초에 바뀔 수 있는 최대량이다(듀티 e4/s). 매 틱 바뀌는 양은 이 값 × 틱 간격(s)까지로 자른다. 0 이면 제한 없이 제어 법칙 출력을 그대로 쓴다. 같은 실행의 이후 `BENCH_HOLD` 는 이 값까지 같아야 한다(다르면 `bad_value`).
- 쓸 수 없는 표본(카운트 없음·손실·0x0000 잠정)이나 유한하지 않은 제어 상태에서는 그대로 즉시 0 이다. 데드밴드 안에서 제어 법칙이 요청하는 0 은 이 제한을 따라 내려간다(실제 듀티는 slew 로 0 에 닿는다). 0 으로 반올림되는 작은 양수는 호스트가 거부한다(0 만 '제한 없음').
- 호스트 기본은 10000(1.0 듀티/s)이다. 근거는 실보드 기록 2026-11-30 오후다: 위치 유지 출력이 한 틱에 0 → 0.136 으로 뛴 순간 Jetson 이 재부팅됐고, 초당 0.5 사다리꼴로는 듀티 0.5 에서도 버텼다.

### 8.13 드라이버 고장 처리와 슬루율 (bench14, 2026-11-30 사용자 요청)

`BENCH_SET.drv_cfg`(u8, 끝에 붙음)는 이 실행의 DRV8244 동작을 고른다. 모르는 비트는 `bad_value` 다.

| 비트 | 뜻 |
|---|---|
| 0 | 1 이면 TSD 래치(CONFIG1.TSD_RETRY 0): 과열하면 칩이 고장 해제까지 꺼진 채 남는다. 0 이면 bench11 의 자동 재시도. |
| 1 | 1 이면 OCP 자동 재시도(CONFIG1.OCP_RETRY 1). 0 이면 칩 리셋값인 래치. |
| 3–2 | 출력 슬루율(CONFIG3.S_SR): 0 은 17 V/µs(bench13 기본), 1 은 1.2 V/µs(리셋값), 2 는 6.7 V/µs, 3 은 11.4 V/µs. 호스트 기본은 2. |

- 래치 종료는 드라이버 고장 우회 비트가 있는 실행의 보고 경로에서만 일어난다. 우회 비트가 없으면 nFAULT 는 전처럼 FAULT(정지 사유 `fault`)다.
- 벤치 호스트(bench14, 호스트만): 명령 유효 시간 140 ms(보드의 `command_timeout_ms` 150 아래), STATE 120 ms 미수신이면 stale. 운영·HIL·비벤치 시운전 호스트는 60 ms·50 ms 그대로다.
- 받아들인 SET 의 CONFIG1·CONFIG3 이 드라이버의 지금 값과 다르거나, 어느 드라이버가 nFAULT 중이거나, 초기화가 진행 중이면 MCU 는 드라이버를 다시 초기화한다. 이 초기화는 잠금 해제 → CONFIG3·CONFIG4 쓰기와 되읽기 → CONFIG1 쓰기와 되읽기 → CLR_FLT → 잠금 순서이고, 모드는 DISARMED 그대로다. 그동안 `STATE.flags` 의 DRIVERS_READY 가 꺼지고, `BENCH_ARM` 은 `driver_not_ready` 로 거부된다. 호스트는 SET 을 받아들였다는 STATE 와 DRIVERS_READY 를 함께 본 뒤에 ARM 한다. 아직 뜨거운 칩은 CLR_FLT 뒤에도 nFAULT 를 내므로, 식을 때까지 초기화가 재시도되고 ARM 도 계속 거부된다.
- 구동 중 실행 축 드라이버가 nFAULT 이고 상태 바이트(20 ms 마다 읽음)가 TSD(그 실행이 TSD 래치일 때) 또는 OCP(그 실행이 OCP 래치일 때)를 말하면, MCU 는 실행을 `tsd_latched`·`ocp_latched` 로 끝내고 STOPPING 으로 간다. 래치된 칩은 고장 해제나 다음 SET 의 재초기화로 풀린다. 다른 축의 nFAULT 와 자동 재시도 중의 과열은 bench11 대로 보고만 한다(드라이버 고장 우회 비트가 있을 때).
- 열 요약(호스트 계산, 기록·결과의 `heat`): 첫 구동 표본부터 실행 축 상태 바이트가 0xC0 이 아니게 된 첫 표본까지의 시간(ARMED 와 STOPPING 표본 — 래치는 그 상태를 받은 틱에 실행을 끝낸다), 그때까지 구동 표본의 실행 축 평균·최대 전류, 첫 구동 이후 표본 중 TSD 비트가 선 비율, 구동 시간. 시각의 해상도는 STATE 주기(10 ms)이고, 상태 바이트는 20 ms 마다 갱신된다.

### 8.14 바퀴 MT 점프 우회 (bench15, 2026-12-02)

- 펌웨어의 바퀴 그럴듯함 검사는 한 틱의 MT 걸음이 `enc_jump_rad_s`(그때 `max_wheel_rad_s` × 1.5 = 12 rad/s, 바퀴 기준) × max(dt, 주기/2) × 바퀴 한 바퀴 카운트(4096 × 80) / 2π + 1 을 넘으면 그 걸음을 버리고 `ENCODER_JUMP` 를 낸다. 모터축으로는 약 153 rev/s 다. 2026-12-02 L 축 duty 0.74 부근(duty 에 비례하면 약 148 rev/s)부터 `wheel_count` 가 멈춘 것이 관측됐고, 이 문턱에 걸린 것으로 해석했다(틱별 기록으로는 확인하지 않음).
- 그 뒤 한도는 실측으로 바꿨다(2026-12-02 벤치, [기록](../validation/2026-12-02-encoder-jump-limit-bench.md)): `vehicle.yaml` 의 `encoder_jump_limit` 21.3 rad/s(L·R 의 큰 쪽, R 은 L 값 적용; L duty 1.0 무부하 12 V 최고 199.9 rev/s 의 13 V 환산 × 1.25, 모터축 약 271 rev/s)가 점프 한도이자 물리 최대이고, 읽기 간격 한도는 거기서 14 ms 로 나온다(20 ms 이던 것). 이 비트는 그대로 남는다.
- `BENCH_SET.bypass` bit6 `wheel_jump`: 이 실행이 살아 있는 동안 실행 바퀴(L 이면 0, R 이면 1)의 걸음을 점프로 판정하지 않는다. 다른 바퀴는 그대로 판정한다. 16 비트 차이로 펴는 한 틱 걸음은 32767 카운트까지 맞다(1 ms 에 8 바퀴). 이 비트가 있는 동안 실행 바퀴의 읽기 간격 한도는 기본(`enc_gap_max_us`, 지금 14 ms) 대신 8 ms(`DRIVE_BENCH_WHEEL_FOLD_US`)다 — 정격 500 rev/s 에서 16 비트가 접히는 16 ms 의 절반. 늦은 성공과 이어지는 읽기 실패 모두 그 한도를 넘으면 간격(gap)이다. M·H 실행에 이 비트를 주면 `bad_value` 다. 운영 이미지와 다른 빌드는 바뀌지 않는다.
- MT6701 데이터시트(MagnTek Rev 0.1, 2020-03)의 최대 회전 속도는 30,000 rpm(500 rev/s)이고 ABZ 는 1024 PPR(4096 스텝)까지다. 보드는 LPTIM 4 배 모드, 디지털 필터 8 커널 클럭(80 ns)으로 읽고, 두 번 연속 같은 값이 나와야 받는다(`lptim_stable_read`, 4 번 시도). 200 rev/s 에서 한 스텝은 약 1.2 µs 다.
- 속도 유지(호스트, 2026-12-02)는 이 비트를 켠 MT 측정 실행이다(원천 MT, 8.16). 듀티는 호스트의 PI 가 정하고, 속도는 `STATE.wheel_count_*` 의 기울기로 잰다. 실행 바퀴의 카운트 유실은 보드가 결함으로 끊고, 호스트는 공유 비트 `ENCODER_GAP` 을 읽지 않는다(다른 바퀴의 유실로 끝나지 않음). 극성 감시는 끌 수 없고, 목표 반대로 1 rev/s 넘게 0.3 s 돌면 끝낸다.

### 8.15 위치 유지 전류 제한 (bench15, 2026-12-02 사용자 요청)

- `BENCH_HOLD.current_limit_ma`(u16, mA, 0 이면 없음, 20000 넘으면 `bad_value`): 벤치 이미지는 실행 축의 IPROPI 전류(1 kHz)를 5 ms 로 거른 값이 한도를 처음 넘으면 위치 유지 출력의 크기를 한 번 (한도 / 전류) 비율로 줄이고(기준은 직전에 실제로 나간 출력: 기울기 0 인 바퀴 유지는 바퀴 기울기를 거친 값, bench15b), 그 뒤에는 (전류 − 한도) 에 비례해 상한을 움직여(5 duty/(A·s)) 전류를 한도에 맞춘다. 전류가 한도의 75 % 아래로 내려가면 0.5 duty/s 로 되돌린다. 한도에 걸린 동안 적분은 늘지 않는다(2026-12-02 hold_L_220833: 붙잡은 축에서 적분이 듀티를 올려 5 A 래치). 출력 기울기 제한(`slew_e4_per_s`) 뒤에 적용한다. 손으로 붙잡은 축이 5 A 과전류 래치(채널별 `overcurrent_a`)까지 가지 않게 하는 것이고, 과전류 래치 자체는 그대로다.
- 호스트 기본은 4 A(`--hold-current-limit`, 콘솔 `hold.ilim`)이고 0 이면 끈다. 0 mA 로 반올림되는 양수는 거부한다. 결과의 `current_limited_s` 는 실행 STATE 에서 실행 축 전류가 한도의 90 % 이상이던 시간의 합이고, `held_s` 는 실행 축이 멈춘 채(바퀴: STATE 사이 2 카운트 이하) 전류 3 A 이상이던 시간의 합이다(호스트 계산).

### 8.16 위치 유지의 기울기와 적분 (bench15, 2026-12-02)

- 바퀴(L·R) 위치 유지가 시작된 뒤 `slew_e4_per_s` 가 0 이 아니면 그 기울기가 바퀴의 출력 기울기를 대신한다. 보드의 바퀴 기울기(`wheel_duty_slew_per_s` 2.0/s)가 그 위에 한 번 더 걸리지 않는다. 0 이면 올라갈 때만 바퀴 기울기를 쓰고, 같은 방향으로 줄이는 것(전류 제한·카운트 유실·허용 오차)은 바로 지나간다(bench15b).
- 허용 오차 안에서는 적분을 0 으로 되돌린다(이전에는 보존). 허용 오차 밖으로 나갈 때 쌓인 적분이 반대쪽으로 밀지 않게 하는 것이다.
- 정지마찰 모델(정지 0.04–0.065, 운동 0–0.02)에서 허용 오차 250 에 들어오고 400 밖에서만 다시 구동하는 히스테리시스는 순환이 더 많았다(풀린 모터가 띠를 지나 미끄러짐). 그래서 넣지 않았다. 호스트의 모터축 기본값(L·R·H)은 세기 0.006 · 적분 0.05 · 허용 오차 250 · 최소 0.05 · 기울기 6.0/s 이다.
- 속도 유지(호스트, 8.14 와 같은 세대)는 MT 측정 실행으로 나간다. 보드가 ARM 때 바퀴 카운트를 확인하고, 잃으면 결함으로 알린다. 정착 판정은 목표 방향으로 도는 STATE 만 센다(최소 허용폭 0.5 rev/s 가 0 너머까지 닿으므로).

### 8.17 듀티·속도 실행 전류 제한 (bench16, 2026-12-02 총괄 요청)

- 2026-12-02 speed_L_20261202_231708: 사용자가 손으로 부하를 걸자 속도 PI 가 듀티를 0.13 → 0.23 으로 올렸고, 전류 3.8 → 5.66 A 에서 `OVERCURRENT_L` 로 끝났다. 위치 유지의 전류 제한(8.15)을 듀티 실행에도 둔다.
- `BENCH_SET.current_limit_ma` 가 0 이 아니면, 벤치 이미지는 듀티 실행(`mode` 1)의 실행 축에 8.15 와 같은 규칙을 적용한다. 5 ms 로 거른 전류가 한도를 처음 넘으면 직전에 실제로 나간 출력의 크기를 (한도 / 전류) 비율로 줄인다. 그 뒤에는 (전류 − 한도) 에 비례해 상한을 움직이고(5 duty/(A·s)), 한도의 75 % 아래로 내려가면 0.5 duty/s 로 되돌린다. 상한의 처음 값은 그 축의 `duty_max_e4` 다. 첫 감쇠의 기준은 HAL 이 보고한 실제 출력이다(방향 전환의 제동 중이면 0). 한도에 걸린 동안에도 상한이 올라가는 속도는 0.5 duty/s 를 넘지 않는다(전류가 한도의 75–100 % 이면 (한도 − 전류) × 5 가 그보다 컸다). 이 제한이 출력을 줄일 때는 바퀴 기울기(2.0/s)를 기다리지 않는다(8.16 의 기울기 0 유지의 감쇠와 같은 규칙). 올라갈 때는 바퀴 기울기를 그대로 쓴다. 5 A 과전류 래치는 그대로다.
- 호스트 기본: 콘솔 속도 실행은 4 A(`run_ilim`), 그 밖의 듀티 실행은 0(끔; 듀티 1.0 측정 같은 무부하 시험)이다. 실행마다 칸에서 바꾸고, CLI 는 `--run-current-limit`(기본 0)이다. 0 mA 로 반올림되는 양수와 20 A 초과는 거부한다. 위치 유지에는 쓰지 않는다(`hold.ilim`).
- `BENCH_STATE.drive` bit 6(0x40, bench16): 이 실행의 전류 제한(위치 유지의 것 또는 듀티 실행의 것)이 직전 틱에 실행 축 출력을 요청보다 낮게 붙잡았다. ARMED·DRIVING 인 실행에서만 선다.
- 속도 실행의 호스트 PI 는 이 비트가 선 BENCH_STATE(이 실행의 것) 동안 적분을 늘리지 않고, 출력을 그때 STATE 의 듀티(보드가 낸 값) 크기로 맞춘다. 이 상한은 PI 자신의 내림 기울기보다 앞선다(보드가 이미 줄였으므로).
- 결과의 `current_limited_s`(실행 축 전류가 한도의 90 % 이상이던 시간의 합)와 `current_limit_a` 는 위치 유지와 듀티 실행에 같은 규칙으로, 콘솔과 CLI(`bringup`) 결과 모두에 남는다. CLI 의 `bench_set_sent` 기록에는 `current_limit_ma` 가 실린다.

### 8.18 승강 호밍 (호스트, 2026-12-03 총괄 요청)

- wire 변경 없음. 콘솔의 `home` 실행은 H 의 KTH 측정 듀티 실행(`mode` 1, 원천 KTH, `stop_counts` 0)이고, 듀티는 호스트 루프(`src/forklift_core/plant/bench_home.py`)가 정한다. 거리 실행이 아니므로 보드는 실행 중 듀티 부호가 바뀌어도 받는다(8.3 의 '한 방향' 규칙은 `stop_counts` ≠ 0 에만). 부호가 바뀌는 틱은 HAL 의 반전 제동을 거친다.
- 순서: KTH 카운트 기울기 기준 속도 PI 로 내림(상한 `home.cap`, 보드 전류 제한 `home.ilim` → `BENCH_SET.current_limit_ma`) → 바닥 판정 → 0.5 duty/s 로 줄여 ±1(1e-4)까지 → 반대 부호 ±1 → 올림(새 PI, 내림 쪽 속도 창을 넘겨받지 않음) → 바닥에서 `backoff` 카운트 올라가면 줄여서 끝 0. 끝 0 전에는 0 을 보내지 않는다(0 은 실행을 끝낸다, 8.3). 부호 전환과 끝 0 은 보드가 그 쪽 ±1 을 받았다는 증거(`STATE.duty_e4[H]` 가 정확히 그 쪽 ±1, 그 짝의 `BENCH_STATE` 전류 제한 비트 꺼짐 — 0 이나 전류 제한 중 출력은 요청이 아니다)가 보일 때만 하고, 부호 전환은 그 순간 최신 짝의 카운트를 쓸 수 있을 때만 정한다. 정한 뒤에는 보드가 새 쪽 ±1 을 보이고 카운트를 쓸 수 있을 때까지 새 쪽 ±1 만 보낸다(키우지도 옛 쪽으로 되돌리지도 않는다; ±1 은 옛 쪽 ±1 만큼 출력이 없다). 그 뒤에 새 쪽 PI 가 시작한다. 끝나는 사이클에 창 이탈이 같이 읽히면 창 정지가 먼저다. 시간이 모자라면 그 자리에서 줄여 끝낸다. 카운트가 무효인 짝이 오면 그 즉시 출력은 그대로 둔다(줄이지도 키우지도 않음).
- 바닥: 이 실행의 DRIVING 짝 가운데 카운트가 VALID·연속(`run_flags` UNCLEAN 아님)인 것만 쓴다. 연속 표본 `still_s` 동안 H 전류 평균이 `bottom_a` 이상이거나 창 짝의 절반 이상에서 이 실행의 보드 전류 제한 비트(`BENCH_STATE.drive` bit 6)가 섰고, 다음 둘 중 하나면 바닥이다(총괄 2026-12-03, 사용자: 승강 바닥이 플라스틱이라 딱 멈추지 않고 저항이 점점 세지며, 바닥에서도 카운트가 조금씩 움직인다). ① `slowed` — 창의 움직임(±1 백래시를 거친 카운트의 경로 길이 ÷ 창 시간; 센서의 ±1 떨림은 움직임이 아니고, 거꾸로 가거나 오가면 그 길이를 다 센다)이 자유 하강 속도의 `slow_ratio` 미만. 자유 하강 속도는 같은 실행에서 잰 값이고 요청 속도를 빌리지 않는다. 내림 중 겹치지 않는 `still_s` 구간마다 표본 쌍 기울기의 중앙값(Theil–Sen; 카운트 한 점이 틀려도, 짝이 드물어도 거의 안 움직인다)으로 속도를 재고, 요청 속도로 자른다(요청을 넘는 출발 과속은 자유 하강이 아니다). 구간이 둘 이상 보였으면 가장 빠른 값을 쓴다 — 무엇이 늦추기 전에 승강이 낸 속도다(아직 가속 중에 닿으면 마지막 구간, 서서히 늦어지거나 전류가 늦게 올라도 그 전에 낸 속도). 요청 아래에서 과속했다가 낮게 안정되는 승강은 과속 구간이 기준이 되어, 손 오판 선이 안정 속도 기준으로는 조금 올라간다(모형: 1.56 rev/s 로 과속한 뒤 1.33 에서 안정되면 안정 속도의 20 % 로 잡아도 바닥, 25 % 면 아님). 모든 표본은 한두 표본 늦게 튄 값 거르기를 거쳐 판정 창·구간(내림 중)과 올림 완료 판정에 쓰인다: 마지막으로 받아들인 표본과 뒤 표본을 이은 선에서 64 카운트 넘게 벗어나면 튄 값으로 보고 둘 다에서 뺀다(벗어나면 가장 새 표본이 튄 것일 수도 있어 한 표본 더 보고 정하고, 붙든 두 표본이 다 벗어나면 튄 값이 아니라 건너뜀으로 보고 창과 구간을 다시 시작한다). 그래서 튄 카운트 하나는 비율을 통과시키지도, 판정 카운트(올림 목표의 기준)가 되지도, 올림을 끝내지도 않는다. 판정 카운트는 창의 마지막으로 받아들인 카운트다. 창이나 구간 안에서 걸러 낸 표본이 둘 이상이면 증거로 쓰지 않는다(반복되는 왕복을 거르기가 지우면 정지처럼 보인다). 유효 짝이 들어오는데 거르기가 150 ms 넘게 하나도 받지 않으면 카운트를 모르는 것으로 본다(stale; 그 시계는 받아들인 표본으로만 다시 시작한다). 올림 중에 카운트를 잃으면(거르기가 계속 거부, 무효 카운트, 짝이 0.1 s 넘게 안 옴, 감시가 본 50 ms 넘는 틈) 콘솔의 0.3 s 를 기다리지 않고 바로 끝 감속으로 내려 원점 없이 끝낸다(`count_lost`). 그 밖에는 콘솔이 듀티를 붙든 뒤 0.3 s 에 `home_feedback_lost` 로 끝낸다(서로 다른 시각의 표본이 5 개 미만인 구간, 꾸준한 하강이 아닌 구간(앞·뒤 절반의 기울기가 큰 쪽의 20 % 넘게 다름: 가속·감속 중), 표본 하나라도 그 기울기 선에서 구간 이동량의 10 %(최소 16 카운트) 넘게 벗어난 구간은 쓰지 않는다; 그보다 작은 틀린 카운트 하나는 기준을 10 % 안팎까지만 올린다). 이 값이 요청 속도의 1/4 이상이어야 잰 것으로 본다. ② `standing` — 잰 자유 하강이 없으면(처음부터 바닥, 느린 출발, 짧은 접근, 이 상한에서 너무 느린 승강): 첫 유효 카운트부터 보드 시각 2 × `still_s` 뒤, 창 안 카운트가 첫 표본에서 8 카운트 안에 머묾(옛 규칙). 자유 하강은 승강이 실제로 낸 속도라서, 짧은 접근에서는 요청보다 낮다. 그 속도의 `slow_ratio` 보다 빨리 계속 기어가는 바닥은 못 찾고, 시간이 끝날 때까지 상한으로 누른다(모형, 요청 2 rev/s: 0.5 회전 위에서 출발하면 자유 하강 약 1.2 rev/s 라 0.1 rev/s 로 기는 바닥은 찾고 0.3 rev/s 는 못 찾음; 1 회전 위 1.56 rev/s 면 0.3 은 찾고 0.35 는 못 찾음; 2 회전 위 1.86 rev/s 면 0.35 도 찾음. 듀티당 속도가 40 % 인 느린 모터는 2 회전 위에서 0.3 rev/s 를 못 찾고 2.5 회전 위에서 찾음). 그래서 바닥에서 2 회전 넘게(절차: 첫 원점 + 2.5 회전) 위에서, 매번 같은 시작 카운트로 시작한다. 창·구간의 시각 비교는 보드 µs 정수로 한다. 실행 끝 감속(호스트 PI 의 끝 기울기)에 들어간 뒤에는 판정하지 않는다(그 감속은 끝 기울기 탓이고 올릴 시간도 없다; 그래서 끝 직전에 닿은 바닥은 `bottom_not_found` 가 될 수 있다 — 판정할 수 있는 시간 안에 바닥을 확인하지 못했다는 뜻). 손으로 잡아 움직임을 그 비율 아래로 늦추고 전류가 오르면 바닥과 구별하지 못한다(모형, 요청 2 rev/s: 50·30·20 % 로 잡으면 아님, 15·5 % 면 바닥으로 읽음) — 호밍 중에는 승강을 잡지 않는다. 내려가는 도중 무엇에 걸려 보드 전류 제한이 승강을 그 비율 아래로 늦춰도 바닥으로 보고 원점을 낸다(결정: 총괄의 규칙이 전류 제한을 전류 오름과 같이 치고, 둘을 가를 증거가 없다; 결과의 바닥까지 하강 카운트·전류로 본다) (결과 화면의 '호밍 판정 한계' 줄도 같은 말을 한다; 하드웨어 날 절차와 같은 설정 3 회 원점 편차 시험은 `docs/plans/2026-12-03-lift-homing-bench-procedure.md`). 올림 목표는 판정 때 카운트에서 `backoff` 위이고 판정 뒤 돌아서는 동안 더 눌린 깊이와 무관하다. 원점은 그 올림·감속·정착 뒤 잰 정지 위치이므로, 판정 때까지 플라스틱을 누른 깊이만큼 같이 옮겨진다(모형: 무른 정도 50·200·800 카운트에서 판정 때 눌림 457·720·1,997 카운트; 아주 무른 1,200 이면 원점이 첫 접촉점보다 약 890 카운트 아래). 무효 표본·raw 0x0000 프레임(MISO 고정 LOW 와 구별 못 함, 8.5)·50 ms 넘는 틈은 판정 창을 다시 시작한다. 바닥 뒤의 0x0000 은 연속성 상실로 본다(보드가 다시 기준을 잡는 동안 올림 회전이 통째로 빠질 수 있다). 이 감시는 구동 짝만이 아니라 끝 0 뒤 제동·정지 관측까지 이 ARM 의 H KTH 짝 전부에 걸리고, 바닥 뒤 받은 짝 사이 보드 시각 틈이 50 ms 를 넘거나 정지 관측을 닫을 때 그 시작(관측에 들어갈 때 본 최신 짝) 이후 받은 짝의 보드 시각이 그동안 흐른 호스트 시간을 50 ms 안까지 따라오지 못해도(마지막 짝이 빠졌거나 링크에서 늦었다: 짝 전체든 BENCH_STATE 만이든, 또는 마감이 늦었다; 늘 같은 지연은 둘을 같이 밀어 통과)(링크에서 짝이 빠진 동안 0x0000 이나 내려앉음이 있었을 수 있다) 원점은 없다(count_lost, 다시 실행). 실제 승강이 raw 0 에 정확히 멈추면 바닥을 못 찾고 끝난다(원점 없음 쪽 실패). 최고 전류는 무효 짝까지 모든 짝에서 잰다.
- 원점: 실행 뒤 DISARMED 정지 위치(`rest_position` 의 `settled_at_100hz` 카운트)다. 바닥을 못 찾았거나, 올리기를 못 마쳤거나, 바닥 뒤 카운트가 한 번이라도 무효·0x0000 이었거나, 깨끗하게 끝나지 않았거나(호스트가 올림 완료로 직접 끝냄·보드 끝 사유 `end_zero`·결과 확인·중단·창 정지·늦은 실패 없음·run_cleanup 판정 통과·정지 관측 중 기록 없음이 모두여야 함: 호스트 시간 만료·STOP·정지 중 ESTOP 은 아님), 정지 위치가 바닥에서 `backoff` 의 절반 미만(2 × 거리 < `backoff`)으로 다시 내려앉았거나, 정지 위치가 확인되지 않으면 원점은 null 이다. 결과 `home` 에 `outcome`(homed·wrong_direction·bottom_not_found·backoff_incomplete·count_lost·ended_early·sank_back·origin_unconfirmed), 바닥 시각·카운트·판정 창 평균 전류, 바닥 직전 자유 하강 속도(`free_rps`; 구간 둘이 모이기 전은 null), 자유 하강을 잰 것으로 봤는지(`free_seen`), 판정 규칙(`bottom_rule`: slowed·standing), 판정 때 움직임 비율(`bottom_speed_ratio`, slowed 만), 판정 창 카운트 폭(`bottom_window_counts`, 최대 − 최소), 바닥까지 하강 카운트(standing 이면 자유 하강이 없었다: 이미 바닥이거나 듀티 부족), 최고 전류, 원점 카운트와 바닥에서의 거리, 설정이 남는다.
- 기본값(총괄 2026-12-02, 실측 뒤 조정): 상한 0.06, 전류 제한 1.5 A, 2 rev/s(KTH 축), 10 s, 올림 0.5 회전, 판정 0.3 s, 속도 비율 0.2, 바닥 전류 0.3 A(리프트 모터의 상한 듀티 정지 전류 미측정이라 낮게 시작), `down_sign` −1(H 의 내림 방향 미측정). 모두 칸에서 바꾸고, 필수 칸·확인 절차는 없다. 내림 방향이 틀리면 위 끝을 바닥으로 읽으므로 첫 실행은 방향부터 본다(화면 안내).
- 시작 방향 감시(총괄 2026-12-03, 확인 칸이 아닌 실행 중 감시): 첫 유효 카운트부터 0.3 s 안에 카운트가 선언한 내림 쪽(`down_sign` × `count_sign`)의 반대로 16 카운트 넘게 움직이면 바로 끝낸다(`home_wrong_direction`, outcome `wrong_direction`). 카운트만 보므로 카운트가 듀티에 반대로 답하는 경우(`count_sign` 오류)를 잡는다. `count_sign` 이 맞고 `down_sign` 만 틀리면 카운트는 선언한 쪽으로 움직이면서 승강은 올라가므로 이 감시로는 못 잡는다(승강 높이의 원점·부호가 아직 실측 전, s10_preconditions C11).
