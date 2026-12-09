# 승강 L2a — 다회전 카운트로 `STATE.lift_m`·승강 PI (계획)

작성 2026-12-08 · 2판(총괄 결정 (가) 2026-12-08 밤 + Codex r1·agy ③ 반영) · 총괄 배정 2026-12-08 밤("L2: 승강 다회전 누적을 `STATE.lift_m` 과 승강 PI 제어에 넣는 펌웨어 작업 … 기어비는 파라미터로 … 하드웨어 날 S2·C11 에서 실제 기어비가 나오면 바로 굽게 준비", 굽기는 총괄). 상위 계획: [`2026-12-03-lift-multiturn-homing.md`](2026-12-03-lift-multiturn-homing.md) 3 절(L2).

## 0. 결론

상위 계획의 L2 를 둘로 나눈다. L2b(펌웨어 호밍 `HOME_*`·`homed`·`not_homed`·v5)는 나중이다.

| PR | 내용 | 계약 |
|---|---|---|
| **L2a-1** | 측정 표시로 켜는 다회전 승강 위치·PI(2.1–2.6), 호스트 환산·C11 결속·텔레옵 끝값(2.8), HIL 모형(2.7) | 없음(v4) |
| **L2a-2** | DEGRADE 에서 승강 위치가 무효일 때 L1 열린 루프 내리기(3 절) | v4 에 `DRIVE` flags bit1 |

- **켜는 조건(총괄 결정):** `vehicle.yaml` `lift` 의 `turns_per_m`·`count_sign`·`duty_sign`·`travel_m` 이 **모두** `measured: true` 일 때만 다회전 경로가 컴파일된다. 그 밖의 이미지는 main 과 **바이트가 같다**(완료 조건, 5 절).
- 두 PR 은 같은 굽기에 들어간다. 오늘(12-09) 굽는 bc0f97f8 은 그대로다. 예비 측정·계산은 운영 줄 1.0(별도 PR, `tools/hwday/lift_ratio.py`).

## 1. 지금 (main 670e348a)

| 항목 | 지금 | 근거 |
|---|---|---|
| 승강 위치 | `abs_axis` 한 바퀴 각도 ÷ `sensor_per_joint` 10, 범위 −0.01–0.25 m, 영점 π | `abs_axis.c` 54–83, `board_config.c` 57–64 |
| 다회전 카운트 | `lift_turns`(L1a): `reported`·`origin`(첫 신뢰)·`epoch`, `STATE` 로만 보고 | `kth_turns.c` 193–246, `drive.c` 823–840·2754–2768 |
| 환산 헤더 | `FW_LIFT_COUNTS_PER_M` = 4096 × `turns_per_m`(잠정 4), `FW_LIFT_COUNT_SIGN`·`FW_LIFT_DUTY_SIGN` +1, `FW_LIFT_MIN_M`·`MAX_M` −0.01·0.25 — 정의만 있고 펌웨어가 쓰지 않음 | `tools/real_vehicle_header.py` 55–58 |
| 승강 출력 부호 | `duty_sign[H]` = 1 고정 | `board_config.c` 68 |
| HIL 모형 | 승강 프레임을 `c.lift.sensor_per_joint` 10 으로 만들고 영점 0(원시 0 = 0x0000 → L1a 카운트 비신뢰), 카운터 기본 = 보드 헤더(512/ms, 틈 3 ms → 호스트 멈춤마다 상실). STM32 `hil` 이미지는 `board_hal_hil.c` 77 에서 `plant_init` 을 직접 부름 | `mcu_model.c` 408–431, `plant.c` 22–66 |

## 2. L2a-1

### 2.1 켜는 방식 — 컴파일 시점

- 생성기(`real_vehicle_header.py`, 판정은 `plant/real_lift.py` 의 같은 함수 계열)에 `FW_LIFT_MULTITURN` = 네 항목 모두 `measured` 를 더한다. CMake 는 configure 때 이 값을 읽어(기존 `--print-lift-record` 처럼 `--print-lift-multiturn`) 벤치가 아닌 보드 빌드 8 종(normal·normal_open·commission_locked·fw_open·fw_single·hil·uart7·stall)에 `FW_CORE_LIFT_MULTITURN` 을 정의한다. **호스트 `mcu_model` 은 늘 다회전 코어(`fw_core_mt`)를 링크**하고 `lift_axis` 가 모두 0 이면 실행 중에도 꺼진다(측정 설정일 때만 켬), **벤치 이미지는 절대 정의하지 않는다**(Codex P1-3: 벤치의 H 부호·좌표 보존). (구현 때 바꿈: `hil` 이미지도 게이트를 따른다 — 측정 전 오늘 밤 이미지가 모두 bc0f97f8 과 같게.)
- 새 코드(설정 필드 포함)는 모두 `#if defined(FW_CORE_LIFT_MULTITURN)` 안에 둔다 → 꺼진 이미지는 main 과 같은 바이트.
- `fw_single` 의 H 는 KTH 없이 듀티로만 도는 시운전 경로라 이 변경의 영향을 받지 않는다(승강 위치를 읽지 않음).

### 2.2 원점·유효성

- `lift_m = kth_turns_diff(reported, origin) × count_sign ÷ counts_per_m`(위가 +, 상위 계획 2.5).
- **원점 = 전원 투입 리셋(`DRIVE_RESET_POWER`) 부팅의 첫 신뢰 카운트**(L1a `origin`). 핀·IWDG·소프트웨어·기타 리셋으로 부팅하면 승강은 그 부팅 동안 **무효**(Codex P1-1: 높은 곳 재부팅이 0 m 로 보임). 다회전 이미지에서는 **브라운아웃 단독(RCC_RSR 의 BORRSTF 만, PORRSTF 없음)도 전원 투입이 아니다** — `reset_cause.c` 가 `DRIVE_RESET_OTHER` 로 보고한다(Codex 구현 r1 P1-1; 꺼진 이미지는 그대로). 운영 규칙: 포크를 바닥까지 내린 뒤 MCU 전원을 넣는다. USB 가 꽂혀 있으면 주 전원을 꺼도 MCU 가 꺼지지 않을 수 있다(agy ③ 4, 역전원 미검증) — '전원을 껐다 켠다'는 USB 를 뽑는 것까지다. ARM·정지는 지금처럼 그 자리(측정 위치)를 잡는다. `travel_m` 끝이나 그 밖 5 mm 여유 구간에서는 승강 PI 출력이 바깥쪽이면 0 으로 막고 적분을 지운다 — 바깥으로 더 밀지 않고, 안쪽으로의 이동은 `travel_m` 안으로 잘린 DRIVE 목표로만 시작한다. 포크가 `travel_m` 안으로 돌아오면 밖에 남은 유지 목표·기준을 끝값으로 자른다(구현 r1 P2-5 의 목표 자르기는 ARM 만으로 H 듀티를 만들어 r2 P2-2 에서, 끝으로 돌아온 포크를 옛 목표로 다시 미는 것은 r3 P2-2 에서 고침).
- **유효** = 원점 있음(위 조건) ∧ 카운트 유효(`have && !lost`) ∧ 부팅 뒤 상실 0(`lturns.k.losses == 0`, u32; 상실은 첫 신뢰 표본 뒤에만 생긴다, `kth_turns.c` 96·121–131). 상실 뒤 되살아난 카운트는 위상만 맞춘 값이라(`kth_turns.c` 238) 원점과 관계가 없다 → 그 부팅 동안 무효(총괄 승인).
- 잠정(0x0000) 프레임: 유효 유지, 위치는 `reported` 가 붙든 마지막 값(L1a 그대로), PI 는 그 값으로 계속 돈다.
- **0x0000 은 L1a 의 틈 규칙 그대로(구현 검토에서 되돌림):** 처음 계획은 다회전 빌드에서 0x0000 만 오는 구간의 상실 기준을 100 ms 로 넓히고 재고정 간격도 같이 넓혔다(총괄 승인). Codex 구현 검토 r1 P1-2 가 이를 깼다. ① 0x0000 뒤 프레임이 틈(3 ms)보다 오래 안 와도 복귀 프레임이 넓힌 간격으로 통과했고, ② 넓힌 간격의 한계(`zero_hold × 2 × lift_rate_max × counts_per_m ≤ 1536`)는 PI 기준 속도에 기댄 것이라, COMMISSION·역구동·PI 포화처럼 기준을 거치지 않는 움직임에서는 반 바퀴를 넘어 랩을 틀릴 수 있다. 검증된 물리 속도 한계는 카운터의 걸음 한계(512/ms)뿐이고, 그 한계로는 3 ms 를 넘는 공백 뒤 재고정을 믿을 수 없다. 그래서 유예를 없애고 bc0f97f8 의 L1a 규칙(0x0000 만 `gap_us` 넘게 → `KTH_TURNS_CAUSE_ZERO` 상실)을 그대로 쓴다. 대가: 원시 0 근처의 느린 통과는 상실이다. 기준 0.02 m/s 에서 한 값에 머무는 시간은 약 12.2 ÷ `turns_per_m` ms 이고, 1 ms 표본이 0 을 두 번 잡으면 취득 폭(보드 약 50 µs)까지 더해 복귀 간격이 3 ms 를 넘는다 — 8 turns/m 에서도 `4095 → 0 → 0 → 1` 이 무장 중 FAULT 다(Codex 구현 r2 P2-3; 처음 적은 '약 5 turns/m 아래만'은 틀림). PI 가 목표에 다가가며 느려지는 구간, 원시 0 에 멈춰 선 경우(4096 분의 1)도 같다. 상실은 조용하지 않다(`COUNT_VALID`·`lift_m` NaN, 무장 중이면 FAULT) — 3 절의 DEGRADE 내리기와 전원 재투입으로 돌아온다. **켜는 조건(측정 PR 전):** 측정한 `turns_per_m` 의 보드에서 원시 0 을 양방향으로 느리게(조그 끝 감속 포함) 몇 번 지나 상실 빈도를 본다(4 절). 잦으면 이 절을 다시 연다 — 유예를 다시 넣는다면 검증된 물리 속도 상한으로 재고정 범위를 묶어야 한다.
- `out_of_range` = `lift_m` ∉ [`min_m` − 0.005, `max_m` + 0.005]. `DRIVE` 목표 자르기는 [`min_m`, `max_m`] 그대로 — 끝값을 따라가다 한두 카운트 넘는 것이 결함이 되지 않게(Codex P2-7). ARM·CLEAR 조건, 구동 중 결함, DEGRADE 차단, 기준 되돌림(#839), PI, `STATE.lift_m` NaN 은 지금 규칙에 이 값을 끼운다.
- `abs_axis` 승강 갱신은 진단(`STATE.kth_frames`·`crc_errors`·`alt_crc_errors`[1])에만 남는다.

### 2.3 설정

- `drive.h`(다회전 빌드만): `lift_axis_config { float counts_per_m; int8_t count_sign; float min_m, max_m; }` 를 `drive_config.lift_axis`. `drive_config_valid`: 모두 0 이면 꺼짐, 아니면 `counts_per_m` 유한·> 0, `count_sign` ±1, `min_m < max_m` 유한, `max(|min_m|,|max_m|) × counts_per_m < 2³⁰`. `duty_sign[H]` 의 측정값은 운용(DRIVE) 빌드에만 넣고, 시운전 빌드는 H 의 원래 듀티 부호를 지킨다(구현 r1 P2-4).
- 보드(다회전 빌드만): `lift_axis = {FW_LIFT_COUNTS_PER_M, FW_LIFT_COUNT_SIGN, FW_LIFT_MIN_M, FW_LIFT_MAX_M}`, `duty_sign[H] = FW_LIFT_DUTY_SIGN`, `lift_pi.out_max = min(0.2, FW_LIFT_MAX_DUTY / 10⁴)`.
- 카운터 한계(바꾸지 않음): 보드 `step_per_ms` 512·틈 3 ms 는 모터 125 rps 에서 왔다. 실제 승강 모터 속도와 취득 간격은 하드웨어 날에 `lift_peak_step`·`lift_epoch` 로 본다 — 목표 기울기(0.02 m/s)가 모터 속도를 막지 않으므로(하강 중력·포화) 환산값만으로 통과를 보장하지 못한다(Codex P2-2, agy ③ 7).

### 2.4 DEGRADE

- 승강 위치가 무효면 DEGRADE 무장에서 H 는 차단(지금 규칙, `drive.c` 1020·1632). 열린 루프 내리기는 3 절.

### 2.5 벤치

- 벤치 이미지는 매크로가 없어 지금 그대로다(좌표·H 부호·`fw_single`).

### 2.6 STATE

- 계약 v4 그대로. `lift_m` 의 뜻만 다회전 빌드에서 '전원 투입 때 높이 기준 미터'가 된다. `HOMED` 는 0 그대로다(r2 에서 다회전 원점에 켜 봤으나, 카메라 장착의 하단 기준이 호밍 백오프 좌표로 해석되고 원점이 생기기 전 보드는 단회전처럼 보여 r3 에서 되돌림). 보드의 승강 방식은 USB 제품 문자열의 빌드 표지 ` lift=mt` 가 말한다(`build_info.h.in` 의 `FW_LIFT_TAG`, `FW_LIFT_MT_GATE` 일 때만; 도구가 접미사로 읽는 `lim=lr1`·`sa1`·`bench16` 앞에 둔다). 꺼진 이미지는 빈 문자열이라 바이트가 같다. 상실·리셋 뒤에는 `COUNT_VALID` 가 1 이어도 `lift_m` 이 NaN 일 수 있다 — 계약 문서 v4 절에 적는다(Codex P3).

### 2.7 HIL 모형

- `plant_init` 이 다회전 빌드에서 승강 프레임을 `lift_axis.counts_per_m`·`count_sign` 으로 만들고, 높이 적분에 `duty_sign[H]` 를 곱한다(물리 '위' = 적용 듀티 × 부호). 그래서 어떤 부호 조합이든 모형과 보드가 맞는다(Codex P2-5, agy ③ 2). STM32 `hil` 이미지와 보드 시험도 같은 함수를 쓴다.
- 호스트 `mcu_model`: 자체 `turns_per_m` 4(16,384 카운트/m, `--lift-turns-per-m` 로 바꿈), 범위 −0.01–0.3 그대로, 기본 승강 원시 영점 2048, 기본 카운터 4 카운트/ms·틈 500 ms(4 × 500 = 2,000 < 2,048; 모형 최고 1.31 카운트/ms). 승강 밀기(SIGUSR1)는 틱당 0.2 mm 로 나눠 적용한다(4·6 mm 한 틱 점프는 걸음 한계로 상실, Codex P2-6·agy ③ 3). 모형 높이를 카운트로 바꾸는 호스트 시험은 모형 값을 쓴다(Codex P2-4).

### 2.8 호스트

- 4b·내부 FREE 게이트의 높이 환산 `(count − origin) / counts_per_m` 에 `count_sign` 과 32 비트 모듈러 차를 넣는다(`inside_free_shot.py` 141, `inside_free_gate.py`, `tools/hwday/inside_free_4b.py` 119; Codex P2-4).
- C11 결속(Codex P1-4): 불러온 설정의 승강이 다회전(`FW_LIFT_MULTITURN`)이면 C11 은 `binds.vehicle_calibration_id` 가 그 설정의 보정 ID 와 같아야 한다(`real_preconditions.py`). 아니면 `precondition:C11:lift:vehicle_calibration_id`(결속 없음은 `binds_missing`). 또 C1 이 연결된 보드의 `STATE.vehicle_calibration` 을 그 ID 의 앞 32 비트와 대조한다(`precondition:C1:board:vehicle_calibration`, 구현 r1 P1-3 — 다른 보정이나 단회전 이미지에 C11 승인이 붙지 않게). 보정 ID 는 같은 yaml 이면 단회전 코드도 같으므로, C1 은 승강 방식도 제품 문자열의 `lift=mt` 로 양방향 대조한다: 다회전 설정인데 표지가 없으면 `precondition:C1:board:lift_single_turn_board`, 단회전 설정인데 있으면 `precondition:C1:board:lift_multiturn_board`(구현 r2 P1·r3 P1). 원점 유효성은 C1 이 보지 않는다 — 원점 없는 다회전 보드는 승강이 무효라 무장(DEGRADE 아님)이 `SENSOR_INVALID` 로 거부한다. 꺼진 설정은 지금 그대로 — 내일 측정 전 C11·C1 은 형식이 바뀌지 않는다.
- 텔레옵 승강 끝값(`teleop_lift.py` 29–35)을 `vehicle.yaml` `lift.travel_m` 에서 읽는다(agy ③ 5, Codex P2-7). 시험은 그 파일과 대조한다.

### 2.9 시험 먼저 (L2a-1)

코어(`test_drive.c` 를 다회전 정의로 한 번 더 빌드한 `test_drive_lift_mt` 와, 꺼진 정의의 기존 `test_drive`):
1. `lift_m_follows_the_multiturn_count`: 원시 2048 전원 부팅 → 여러 바퀴(`> 4096` 카운트)를 걸음 한계 안에서 올림 → `lift_m` = Δ × sign ÷ counts_per_m(1e-6), `count_sign` −1 도.
2. `lift_pi_drives_across_a_wrap`: 원시 4000 부팅, 목표가 원시 0 을 지나는 높이 — H 듀티 부호 유지·도달.
3. `lift_zero_keeps_the_gap_rule`: 0x0000 2 ms → 유효·위치 그대로, 이어 비영 프레임 → 정상; 0x0000 5 ms → 상실 → `lift_m` NaN; 0x0000 하나 뒤 틈 넘는 공백 → 상실; 무장 중 결함. `lift_hold_here_stays_inside_the_travel`: 여유 구간에서 ARM·정지 → 목표가 `travel_m` 끝.
4. `lift_loss_invalidates_until_power_reset`: 틈 상실 뒤 프레임 복귀(`COUNT_VALID` 1)에도 무효, ARM `sensor_invalid`(래치 전)·결함 뒤 `latched`, DEGRADE ARM 은 H 차단으로 수락.
5. `lift_non_power_reset_has_no_origin`: `DRIVE_RESET_IWDG`·`PIN`·`SOFTWARE` 부팅 → 무효.
6. `lift_range_margin`: `max_m` + 0.004 → 범위 안, + 0.006 → 범위 밖; 목표는 [`min_m`, `max_m`] 로 잘림.
7. `lift_axis_config_validity`: 잘못된 값마다 `drive_init` 거부.
8. 꺼진 빌드: 기존 `test_drive` 전부 그대로 통과(바뀐 줄 없음).
보드: `test_board_config.c` — 다회전 정의로 빌드한 변형에서 `lift_axis` = 헤더 네 값, `duty_sign[H]`, `out_max`.
HIL: 기존 승강 시험(`test_real_run_hil*.py`)이 다회전 모형으로 통과, 밀기 시험(6/4 mm)이 판정을 유지, 승강 0.25 m(한 바퀴 넘김)에서 `lift_m` 연속, `count_sign` −1·`duty_sign` −1 모형 하나.
호스트: 4b 환산 `count_sign` −1·랩, C11 결속(다회전 설정에서 ID 불일치 거부·꺼진 설정 그대로), 텔레옵 끝값.

## 3. L2a-2 — DEGRADE L1 열린 루프 내리기 (총괄 결정 2026-12-08 밤)

사용자 원칙 '부품 하나 없다고 전체 멈춤 금지'. 승강 위치가 무효일 때(2.2) 운용자가 눈으로 보며 포크를 내리는 기능이다.

- **조건(보드):** 다회전 빌드, DEGRADE 무장, H 가 센서 무효로 차단된 상태(`LINK_ARM_LIFT_OFF` 로 끈 것은 제외). 그 밖에서 이 비트가 오면 `bad_value`.
- **메시지:** `DRIVE` flags bit1 `LINK_DRIVE_FLAG_LIFT_LOWER`(0x02). `lift_hold` 와 같이 켜거나 바퀴 목표가 0 이 아니면 `bad_value`(Codex L2a-2 r1 P1-1). 옛 이미지는 bit1 을 `bad_value` 로 거부하므로(`drive.c` 1760), 호스트는 (a) 불러온 설정이 다회전이고 (b) `STATE.vehicle_calibration` 이 그 설정의 보정 ID 앞 32 비트와 같고 (c) 보드의 USB 제품 문자열에 `lift=mt`(2.6)가 있을 때만 보낸다.
- **누르는 동안만:** 그 `DRIVE` 의 명령 마감(≤ 150 ms) 동안만 내린다. 비트 없는 `DRIVE`(놓음)·만료·STOP 이면 그 틱에 H 0.
- **출력:** 논리 아래 × `drive_config.lift_lower.duty`(0.06, `board_config.c` 에서 `lift_pi.out_max` 이하로 자름) × `duty_sign[H]`. 내리는 동안 H 드라이버는 켠다(`drvoff[H] = lift_cut && !lowering`), 여유 구간의 바깥쪽 출력 막기(2.2)는 위치가 무효라 해당 없다. 올리는 비트는 없다(R1 은 막힘 — 호스트는 R1 을 보내지 않고, 보드에는 올리는 길이 없다).
- **하한 아래로는 안 내림:** 카운트가 유효하고 위치가 `travel_m` 하한 이하이면(범위 밖으로 끊긴 경우) 그 누름은 멈춘다(r1 P1-3).
- **한 번 누를 때 상한:** 연속 3 s. 넘으면 비트 없는 `DRIVE` 를 받을 때까지 H 0.
- **하단 정지:** 내리는 중 H 전류가 `FW_LIFT_HOME_BOTTOM_MA_MIN`(300 mA, 잠정) 이상으로 100 ms 계속되거나, 카운트가 유효할 때 기동 300 ms 뒤 200 ms 동안 |Δ카운트| ≤ 8 이면 정지 — 놓을 때까지 H 0.
- **호스트(텔레옵):** `RealTeleopCore(lift_lower_calibration=…)`(브리지가 `teleop_lift_lower_calibration(vehicle)` 로 줌, 단회전 설정이면 None)와 `lift_lower_board`(브리지가 연결 때 제품 문자열로 정함). 무장한 TELEOP·정책 허가·라이브 입력·위 정지 없음(조그와 같은 공통 조건) 위에, 보드 보정 ID 일치·부품표의 승강이 `missing`(센서로 끊김; 운전자 끔·`lift_off_held` 는 제외)·전후 입력 놓음·바퀴 1 s 정지·조그와 같은 실측 정지 확인(`stand_unconfirmed`, r1 P1-1; MT 하나만 실측이면 그 바퀴 카운트 정지, r2 P1-1)·다시 누름 대기 아님이면 L1 을 누르는 사이클의 `LiftStep` 이 `mode="lower"`(바퀴 0) 가 되고, 포트가 `Drive(lift_lower=True)` 를 만든다(`lift_hold` 없음). 포트가 의도에서 다시 짜는 프레임(바퀴 0·높이 유지)은 내리기를 `keep` 으로 바꿔 내리지 않는다. 콘솔 `lift_dirs` 에 −1 을 더하고, 부품표 승강 줄에 'L1 로 내릴 수 있음 / L1 내리는 중 — 눈으로 보고 내림 · 위치 모름' 을 붙인다. R1 은 아무것도 보내지 않는다. **다시 누름(r1 P1-2):** 내리던 누름이 L1 을 누른 채 끝나면(보드 정지·R1 함께 누름·승강 끔→켬·그 밖의 막힘), 또는 내리기가 막힌 동안 L1 을 누르고 있었으면(r2 P1-2) 콘솔이 그 뒤 메시지에서 `lift_input_released` 를 보고할 때까지 내리지 않는다(이유 `release_first`, 조그의 `_after_need` 와 같은 규칙) — 보드는 비트 없는 `DRIVE` 하나를 놓음으로 보고 다시 내리기 때문이다. 내린 뒤 원점을 다시 잡으려면 MCU 전원을 껐다 켠다(USB 포함).
- **시험 먼저:** 코어 — 조건 밖 거부, 누르는 동안만·놓으면 그 틱 0, 3 s 상한과 놓은 뒤 재개, 전류 정지, 카운트 정지, `lift_hold` 와 같이 켬 거부, 바퀴는 영향 없음; 호스트 — (a)(b)(c) 아니면 비트 없음(이유 `unsupported`·`board_single_turn`·`board_calibration`·`not_cut`), R1·운전자 끔 무시, 주행 입력·바퀴 정지 대기, 듀티 0 으로 굴러가는 차(`stand_unconfirmed`), 누른 채 재시작 금지(`release_first`), 놓을 때 쓰지 못한 한 사이클의 내리기 프레임 폐기, 짠 프레임은 내리지 않음, 표시. 계약 벡터 `drive_lift_lower_000b`.

## 4. 남는 위험

- 원점 = 전원 투입 높이(L2b 전): 높은 곳에서 켜면 위로 0.25 m 가 더 열린다. 운영 규칙에 기댄다.
- 실차 상실 빈도(SPI·틈): 잦으면 매번 내리고 재부팅. 하드웨어 날 L1a 관측(`lift_epoch`)이 보여 준다.
- P 제어(kp 2, 적분 없음)의 정상 오차와 기구의 비선형(백래시·처짐)은 이 계획 밖이다(agy ③ 7·8). C11 의 줄자 대조가 보여 준다.
- 원시 정확히 0 에서 켜면 첫 신뢰 표본이 없어 승강 무효(4096 분의 1).
- 원시 0 근처 느린 통과·정지의 상실(2.2 끝): 켜기 전 보드에서 양방향 저속 통과로 빈도를 본다. 잦으면 측정 PR 을 멈추고 2.2 를 다시 연다.
- 공백 중 랩 오인: 3 ms 넘는 공백은 모두 상실이므로 재고정이 반 바퀴를 넘을 수 있는 경우는 걸음 한계(512/ms) 위의 속도뿐이다(L1a 와 같음). 유예를 없앤 대가는 2.2 끝(느린 통과·원시 0 정지).

## 5. 완료 조건 — 꺼진 이미지는 바이트가 같다

- 머지 요청에 비벤치 8 종 표: 지금 `vehicle.yaml`(측정 표시 없음)로 bc0f97f8 과 브랜치를 빌드해 8 종 모두 적재 바이트가 같음(이미지에 박히는 빌드 커밋 문자열만 같은 값으로 맞춰 비교, `firmware/tools/compare_images.sh`)·`size -A` 의 적재 섹션 같음. 그리고 네 항목을 `measured: true` 로 바꾼 임시 설정으로 빌드한 7 종(다회전 켜짐)의 크기 표, 벤치 기호 0.
- 같은 비교를 시험으로 남긴다: `firmware/tools/` 의 비교 스크립트(두 커밋 빌드 → objdump 차)를 PR 에 넣고 결과를 `docs/validation/` 기록에 남긴다.

## 6. 자체 검토

- ① 원자료 재계산(Claude, 2026-12-08): 125 rps × 4096 ÷ 1000 = 512 카운트/ms(`max_motor_rps`), 512 × 3 = 1,536 < 2,048. 모형 0.1 m/s/듀티 × 0.8 = 0.08 m/s × 16,384 = 1.31 카운트/ms < 4, 4 × 500 = 2,000 < 2,048. 잠정 0.02 m/s × 16,384 = 328 카운트/s → 원시 한 값 약 3.05 ms(agy ③ 1 과 일치). 상실은 `have` 뒤에만(`kth_turns.c` 96·121–131) → u32 `losses == 0` 로 판정(u16 `epoch` 는 랩). 4 turns/m·원시 2048 이면 첫 랩은 0.125 m(Codex P2-6 과 일치, 1판 시험 2 의 0.10 m 는 랩을 안 지남 → 고침). 기록 행에 `lift_count`·`duty_e4`(적용 듀티) 있음(`record_rows.py` 13, `drive.c` 2771).
- ② Codex 적대적 r1(1판): P1 4·P2 7·P3 1. 처리: P1-1 → 전원 투입 리셋만 원점(2.2). P1-2 → 측정 표시 컴파일 게이트·`out_max` 상한(2.1·2.3), `fw_single` 명시. P1-3 → 벤치는 매크로 없음(2.1·2.5). P1-4 → C11 보정 ID 결속(2.8). P2-1 → 0x0000 유예 100 ms(2.2). P2-2 → 하드웨어 날 관측으로 남김(2.3). P2-3 → 운영 줄 1.0 별도 PR(예비 측정·연속성·두 부호, 조사 앞). P2-4 → 4b 환산·모형 값 결속(2.7·2.8). P2-5 → `plant_init` 에서 부호·환산(2.7). P2-6 → 밀기 분할·시험 고침(2.7·2.9). P2-7 → 결함 여유 5 mm·텔레옵 끝값(2.2·2.8). P3 → 계약 문서(2.6).
- ③ agy 독립(Gemini 4 Neon High, 1판·적히지 않은 전제): 10 건. 1(0x0000 저속) → 2.2 유예. 2(STM32 hil 이미지) → 2.7. 3(밀기) → 2.7. 4(USB 역전원·주 전원 차단 상실) → 2.2 운영 규칙·4 절, 상실 뒤 3 절로 내림. 5(호스트 해석) → 2.8. 6(`arm_without_kth` 황금 시험) → 꺼진 빌드는 그대로, 다회전 빌드 변형에서는 상실 뒤 무효가 기대값(시험을 그 뜻으로 고침). 7·8(P 제어·기구 선형성) → 4 절 남는 위험. 9(보정 ID 무효 사슬) → 운영 줄 1.0 을 조사 앞으로. 10(죽은 `c.lift` 값) → 2.2 진단 전용 주석·텔레옵 끝값을 `vehicle.yaml` 에서.
- 구현 중 발견(2026-12-08): 유예 뒤 재고정의 간격 한계(2.2) — 다회전 시험이 먼저 실패해 드러남(아래 r1 에서 유예 자체를 없앰).
- Codex 구현 검토 r1(2026-12-08, gpt-6.2-sol·high): P1 3·P2 3. 꺼진 설정의 8 종 적재 바이트가 bc0f97f8 과 같음은 Codex 도 재현. 처리: P1-1 브라운아웃 단독 원점 → 다회전 이미지에서 BOR 단독은 `OTHER`(2.2, `test_weact_h743_reset_cause_mt`). P1-2 0x0000 복귀·랩 오인 → 유예를 없애고 L1a 틈 규칙(2.2; 총괄 승인 사항을 되돌림 — 보고). P1-3 보드의 보정 미대조 → C1 이 다회전 설정에서 `STATE.vehicle_calibration` 을 이 설정 ID 의 앞 32 비트와 대조(`precondition:C1:board:vehicle_calibration`, 2.8). P2-4 `fw_single` H 부호 → 측정 부호는 운용 빌드에만(2.3). P2-5 여유 구간 목표 → ARM·정지 목표를 `travel_m` 안으로(2.2). P2-6 모형 유예 산식 → 유예가 없어져 해당 없음.
- Codex 구현 검토 r2(같은 스레드): P1 1·P2 3. 브라운아웃 거부·4 ms 공백 상실·꺼진 8 종 바이트 같음은 재현. 처리: P1 보드 승강 방식 미대조 → 다회전 빌드가 `HOMED` 를 내고 C1 이 양방향 대조(2.6·2.8). P2-2 ARM·만료만으로 H 듀티 → 목표 자르기를 되돌리고 여유 구간의 바깥쪽 출력만 0(2.2). P2-3 원시 0 느린 통과는 5 turns/m 아래로 한정되지 않음 → 2.2·4 절을 고치고 켜는 조건에 보드 저속 통과 관측을 넣음(코드 변경 없음, 총괄 지시대로 4 절 기록). P2-4 모형 시운전 H 부호 → `mcu_model` 도 운용 빌드에만 측정 부호(2.3).
- Codex 구현 검토 r3(이 PR 의 마지막 회차): P1 1·P2 3. 처리: P1 원점 전 다회전 보드가 `HOMED`=0 으로 단회전처럼 통과 → 방식 표지를 제품 문자열 ` lift=mt` 로 옮기고 C1 이 그것을 대조, `HOMED` 변경은 되돌림(2.6·2.8). P2-2 끝으로 돌아온 포크를 밖의 옛 목표로 다시 밂 → 끝에서도 바깥쪽 출력을 막고, 안으로 돌아오면 목표·기준을 끝값으로(2.2). P2-3 `HOMED` 가 카메라 하단 기준에 백오프를 더함 → `HOMED` 를 되돌려 해당 없음. P2-4 시운전 모형 플랜트 극성이 명령 부호를 따름 → 모형 플랜트는 측정 `duty_sign` 을 따로 쓴다(`mcu_model.c`). r4 는 돌리지 않았다(PR 당 1–3 회). 남은 P3: `gen_build_info.cmake` 의 126 자 검사는 ` lift=mt`(8 자)를 세지 않는다 — 다회전 이미지의 문자열은 약 80 자라 여유가 있다.
- 총괄 결정(2026-12-08 밤): (가) 승인 — 측정 표시 게이트·바이트 같음 시험, 리셋 뒤 무효, 0x0000 유예 100 ms, 원점 규칙. 바꾼 것: 상실 뒤 '손으로 내리기'만 두지 말고 DEGRADE L1 열린 루프 내리기(3 절).
- Codex L2a-2 구현 검토 r1(2026-12-08): P1 3·P2 2. 처리: P1-1 굴러가는 차에서 내림 → 호스트가 조그의 실측 정지(`stand_unconfirmed`)를 요구, 보드는 바퀴 목표가 0 이 아닌 내리기 `DRIVE` 를 `bad_value`(3 절). P1-2 L1 을 누른 채 R1·승강 끔→켬으로 3 s 상한·하단 정지 재시작 → 누름이 끝나면 실제 놓음 보고 뒤에만 다시 내림(`release_first`). P1-3 유효한 위치가 하한 아래인데 더 내림 → 보드가 그 누름을 멈춤. P2-4 L2a-1 만 있는 다회전 보드에 내리기 비트 → L2a-1 과 L2a-2 를 **한 PR 로 머지**해 L2a-1 단독 커밋이 main 에 없게 함(측정 표시 PR 은 그 뒤라 그런 이미지가 생길 수 없음). P2-5 놓음 시험이 폐기 없이도 통과 → 쓰지 못한 사이클을 하나로 줄이고 무장 유지·첫 `DRIVE` 의 비트를 봄(폐기를 끄면 실패함을 확인).
- Codex L2a-2 구현 검토 r2(2026-12-08, a5aaafcfb): P1 2·P2 1. 처리: P1-1 MT 하나를 끄면 양 바퀴 정지 판정을 건너뜀 → 양쪽이 실측이 아니면 남은 실측 바퀴의 카운트가 서 있어야 함(`counts_still(wheels=…)`, `stand_unconfirmed`); 보드 쪽 지적(첫 0 목표 프레임에서 바퀴 듀티가 내려가는 동안 H 도 켜짐)은 `slew_range` 가 커지는 쪽만 제한해 0 목표에서 듀티가 그 틱에 0 이 되므로 해당 없음 — 시험 `lift_lower_starts_with_the_wheels_at_zero` 로 고정. P1-2 승강 끔 동안 누른 L1 이 켬에서 바로 내림 → 내리기가 막힌 사이클에 L1 이 눌려 있으면 다시 누름 대기(`release_first`). P2-3 누름을 끝낸 메시지 자체가 놓음이면 대기를 걸지 않음. 세 호스트 시험은 고치기 전 코드에서 실패함을 확인. r2 가 이 PR 의 마지막 회차(PR 당 1–3 회).
