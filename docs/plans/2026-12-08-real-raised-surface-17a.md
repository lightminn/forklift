# 실차 작업별 면 높이 17-a — S10-A 두 칸, LiftPlan 동결, 코어 높은 면 분기를 실차에서 (2026-12-08)

하드웨어 날 모의 점검 17 번이다. 결정은 둘이다.
- 사용자(2026-12-08, 총괄 경유): 실차에서도 컨베이어 위 팔레트를 집게 한다. 면 > 0 은 경고하고 시도한다. 승강 한계를 넘는
  높이만 거부한다.
- 총괄 범위(2026-12-08): 17-a 만 하드웨어 날 전에 한다. 실차 D5 를 면 기준으로 바꾸는 일과 받침 증거·근접 채택 이식(17-b)은
  하드웨어 날 뒤로 미룬다. 그날 면 > 0 작업은 지금 D5(경고·진행)로 시도하고, 받침 증거는 기록만 남긴다. 운용자 확인은 콘솔
  단추 한 번이다.

시뮬 쪽 설계는 [승강 높이 계획](2026-12-03-lift-height-surfaces.md)(이하 '승강 계획')이다. 이 문서는 그것을 실차로 잇는 차이만
적는다.

## 0. 지금 (main bcccc2bb)

- S10-A(`config/real/s10a.yaml`)에는 면 높이 칸이 없다. 실차 조립은 `options.lift_plan` 을 넘기지 않으므로
  `_raised_plan()` 이 늘 None 이고, 늘 바닥 작업이다(`real_run.core_options` 299, `real_assembly.assemble` 490).
- 코어는 접근 도착에서 높은 면 작업을 실차에서 두 번 막는다. `require(self.baseline is None, "surface_unsupported:live")` 와
  `require(not self._real_vehicle(), "surface_unsupported:real")` 이다(`core.py` 702–703). 실차 조립은 baseline 을 잡는다
  (`real_assembly.py` 517).
- 높은 면 분기가 부르는 훅 가운데 실차 `RealHooks` 에 없는 것이 있다(`hook_contract.py`).
  - CONTROL 인데 실차에 없는 것: `stand_sample`, `tips_outside_face_m`, `surface_evidence`, `raised_tilt_window`. 마지막 것은
    `_raised_perception` 경로에서만 쓰인다.
  - SIM_ONLY·HUMAN 이라 실차에서 늘 예외인 것: `insert_sweep_clearance_m`, `fork_pocket_clearance_m`, `fork_load_state`,
    `pallet_z`, `pallet_tilt_rad`.
- 들기·내리기 판정이 갈린다. 높은 면 분기 `_raised_lift_stage` 는 시뮬 참값 `pallet_z` 로 판정한다(1498–1505). 바닥 실차는
  운용자 확인 `lifted`·`settled` 다(1576–1602).
- 서서 올림(`raise_pick`)은 러너가 매 틱 `core.raise_pick_wait(t)` 를 불러야 돈다(`run_transport.py` 11096). 실차 루프는 부르지
  않는다. `raise_pick` 은 tracker 가 없는 단계라 실차 루프에서는 follow 없이 바퀴 0 으로 서 있는다. 승강은
  `lift_and_timers` 가 램프한다.
- 승강 한계: 보드 `vehicle.yaml lift.travel_m` = [-0.01, 0.25](잠정, C12 의 보드 상한). 동봉 팔레트는 밑판이 없다. 입구
  높이 6.5 cm(`bundled_pallet_measurements.yaml entry_height_cm`)가 포켓 천장이다.

## 1. 바꾸는 것 (Codex 계획 1 회차 뒤 좁힌 범위)

17-a 는 **높은 면에서 집어 바닥에 놓는 작업**(pick ≥ 0, drop = 0)만 연다. 실차의 들기·하역·빼기는 지금 바닥 실차 절차를
그대로 쓰고, 운반 높이만 LiftPlan 의 값으로 바꾼다. 높은 면에 놓기(drop > 0)는 17-a2 로 미룬다. 그 경우 준비가
`lift_plan:raised_drop_real_later` 로 거부하고, 이것이 이 PR 의 한계라고 경고 문구에 적는다.

### 1.1 면 높이 입력: 배치 파일 → 등록 → S10-A

- 배치 파일(`site_layout/1`)의 팔레트와 하역 칸에 `surface_m` 을 둔다. 필수이고 유한하며 ≥ 0 이다. 등록은 이 값을 S10-A 의
  `pallet.surface_m`·`destination.surface_m` 으로 옮긴다. 현장은 등록을 그날 하므로 등록 갱신 순서는 바뀌지 않는다. 이미 만든
  S10-A 는 칸이 없어 `pallet_surface_m_unset` 으로 거부되므로 다시 등록해야 한다. 현장 줄에 그렇게 적는다.
- `S10AConfig.pallet_surface_m`·`destination_surface_m`: 없으면 `*_surface_m_unset`, 형식이 틀리면 `*_surface_m_invalid`
  로 거부한다. 입력이 없는 것이기 때문이다.

### 1.2 LiftPlan 동결 (`src/forklift_core/live/real_lift_plan.py`)

- 바닥 작업(0, 0)은 LiftPlan 을 만들지 않고, URDF·팔레트 계측 파일도 새로 읽지 않는다. `options` 와 기록이 지금과 같다.
- 높은 작업일 때 계산하는 값:
  - 블레이드 높이: 준비가 이미 해시와 대조해 읽은 URDF 바이트의 `*_fork_collision` 에서 읽는다.
  - stroke: 보드 상한 `vehicle.lift.travel_m[1]`, `end_margin_m` 은 0.01 이다.
  - 포켓 띠: 동봉 팔레트 계측 `entry_height_cm` 에서 (0, 0.065) 로 정한다. 파일의 sha256 은 머리 행에 남긴다(C6 결속 밖, 한계로 적음).
  - `sag = None`, `base_carry_m = lift_target_m` 이다.
- `plan_lift` 의 거부와 최종 운반 목표가 `stroke − margin` 을 넘는 경우는 `lift_plan:<reason>` 으로 거부한다.
  확인한 수치: 0.13 → 0 이면 pick 0.13, carry 0.24 이다. 0.20 은 `surface_too_high`(최대 0.1625)로 거부된다.

### 1.3 면 > 0 은 경고하고 시도

경고 `raised_surface_real` 에는 면 높이, 운반 높이, 그리고 증명되지 않은 조건을 적는다.
- 실차 D5 가 면 기준이 아니다(17-b). 그래서 D5 우회로만 돈다.
- 운반 높이 전복 시험(S9a)이 없다.
- C11 이 그 높이를 붙들어 본 적이 없다(C11 hold 의 최고 높이를 함께 적음).
- 컨베이어 돌출부의 수직 스윕 여유는 현장 전제다. 시뮬은 이것을 검사하지만 실차는 검사하지 않는다.
- `lift_rate_mps > 0.02` 이면 그 값도 적는다(총괄 결정, 보드 속도).

### 1.4 코어: 실차 갈래 (모두 `_real_vehicle()` 아래, 시뮬 경로는 바이트 단위로 같다)

- **접근 도착**: 17-a 는 A(등록 팔레트)만이다. 인식(B/C) 제출은 루프의 제출 판정이 `surface_unsupported:real_recognised` 로
  거부하고(움직이기 전), 코어의 접근 끝에도 같은 거부가 남는다. `surface_evidence()` 는 기록만 한다. `pick > 0` 이면
  `raise_pick` 으로 간다. (C 의 서서 올림은 17-b.)
- **`raise_pick_wait` 실차 갈래**:
  - 정지 창은 루프의 바퀴 정지 증거 `hooks.raise_stand(t)` 다. 이전 주행 프레임의 효력이 끝났고(outstanding settled,
    그 MCU 기한 뒤의 STATE), 그 뒤 STATE 들의 바퀴 카운트가 멈췄고, 오도가 연속이며, 바퀴 목표가 0 일 때 참이다.
    승강 정지 조건은 넣지 않는다(StandWindow 대신).
  - 창이 열릴 때 tips ≥ 0.05 + 허용치를 본다. 날 끝은 지도 프레임 base 자세, `planning_pickup`, S10-A 깊이, URDF 블레이드로
    계산한다. 창이 닫히면 실측 높이를 붙든다(처짐 0).
  - 도착은 시뮬 `_lift_arrived` 대신 실차 기준이다. 명령 램프가 끝났고, 신선한 판독(`_lift_read` usable)이
    LIFT_REACH_M(5 mm) 안이어야 한다. 바닥 `lifted` 와 같은 기준이다.
  - 제한 시간은 바닥 실차 들기와 같은 4.5 s + LIFT_REACH_LIMIT_S(10 s)다. 그래서 호스트 속도와 보드 속도 차이에
    걸리지 않는다(Codex P1-1).
  - 삽입 스윕 여유(SIM_ONLY)는 재지 않고 `insert_clearance` 에 `unmeasured_real` 을 남긴다.
- **들기·내리기**: 실차는 `_raised_lift_stage` 를 타지 않는다. 바닥 실차 `lifted`·`settled` 문(4.5 s 뒤 운용자
  단추)으로 간다. `lifted` 의 목표, 요청 키, 유지 조건과 잔류 모드는 `_carry_target_m()` 을 읽는다. 바닥 작업이면 이 값은
  `lift_target_m` 이다. 그래서 S10 의 `_s10_end`, `_lift_accept`, `_place_pallet`, `settled_at`, 확인 뒤 새 스캔 빼기 검사,
  `withdrawn`, `cargo.confirm_out()` 이 모두 그대로 이어진다(Codex P1-4·5, P2-2).
- **`_raised_load` 실차**: 화물의 load 로 정한다. confirmed 는 loaded, none 은 empty, acquiring·releasing 은 unknown 이다
  (P2-2). 처짐이 0 이라 붙드는 높이는 실측값이다. 실차의 `_raised_fail` 은 RealRequireFailed 로 루프의 DISARM 경로를 탄다.
  삽입 전(빈 포크)은 cancelled 로 끝나고, 삽입 뒤는 지금의 현장 복구로 간다(P2-3, 문서로 명시).
- 재개: 실차는 pause·resume 을 DISARM 으로 끝내므로 높은 면 재개는 없다.

### 1.5 실차 루프와 훅

- 루프는 `raise_pick` 단계에서 `lift_and_timers` 앞에 `core.raise_pick_wait(t)` 를 부르고, 참이면 바퀴 0 으로 선다.
  readiness·계획 대기·stale·일시정지 틱에는 부르지 않는다. 다음 틱의 바퀴 정지 증거는 처음부터 다시 쌓인다
  (루프의 `_wheels_stood` 가 매 틱 다시 판정한다).
- 서브밋: 높은 작업은 D5 우회가 켜져 있어야 한다. 아니면 `d5_pocket:raised_floor_based` 로 거부한다. 지금 실차 D5 는
  깊이 소스가 없어 우회로만 돌기 때문에 현장 절차는 바뀌지 않는다(P1-2).
- `RealHooks`: `raise_stand(t)`, `tips_outside_face_m()`, `surface_evidence()`(기록만)를 둔다. `stand_sample` 은 실차
  갈래가 부르지 않는다.

### 1.6 시간 예산

`full_transport_budget_s` 에 서서 올림 시간 `pick / min(rate, 0.02)` 와 들기·내리기 차이를 더한다. 바닥은 그대로다.

## 2. 시험 (먼저 쓴다)

1. 배치·등록·S10-A 의 면 칸(필수, 음수·NaN 거부, 복사).
2. `real_lift_plan`: 0.13 → 0 의 값, 0.20 거부, drop > 0 거부, 바닥이면 None.
3. 코어 실차 갈래(코어 단위, 실차 훅 가짜): 접근 도착 → raise_pick(정지 증거가 없으면 승강 명령이 그대로) → 도달 →
   insert. lift → `lifted` 요청(목표 0.24) → 확인 → extract. 시뮬 전용 훅은 한 번도 불리지 않는다(fail-closed).
   S10 정지(`s10_stop_at_lift`)는 extract 없이 `_s10_end`. tips 가 안이면 `tips_inside_face`.
4. 루프 HIL: 컨베이어 0.13 → 바닥 한 번. 보드 승강 축 모델이 있으면 그것으로 하고, 영속 기록이 닫히는 것까지 본다.

검증: 바뀐 파일의 시험(ws1), runs29(시뮬 갈래 29/29), 루프 HIL.

## 3. 범위 밖 (17-b·17-c)

- 실차 D5 포켓 검사의 면 기준화. 그날은 바닥 기준 판정의 경고·진행으로 간다.
- 받침 증거의 판정(원거리 원시 기준점·중력 롤피치·근접 채택 odom 고정·유일성).
- S9a 현장 줄(문서, 17-c).

## 4. 자체 검토

- Codex 계획 1 회차: P1 5 건, P2 4 건을 받았다.
  - P1-1 승강 시간: 실차 제한을 바닥 실차와 같은 4.5 + 10 s 로 했다.
  - P1-2 D5 가 막음: 높은 작업은 D5 우회에서만 돈다.
  - P1-3 정지 증거: 루프의 바퀴 정지 증거를 쓴다.
  - P1-4 하역: drop > 0 은 미루고 바닥 하역 절차를 그대로 쓴다.
  - P1-5 S10·C: 바닥 실차 문을 재사용하고, C 확인 뒤에 서서 올림을 둔다.
  - P2-1 판독 분해능: 도달을 5 mm 실차 기준으로 정했다. 판독은 오늘 바닥 들기와 같은 `STATE.lift_m` 이다.
    다회전 호스트 높이(L3)는 main 에 없다.
  - P2-2 요청 키와 화물: `_carry_target_m` 과 load 대응으로 처리했다.
  - P2-3 끝 분류: 문서로 명시했다.
  - P2-4 바닥 동등성: 바닥 작업은 새 읽기가 없다. 기존 S10-A 는 다시 등록해야 한다.
- Codex 구현 1 회차: P1 2 건, P2 5 건, P3 2 건.
  - P1-1 `raise_tips` 가 `Pose2D` 를 첨자로 읽음: `x_m`·`y_m`·`yaw_rad` 로 읽고 실제 `Pose2D` 회귀를 넣었다.
  - P1-2 C11 행이 증명하는 높이: 줄자와 `state_lift_m` 가운데 낮은 쪽까지로 바꾸고 0.5 cm 덧셈을 뺐다(현장표도).
  - P2-1 삽입 직전 높이가 빠진 대기가 풀리지 않음: insert 의 다음 이동 프레임(첫 프레임이나 재개) 전 틱에 새 읽기가 집기
    높이 ± 5 mm 밖이면 측정 높이를 붙들고 `recovery_required:insert_lift_lost` 로 끝낸다(오래된 읽기는 송신 대기 그대로).
  - P2-2 송신 단계 대기에서 바퀴 정지 창이 남음: `_wait_frame` 이 `raise_pick` 이면 정지 창을 다시 시작한다. 진입 틱의 바퀴
    목표는 이미 0 이다(`raise_pick` 은 트래커가 없어 요청 속도 0). 감속 중의 움직이는 프레임은 `_wheel_mcu_until` 을 밀어
    정지 창이 그 뒤에 열린다.
  - P2-3 `lift_plan_spent` 가 미션 끝에 지워짐: 세션 속성으로 옮기고(기록 사본은 남김) 콘솔의 load 도 같은 유효 계획을 읽는다.
  - P2-4 실차 `--precheck` 가 운반 높이를 안 봄: `precheck_lift_refusal` 로 같은 계획·C11 판정을 낸다. `autonomy.yaml`
    `lift_rate_mps` 0.06 은 기존 C11 거부(보드 0.02)로 현장 동기화 대상이며 이 PR 범위 밖이다.
  - P2-5 높은 C 가 움직인 뒤에 거부됨: 제출에서 B/C 를 거부한다.
  - P3: HIL 시험은 송신 순서로 읽고, 계획 1.4·현장표의 A 전용·바닥 재등록 절차를 적었다.
- Codex 구현 2 회차: P1 2 건, P2 2 건. 모두 1 회차의 "insert → raise_pick 되돌림"에서 왔다(그 틱의 전진 속도가 남음, 재올림이
  새 정지 증거보다 먼저 시작, 되돌림이 D5 확인 객체를 지움, 삽입 진입으로 생긴 화물 관계가 남아 중단이 현장 복구로 감).
  되돌림을 빼고 위 P2-1 처럼 그 자리에서 높이를 붙들고 끝내도록 바꿨다. 판정은 트래커 출력이 송신되기 전에 예외로 틱을 끝낸다.
