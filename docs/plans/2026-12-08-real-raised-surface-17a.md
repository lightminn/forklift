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

## 1. 바꾸는 것

### 1.1 S10-A 두 칸 (필수)

- `pallet.surface_m`, `destination.surface_m`: 받침 윗면 높이(m, 바닥 = 0, 실측). 유한하고 ≥ 0 이어야 한다.
- 없거나 형식이 틀리면 `s10a:surface_missing:<which>` / `s10a:surface_invalid:<which>` 로 준비가 거부된다. 입력이 없는 것이므로
  거부한다(사용자 원칙: 입력이 없거나 어긋날 때만 거부).
- `config/real/s10a.yaml` 과 시험 S10-A 들에 `0.0` 을 넣는다. 그래서 지금 바닥 작업은 그대로다.

### 1.2 LiftPlan 동결 (새 모듈 `src/forklift_core/live/real_lift_plan.py`)

`plan_for(s10a, *, chassis_urdf, vehicle, settings, pallet_measurements) -> (LiftPlan, record)`:
- `LiftGeometry`: 차체 URDF 의 두 `*_fork_collision` 상자 바닥·위(포크대 0 에서)를 쓰고, `stroke_m` 은 보드 상한
  `vehicle.lift.travel_m[1]`, `end_margin_m` 은 0.01 이다(시뮬과 같은 `e`). URDF 읽기는 `sim/isaac/raised_job.read_lift_geometry`
  의 같은 규칙을 src 로 옮긴다. src 는 sim 을 import 하지 않는다.
- `PocketBand`: 밑판이 없으므로 `floor_m = 0`, `ceiling_m = entry_height_cm / 100`.
- `sag = None`. 실차 승강은 위치 제어라 처짐 0 으로 둔다(승강 계획 2.2 "sag(0) 은 실차 0"). 그래서 `load_kg` 는 결과에 영향이
  없다. C11 의 `pallet_mass_kg` 를 기록용으로만 넣는다.
- `base_carry_m = settings["lift_target_m"]`(0.20).
- `LiftPlanRefused` 가운데 `lift_target_exceeds_stroke`·`surface_too_high` 는 승강 한계를 넘는 것이므로 거부한다
  (`lift_plan:<reason>` + detail). `surface_invalid` 는 1.1 에서 먼저 걸린다.
- 결과는 `RunPrep.lift_plan`(동결)과 머리 행 `lift_plan`(입력·목표·출처)에 남긴다. 바닥 작업(0, 0)은 `plan.floor` 라 코어에
  넘기지 않는다. 넘기지 않으므로 옵션·기록·코어 동작이 지금과 바이트 단위로 같다(runs29 와 기존 HIL 기록의 동등성).

### 1.3 면 > 0 은 경고하고 시도

준비가 `raised_surface_real` 경고 하나를 남긴다(머리 행 `warnings`, 콘솔 주황 줄). 경고에는 면 높이 둘과 운반 높이
(`carry_command_m`), 그리고 증명되지 않은 조건 셋을 적는다.
1. 실차 D5 가 면 기준이 아니다(17-b).
2. 높이를 올린 채 운반하는 전복 시험(S9a)이 없다(17-c 현장 줄).
3. C11 이 이 높이를 붙들어 본 적이 없다. C11 `hold` 행 가운데 가장 높은 `raised_cm` 이 운반 높이보다 낮으면 그 값도 적는다.

C11 판정 자체는 바꾸지 않는다. 목표 높이 행(`lift_target_m`)은 그대로 요구한다. 면별 운반 높이는 위의 경고로만 보인다. 총괄이 말한
'C11 면별 목표'는 이 경고와 C11 기록에 높이 행을 더 적을 수 있다는 것으로 푼다. 더 높은 행을 적으면 경고의 3 이 빠진다.

### 1.4 코어: 높은 면 분기의 실차 갈래 (모두 `self._real_vehicle()` 아래, 시뮬 경로는 그대로)

| 자리 | 시뮬(지금) | 실차(이 PR) |
|---|---|---|
| 접근 도착 702–706 | baseline 없음·실차 아님 require, `surface_evidence()` require | 실차면 baseline 허용. `surface_evidence()` 는 실차 훅이 기록만 하고 None |
| `raise_pick_wait` | 러너가 매 틱 부름 | 실차 루프가 `raise_pick` 단계에서 매 틱 부름(1.5) |
| `_insert_clearance_or_fail` | `insert_sweep_clearance_m` ≥ 2 mm | 실차는 재지 않는다. `insert_clearance` 행에 `unmeasured_real` 을 남기고 `insert_clearance_unmeasured` 경고 후 진행 |
| `_raised_lift_stage` 들기 | 도착 뒤 `pallet_z − pick > 0.06` | 도착 뒤 `_operator_gate("lifted")`. 확인이면 extract, 거부면 `_raised_fail("pallet_not_lifted")`, timeout 은 바닥과 같은 처리 |
| `_raised_lift_stage` 내리기 | `pallet_z`·기울기, drop > 0 이면 빼기 허가 상자 검사 | 도착 뒤 `_operator_gate("settled")`. 상자 검사는 하지 않는다(`withdraw_permit` 에 `unmeasured_real`) |
| `_raised_withdraw_watch` | 매 틱 `fork_pocket_clearance_m` | 실차는 하지 않는다 |
| `_raised_load` | 포켓 안은 `fork_load_state()` 접촉 | 실차는 화물 관계로 정한다. `cargo.relation` 이 실린 상태(들기 확인 뒤 ~ 내림 확인 전)면 `loaded`, 아니면 `empty` |
| 높은 내림 뒤 정리(`_raised_settle`) | `stand_sample`·`tips_outside_face_m` | 같은 흐름, 실차 훅 둘(1.5). 빼기 끝 뒤 `withdrawn` 운용자 확인은 바닥과 같이 연다 |

- `_raised_fail` 의 `recovery_required:<cause>` 끝은 그대로다. 실차에서는 현장 복구 절차로 이어진다. 실차는 처짐 0 이라 정지
  명령은 측정 높이가 된다.
- 운용자 확인은 기존 `operator_request`(kind `lifted`·`settled`·`withdrawn`)를 그대로 쓴다. 콘솔 단추 한 번이다. 새 확인 절차는
  없다.

### 1.5 실차 루프와 훅

- 루프: `ms.phase == "raise_pick"` 이면 `lift_and_timers` 앞에서 `core.raise_pick_wait(t)` 를 부른다. 그 틱은 바퀴 0 으로 서
  있다. tracker 가 없는 단계라 follow·permission 은 지금도 돌지 않는다. 일시정지·계획 대기·stale 일 때는 부르지 않는다
  (`stepped_` 와 같은 조건).
- `RealHooks.stand_sample(t)`: `StandSample(stamp_s=t, speed_mps=루프 측정 속도(signed), yaw_rate_radps=루프 IMU/오도 yaw rate,
  wheels_zero=마지막으로 쓴 DRIVE 의 바퀴 속도가 0, pose=루프의 rear→base 자세, generation=오도 세대)`.
- `RealHooks.tips_outside_face_m()`: 차 자세(base)와 팔레트 추정 자세로 `tips_outside_face_m` 을 계산한다. 이 계산은
  `raised_job.tips_outside_face_m` 을 src 로 옮긴 순수 함수다. 블레이드는 실차 URDF 에서 읽는다.
  - 집기(`raise_pick`): 팔레트 자세는 `core.pocket["planning_pickup"]`(지도), 깊이는 S10-A `pallet.depth_m` 이다.
  - 정리(`settle`): 놓은 자세(`core.placed_pallet` 또는 하역 목표)를 쓴다.
  - 추정이 없으면 NaN 을 돌려준다. 그러면 코어는 `tips_inside_face` 로 실패한다. 입력이 없을 때의 거부다.
- `RealHooks.surface_evidence()`: 받침 증거를 기록만 한다. 팔레트 추정 z(있으면)와 면 높이, `state: "record_only_real"` 을
  `state["surface_evidence"]` 에 남기고 None 을 돌려준다(총괄: 그날은 기록만).
- `hook_contract`: 실차 클래스가 위 셋을 구현한다. SIM_ONLY·HUMAN 훅은 실차 갈래에서 부르지 않는다. 부르면 지금처럼
  `TruthAccessViolation` 이 난다.

### 1.6 시간 예산

`real_case_a.full_transport_budget_s` 의 승강 시간에 LiftPlan 을 반영한다. 높은 작업이면 서서 올림 `pick/rate`, 들기
`(carry − pick)/rate`, 내림 `(carry − drop)/rate`, 정리 `drop/rate` 를 쓴다. 바닥은 지금 식 그대로다.

## 2. 시험 (먼저 쓴다)

단위:
1. `real_lift_plan`: 바닥 (0, 0) 은 `floor`. 컨베이어 0.13 → 0 은 목표가 승강 계획 식과 같다. 보드 상한을 넘는 면은
   `lift_plan:lift_target_exceeds_stroke`. 칸이 없거나 음수면 `s10a:surface_*`.
2. 준비: 면 > 0 이면 `raised_surface_real` 경고(조건 셋, 운반 높이, C11 최고 행). 바닥이면 경고 없음, `options` 에 `lift_plan`
   없음.
3. 코어 실차 갈래(`real_loop_rig` 또는 코어 단위): 접근 도착 → `raise_pick` → 서서 올림 도착·tips 밖 → insert. 들기 도착 →
   `lifted` 요청 → 확인 → extract. 내리기 도착 → `settled` 요청 → 확인 → withdraw. 높은 정리 → return_home. 시뮬 전용 훅은
   한 번도 불리지 않는다(fail-closed 훅으로 감싼 상태에서 통과).
4. 거부 경로: `lifted` 거부 → `recovery_required:pallet_not_lifted`. tips NaN → `tips_inside_face`.

통합(HIL): MCU 모델에서 컨베이어 0.13 → 바닥 작업 한 번. 승강 다회전 판독이 모델에 있어야 한다. 없으면 이 PR 에서 모델의
승강 축을 쓰는 HIL 시험 하나로 대신하고 그 범위를 적는다.

검증: 바뀐 파일의 시험(ws1), runs29(코어를 건드림, 시뮬 갈래는 그대로여야 29/29), HIL 운영 1 회.

## 3. 범위 밖 (17-b·17-c)

- 실차 D5 포켓 검사의 면 기준화. 그날은 바닥 기준 판정의 경고·진행으로 간다.
- 받침 증거의 판정(원거리 원시 기준점·중력 롤피치·근접 채택 odom 고정·유일성).
- S9a 현장 줄(문서, 17-c).

## 4. 자체 검토

(검토 뒤 채운다)
