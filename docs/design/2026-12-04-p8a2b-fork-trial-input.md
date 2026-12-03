# P8a-2b — 포크 끼워 보기 입력 (실측표 11·12 번을 모형 도구가 받음)

2026-12-04 · 계획 `docs/plans/2026-12-03-real-full-pipeline.md` 3.12·7 절 P8a-2 · 실측표 `docs/plans/2026-12-03-bundled-pallet-measurement-sheet.md` · P8a-2a(실측표·1 번 6 값) 위

## 1. 지금 있는 것

- `tools/bundled_pallet_model.py`(P8a, #721): 실측 파일 → 형상·S10-A 값·삽입 깊이·횡 여유·예산·깊이 방향 판정·`ready`. 횡 여유와 천장은 **옛 11 번**(`pocket_sections`: 깊이마다 캘리퍼스 단면)으로 계산한다.
- 실측표는 바뀌었다(14–19 회차, 총괄 2026-12-03): 11 번은 **앞줄 벽 위치 4 값 + 최저 천장 1 쌍 + 사진 2 장**, 날이 지나는 곳의 여유는 **12 번 실제 포크 끼워 보기**(`fork_trial`)가 직접 잰다. 깊이별·날별 단면은 없다.
- 실차-인식의 `spec_from_model` 은 `face_42`·`face_30` 의 다리 폭·간격·후퇴, `deck_outline_m`·`deck_thickness_m`·`entry_height_m` 만 읽는다(`pocket_sections` 는 안 읽음).

## 2. 실측 파일 형식(바꿈)

`pocket_sections` 를 없애고 세 항목을 둔다. 다른 항목은 그대로.

| 키 | 값 | 비고 |
|---|---|---|
| `front_row_walls_cm` | `[왼 포켓 왼벽, 왼 포켓 오른벽, 오른 포켓 왼벽, 오른 포켓 오른벽]` — 42 면, 상판 **왼쪽 바깥 모서리 = 0**, 다리 높이 가운데 | 11 번 (가). 증가 순서여야 함(아니면 거부) |
| `pocket_ceiling_cm` | `[최저 천장 높이, 그 자리의 깊이]` — 42 면 앞에서 | 11 번 (나). `entry_height_cm` 보다 높게 적혀도 거부하지 않고 둘 중 낮은 값을 쓴다(3 절 천장) |
| `fork_trial` | 아래 매핑 또는 null | 12 번(하드웨어 날 행 10b) |

`fork_trial` 값(모두 필수, 빠지면 거부):

```yaml
fork_trial:
  value:
    pallet_id: "P1"                 # 팔레트에 펜으로 적은 번호
    depth_line_mm: 312.0            # 날에 그은 끼워 보기 깊이 선: 날 끝에서 선까지(= 팔레트 앞면이 선에 닿을 때의 삽입 깊이), 도구가 준 값
    lift_height_m: 0.012            # 콘솔 lift_reading(내려앉았으면 그 높이)
    fork: {y_m: [0.095, -0.095], width_m: [0.040, 0.040], top_m: 0.0525}   # 그때의 포크 구성(행 6b)
    faces:
      A: {fit: in, moves_mm: [5.0, 5.5, 4.0, 4.5], retreat_mm: [0.5, 1.0]}  # [왼 앞, 왼 뒤, 오른 앞, 오른 뒤]
      B: {fit: in, moves_mm: [4.5, 5.0, 4.0, 4.0], retreat_mm: [1.0, 0.5]}  # fit: in | stuck
  source: "이름, 2026-12-1x, 포크 끼워 보기"
```

`face_42.leg_width_mid_cm` 는 키를 두되(옛 파일 호환) 비어 있으면 `front_row_walls_cm` 에서 **가운데 다리 중간 폭 = 오른 포켓 왼벽 − 왼 포켓 오른벽** 을 계산해 `spec` 에 `measured`(출처: `front_row_walls`)로 넣는다.

## 3. 계산

공용 모듈 **`src/forklift_core/live/fork_trial.py`(P5b 의 소비자 `live/real_case_a.py` 옆)**(SDK·ROS 없음). 모형 도구와 P5b 의 송신 관문이 같은 함수를 쓴다.

- `max_reach_m(target_m, along_error_m, yaw_max_deg, blades)` = `target + along_error + r_max × sin|yaw_max|`, `r_max` = base_link 에서 두 날의 네 모서리 횡거리 `|y ± w/2|` 의 최대(뒤 차축 중심선 기준). 깊이 방향 오차 `along_error` = 정지 + SLAM along + 배치 along(계획 3.12 의 `longitudinal`).
- `depth_line_mm(...)` = `max_reach_m + 4 mm`(실측 중 후퇴 최대 2 mm + 읽기 2 mm). 행 10b 에서는 오차 항이 아직 없으므로 **사전 상한**(실측 전 보수값)으로 낸다: 모형 도구가 `--along-error-prior-m`·`--yaw-prior-deg` 를 받고, 행 12b 의 실측 오차가 그 사전 상한 안인지 대조한다(넘으면 `depth_line_stale` → 10b 다시).
- `judge(trial, *, blades, top_m, lift_height_m, lift_tol_m, max_reach_m)` → `FitResult`:
  - **유효성**: 두 면 모두 있음, 면마다 `|앞 − 뒤| ≤ 2 mm`(돌았음 아님) 쪽마다, `retreat ≤ 2 mm`. 어기면 `not_ready: trial_invalid:<면>:<이유>`.
  - **걸림**: 어느 면이든 `stuck` → `not_ready: stuck:<면>`.
  - `m` = 두 면 × 네 이동 값의 최소 − 2 mm(자 읽기). 원값 보존.
  - **횡 기준 차** `d_c` = 두 날 바깥면 가운데 `((y_L + w_L/2) + (y_R − w_R/2)) / 2` − 0(운용 경로는 팔레트 중심선에 뒤 차축 중심을 둠, `pallet_mission.py` 466). `m_eff = m − |d_c|`.
  - **사용 가능 깊이** = `depth_line − max(모든 후퇴) − 2 mm`. `max_reach_m` 이 이것을 넘으면 `not_ready: depth_short`.
  - **결속**: 지금 포크 구성의 네 날 모서리가 시험 때보다 각자 마주 보는 벽(왼 날 +y 는 왼 포켓 바깥벽, −y 는 가운데 다리; 오른 날 +y 는 가운데 다리, −y 는 오른 포켓 바깥벽) 쪽으로 나온 최대량 `fork_growth` 를 **원래 좌표로** 계산해 `m_eff = m − |d_c| − fork_growth`. 그것이 2 mm 를 넘거나 날 윗면이 시험 때와 1 mm 넘게 다르면(높으면 천장, 낮으면 더 아래의 벽·리브를 만남 — 2 회차 P1-1) 다른 구성 `not_ready: fork_changed`(반올림 지문만 비교하면 각 모서리 1.47 mm 변화가 숨음 — Codex 1 회차 P1-1). 지금 포크 구성을 재지 않았으면 `fork_unknown`. 시험 때 승강 높이가 운용 진입 높이 ± `lift_tol_m` 밖이면 `not_ready: lift_height`. 지문은 `fork` 매핑의 정규화 sha256 앞 12 자로 보고서에 남긴다(이력용). 걸린 면은 실측표대로 이동·후퇴를 `null` 로 적어도 읽고 `stuck:<면>` 으로 막는다. 걸린 면이 하나라도 있으면 수치를 적었어도 `m`·`m_eff`·사용 가능 깊이는 없다(Codex 1 회차 P2-5, 2 회차 P2-3). 날 구성은 공용 함수마다 `checked_blades` 로 유한·양의 폭·왼 날(+y) 먼저·겹치지 않음을 확인하고 아니면 `ValueError`(오른 날 NaN 이 `max()` 에서 건너뛰어져 유효 구성으로 통과하던 것 — 2 회차 P1-2). `judge` 에 비유한·음수 값(도달 깊이·승강 높이·허용 오차)을 주면 호출자 오류(`ValueError`).
- **운용 판정식**(P5b 가 송신 관문에서 같은 함수 `lateral_fits` 로): `|앞면 평면의 횡 오프셋| + tan|요| × 깊이 선 길이 + 횡 오차 예산 ≤ m_eff`. **기준 평면(Codex 1 회차 P1-3)**: 오프셋과 횡 오차는 팔레트 앞면 평면(날 끝이 들어가는 곳)에서의 두 날 값이고, 요 항은 그 평면 너머 깊이 선까지의 회전만 덮는다. 뒤 차축 자세는 `offset_at_face_m(오프셋, 요, 차축 → 앞면 거리)` 로 먼저 옮긴다(1° 에 차축–날 끝 1.29 m 면 22.5 mm — 깊이 선 지렛대로는 3.9 mm 만 빠짐). **P5b 관문은 `lateral_fits` 하나만 묻는다** — 시험이 `ready` 가 아니면(걸림·`fork_unknown`·`fork_changed`·시험 선 짧음/그을 수 없음 등) 거짓(2 회차 P2-3). 그래서 시험 선 대조도 `judge` 안에 있다: `required_line_m`(오늘 사전 상한으로 그은 선)보다 짧으면 `depth_line_short`, `forward_limit_m` 을 넘으면 `depth_line_unreachable`, 둘 중 하나라도 없으면 `depth_line_unknown`(3 회차 P2-1). 승강 높이는 포크 구성을 알면 **날의 실제 높이**(윗면 + 승강)로 시험과 대조한다 — 윗면 0.9 mm 와 승강 3 mm 가 각각 통과해도 합쳐 3.9 mm 면 `lift_height`(3 회차 P2-3). 요는 45° 미만만 판정하고(그 이상·비유한·음수 예산은 거짓), 모형 도구는 `heading + 배치 요` 가 45° 이상이면 입력 오류(합이 90° 를 넘으면 tan 이 음수가 되어 여유를 늘림 — P1-2). 모형 도구의 `budget` 은 이 식으로 남는 배치 허용을 낸다(원값으로 계산하고 보고에만 반올림 — 반올림한 `m_eff` 로 낸 허용이 `lateral_fits` 에서 거부되던 것, P2-4): `m_eff − SLAM 횡 − 추종 횡 − 측정점→앞면 × tan(|heading| + |배치 요|) − 지렛대 × tan(|heading| + |배치 요|)`. **측정점→앞면 항 `to_face_m`(6 회차 P1)**: 관문은 앞면 평면의 오프셋을 읽는데 오차는 다른 점에서 잰다 — `fork_tip` 이면 앞면 안쪽 `삽입 + 길이 방향 오차` 에 선 날 끝, `rear_axle` 이면 앞면 뒤 `L − 삽입 + 길이 방향 오차` 의 뒤 차축(오차는 먼 쪽으로: 날 끝은 지나쳐, 차축은 덜 들어가 서는 쪽, 7 회차 P2-1; 길이 방향 오차를 모르면 예산도 `missing`). 관문은 접근 자세부터 삽입 송신마다 걸리므로 거리는 그 구간 전체의 최대다 — 삽입 직선 시작은 날 끝이 앞면 앞 `approach_gap`(임무 기하 기본 0.10 m) + 접근 추종기 도착 허용 `approach_arrive`(임무 코어의 비관측 추종기 `position_tolerance_m` 0.008 — 그만큼 덜 와도 `arrived` 로 보고 `insert` 로 넘어감, 9 회차 P2; 값이 어긋나면 시험이 잡음), 차축은 거기서 L 더 뒤(8 회차 P2). 길이 방향 오차는 정지점과 함께 시작점도 옮긴다(앞면이 등록보다 멀면 접근 자세에서도 멀다, 10 회차 P2-2): `fork_tip` 은 max(삽입, 시작 간격) + 오차, `rear_axle` 은 L + 시작 간격 + 오차, 보고 `to_face_distance_m`. **삽입 시작점의 도착 허용(10 회차 P2-1)**: 추종기는 8 mm(평면 거리)·0.02 rad 안이면 `arrived` 로 보고 `insert` 로 넘어간다. 그 자세에서 날 끝은 실제로 `L × tan(요)` 만큼 옆에 있으므로(1.29 m·0.02 rad 면 26 mm) 외삽이 아니라 실제 편차다. 그래서 P5b 의 첫 삽입 송신은 실제 자세를 `lateral_fits` 로 판정하고(통과 못 하면 삽입하지 않고 `insert_start_misaligned` 로 멈춤), 모형 도구는 그 자리에서 예산이 남기는 도착 요 `budget.start_check.arrival_yaw_room_rad`(뒤 차축, SLAM 횡 + 추종기 위치 허용, 거리 L + 시작 간격 + 오차)와 추종기 허용이 그 안인지(`tracker_tolerance_fits`)를 정보로 보고한다(`ready` 조건 아님). 배치 요는 절댓값으로 빼고(11 회차 P2-1), 추종기의 요는 SLAM 추정이므로 SLAM 요 오차 `slam_heading_deg` 도 뺀다(없으면 `start_check.missing`, 11 회차 P2-3). 남는 값은 D7 이 채택한 배치 횡 허용 `place_lateral_m` 으로 계산한다(`place_lateral_basis: adopted`; 주지 않으면 예산이 남긴 값 `budget_left` 로 진단만, 채택값이 남은 값보다 크면 `place_lateral_over_budget`, 11 회차 P2-2). 시험 고정값(m_eff 42.5 mm, 배치 요 0)에서 남는 도착 요는 약 0.0056 rad 라 0.02 rad 허용으로는 첫 송신이 거의 늘 거부된다 — 실차 접근의 도착 요 허용을 이 값 이하로 좁히는 일은 P5b(실차 접근 한정, 재생 게이트)에 넘긴다. 그 거리만큼 요가 옮기는 횡을 뺀다(P5b 자신의 자세에 `offset_at_face_m` 을 쓰는 것과 같은 꼴; 1° 에 1.11 m 면 19.4 mm). 지렛대는 깊이 선 길이(시험이 없으면 면 간격 대용 `face_only` 와 삽입 깊이, 깊이 방향 오차를 알면 도달 깊이). 깊이별·날별 환산 없음.
- **깊이 방향(Codex 1 회차 P2-3)**: 요가 바깥 날 모서리를 `r_max × sin(요)` 만큼 한 날은 더 깊게, 다른 날은 더 얕게 돌리므로 들기 전 최소(깊이/2)는 `삽입 − 오차 − r_max sin(요)` 로 본다. 정지 오차 `stop_m` 은 행 12b 대로 **차체 중심선 위 날 끝 평면의 점에서 외부 기준으로 잰 값**(`--error-reference fork_tip`, 기본; 두 날 끝 중심의 중점이 아님 — 비대칭 포크에서 모서리 거리가 달라짐, 4 회차 P2-2)이라 차축 기준 요가 날 끝을 당기는 몫과 그 실행의 SLAM 길이 방향 오차가 이미 들어 있다 — 그래서 `fork_tip` 이면 `slam_along_m` 은 더하지 않는다(`slam_along_in_stop`, 4 회차 P2-3). 팔레트의 배치 요는 행 12b 가 보지 못한 것이므로, 날 끝 평면의 깊이를 차체–팔레트 사이 각으로 팔레트 축에 투영한다: 얕은 모서리 `(삽입 − 오차) cos(요) − (r_max + 횡 상한) sin(요)`(4 회차 P2-1), 깊은 쪽 `삽입 + 오차 + (r_max + 횡 상한) sin(요)`. **횡 상한(5 회차 P1)**: 횡 관문은 m_eff 까지의 횡 편차를 통과시키고, 그 편차가 요를 거쳐 팔레트 축 깊이로 들어온다. 횡 상한 = 시험이 있으면 포크 증가분 없이 낸 시험 m_eff(그 상한값 — `lateral_fits` 가 |오프셋| + 예산 ≤ m_eff 로 막으므로, 6 회차 P3), 시험 전에는 앞면 틈 여유. 공용 `max_reach_m(..., lateral_offset_m=)` 은 이 항을 **필수 인자**로 받는다(빠뜨리면 도달 깊이를 짧게 그림). 깊이 선도 같은 횡 상한으로 긋는다(`depth_line.lateral_bound_m`) — 시험 전에는 앞면 틈 여유, 시험 뒤에는 그 m_eff 라 m_eff 가 앞면 틈보다 크면 다시 그을 선이 길어지고 앞면 틈으로 그은 시험 선은 `depth_line_short`(6 회차 P2). P5b 는 `max_reach_m` 에 `|자기 앞면 오프셋|` + 아직 열린 횡 오차 예산(또는 승인된 횡 상한 전체)을 넘긴다 — 절댓값을 먼저 취한다(부호 있는 −20 mm + 15 mm 는 35 mm 상한이지 5 mm 가 아님, 7 회차 P2-2). 횡 오차도 같은 기준: `fork_tip` 이면 `tracking_lateral_m` 이 외부로 잰 날 끝 전체 횡 오차(SLAM 포함)라 `slam_lateral_m` 은 더하지 않는다(`slam_lateral_in_tracking`, 5 회차 P2); `rear_axle` 이면 추종 잔차 + SLAM. 인자 이름은 둘을 함께 정하므로 `--error-reference`. 뒤 차축 기준 값을 줄 때(`rear_axle`)만 `L(1 − cos 요)` 를 더 뺀다(L = 뒤 차축–날 끝, 차체 모형에서 읽음; 2 회차 P2-1, 이중 계산은 3 회차 P2-2; 전진 쪽은 이 항 없이가 보수적), 전진 한계는 `삽입 + 오차 + r_max sin(요)` 로 본다. heading 을 모르면 깊이 방향도 `missing heading_deg`.
- **운용 최대 도달 깊이**: 깊이 방향 판정이 가능하고 heading 을 알면 `max_reach_m(삽입 깊이, along = 도달 − 삽입, yaw = |heading| + |배치 요|, 날)` 을 `judge` 에 넘긴다. 모르면 `None` → `depth_unknown`.
- **천장**: `min(entry_height, pocket_ceiling 높이)` 하나를 깊이 전체에 쓴다(보수적). 날 윗면은 행 6b 에서 호밍 바닥 기준으로 잰 값이고, 운용에서는 진입 높이와 그 허용 오차만큼 올라가므로 `날 윗면 + 진입 높이 + 허용 오차` + 5 mm(`fork_fit.VERTICAL_MARGIN_M`) 밑이면 `entry_too_low`(Codex 1 회차 P2-2).
- **깊이 선 출력(P2-1·P3)**: 사전 상한이 없으면 `not_ready: depth_line missing …`, 선이 전진 한계(`min(운반대 한계, 깊이)`)를 넘으면 그을 수 없으므로 `depth_line_unreachable`. 선은 다음 정수 mm 로 올려 낸다(`depth_line_mm`, 원값은 `depth_line_raw_mm`) — 내림하면 정확한 경계에서 자기 상한을 거부. 12 번 '들어감'이 실제 날 높이에서 한 번 더 확인한다.

## 4. `ready` 조건(바뀐 부분)

`pocket_sections` 관련 조건을 빼고: `front_row_walls_cm`·`pocket_ceiling_cm` 측정(없으면 `<키> unmeasured`), `fork_trial` 있음(`fork_trial missing`)·유효·걸림 없음·`fork_changed`/`lift_height`/`depth_short` 아님(각각 `fork_trial <사유>`), 예산이 `m_eff` 로 가능, 깊이 선이 신선함(실측 오차가 사전 상한을 넘으면 `depth_line_stale`)·사전 상한 있음·그을 수 있음, 그리고 **시험 기록의 선**이 오늘 사전 상한으로 그은 선 이상이고(`fork_trial depth_line_short` — 상한을 올리면 옛 시험이 그 깊이를 확인하지 못함) 전진 한계 이하(`fork_trial depth_line_unreachable`)일 것(2 회차 P2-2; 판정은 공용 `judge` 가 함, 3 회차 P2-1). 지금 포크 구성(날·윗면)을 재지 않았으면 결속을 맞다고 읽지 않고 `fork_trial fork_unknown`, 운용 진입 높이나 허용 오차가 없으면 `fork_trial lift_height_unknown`, 운용 최대 도달 깊이를 못 내면 `fork_trial depth_unknown`. 30 면 진입은 `fork_trial` 이 42 면만이므로 늘 `not_ready: face_30_untried`(시험은 적용하지 않음).

## 5. 범위 밖

- 제출·채택의 팔레트 ID ↔ `fork_trial.pallet_id` 대조는 P5b·P6b(등록본·`s10a.yaml pallet.id` 를 가진 쪽)가 이 모듈의 `FitResult.pallet_id` 를 읽어 한다.
- 포크 구성을 `vehicle.yaml` 로 옮기는 일은 P5b. 이 PR 은 지금처럼 `--blade-y-m`·`--blade-width-m`·`--blade-top-m` 인자로 받는다.
- 승강 허용 오차의 값(`--lift-tol-m`)은 승강 연결(P5·L3)이 정한다. 이 PR 은 인자(`--lift-height-m`·`--lift-tol-m`)로만 받고, 없으면 `lift_height_unknown` 으로 두어 `not_ready`.

## 6. 시험(먼저)

`fork_trial` 모듈: `m`·`m_eff`(d_c 부호·비대칭 날)·사용 가능 깊이·최대 도달 깊이(네 모서리, 요 부호)·깊이 선(+4 mm); 면 하나 없음·이동 값 3 개·`|앞−뒤|` 2.5 mm·후퇴 2.5 mm·`stuck`·포크 구성 1 mm 다름·승강 높이 밖·허용 오차 없음·깊이 부족 각각의 `not_ready`. 모형 도구: 옛 `pocket_sections` 키 거부(형식이 바뀌었음을 알림), 벽 4 값 순서 거부, 천장이 진입 높이보다 낮으면 그 값으로 `entry_too_low`·높으면 진입 높이를 씀, 가운데 다리 중간 폭 계산, 예산이 `m_eff` 와 깊이 선 지렛대를 씀(시험 없으면 `face_only`), 깊이 선(사전 상한)·`depth_line_stale`, 결속 사유(`stuck`·`lift_height`·`fork_changed`·`depth_short`·`fork_unknown`·`depth_unknown`), 30 면 `face_30_untried`, 실차-인식의 `spec_from_model` 이 읽는 키가 그대로임.

## 7. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex P8a-2b 코드 1 회차(새 스레드) | P1: 반올림 지문이 1.47 mm 모서리 변화를 숨김; 합성 요 ≥ 90° 에서 tan 이 음수, `judge` 에 NaN 이 통과; 뒤 차축 기준 오프셋과 깊이 선 지렛대를 섞으면 날 끝 편차 과소. P2: 사전 상한 없이·그을 수 없는 선으로 `ready`; 천장에 승강 범위 빠짐; 요로 얕아지는 날의 들기 전 최소 빠짐; 반올림한 `m_eff` 로 낸 허용이 공용 판정에서 거부; 걸린 면의 `null` 이동값을 파서가 거부. P3: 깊이 선 내림; 대칭 시험이 `r_max`·`m_eff` 회귀를 놓침 | 모두 반영(3·4 절의 'Codex 1 회차' 표시): 모서리 증가량을 `m_eff` 에서 빼고 2 mm·윗면 1 mm 넘으면 `fork_changed`; 요 45° 미만, 비유한 입력 거부·판정 거짓; 앞면 평면 기준을 함수·계획 3.12·P5b 문단에 명시하고 `offset_at_face_m`; 상한 누락·`depth_line_unreachable`; 운용 윗면; 얕은 모서리; 원값 계산; 걸린 면 `null` 허용; 선 올림; 비대칭 날 시험 |
| Codex P8a-2b 코드 2 회차(같은 스레드) | P1: 날이 낮아져도 통과(윗면 상승만 봄); 오른 날 NaN 이 공용 함수에서 유효 구성으로 통과. P2: 들기 전 최소에 차축 기준 요의 `L(1 − cos)` 빠짐(3°·1.29 m 에서 1.77 mm); 시험 기록의 선을 오늘 선·물리 한계와 대조하지 않음; 수치 있는 `stuck`·`fork_unknown` 도 `lateral_fits` 통과. P3: 한 날만 이동·좌우 뒤집힘 시험 | 모두 반영: 윗면 양방향 1 mm; `checked_blades`; `axle_yaw_shortening_m`(차체 모형 `read_chassis_reference_m`); `depth_line_short`·`depth_line_unreachable`; 걸린 면이면 `m_eff` 없음, `lateral_fits` 는 `ready` 필요; 한 날 시험 추가, 뒤집힘은 `ValueError` 시험 |
| Codex P8a-2b 코드 3 회차(같은 스레드) | P2: 시험 선 대조가 모형 도구에만 있어 `lateral_fits` 하나만 묻는 P5b 관문을 통과; 행 12b 가 날 끝에서 정지 오차를 재면 `L(1 − cos)` 이중 계산; 윗면 변화와 승강 차이를 따로 비교해 실제 높이 차가 허용을 넘어도 통과. P3: 파서가 겹친 날을 받음 | 모두 반영: `judge(required_line_m=, forward_limit_m=)` 로 공용 판정에; `stop_reference`(기본 `fork_tip`, `rear_axle` 일 때만 L 항); 실제 높이(윗면 + 승강) 대조; 파서가 `checked_blades` |
| Codex P8a-2b 코드 4 회차(같은 스레드) | P2: 날 끝 정지 오차가 빈 시험선에 없던 팔레트 배치 요의 투영을 포함한다고 봄(5°·19 mm 에서 149.71 mm 인데 통과); 비대칭 포크에서 '날 끝 중앙'이 두 날 끝 중심의 중점이면 모서리 보정 부족; 실제 SLAM 으로 돈 행 12b 의 외부 정지 오차에 SLAM along 을 다시 더함 | 모두 반영: 날 끝 평면 깊이를 `cos(요)` 로 팔레트 축에 투영; 측정점을 차체 중심선 위 날 끝 평면으로 정의(행 12b·도구 문서); `fork_tip` 이면 `slam_along_m` 을 더하지 않음, `rear_axle` 이면 정지 잔차 + SLAM |
| Codex P8a-2b 코드 5 회차(같은 스레드) | P1: 배치 요와 횡 편차가 함께 있으면 횡 편차 × sin(요) 만큼 깊이가 바뀌는데 빠져 시험 깊이를 넘겨도 `ready`(210.39 > 210 mm; 반대쪽 149.53 < 150 mm). P2: 행 12b 의 외부 횡 실측에 SLAM 횡을 다시 더함 | 반영: 횡 상한(앞면 틈 여유와 시험 m_eff 상한 중 큰 값) × sin(요) 를 깊이 상·하한과 공용 도달 깊이(필수 인자 `lateral_offset_m`)에; `--error-reference` 로 이름을 바꾸고 `fork_tip` 이면 `slam_lateral_m` 을 더하지 않음 |
| Codex P8a-2b 코드 6 회차(같은 스레드) | P1: 예산이 오차를 앞면 평면으로 옮기지 않음(뒤 차축 1.11 m 뒤·요 1° 면 19.4 mm 가 m_eff 12 mm 를 넘는데 통과). P2: 시험 m_eff 가 앞면 틈보다 크면 관문이 더 큰 횡 편차를 통과시키는데 깊이 선은 앞면 틈으로 그음. P3: 횡 상한을 max(앞면 틈, m_eff) 로 잡아 시험 뒤에도 앞면 틈이 남음 | 반영: 예산에 `to_face_m`(측정점→앞면 거리 × tan 요); 횡 상한은 시험이 있으면 m_eff, 없으면 앞면 틈; 깊이 선을 같은 상한으로(`lateral_bound_m`); `max_reach_m` 문서에 P5b 가 넘길 값 |
| Codex P8a-2b 코드 7 회차(같은 스레드) | 새 P1 없음. P2: 앞면까지 환산 거리가 명목 삽입 깊이에 고정돼 정지 오차 경계에서 P5b 와 판정이 갈림(목표 180·실제 200 mm·요 3°·m_eff 21.5 mm 에서 도구 `ready`, `lateral_fits` 거부); P5b 호출 계약에서 부호 있는 오프셋에 예산을 더하면 상한이 줄어듦 | 반영: 환산 거리 = 삽입 ± 길이 방향 오차(먼 쪽), 그 오차를 모르면 예산 `missing`; `max_reach_m` 문서·설계 문서에 `|앞면 오프셋| + 남은 예산` |
| Codex P8a-2b 코드 8 회차(같은 스레드) | 7 회차 두 건 닫힘, 새 P1 없음. P2: `rear_axle` 예산이 정지점 거리(1.11 m)만 써서 삽입 시작(차축이 앞면 1.39 m 뒤)을 덮지 못함 — 요 0.5°·m_eff 12 mm 에서 도구 `ready`, 시작점 앞면 오프셋만 12.13 mm | 반영: 환산 거리를 관문이 걸리는 삽입 구간 전체의 최대로(`approach_gap`, 기본은 임무 기하), `to_face_distance_m` 보고 |
| Codex P8a-2b 코드 9 회차(같은 스레드) | 8 회차 닫힘, 새 P1 없음. P2: 접근 추종기가 8 mm 덜 온 자세를 `arrived` 로 보고 삽입으로 넘어가는데 시작 거리에 빠짐(요 0.5°·m_eff 14.1 mm 에서 명목 1.390 m 로 `ready`, 실제 1.398 m 에서 14.14 mm 로 거부) | 반영: 시작 간격에 `approach_arrive`(기본 0.008, 임무 코어 추종기 허용과 같은지 시험으로 고정) |
| Codex P8a-2b 코드 10 회차(같은 스레드) | 9 회차 닫힘, 새 P1 없음. P2: 시작점의 횡(평면 8 mm 안 횡 7 mm)·요(접근 0.02 rad) 도착 허용이 예산에 없음(측정 요 0.5°·m_eff 20 mm 에서 도착 요 0.019 rad 가 30.65 mm 요구); 길이 방향 배치 허용이 시작 거리에 없음(배치 20 mm·m_eff 14.2 mm 에서 1.410 m 로 거부) | 반영: 시작 거리에 길이 방향 오차; 첫 삽입 송신이 실제 자세를 `lateral_fits` 로 판정(P5b, 거부 `insert_start_misaligned`)하고 모형 도구는 `start_check`(남는 도착 요·추종기 허용 적합 여부)를 보고, 도착 요 허용 축소는 P5b 로 |
| Codex P8a-2b 코드 11 회차(같은 스레드) | 10 회차 P2-2 닫힘, P2-1 방향(정보 보고 + P5b 런타임 관문) 타당, 새 P1 없음. P2: `start_check` 가 부호 있는 배치 요를 빼서 −1° 가 여유를 늘림; `ready` 인데 P5b 가 쓸 도착 요 상한이 없을 수 있음(SLAM 횡 없음·배치 허용 전부 사용); 추종기 요가 SLAM 추정인데 SLAM 요 오차가 빠짐 | 반영: 배치 요 절댓값; 오차 키 `slam_heading_deg` 를 시작 여유에서 뺌(없으면 missing); 채택 배치 횡 `place_lateral_m` 으로 시작 여유를 결속, 초과는 불가; P5b 는 D7 확정 때 채택값으로 다시 계산한 유효 상한만 결속하고 없거나 0 이하면 확정 거부 |
| Codex P8a-2b 코드 12 회차(같은 스레드) | 11 회차 세 건 닫힘, 새 P1 없음. 계획 P2: 첫 송신의 SLAM 요 보정을 `오차 × 거리` 로 더하면 경계에서 작음(0.015 + 0.010 rad 에서 42.4967 대 42.5033 mm); 행 12b 가 SLAM 횡·요 오차를 따로 내는 절차 없음 | 반영(계획 15087473): 첫 송신은 SLAM 요 오차를 각에 합친 뒤 앞면 환산·깊이 선 항(모형 도구의 시작 여유도 각에서 뺌); 행 12b 가 접근 도착 때 외부 참 자세와 같은 시각 SLAM 자세를 짝지어 `slam_lateral_m`·`slam_heading_deg` 기록 |
| Codex P8a-2b 코드 13 회차(같은 스레드) | 12 회차 닫힘, 새 P1 없음. 계획 P2: 첫 송신에 요 상한 한쪽만 부호 있는 앞면 환산에 넣으면 오프셋이 상쇄(−15 mm·−0.014 + 0.005 rad 에서 15.80 대 45.80 mm); 행 12b 의 짝이 원시 `odom` 이면 SLAM 보정 오차가 0 으로 기록 | 반영(계획 41e96204): 참 요 구간 양 끝마다 `lateral_fits`, 둘 다 통과; 틱 기록의 지도 좌표 `rear` 와 짝 |
| Codex P8a-2b 코드 14 회차(같은 스레드) | **새 P1/P2 없음** — 양 끝 검사는 판정식이 tan ψ 에 볼록이라 구간 전체를 덮음, `rear` 가 제어에 쓴 SLAM 보정 자세임을 로깅 코드로 확인 | 수렴(코드 e3b599aa, 계획 41e96204) |
