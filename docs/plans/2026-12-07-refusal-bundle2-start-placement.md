# 거부 전환 묶음 2 — 출발·배치 허용 (2026-12-07)

근거:
- 총괄 확정 사항(2026-12-05, Codex 교차검증 반영).
- 사용자 결정(2026-12-05). 사용자 지시는 "기준 미달이어도 끝까지 시도"다.
- 원칙: 정확도·품질 미달은 **경고 = 화면 한 줄 + 기록 한 줄**로 처리하고 진행한다. 새 확인 절차는 넣지 않는다. 멈추는 쪽 보호는 유지한다.

사용자 결정(Codex 의 '유지' 의견과 갈린 채 사용자가 정함, 8 절):
- `case_a:placement`, `path_refusal`(승인 통로 밖): 경고를 내고, 콘솔에 계획 경로를 보여 준 뒤 진행한다. 옆 사람이 멈출 수 있다.
- C5 lidar `mount_unmeasured`, C12 vehicle 키 `unmeasured`: 공칭값을 쓰고 경고·기록한 뒤 진행한다. 하드웨어 날에 줄자 실측값으로 바꾼다.

총괄 확정 사항 중 이 묶음 몫:
- `not_at_start`: 자세가 없으면 B(재시도·유지), 잔차만이면 A(경고).
- "정지 중 작은 드리프트는 경고(현재 자세로 경로 재검사)".
- S10 전제 중 정확도 근거 항목은 같은 원칙으로 처리한다.
- 경고 기록에 수치를 담는 배선을 넣는다. 지금 실차 `record(name, obj)` 는 name 만 남긴다.
- 게이트: 재생 게이트(runs29 29/29) + 운영 HIL.

겹침: 파이프라인 PR-c2 가 `_operating_submit_refusal` 을 나눠 `_operating_submit_place_refusal` 을 만든다. 또 `real_status.warnings` 와 `start_warnings(t)` 를 넣는다. 구현은 PR-c2 머지 뒤 main 에서 한다.

## 1. 범위

### 1.1 출발 잔차 (A, 유효 자세만)

"잔차"는 **유효한 자세가 있을 때** 테이프 출발점(`start_rear`)과의 거리·요가 `START_TOL`(0.10 m / 5°)을 넘는 것이다. 자세가 없는 경우의 동작은 지점마다 지금 그대로다.

| # | 지점 (main 6e5284dc) | 지금 | 바뀐 뒤 |
|---|---|---|---|
| 1 | `_attempt_judge`(공용 재측위). 추적기의 `applied` 보정과 같은 틱 오도메트리로 자세를 만든다 | 잔차 → `not_at_start` 시도 거부(C 재시도 confirm 예외) | 잔차는 시도를 막지 않는다. 수치를 시도에 보관하고, `_close_generation` 이 성공한 뒤 잠금 밖에서 `start_off_tape` 경고(where=`reloc`)를 낸다. 추적기 `applied` 없음 → `not_at_start` 유지. 세대·출처 검사(`relocalize_stale`·`_no_reply`·`_seeding`·`_layer`·시간 상한)는 그대로. C 재시도 예외는 그대로. 비운영 HIL 의 `start_pose` 우회도 그대로(`_off_start` 가 False) |
| 2 | 준비 머리 `_before_arm() and _off_mission_start(rear)` (4307) | A 잔차 → 미션 취소 `not_at_start`. 자세 없음은 지금도 통과 | A 잔차 → 경고(where=`prepare`) 후 진행. 자세 없음은 지금처럼 통과한다(ARM 이 막는다) |
| 3 | 운영 제출 판정 → PR-c2 의 `_operating_submit_place_refusal` | `case_a:start_unknown`(자세 없음) / `case_a:not_at_start` | `start_unknown` 유지. `not_at_start` → 경고(where=`submit`) 후 다음 검사로 계속 |
| 4 | ARM 쓰기 (5401) | `_rear_now is None` 또는 출발 밖 → `not_at_start` 알람 | 자세 없음은 알람 유지. A 잔차는 거부하지 않는다 |
| 5 | 첫 움직이는 DRIVE (5477) | A 잔차 → 알람. 자세 없음은 지금도 통과 | A 잔차는 거부하지 않는다. 자세 없음은 지금처럼 통과(ARM 이 막음). 그 대신 1.2 의 계획 시작 재검사를 여기서 한다 |

- 4·5 번은 쓰기 판정(`judge`) 안이다. `judge` 는 송신 잠금과 쓰기 마감 안에서 여러 번 불리고, 그 프레임이 끝내 안 나갈 수도 있다. 그래서 그 안에서는 `warn()` 을 부르지 않는다.
  - `judge` 는 수치만 틱 상태에 적는다. 키는 (미션 ID, 프레임 seq)이고 값에 where(`arm`·`first_drive`)를 담는다. 재판정과 폐기를 송신 결과로 구별한다.
  - 송신이 끝난 뒤 잠금 밖에서, 그 프레임이 **다 쓰였을 때만** `start_off_tape` 경고를 낸다. 제출·준비 때 9.5 cm 였다가 ARM 대기 중 11 cm 가 된 경우도 이렇게 한 줄 남는다.
  - 1.2 의 알람 수치도 같은 방식으로 적어 두고, 그 알람으로 프레임이 막혔을 때 낸다.
- 자세 출처는 지금 그 지점이 쓰는 것을 그대로 쓴다. 제출의 `slam_rear()` 는 출력이 닫힌 동안 SLAM 보정 없는 오도메트리를 줄 수 있다. 하지만 지금도 그 값으로 거부 판정을 했고, ARM 은 "그 회차의 실 SLAM processed 가 신선해야" 한다는 기존 조건(#623 결정 1)으로 따로 막힌다.
- SLAM 자세의 유효성(lost·warming_up 등)은 묶음 1 의 몫이다. 이 묶음은 그 판정을 바꾸지 않는다.

### 1.2 계획 시작 재검사 (새로 넣음, A 운영)

- 출발 검사가 경고로 바뀌면, 계획을 세운 자세와 첫 움직임 직전 자세가 다를 수 있다. 원인은 채택 뒤·ARM 뒤 밀림이다. D5 의 `operator_start_moved` 감시는 첫 ARM 까지만 본다.
- 채택 때 approach 의 첫 자세(계획을 요청한 뒤차축 자세)를 `_plan_start_rear` 로 고정한다.
- 첫 움직이는 DRIVE(5 번 지점)에서 지금 자세 `_rear_now` 와 `_plan_start_rear` 의 **평면 거리와 차체 요 차이**를 잰다. 상수 시간이라 송신 잠금 예산에 걸리지 않는다.
  - `path_deviation` 은 쓰지 않는다. 경로 전체에서 가장 가까운 선분을 고르므로 진행 방향 밀림을 못 잡는다(Codex 2회차 반례: 0.8 m 밀림이 0 m·0°). 801 점에서 7 ms 가 걸려 판정 예산 5 ms 를 넘는다.
- `START_TOL`(0.10 m / 5°) 안이면 그대로 간다. 추종기가 흡수하는 범위다.
- 밖이면 `not_at_plan_start` 알람을 낸다. 지금의 `not_at_start` 쓰기 거부와 같은 길(미션 종료)이다.
  - 수치 `{moved_m, yaw_deg, tol_m, tol_deg}` 는 그 프레임을 거부한 `gate` 판정 행에 붙인다. 틱의 최종 종료 문자열(부분 송신 재판정이면 `link_stuck` 일 수 있음)과는 따로 남는다.
  - 콘솔 재시도 문구는 기존 재무장 절차를 따른다.
  - 운용자가 다시 제출하면 그 자리의 자세에서 새로 계획한다. 이것이 "현재 자세로 경로 재검사"다. 결정의 B 분류(재시도)에 해당한다.
  - 테이프에서 벗어난 자리에서 처음부터 계획한 경우는 이 검사에 걸리지 않는다. 계획 시작이 곧 그 자리이기 때문이다.
- `_moved_for` 가 설정되면(첫 움직이는 DRIVE 가 다 쓰임) 이 검사는 끝난다. 지금 출발 검사가 끝나는 시점과 같다.

### 1.3 배치·통로

| # | 지점 | 지금 | 바뀐 뒤 |
|---|---|---|---|
| 6 | 제출의 `_operating_submit_refusal_of` 배치 검사 | `case_a:placement`·`case_a:placement_unset` 이면 그 자리에서 return | `case_a:placement`(허용치 밖) → `case_a_placement` 경고. **return 하지 않고 D5 깊이 소스·운용자 확인 검사를 계속한다.** `placement_unset`(제출 팔레트 자세 없음, 또는 승인 배치 없음)은 거부 유지 |
| 7 | `real_run._case_a_started`(채택) | 첫 사유로 `RealRequireFailed` | `rca.path_check` 가 **모든 단계를 끝까지** 본다. 거부(첫 거부 사유): `_missing`, `insert_reverse`, `approach_reverse_in_d5_lead`(아래). 그것이 없고 `_outside_corridor`·`approach_reverse` 만 있으면 `case_a_path` 경고 + `case_a_view` 를 채우고 진행한다 |

- **승인 배치 없음은 이 묶음에서 열지 않는다.** `check_pallet_pose` 가 없으면 `prepare_run` 과 코어 조립이 이미 `check_pallet_pose_unset` 으로 거부한다. `check_plan`(기준 경로·운반 시간 예산)과 C5 `scan_coverage` 결속도 그 자세를 쓴다. 그래서 채택 단계의 `placement_unset` 은 실제로 오지 않는 방어선이고, 그대로 둔다.
- **통로 안 접근 후진(`approach_reverse`)은 경고다**(총괄 2026-12-07, 9 절 질문의 답). 사용자 결정의 취지(승인 범위를 벗어나도 경로를 보여 주고 시도)와 같다. LiDAR 360° 장애물 정지와 옆 사람 STOP 은 그대로다.
  - 경고 수치에 후진 구간을 단계별로 적는다: `reverse_m`(후진 길이 합).
  - 콘솔 지도는 후진 구간을 따로 표시한다(4 절).
  - Codex 는 1회차에서 결정 문구("승인 통로 밖")만 근거로 거부 유지를 권했다. 총괄 답에 따라 경고로 간다(8 절).
- **삽입 후진(`insert_reverse`)은 구조 거부로 남긴다**(Codex 3회차 P2-1).
  - 정상 플래너는 insert 를 항상 방향 +1 직선으로 만든다(`pallet_mission` 2068).
  - 삽입 중 화물 기록은 깊이가 늘 때만 점을 더하고(`cargo` 115), 현장 복구는 그 기록을 깊이 역순으로 따라간다. 삽입 끝 검사도 채택 경로의 끝 자세를 믿는다.
  - 그래서 insert 후진은 포켓 추종·승강 전 검사·복구 계약이 전제하지 않는 경로다. 멈추는 쪽 구조 판정으로 둔다.
- **D5 면제 구간 안의 후진은 구조 거부다**(`case_a:approach_reverse_in_d5_lead`, Codex 3회차 P2-2).
  - 포켓 첫 프레임 정지와 D5 면제(깊이 소스가 없는 우회에서는 면제 영역 안의 검사가 늘 `ok`)는 approach 의 남은 길이가 `alignment_straight_m + KNOWN_FRAME_LEAD_M`(0.20 m) 이하가 되면 열린다(`core._known_first_frame`). 이 조건은 마지막 후진 구간이 끝났는지 보지 않는다.
  - 그래서 approach 의 마지막 `alignment_straight_m + KNOWN_FRAME_LEAD_M` 안에 후진 구간이 하나라도 있으면 채택을 거부한다. 면제가 열린 뒤 후진을 재개하는 경로를 막는 결속이다.
  - 거리 규칙: `directions[i] < 0` 인 구간의 끝 샘플 `i` 부터 approach 끝까지의 **샘플 간 평면 거리 누적합**이 `alignment_straight_m + KNOWN_FRAME_LEAD_M` **이하**면 거부한다. 추종기의 `remaining_to_goal_m()` 과 같은 측정이다. 플래너의 `length_m`(원호 길이)은 쓰지 않는다.
  - 추종기 진행량은 현재 기어 구간 끝에서 멈추므로, 마지막 후진 끝에서 남은 길이가 문턱보다 크면 후진 중에는 첫 프레임 정지 조건에 들어가지 않는다(Codex 4회차 확인).
  - 코어는 고치지 않는다(면제 조건을 바꾸면 모든 장면의 정지 위치가 바뀐다). 값은 `prep.geometry.alignment_straight_m` 과 `MissionCore.KNOWN_FRAME_LEAD_M` 을 그대로 읽는다.
- **후진 커버리지의 증거 범위**(Codex 3회차 P2-3):
  - C5 `scan_coverage` 결속은 장착 설정 해시와 테이프 기준 통로만 담는다. 기어 방향이나 회전하는 차체의 정지 궤적은 담지 않는다. 그래서 후진 커버리지를 증명하지 않는다.
  - 후진 중 보호는 런타임 층이 맡는다. 층은 지금 기어 구간과 방향을 읽고 그 방향의 허가를 계산한다(`real_loop` 2701 `leg_ahead`). 후방이 점유되었거나 관측되지 않으면 비영 후진을 내지 않는다.
  - Standard 모드 현장 절차(2026-12-07 계획 87 행)에 후방 FREE 확인이 이미 있다.
  - 운영 명세(2026-11-26 177 행)의 전진 전용 조항은 S10 승인 범위의 설명으로 남는다. 이 묶음 뒤로는 그 범위 밖의 접근 후진이 경고와 함께 운영에서 돈다. 그 근거는 위 런타임 층과 옆 사람 STOP 이다.
- **단계 없음(`_missing`)은 실제로는 코어가 먼저 막는다.** 채택에서는 추적기 생성이 `started` 훅보다 먼저라, 단계 누락은 그 전에 예외로 끝날 수 있다. `path_check` 의 `_missing` 은 그 뒤의 방어선이다. 시험은 순수 함수에서 "통로 밖 + 뒤 단계 누락"이 거부가 되는 것을 고정한다.

### 1.4 S10 전제 (조립)

| # | 항목 | 지금 | 바뀐 뒤 |
|---|---|---|---|
| 8 | C5 `mount_unmeasured` | 조립 거부 | `operating_warnings(f)` 로 옮긴다. 공칭 마운트(`lidar.yaml mount.xyz`·`yaw_deg`)는 이미 5a·5b 경로로 층·SLAM 이 쓰고 있다 |
| 9 | C12 vehicle 정확도 키 `measured: false` | `:unmeasured` 조립 거부 | 정확도 키 여섯 개는 경고: `wheel_counts.left`·`wheel_counts.right`·`wheel_radius`·`steering_map`·`wheel_rate_limit`·`steering_control`. **`provenance_missing` 은 거부 유지**(원문 범위 밖이고, 차량 로더도 조립 전에 거부한다) |

- 경고의 수치는 원시 YAML(`wheel_radius: null`)이 아니라 **실행이 실제로 쓰는 값**이다. `prep.vehicle` 에서 읽는다: 바퀴 반지름(공칭이면 차체 모델 값), 카운트, 조향 한계, 속도 상한, 조향 제어 값.

### 1.5 기록 배선

| # | 지점 | 바뀐 뒤 |
|---|---|---|
| 10 | `real_run` RealHooks `record=lambda name, obj: …` (1784) | 행 `{"t": "record", "name", "obj"}`. `obj` 는 `_record_obj(obj)` 로 만든다: JSON 기본형(숫자·문자열·bool·None·list·dict)은 그대로 두고, 그 밖은 `str`. 깊이 4, 리스트 64 개, 문자열 1024 자에서 자르고 잘렸으면 `truncated: true`. 직렬화한 행이 8 KiB 를 넘으면 `{"truncated": true, "bytes": n}` 만 남긴다. 순환·예외는 `obj_error: <type>` |
| 11 | `tools/real_autonomy.py` preconditions 명령 | `record["warnings"]` 추가. 종료 코드는 refused 로만 정한다 |

## 2. 경고 형식과 도달 경로

### 2.1 루프 경고

`RealLoop.warn(t, kind, values, key)` 로 낸다. (미션, kind, key)당 한 번이다. PR-c2 뒤로는 `real_status.warnings` 로 콘솔에 보인다.

| kind | 수치 | key |
|---|---|---|
| `start_off_tape` | `{start_m, start_deg, tol_m, tol_deg, where}` | 미션당 한 번(key None, 처음 걸린 지점의 where). 재측위는 `("reloc", generation, attempt)`: 같은 세대의 앞 시도가 다른 이유로 실패해도 다음 시도의 경고가 묻히지 않는다 |
| `case_a_placement` | `{d_m, yaw_deg, tol_m, tol_deg, pallet_id}` | pallet_id |
| `case_a_path` | `{reasons, stage, max_off_m, half_m, reverse_m}`. `reverse_m` 은 원본 경로에서 `i ≥ 1` 인 후진 구간(`directions[i]` 는 `i−1 → i` 구간의 방향, `directions[0]` 은 복제값)의 길이를 approach 에서 합한 값 | None |
| `not_at_plan_start` | `{moved_m, yaw_deg, tol_m, tol_deg}` | None (알람과 같이 남는 기록) |
| `precondition_unmeasured` | `{precondition, file, key, applied}` | `(file, key)`: 항목마다 한 줄 |

- **제출 경고의 미션 ID**: 제출 판정은 `commands.apply()` 전에 돌고, 새 `mission_id` 는 수락 때 생긴다. 깊이 소스가 있으면 판정은 묶음의 첫 제출만 보지만, apply 는 첫 제출이 거부되면 다음 제출을 수락할 수 있다.
  - 그래서 판정 때 경고를 모아 두지 않는다. apply 뒤 **수락된 미션 자체**로 다시 계산한다.
    - 배치: 수락된 미션의 팔레트 자세로 `placement_check` 를 다시 돈다(순수 함수, 상수 시간).
    - 출발: 판정 때 쓴 자세(`_submit_rear`)로 잔차를 다시 잰다.
  - 그 결과를 새 미션 ID 와, 수락 레코드의 `request_id` 를 붙여 낸다.
  - 거부된 제출은 경고를 내지 않는다. 거부 사유가 이미 기록된다.
  - 시험: 첫 제출이 오래된 revision 으로 거부되고 둘째가 수락된 묶음 → 둘째의 배치 경고가 그 미션 ID 로 남는다.

### 2.2 조립 경고

`operating_warnings(f)` → `real_preconditions(prep, …)` 가 `prep.precondition_warnings` 에 담는다. 머리 행과 시작 줄은 조립보다 먼저 나가므로, 경로는 셋이다.
1. **기록**: `assembly_refusal` 이 판정한 직후 `events` 로 `{"t": "precondition_warnings", "warnings": [...]}` 한 행을 낸다. `assemble_run(prep, sources, events=record.put)` 에 이미 events 가 있다.
2. **CLI 화면**: `tools/real_autonomy.py` 에서 `assemble_run` 이 돌아온 뒤 `precondition_warning:<C>:<file>:<key>` 를 stderr 에 한 줄씩 쓴다. 지금 `run_warning_lines` 와 같은 형식이다.
3. **브라우저**: 조립 때 `loop.precondition_warnings` 를 넣는다.
   - `real_status.warnings` 는 최근 8 건이라 운행 중 밀려난다. 그래서 전제 패널에는 따로 넘긴다: `_preconditions_view` 가 `warned: [전체 항목]` 을 싣는다. 경고가 있는 C5·C12 는 `passed` 가 아니라 `warned` 로 보인다.
   - 프런트(`realpanel.js` 전제 행 표시)에 `warned` 분기를 넣는다("경고 — 공칭값"). 지금 렌더러는 모르는 상태를 `막힘` 으로 보이므로 이 분기가 없으면 틀리게 보인다. PR-c2 의 `start_warnings(t)` 첫머리, 운반 모드 검사보다 앞에서 각각 `warn(t, "precondition_unmeasured", {...})` 로 낸다. 그러면 `real_status.warnings` 에 오른다.

### 2.3 수치를 내는 순수 함수 (`real_case_a`)

- `placement_check(pallet_pose, check_pose) -> (reason | None, figures)`.
- `path_check(plan, segment) -> (refusals: list, warnings: list, figures)`. 모든 단계를 끝까지 본다. figures 는 가장 큰 통로 이탈과 그 단계다.
- 기존 `placement_refusal`·`path_refusal` 은 첫 사유만 돌려주는 얇은 포장으로 남긴다. 다른 호출자와 기존 시험이 그대로 쓴다.

## 3. B·C 출발 기준은 그대로

- B 의 `b_observe_rear`(START_TOL)와 C 의 핸드오프 정지 위치(D5_STILL)는 인식이 관측·판정한 기하에 묶여 있다. C 는 그 정지 위치에서 구역을 결속한다.
- 이 기준은 테이프 출발점의 정확도가 아니라 인식 결과의 전제다. 총괄 배정상 B·C 는 실차-인식 몫이다.
- `_off_mission_start` 의 B·C 분기와 제출 판정의 `b:not_at_start`·`c:not_at_start` 는 손대지 않는다.
- D5 영역(등록 팔레트에서 만든다), 선언 seed(테이프), F1(선언 완료의 출처)도 새 출발 자세로 바꾸지 않는다.

## 4. 콘솔 경로 표시

- 운영 A 미션이 채택되면(`_case_a_started`) 루프의 `case_a_view` 를 채운다. 통로 밖이 아니어도 채운다.
  - `poses`: approach + insert 자세 `[x, y, dir]`. 0.05 m 간격으로 솎되 시작점·끝점·기어 전환점과 각 방향 구간의 양 끝은 남기고, 최대 400 점. 5 cm 보다 짧은 후진 구간도 점선으로 남는다.
  - `corridor`: `[[x0, y0], [x1, y1]]`.
  - `half_m`, `breach`(경고 사유 목록 또는 null), `mission_id`, `adopted_s`.
- **발행 순서(보장 범위)**: `case_a_view` 가 바뀐 틱의 끝에 `real_status` 를 바로 발행한다. 기존 100 ms 주기를 기다리지 않는다. PR-c2 가 결과 수 변화 때 즉시 발행하는 조건에 "view 변경"을 더한다.
  - 보장하는 것은 **발행 순서**다: 경로를 담은 상태가 채널에 들어간 뒤에 첫 움직이는 DRIVE 가 나간다. 채택 틱에서 ARM 이 요청되더라도, 첫 움직이는 DRIVE 는 ARM 응답 뒤의 틱에서 나간다.
  - 서버 펌프·WebSocket 큐·브라우저 그리기를 거친 **화면 도달은 보장하지 않는다.** 화면 도달을 출발 조건으로 삼으면 확인 단계가 되므로, 새 확인 절차를 넣지 않는다는 원칙에 따라 넣지 않는다. 옆 사람의 STOP 이 그 뒤를 맡는다.
  - 관측점: `real_status` 는 `channels.put()` 으로 나가고 런 JSONL 에 상태 행으로 남지 않는다. 그래서 view 를 실은 상태를 넣을 때 기록 행 `{"t": "case_a_view_published", "mission_id", "mono_ns"}` 를 하나 낸다.
  - 운영 HIL 은 이 시각과 같은 미션의 첫 비영 DRIVE 첫 바이트 시각을 비교한다. 보고도 이 수준으로 한다.
- **수명**: 그 미션이 끝나거나 다른 미션이 시작되면 지운다. 채택 때의 경로임을 표시한다(콘솔 문구 "채택 때 경로").
  - 재계획 뒤에는 회색으로 흐리게 그린다. 루프가 `replanned_since: true` 를 붙인다.
- `map.js` 는 `bPreview` 와 같은 방식으로 그린다.
  - 통로는 점선 띠(폭 2 × half_m)다.
  - 경로는 선이다. breach 가 있으면 경고색, 없으면 기본 도로색이다.
  - 후진 구간(`dir < 0`)은 지금 `plan` 그리기처럼 주황 점선으로 겹쳐 그린다.
- `main.js` 의 모델 `caseAView` 는 `realStatus.case_a_view` 를 그대로 쓴다. `mission_id` 가 지금 활성 미션과 같을 때만 그린다. B 미리보기의 `confirmRegion` 조건은 쓰지 않는다.
- 새 버튼이나 확인 단계는 없다.
- 경고 문구 표(PR-c2 의 경고 목록 표시)에 kind 별 한국어 한 줄을 넣는다.
  - `case_a_path`: 사유별로 문구를 나눈다. 통로 밖 → "승인 통로 밖 경로 {max_off} cm — 스캔 커버리지 미확인, 지도에 표시". 후진 → "승인 경로에 없는 후진 {reverse} m — 지도에 점선 표시". 둘 다면 두 문구를 이어 쓴다.
  - `case_a_placement`: "팔레트가 승인 배치에서 {d} cm·{yaw}° 벗어남".
  - `start_off_tape`: "출발점에서 {d} cm·{yaw}° 벗어남".
  - `not_at_plan_start`: "계획 뒤 차가 움직임 — 다시 제출".
  - `precondition_unmeasured`: "{항목} 미측정 — 공칭값 사용".

## 5. 위험과 받아들이는 것

- **출발 잔차**: 출발 잔차를 받아들인다. 재측위가 다른 곳으로 수렴한 경우도, 잔차가 크면 경고로만 남는다.
  - 충돌 보호는 지도 자세가 아니라 실 스캔 층(차체 기준)에 있다. 그래서 정지 쪽은 그대로다.
  - 계획은 그 순간의 추정 자세에서 세운다. 경고 수치와 콘솔 경로로 옆 사람이 판단한다.
- **통로 밖**:
  - 승인 통로(`scan_coverage` 결속)는 커버리지를 확인한 곳이다. 그 밖은 커버리지가 확인되지 않았다.
  - 그 사실을 경고 문구에 적는다.
- **C5 공칭 마운트·C12 공칭값**: 층 투영, 오도메트리, 조향 정확도가 떨어진다. 결과 기록에 경고가 남는다.
  - **정지 쪽 계산에도 들어간다**(agy 지적, 코드 확인):
    - `EncoderSpeedParams` 는 `wheel_radius_m`·`counts_per_wheel_rev`·`steering.curvature_range` 로 안전 속도를 낸다.
    - 층의 투영과 곡률 여유도 `lidar.mount`·`steering.curvatures_inv_m` 를 쓴다.
    - 그래서 공칭값이 실물과 다르면 속도를 낮게 보고 정지 거리가 모자랄 수 있다.
  - 사용자 결정(공칭값 + 경고, 하드웨어 날 줄자 실측으로 교체)을 따른다. 이 사실은 9 절로 총괄에 올린다.
- **출발 잔차와 층 격자**:
  - 층 격자는 S10-A 구역을 "오도메트리 원점 = 테이프 출발점"으로 옮기고 1 m 여유(`HALL_MARGIN_M`)를 더해 만든다.
  - 차가 테이프에서 멀리 벗어나 있으면 구역의 일부가 격자 밖으로 나간다. 격자 밖은 FREE 가 아니므로 주행 허가가 나지 않는다.
  - 그래서 사각이 아니라 그 가장자리에서 멈추는 쪽으로 실패한다. 받아들인다.

## 6. 시험(먼저 작성)

- `test_real_loop_u3b1.py`:
  - 제출 판정:
    - 배치 밖 → 경고 + 수락. 경고는 새 미션 ID 와 `request_id` 를 담는다.
    - 출발 잔차 → 경고 + 수락.
    - 팔레트 자세 없음 → `case_a:placement_unset` 거부.
    - 출발 자세 없음 → `case_a:start_unknown` 거부.
    - 거부된 제출의 경고는 없다.
  - **배치 밖 + D5 미확인이 동시에** 있으면 → `operator_start:unconfirmed` 거부. 배치 경고가 D5 검사를 건너뛰지 않는다. 운용자 확인은 있지만 다른 팔레트·revision 에 묶인 경우로 시험해, 배치 검사 뒤의 **팔레트별 D5 결속 검사에 실제로 도달했는지** 고정한다.
  - 첫 제출이 오래된 revision 으로 거부되고 둘째가 수락 → 둘째의 배치 경고가 그 미션 ID·request_id 로 남는다.
  - 드리프트 시험(281–303): 테이프 잔차만이면 무장·주행 + `start_off_tape`.
  - 늦은 출발 경고는 두 경우로 나눈다. ARM 이 아직 쓰이지 않았거나 부분 송신 중에 넘으면 where=`arm`. ARM 이 다 쓰인 뒤 응답을 기다리는 동안 넘으면 where=`first_drive`. 둘 다 그 프레임이 다 쓰인 뒤 한 줄이다.
  - 자세 없음 시험(ARM) → `not_at_start` 유지.
  - **채택 뒤 밀림** → 첫 DRIVE 에서 `not_at_plan_start`. 경우: 옆으로 밀림, **진행 방향으로 밀림**, **제자리 요 변화**. 테이프에서 벗어난 자리에서 처음부터 계획 → 주행. `start_rear` 를 옮기지 않고 `_rear_now` 를 옮겨 재현한다.
  - 부분 송신 재판정에서 `not_at_plan_start` 가 나면 수치가 거부한 프레임의 `gate` 행에 남는다.
  - `_case_a_started`:
    - 통로 밖 → 예외 없음 + `case_a_path` 경고 + `case_a_view.breach`.
    - 접근 후진 → 예외 없음 + `case_a_path` 경고(`reverse_m`) + `case_a_view.breach`.
    - 통로 밖 + 접근 후진 → 경고 하나에 두 사유.
    - 삽입 후진 → 거부.
    - approach 끝 `alignment_straight_m + 0.20 m` 안의 후진 → `approach_reverse_in_d5_lead` 거부. 곡선 경로에서 경계 바로 안·같음(거부)·바로 밖(경고)을 시험한다.
  - 실제 채택 흐름의 d5_lead 거부 하나: 그 미션이 `approach_reverse_in_d5_lead` 로 끝나고 ARM·비영 DRIVE·D5 면제·`case_a_view_published` 가 생기지 않는다.
    - `reverse_m` 은 `i ≥ 1` 구간만 센다. 4 cm 후진 구간이 지도 축약에 남는다.
    - `_missing` → 거부.
    - 통로 밖 + 뒤 단계 누락 → 거부.
- `test_real_case_a.py`(또는 u3b1 안): `path_check` 가 모든 단계를 끝까지 보고, 거부·경고·최대 이탈을 낸다. 기존 포장의 첫 사유는 그대로다.
- `test_real_loop_relocalize.py`:
  - 잔차 시도는 성립 + 경고. 경고는 `_close_generation` 이 끝난 뒤 잠금 밖에서 낸다(수치는 시도에 보관).
  - 같은 세대에서 첫 시도는 커밋 실패(층 대기·STOP), 둘째는 성공 → 경고는 둘째 시도의 것 한 줄.
  - 추적기 `applied` 없음 → `not_at_start`.
  - C 재시도 예외, 비운영 `start_pose` 우회는 그대로.
- `test_real_loop_b_mission.py`·`test_real_loop_c_mission.py`: B·C 출발 거부는 그대로.
- `test_real_preconditions.py`:
  - `mount_unmeasured`·정확도 키 여섯 개의 `measured: false` 는 거부에 없고 `operating_warnings` 에 있다(실제 적용값 포함).
  - `encoder_jump_limit` 미측정, `provenance_missing`, C13, 결속 불일치는 거부로 남는다.
- `test_real_run.py`:
  - record 행에 obj: 숫자 보존, 자름, 8 KiB 상한, 순환 → `obj_error`.
  - 조립 뒤 `precondition_warnings` 기록 행.
- `test_real_autonomy_tool.py`: preconditions 명령의 warnings 와 종료 코드. `run_real` 경로의 stderr 줄.
- 콘솔(`tests/unit/console/`): `case_a_view` 를 활성 미션일 때만 그린다. 문구 표에 다섯 kind 가 있다.
- 통합(운영 HIL, `test_real_run_operating*.py`):
  1. 통로 밖 계획이 경고와 함께 끝까지 간다. `case_a_view_published` 시각이 첫 움직이는 DRIVE 첫 바이트보다 먼저다.
  1b. 접근 후진 계획(같은 실행을 함께 써도 됨): 실제 후진 DRIVE 가 나간다. 기어 전환 때 정지한다. 후방 점유·미관측이면 비영 후진이 나가지 않는다.
  2. 출발 잔차만 → 진행. 자세 없음 → ARM 거부.
  3. 배치 경고 + D5 미확인 → 거부.
  4. 조립 경고가 기록 행·stderr·`real_status.warnings`·전제 패널 `warned` 네 곳에 도달한다. C5 와 C12 여러 키가 동시에 경고인 경우.

## 7. 순서

1. 이 계획을 Codex 가 검토한다. 독립 검토 3회: 원자료 재확인, Codex 적대적 검토, agy "적히지 않은 전제".
2. PR-c2 머지를 기다린 뒤 main 에서 브랜치를 다시 맞춘다.
3. 시험 → 구현 → 파일 단위 확인(ws1).
4. Codex 구현 검토를 "새 P1/P2 없음"까지 받는다.
5. runs29 재생 게이트 29/29, 운영 HIL, ws1 전체 pytest 한 번(인자 없음).
6. PR → 머지 → 총괄 보고와 정리 목록.

## 8. 자체 검토

**사용자 결정과 Codex 유지 의견(2026-12-05)**:
- 사용자는 배치·통로 밖과 C5·C12 미측정을 경고로 정했다.
- Codex 는 교차검증 때 이 항목들의 거부 유지를 권했다. 근거: 커버리지·보정 미확인 상태의 실차 주행.
- 사용자 결정을 따르고, 그 위험을 5 절과 콘솔 문구에 적는다.

**원자료 재확인(Claude, 2026-12-07)**:
- `start_rear` 를 쓰는 곳은 다섯 가지다.
  - 출발 검사(1–5).
  - 재측위 선언 seed(`_declare_apply`): 테이프 출발점의 base 자세에 seed 를 놓는다.
  - `no_start_pose` 준비 판정.
  - `freeze_submit` 기록.
  - 운영 SLAM 소스의 시작 자세, 테이프 기준 통로(`rca.corridor`), 오도메트리 격자 범위(`_odom_bounds`).
  - 운영 A 의 복귀 목표는 `start_rear` 가 아니라 `cfg.wait_pose` 다(Codex 2회차 P3 로 바로잡음).
- A 의 계획은 `known_pallet_request(t, rear, …)` 로 **그 순간의 자세**에서 세운다. 그래서 잔차를 받아도 경로가 테이프 출발점에 묶이지 않는다.
- 선언 seed 는 차가 테이프 위에 있다고 가정한다. 잔차가 크면 그 seed 가 틀린 것이다. 그 뒤 판정(1번)은 SLAM 의 보정 결과를 테이프와 비교한다. 이 잔차도 경고로 바뀐다(5 절의 받아들이는 위험).

**Codex 계획 1회차(P1 0, P2 7, P3 3) → 처리**:
- P2-1 승인 배치 없음은 조립에서 이미 거부되어 미션에 오지 않음 → 열지 않음. `placement_unset` 거부 유지(1.3).
- P2-2 첫 사유만 보면 뒤의 구조 거부·D5 검사가 가려짐 → `path_check` 가 끝까지 봄. 제출은 배치 경고 뒤 D5 검사를 계속함. 동시 발생 시험을 넣음(1.3, 6).
- P2-3 준비·첫 DRIVE 의 A 자세 없음은 지금도 별도 거부가 없음 → "유효 자세의 잔차만 경고, 자세 없음 동작은 그대로"로 지점별 명시. 재측위 세대·출처, C 재시도, 비운영 우회, B·C 고정(1.1).
- P2-4 계획 뒤 밀림 → 1.2 계획 시작 재검사(`not_at_plan_start`, 재제출로 현재 자세에서 재계획). 밀림 시험은 `_rear_now` 를 옮겨 재현.
- P2-5 통로 안 후진 → 9 절 질문으로 총괄에 올림. 총괄 답(2026-12-07): 경고 + 지도에 후진 구간 표시로 진행. **Codex 의견(결정 문구대로 거부 유지)과 갈린 채 총괄 결정을 따른다.** 콘솔 문구는 후진과 통로 밖을 나눈다.
- P2-6 조립 경고가 머리 행·시작 줄 뒤에 생김 → 기록 행·stderr·`start_warnings` 세 경로(2.2). `provenance_missing` 거부 유지. 수치는 실제 적용값.
- P2-7 경로 표시가 주행보다 늦을 수 있음 → view 변경 때 즉시 발행, 운영 HIL 에서 순서 확인. `mission_id` 로 연결(4).
- P3 제출 경고 ID → 수락 뒤 새 미션 ID 로 냄(2.1). record obj 크기 계약(1.5). 경로 솎기에서 전환점 보존, 수명·재계획 표시(4).

**Codex 계획 2회차(P1 0, P2 5, P3 3) → 처리**:
- P2-1 `path_deviation` 은 진행 방향 밀림을 못 잡고 느림 → 채택 때 approach 첫 자세를 고정하고 평면 거리·요로 비교(1.2).
- P2-2 ARM·첫 DRIVE 에서 처음 넘으면 경고가 없음 → `judge` 는 수치만 적고, 프레임이 다 쓰인 뒤 잠금 밖에서 경고(1.1).
- P2-3 수락된 제출이 판정된 것이라는 보장 → apply 뒤 수락된 미션 자체로 다시 계산(2.1). 거부 뒤 수락 시험, 팔레트별 D5 결속 도달 시험.
- P2-4 화면 표시 순서 → 보장 범위를 발행 순서로 명시, 화면 도달은 확인 절차 금지 원칙으로 보장하지 않음(4).
- P2-5 조립 경고 여러 건 → 항목별 key, 전제 패널에 전체 목록 `warned`, 프런트 `warned` 분기(2.2).
- P3 `not_at_plan_start` 수치를 거부한 프레임의 gate 행에 붙임. 재측위 경고는 세대 닫기 성공 뒤. 8 절의 복귀 기준 정정.

**Codex 계획 3회차(P1 0, P2 3, P3 3) → 처리**:
- P2-1 접근 후진 허용이 insert 후진까지 엶 → `insert_reverse` 구조 거부 유지(1.3). 총괄 답(통로 안 후진 경고)은 접근 후진에 적용한다. 이 해석은 총괄 보고에 적는다.
- P2-2 D5 면제가 열린 뒤 후진 재개 가능 → approach 끝 `alignment_straight_m + 0.20 m` 안의 후진을 채택 단계에서 구조 거부(1.3). 코어 면제 조건은 바꾸지 않음.
- P2-3 C5 결속은 후진 커버리지를 증명하지 않음 → 증거 범위를 1.3 에 적음(런타임 층의 기어 방향 허가, 현장 후방 FREE 확인, 옆 사람 STOP). 운영 HIL 에 실제 후진 DRIVE·기어 전환 정지·후방 점유 시 억제를 넣음(6).
- P3 `reverse_m`·지도 축약의 구간 규약, 늦은 경고 where 를 arm·first_drive 로 나누고 (미션, seq)로 연결, 발행 순서 관측점(`case_a_view_published` 기록 행).

**Codex 계획 4회차: 새 P1/P2 없음(수렴).** P3 두 건(거리 규칙과 등호, 실제 채택 흐름 시험)을 1.3·6 에 넣었다. 채택 거부는 경로·추종기 설치 뒤 `live_mission_start` 에서 나므로 채택·접근 진입·ARM 전에 끝나고, 다음 채택이 다시 설치한다(코어·플래너 변경 없음).

**agy 독립 검토("적히지 않은 전제", Gemini 4 Neon High) → 처리**:
- 1(높음) C12 값·마운트가 정지 쪽 계산(SafetySpeed·층 투영)에 들어감 → 코드로 확인. 사용자 결정을 유지하고 5 절에 적음. 9 절 질문으로 올림.
- 2(높음) 경로 표시가 ARM·첫 DRIVE 보다 늦을 수 있음 → Codex P2-7 과 같은 처리(즉시 발행, HIL 순서 확인).
- 3(높음) 테이프에서 멀면 층 격자 밖 → 확인 결과 격자 밖은 허가 실패(멈춤)라 사각이 아님. 5 절에 적음.
- 4(높음) 계획 뒤 SLAM 점프·밀림 → 1.2 계획 시작 재검사. 깊이 소스가 있어도 적용된다.
- 5(높음) 첫 사유 반환이 `_missing` 을 가림 → Codex P2-2 와 같은 처리.
- 6(높음) 경고 중복 억제로 묻힘·오귀속 → 제출은 수락 뒤 미션 ID. 재측위 key 에 attempt 를 넣음. `start_off_tape` 는 미션당 한 번(2.1). `WARNINGS_KEPT` 8 은 PR-c2 의 표시 상한이고, 기록에는 다 남는다.
- 7(중간) 콘솔 전제 패널이 C5·C12 를 통과로 보임 → `warned` 로 보임(2.2).
- 8(중간) `judge` 안에서 `warn()` 을 부르면 안 됨, 첫 DRIVE 의 자세 없음 → 판정 안에서는 경고하지 않음. 자세 없음 동작은 그대로임을 명시(1.1).
- 9(중간) record obj 직렬화 비용 → 크기 계약과 틱 안 사본(1.5).
- 10(중간) 문구에 수치와 사유 구분 → 문구에 수치를 넣고 후진·통로 밖 문구를 나눔(4).

## 9. 총괄 질문과 답 (2026-12-07)

- 통로 안 후진도 경고로 바꿀지 → **경고 + 콘솔 지도에 후진 구간 표시로 진행.** LiDAR 360° 장애물 정지와 옆 사람 STOP 은 그대로다. Codex 의 유지 의견은 8 절에 적었다.
  - 적용 범위: 접근(approach) 후진이다. 삽입 후진과 D5 면제 구간 안의 후진은 구조 판정이라 거부로 남는다(1.3, Codex 3회차).
- C12 정확도 키와 C5 마운트가 정지 쪽 계산에도 쓰이는 점 → **공칭값 + 경고로 코드를 바꾸고, 하드웨어 날에는 자율 주행 전에 S2·S7·S8 측정을 먼저 한다**(측정값이 들어오면 경고가 사라진다). 공칭값 경로는 측정을 못 한 채 달리게 되는 경우를 위한 것이다.
