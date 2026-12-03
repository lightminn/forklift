# P8b-실차 + C(⑩) — 정지 관측 후보 작업자, B 접근 전용 등록, C 재등록 (2026-12-04)

계획 `docs/plans/2026-12-03-real-full-pipeline.md` 21판의 ⑩ 이다(0.2·0.3·3.12·5.1 행 0·7 절 ⑩ 줄, 33–34 회차 P1-1·P1-2). 판정 함수와 개발·판정 묶음은 ⑨ 설계(`docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md`)가 맡고, 이 문서는 그 함수를 실차 루프에 잇는 부분이다: 정지 구간, 카메라 프레임 소비, 후보, B 등록·접근 전용 채택, C 재등록, 두 경로의 C5 대조, A 대비 경로 전환.

담당: 실차-인식 세션(총괄 배정 2026-12-03). 선행: ⑤b(D435i 단일 소유·프레임 고리), ⑥, ⑨. 12 월 범위 밖(총괄 결정): 30 cm 면 인식, 운용자 후보 고르기 전용 화면, 움직이며 보는 제안, 삽입 중 추적(7e-2b). 1판(Codex 전).

## 0. 원칙

- **관측은 정지해서 한다.** B·C 프레임은 차가 멈춘 구간에서만 받고, 프레임의 취득 구간 전체가 그 정지 구간 안이어야 쓴다(계획 0.2). 계산 중 정지 구간이 끝나거나 SLAM 보정·재위치추정 세대·카메라 세대가 바뀌면 결과를 버린다.
- **두 미션으로 나눈다(1판 설계 선택, 5 절).** B 등록본은 '접근 전용 미션'(접근 끝 = C 관측 자세에서 끝남, 포크는 팔레트에 닿지 않음)만 연다. C 는 그 미션이 끝난 뒤 새 정지 구간에서 관측해 재등록하고, 기존 known-pallet 미션(확인 → ARM → 접근 → 삽입 …)을 새로 연다. 진행 중 목표 갱신·진행 중 등록 허용·접근 끝 삽입 보류 같은 새 미션 내부 전이를 만들지 않는다 — 33 회차 P1-1 이 짚은 세 막힘(첫 ARM 전 확인, 접근 끝 바로 `insert`, 진행 중 `pallet_register` 거부)을 바꾸지 않고 지난다.
- **확인 여섯 항목은 그대로**, 등록 일련번호와 범위(`approach`|`insert`)에 묶는다. B 등록본의 확인으로는 삽입 미션이 열리지 않는다.
- **판정은 ⑨ 의 운용 경로 판정 함수만 쓴다**(참 자세는 채점 전용, 운용 경로에는 없음).

## 1. 인터페이스(계획 0.3 과 같은 문장 — 바꿀 때는 실차-전체-파이프라인에 알린다)

- **후보·등록(⑩ → ⑧·⑥).** 후보 = (후보 ID, 지도 자세 x·y·요, 면 크기, 근거, 카메라 세대, SLAM 세대, 정지 구간 ID, 기한). 서버가 등록 때 세대·정지 구간·기한을 다시 대조한다. 등록본에는 `stage: B|C` 가 붙는다. B 등록본은 접근만 열고, 확인 범위는 '접근'이다. C 등록본은 삽입을 열고 B 등록본의 후속(같은 팔레트 번호, 새 일련번호)이다. 둘 다 기존 `operator_input` 등록 경로를 쓰고, `recognition_proposal` 은 근거 메타데이터로만 남긴다. 후보에 `face`(42|30 — 12 월엔 42 만 등록, 30 은 표시만; 서버가 대조)와 `pallet_format`(`bundled` 등)을 둔다. 42 cm 면은 180° 대칭이라 후보 요는 `recognition_range` 의 접근 방향 쪽 면으로 정규화해 낸다. C 등록본은 `parent_serial`(B 등록 일련번호)을 갖고, 개구 관통은 B 관측(1.5–2.0 m)이 입증하므로 parent B 후보의 근거(개구 확인 깊이)를 `recognition_proposal` 메타데이터로 싣는다(등록 칸 변화 없음), 정지 구간 ID 는 C 관측의 정지 구간이다. 서버는 C 등록 때 parent 가 아직 유효한 B 접근 전용 채택인지 대조한다. 정지 구간 판정과 ID 부여는 ⑩ 이 `real_loop` 안에서 맡는다(게이트 대상).
- **D7(⑩ → P5b/⑥ 의 예산 함수).** `recognition_c` = `lateral_m`·`along_m`·`yaw_rad` 와 `n_cells`·`cells_hash`·`source`·`judged_at`(`s10a.yaml` 의 D7 기록). 횡·깊이 판정은 P5b 와 같은 `fork_trial`·오차 예산 함수 하나(`bundled_pallet_model.py` 의 `lateral`·`longitudinal`). B 오차는 D7 에 넣지 않는다. B → C 탐색 창(위치·요 반폭)은 ⑨ 설정 `config/real/recognition_bundled.yaml` 의 `c_search_half_m`·`c_search_half_deg` 이고 하드웨어 날 전에 고정한다.
- **인식 집기 범위(⑧ 의 현장 목록 → ⑩).** `site.yaml` 픽업 항목의 `recognition_range`(중심 자세, 위치 폭, 요 폭, 접근 방향, 개정본, `entry_face: 42`). B 관측 정지 거리·C 정지 거리는 `recognition_bundled.yaml` 의 `b_observe_distance_m`(잠정 1.5)·`c_stop_distance_m`(잠정 0.8) — **렌즈에서 팔레트 앞면 중심까지 삽입 방향 거리**. ⑧ 의 C5 합집합 증거는 '범위 안 모든 자세 × (B 관측점 → C 정지점 → 삽입 종점)' 경로로 계산하고 두 거리 값이 바뀌면 개정본이 바뀐 것으로 본다. 차체 정지 자세는 장착 외참(`depth.yaml mount`)으로 낸다.
- **정지 구간(⑩).** 순수 모듈 `src/forklift_core/live/stop_window.py` 의 `StopWindowTracker`(`update(...)` → `stop_id` 또는 None, `covers(stop_id, t0, t1)`). `real_loop` 에는 틱의 update 한 줄과 후보 투입·등록 대조 호출만. ⑤ 의 '구간 안 연속 프레임 N 개' 호출은 같은 호스트 단조 시계.
- **카메라 단일 소유(⑤ → ⑩).** ⑤ 의 소유자가 프레임(깊이 Z16 + `depth_scale`, 깊이 내부 파라미터, 색 원본·내부 파라미터·깊이→색 외부 변환, 호스트 단조 취득 구간 [t0, t1], 장치 시각·시간 영역, 프레임 번호, `camera_generation`, 동시 스트림 프로필 지문, emitter 상태, 장착 보정 세대)를 낸다. 실차-전체-파이프라인 합의(2026-12-03): 창 토큰 = (`camera_generation`, `frame_gen`), 후보 요청은 토큰을 싣고, `real_loop` 는 `ring.commit_if_valid(token, now, commit)` 으로 원자적으로 적용한다(대기열에 들어간 뒤 카메라를 잃으면 등록 거부). `depth.yaml` 의 `mount.record {serial, sha12}`, `FrameWindow.mount_record` = 그 sha12.

## 2. 정지 구간 — `StopWindowTracker`

`real_loop._still` 이 이미 정지 구간을 정한다(명령 정산 `port.outstanding == settled`, 링크 신선, 속도 유효, 이동 프레임 MCU 기한 뒤 샘플의 `counts_still`, 승강 변화 ≤ `lift_still_m`, 오도메트리 연속, SLAM 신선; 구간마다 `_still_serial` 증가, `_span_moved` 로 구간 안 움직임이면 끊음 — `real_loop.py` 1602–1640). 같은 판정을 두 번 만들지 않는다. 트래커는 그 결과를 받아 **구간의 시각 기록과 무효화 사건**만 더한다:

- `update(now_ns, still_serial | None, slam_key, reloc_gen)` — `still_serial` 은 `_still` 이 참일 때의 번호, 아니면 None. `slam_key` = (SLAM epoch, 보정 세대 `core.obstacle["version"]`). 열린 구간의 `slam_key`·`reloc_gen` 이 바뀌면 그 구간을 그 시각에 닫고, 같은 `still_serial` 이 이어져도 새 `stop_id` 를 준다(구간 안 SLAM 보정은 지도 자세를 바꿈).
- `stop_id` = (세션 epoch, 증가 번호). 닫힌 구간은 [t_start, t_end], 열린 구간은 [t_start, now].
- `covers(stop_id, t0, t1)`: 그 구간이 **지금도 열려 있고** t_start ≤ t0 ≤ t1 ≤ now 일 때만 참. 닫힌 구간의 프레임은 쓰지 않는다(관측 결과를 적용할 때 차가 그 자리에 있어야 지도 자세가 맞음).
- 순수 모듈(시계·입출력 없음), 단위 시험으로 닫힘 사건 전부를 본다.

## 3. 후보 작업자 — 정지 관측

### 3.1 시작

운용자가 콘솔에서 `recognize`(stage `B`|`C`)를 보낸다. 서버는 이렇게 받는다: 리스 유효, 미션 없음(`accepted` … `recovering` 이 아님), 정지 구간 열림, `recognition_range` 가 있는 픽업 항목 지정, stage C 면 아래 5.1 의 parent 조건. 자동 시작은 12 월에 두지 않는다(운용자가 차를 관측 자리에 세운 뒤 누름).

### 3.2 입력 동결

요청을 받은 틱에 다음을 묶어 작업자에 넘긴다(그 뒤 바뀌어도 이 묶음으로 계산): `stop_id`, ⑤ 고리의 창 토큰, '구간 [t_start, now] 안에 취득 구간 전체가 든 연속 프레임 N 개'(B `n_b_frames` 10, C `n_c_frames` 15 — `recognition_bundled.yaml` decision), 그 구간의 SLAM 지도 자세(정지 구간이라 하나; 구간 안 표본 흩어짐이 `D5_STILL_M`·`D5_STILL_RAD` 안인지 확인), 장착 외참과 `mount_record`, 동봉 형상(`config/pallet_spec_bundled.yaml`, 해시), 설정 해시, `recognition_range`(개정본). 프레임이 N 개 모이지 않으면 기다리고, 기한(`observe_timeout_s`, 잠정 5 s) 안에 못 모이면 `frames_short` 로 끝낸다.

### 3.3 계산(틱 밖)

작업자 스레드가 프레임마다 ⑨ 의 `bundled_candidates(frame, spec, stage=…, b_openings_through=…, params=…)` 를 부르고 ⑨ 5 절의 결정 규칙(B: 묶음 5 cm/5°, 표 0.5 이상, 흩어짐; C: 3 cm/3°, 표 2/3 이상, 흩어짐, 모호 1/3)으로 후보를 낸다. 카메라 좌표 → 차체(장착 외참) → 지도(동결한 SLAM 자세). 요는 `recognition_range` 의 접근 방향 쪽으로 정규화(42 면 180° 대칭). 범위 대조: B 후보는 `recognition_range` 중심 ± `range_half`(⑨ 설정) 안, C 후보는 parent B 등록 자세 ± `c_search_half` 안만 남긴다(밖은 기록만). 처리 시간은 행 12·12b 의 부하 측정 대상(계획 0.2: 1.6 s).

### 3.4 적용

결과는 큐로 돌아오고 `real_loop` 가 틱에서 `ring.commit_if_valid(token, now, commit)` 안에서 적용한다. `commit` 은 다시 대조한다: `covers(stop_id, t0_first, t1_last)`, `reloc_gen`·`slam_key` 가 동결 때와 같음, `mount_record` 같음. 하나라도 어긋나면 버리고 사유(`stop_ended`·`camera_changed`·`slam_changed`·`mount_changed`)를 콘솔에 보인다. 남은 후보는 기한(`candidate_ttl_s`, 잠정 60 s)을 붙여 후보 표에 넣는다.

### 3.5 후보 기록

`{candidate_id, stage, pallet_id(지정한 픽업 항목), pose_map(x, y, yaw), face: 42, pallet_format: bundled, identity, reasons, evidence(⑨ 후보의 요약 — B: 개구별 관통 화소·덮음·관통 깊이, 날 자리 칸 수; C: 재료 채움·후퇴 대조·바닥 대조), parent_serial(C), camera_generation, frame_gen, slam_key, reloc_gen, stop_id, deadline_ns, mount_record, spec_hash, config_hash}`. 콘솔은 후보 표(ID·지도 위 표시·판정)를 보인다 — 전용 고르기 화면은 12 월 밖이므로 기존 지도 표시에 후보 자리와 ID 를 겹쳐 그리는 정도.

## 4. B 등록과 접근 전용 채택

### 4.1 등록

`pallet_register` 에 `candidate_id` 를 실어 보낸다(자세는 서버가 후보에서 읽음, 운용자가 친 자세는 받지 않음). 서버 대조(기존 거부 조건 — 미션 진행 중, 모르는 팔레트 — 에 더해):

| 사유 | 조건 |
|---|---|
| `candidate_unknown` / `candidate_expired` | 후보 표에 없음 / `deadline_ns` 지남 |
| `candidate_not_registrable` | `identity != confirmed_shape` 또는 `reasons` 비어 있지 않음(`spec_provisional` 포함 — 형상 실측 전에는 등록 불가) |
| `stop_changed` | 지금 정지 구간이 후보의 `stop_id` 가 아님(관측 뒤 움직였거나 보정됨) |
| `camera_changed` / `slam_changed` | 세대가 후보와 다름 |
| `face_not_42` | 12 월은 42 면만 |
| `outside_recognition_range` | 후보 자세가 `recognition_range` 밖(개정본 대조 포함) |

통과하면 `register_pallet(core, pid, pose)` 를 그대로 부르되 targets 의 `basis` 는 `recognition_b`(`operator_input` 경로, 출처만 다름), 등록본에 `stage: "B"`, `candidate_id`, `recognition_proposal`(후보 기록 전체)을 붙인다. 기존처럼 `register_serial` 증가, 이전 확인 무효(`registered`).

### 4.2 확인(접근 범위)

기존 여섯 항목 확인을 받는다. 결속 키를 `(pallet_id, targets_revision, reloc_gen)` 에서 **`(pallet_id, targets_revision, reloc_gen, register_serial, scope)`** 로 넓힌다(`scope` = 등록본 stage 가 B 면 `approach`, C 또는 운용자 지정 A 면 `insert`). `OperatorStart.ok_for`·`_d5_key`·`_d5_refusal` 이 같은 튜플을 쓰도록 바꾼다. 확인 문구 셋째 줄은 B·C 에서 '팔레트 <번호> 가 화면의 후보 자리에 있고 …'(계획 21판, 새 칸 없음).

### 4.3 제출·채택

제출이 B 등록본을 가리키면 미션 선택 `approach_only` 가 켜진다(운용자가 고르는 칸이 아니라 등록본 stage 로 정해짐):

- 계획: 기존 `known_pallet_request` 를 그대로 쓰되 미션 기하의 `approach_gap_m` 을 **C 관측 간격**으로 바꾼다: `gap_c = c_stop_distance_m − lens_to_fork_tip_m`(삽입 방향, 장착 외참과 차체 모형에서). 접근 끝에서 렌즈–앞면 거리가 `c_stop_distance_m` 이 된다. 정렬 직선(`alignment_straight_m`)은 그대로 — 접근 끝 앞의 곧은 구간이 C 관측의 요 오차를 줄인다.
- 계획 범위: 실차 설정은 `mission_stages == S10A_STAGES`(접근 … 귀환 여섯 단계)를 요구하므로(`real_autonomy.py` 511) 계획은 지금처럼 전 단계를 세우되, 주행하는 단계는 `approach` 하나다.
- 전이: `core.arrive` 의 `approach` 분기 맨 앞에서 `approach_only` 면 종료 단계 `approach_stopped` 로 넘긴다(`near_tracking_stop_at == "insert"` 의 `near_tracking_stopped` 와 같은 꼴, 결과 `approach_only_done`). 실차 루프는 `arrive()` 의 `stop` 을 읽지 않으므로(`real_loop.py` 2415–2419) 종료는 `complete` 와 같은 경로(`core.py` 816·834 의 종료 단계 처리, 명령 상태가 끝남으로 바뀌는 곳)에 `approach_stopped` 를 더해 낸다 — 정확한 자리와 바퀴 0·무장 해제 순서는 ⑩b 구현에서 기존 `complete` 를 따라 확인한다. 포크는 삽입 단계에 들어가지 않는다. 미션 종료 기록에 B `register_serial`·끝 자세·끝 시각을 남긴다(5.1 의 parent 대조 근거).
- 확인 소비: `scope == approach` 확인만 이 제출에 쓰이고, `approach_only` 가 아닌 제출에 `approach` 확인을 쓰면 `operator_start:scope`(제출 검사 `_operating_submit_refusal_of`).
- C5: 채택된 계획의 `approach` 경로 자세만 ⑧ 의 `recognition_range` 합집합 통로에 대조한다(주행하지 않는 뒤 단계는 대조하지 않음, 5.3). 지금의 사례 A 대조(`real_run.py` `_case_a_started`, `real_case_a.path_refusal` — 테이프 출발점에서 승인 배치의 삽입 끝까지 선분, 반폭 0.10 m)는 인식 등록본에는 쓰지 않는다.

## 5. C 관측·재등록·삽입

### 5.1 parent 조건(C 관측 시작과 C 등록 모두에서)

- 마지막 미션이 B 등록본(같은 `pallet_id`, `register_serial` = parent)의 `approach_only` 미션이고 결과가 `approach_only_done`.
- 그 미션 끝 뒤로 차가 움직이지 않았다: 미션 끝 시각 이후 정지 구간이 하나로 이어짐(`StopWindowTracker` 의 지금 구간 t_start ≤ 미션 끝 + `settle_s`), `reloc_gen`·`slam_key` 가 미션 끝과 같음. 운용자가 조금이라도 움직였으면 C 는 거부되고 B 부터 다시 한다(`parent_moved`).
- parent 뒤로 다른 등록이 없음(`register_serial` 가 parent 그대로).

### 5.2 등록

`pallet_register` 에 C `candidate_id`. 4.1 의 대조에 더해 `parent_invalid`(5.1), `outside_search_window`(parent B 자세 ± `c_search_half`), `d7_missing`(`s10a.yaml` 에 `recognition_c` 없음 — C 자세를 집기에 쓰려면 D7 예산이 있어야 함), `b_openings_unverified`(parent 후보의 개구 관통이 거짓, ⑨ 3.3). 통과하면 targets 갱신(`basis: recognition_c`), 등록본 `stage: "C"`, `parent_serial`, `recognition_proposal` = C 후보 기록 + parent B 후보의 개구 근거. `register_serial` 증가로 B 확인은 이미 소비·무효.

### 5.3 확인·제출·채택

- 새 정지 구간(=C 관측 구간이 이어지는 것)에서 기존 여섯 항목 확인, `scope: insert`, C `register_serial` 에 결속.
- 제출은 기존 known-pallet 미션 그대로(접근 → 삽입 → …). 계획기는 지금 자리(렌즈 0.8 m)에서 접근 끝(포크 끝 앞 0.10 m)까지를 계획한다 — 정렬 직선이 모자라면 사례 C(후진 뒤 진입)로 계획할 수 있고, 그것도 C5 대조를 받는다.
- 오차 예산: 채택 전에 P5b 의 `fork_trial`·오차 예산 함수(`lateral`·`longitudinal`)를 D7 `recognition_c` 항으로 불러 통과해야 한다(A 의 배치 허용 항과 따로).
- C5: 채택된 계획의 `approach`·`insert` 경로 자세를 `recognition_range` 합집합 통로에 대조한다. B·C 두 미션 경로를 각각 대조하는 것이 계획 33 회차 P1-2 의 '두 경로 C5 대조'다. 통로 증거와 결속은 ⑧ 이 정한다(`real_preconditions.py` 의 `scan_coverage` 결속에 `recognition_range` 개정본·두 거리 값이 더해짐 — ⑧ 설계와 같은 문장으로 맞춤).
- 삽입 끝은 기존 `_real_insert_end` 그대로(삽입 중 추적 없음).

## 6. A 대비 경로 전환

B 가 후보를 못 내거나(`no_candidate`), C 가 미확정·탐색 창 밖·D7 밖이면 운용자는 A(지도에서 자리를 찍고 줄자·바닥 표시로 놓기)로 간다. 전환은 새 등록(기존 `pose` 를 싣는 `pallet_register`, `basis: operator_input`, `stage` 없음 = A)이고 그 자체로 이전 인식 등록본과 확인을 무효로 한다. A 등록본의 확인 범위는 `insert`, 제출 검사는 지금 그대로(`placement_refusal` — 승인 배치 대비 0.10 m/5°). 인식 등록본에는 `placement_refusal` 을 적용하지 않는다(승인 배치가 아니라 `recognition_range` 와 C5 합집합 통로가 대신함).

## 7. 실패·폐기

| 사건 | 결과 |
|---|---|
| 관측 중 정지 구간 끝(움직임·SLAM 보정·재위치추정) | 결과 폐기 `stop_ended`/`slam_changed`, 다시 `recognize` |
| 카메라 재연결(`camera_generation` 증가) | 고리의 `commit_if_valid` 가 거부, `camera_changed` |
| 장착 보정이 바뀜 | `mount_changed`, 후보 표 비움 |
| 후보 기한 지남 | 등록 거부 `candidate_expired` |
| B 미션 중 정지·취소 | `approach_only_done` 아님 → C 불가, B 부터 |
| C 관측 전 차를 조금 옮김 | `parent_moved` → B 부터 |
| 링크 끊김·현장 복구 | 기존처럼 확인 무효, 후보 표 비움 |

## 8. 시험(먼저 씀)

- 단위 `tests/unit/live/test_stop_window.py`: 구간 열림·닫힘, SLAM 보정·재위치추정으로 닫힘, `covers` 는 열린 구간만, 경계 시각.
- 단위 `tests/unit/live/test_recognition_worker.py`: 입력 동결(동결 뒤 바뀐 SLAM 자세를 안 씀), 프레임 모자람 → `frames_short`, 적용 대조 넷 각각 폐기, 42 면 요 정규화, 범위 밖 후보 표시만, 운용 경로에 참 자세 없음(서명 검사).
- `real_loop` 리그(`tests/unit/live/real_loop_rig.py` 위): B 등록 거부 표 전부, 확인 범위 `approach` 로 `approach_only` 제출만 열림·`insert` 제출 거부, 접근 끝 `approach_stopped` 에서 포크 단계 없음, C 등록 parent 조건 셋, `parent_moved`, C 확인 `insert` 로 삽입 미션, A 전환이 인식 등록본을 무효로 함, 기존 운용자 등록 경로 회귀 없음.
- 재생 게이트(러너·임무 코어 변경이므로 필수), 운영 HIL(B 접근 전용 확인으로 접근이 열리고 C 등록본 확인 전에는 삽입이 거부됨), Isaac live smoke(조립 변경 — GPU 는 총괄에 먼저 물음).

## 9. PR 나눔

- ⑩a: `stop_window.py` + 후보 작업자(순수, ⑤b 고리 인터페이스는 가짜로) + 시험. 게이트 없음.
- ⑩b: `real_loop`·`core` 전이(등록 대조, 확인 범위, `approach_only`, C parent 대조), 콘솔 `recognize`·후보 표, 리그·HIL 시험, 재생 게이트·Isaac smoke. ⑤b·⑥·⑧ 중 먼저 들어간 것 뒤에 main 을 병합해 맞춘다.

## 10. 남는 위험

- 두 미션 사이 정지 구간이 이어져야 C 가 열린다. 운용자가 B 미션 끝에서 차를 건드리면 B 부터 다시 해야 한다(시간 비용, 안전 쪽).
- C 미션은 렌즈 0.8 m 자리에서 시작해 정렬 직선이 짧다. 계획기가 후진(사례 C)을 고르면 시간이 늘고 C5 통로가 그 후진을 덮어야 한다(⑧ 의 합집합 증거가 'C 정지점 → 삽입 종점' 경로를 포함).
- 후보 표시는 기존 지도 위 겹침뿐이다(전용 화면은 12 월 밖). 후보가 둘 이상이면 운용자가 ID 로 고른다.
- ⑨ 10 절의 판정 위험(포크 높이 깊은 곳의 막힘 등)은 그대로 이어진다.

## 11. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| (Codex 전) | | |
