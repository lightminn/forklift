# P8b-실차 + C(⑩) — 정지 관측 후보 작업자, B 접근 전용 등록, C 재등록 (2026-12-04)

계획 `docs/plans/2026-12-03-real-full-pipeline.md` 21판의 ⑩ 이다(0.2·0.3·3.12·5.1 행 0·7 절 ⑩ 줄, 33–34 회차 P1-1·P1-2). 판정 함수와 개발·판정 묶음은 ⑨ 설계(`docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md`)가 맡고, 이 문서는 그 함수를 실차 루프에 잇는 부분이다: 정지 구간, 카메라 프레임 소비, 후보, B 등록·접근 전용 미션, B → C 인계, C 재등록·삽입 미션, 출발 기준, 두 경로의 C5 대조, 승인 범위, A 대비 경로.

담당: 실차-인식 세션(총괄 배정 2026-12-03). 선행: ⑤b(D435i 단일 소유·프레임 고리), ⑥, ⑧(현장 목록의 `recognition_range`·B 관측 자리·C5 합집합 증거), ⑨. 12 월 범위 밖(총괄 결정): 30 cm 면 인식, 운용자 후보 고르기 전용 화면, 움직이며 보는 제안, 삽입 중 추적(7e-2b). 2판: Codex 1 회차(P1 5·P2 3·P3 1) 반영. 3판: Codex 2 회차(P1 4·P2 3)와 실차-전체-파이프라인 합의(2026-12-04) 반영. 4판: Codex 3 회차(P1 1·P2 3) 반영. 5판: Codex 4 회차(P1 1·P2 3) 반영. 6판: Codex 5 회차(P1 1) 반영. 7판: Codex 6 회차(P1 1) 반영. 8판: 새 스레드 독립 검토(적히지 않은 전제, P1 4·P2 2) 반영. 9판: 그 재검토(P1 1·P2 2) 반영, 13 절. 10판: ⑩b 배선 계획(`docs/plans/2026-12-04-p8b-real-b-wiring.md`)의 새 스레드 독립 검토에서 나온 설계 개정 셋 — 프레임 하한(3.2), 범위 기준점(3.3), 깊이 요 상한의 SLAM 요 오차(5.3). 11판(2026-12-05, 사용자 원칙 '기준 미달은 거부 말고 경고·기록 뒤 시도, 멈추는 쪽 보호만 유지', 총괄 배정): `d7_budget` 의 명목 예산 초과·`hold_budget`·`parent_moved` 를 경고·기록으로 고치고 날 간극·물리 판정은 유지(5.1·5.2·5.3·8 절, 파이프라인 거부 표 Codex 21–22 행 조건과 같음).

## 0. 원칙

- **관측은 정지해서 한다.** B·C 프레임은 차가 멈춘 구간에서만 받고, 프레임의 취득 구간 전체가 그 정지 구간 안이어야 쓴다(계획 0.2).
- **두 미션으로 나눈다.** B 등록본은 '접근 전용 미션'만 연다 — 접근 끝(렌즈–앞면 = `c_stop_distance_m`)에서 정상 종료하고 포크는 팔레트에 들어가지 않는다. C 는 그 미션이 끝나고 인계가 확정된 뒤(바퀴 0·명령 정산·AUTO 권한 해제·SLAM 해제) 관측·등록하고, 기존 known-pallet 미션(확인 → ARM → 접근 → 삽입 …)을 새로 연다. 한 미션 안에서 목표를 바꾸면 지금 코드의 막힘(첫 ARM 전 확인, `core.arrive` 접근 끝 바로 `insert` — `core.py` 603–644, 진행 중 `pallet_register` 거부 — `real_loop.py` 592–597, 준비 중 targets 개정의 `prepare:known:targets_changed`)을 모두 바꿔야 한다. 계획 21판의 'B 접근 전용 채택 → 접근 끝 정지·삽입 보류 → C 결과로 목표·경로·등록 일련번호 갱신 → 새 정지 확인 → 삽입'과 같은 효과다(Codex 1 회차: 양립).
- **인식 등록본은 그 관측이 살아 있는 동안만 유효하다.** 관측한 정지 구간이 끝나거나, 지도 보정·재위치추정·카메라·장착이 바뀌면 등록본은 확인·제출·준비·ARM·첫 구동 프레임 어디서든 거부된다(4.3).
- **확인 여섯 항목은 그대로**, 등록 일련번호와 범위(`approach`|`insert`)에 묶는다.
- **판정은 ⑨ 의 운용 경로 판정 함수(`judge_b`·`judge_c`)만 쓴다** — 하드웨어 날 재판정 도구(`recognition_rejudge.py operate`)와 같은 함수(참 자세 없음).

## 1. 인터페이스(계획 0.3 과 같은 문장 — 바꿀 때는 실차-전체-파이프라인에 알린다)

- **후보·등록(⑩ → ⑧·⑥).** 후보 = (후보 ID, 지도 자세 x·y·요, 면 크기, 근거, 카메라 세대, SLAM 세대, 정지 구간 ID, 기한). 서버가 등록 때 세대·정지 구간·기한을 다시 대조한다. 등록본에는 `stage: B|C` 가 붙는다. B 등록본은 접근만 열고, 확인 범위는 '접근'이다. C 등록본은 삽입을 열고 B 등록본의 후속(같은 팔레트 번호, 새 일련번호)이다. 둘 다 기존 `operator_input` 등록 경로를 쓰고, `recognition_proposal` 은 근거 메타데이터로만 남긴다. 후보에 `face`(42|30 — 12 월엔 42 만 등록, 30 은 표시만; 서버가 대조)와 `pallet_format`(`bundled` 등)을 둔다. 42 cm 면은 180° 대칭이라 후보 요는 `recognition_range` 의 접근 방향 쪽 면으로 정규화해 낸다. C 등록본은 `parent_serial`(B 등록 일련번호)을 갖고, parent B 후보의 개구 근거(관통 여부)를 `recognition_proposal` 메타데이터로 싣는다(등록 칸 변화 없음), 정지 구간 ID 는 C 관측의 정지 구간이다. 2026-12-07 수정(⑨ 3.3): 실 기록에서 B 는 개구 관통을 분해하지 못하므로 B 의 막힘·미확인은 경고(`b_opening_blocked`·`b_openings_unverified`)이고, C 는 미확인 인계에서도 관측·저신뢰 등록을 한다. 서버는 C 등록 때 parent 가 아직 유효한 B 접근 전용 채택인지 대조한다. 정지 구간 판정과 ID 부여는 ⑩ 이 `real_loop` 안에서 맡는다(게이트 대상).
- **D7(⑩ → P5b/⑥ 의 예산 함수).** `recognition_c` = `lateral_m`·`along_m`·`yaw_rad` 와 `n_cells`·`cells_hash`·`source`·`judged_at`(`s10a.yaml` 의 D7 기록). 횡·깊이 판정은 P5b 와 같은 `fork_trial`·오차 예산 함수 하나(`bundled_pallet_model.py` 의 `lateral`·`longitudinal`). B 오차는 D7 에 넣지 않는다. B → C 탐색 창(위치·요 반폭)은 ⑨ 설정 `config/real/recognition_bundled.yaml` 의 `c_search_half_m`·`c_search_half_deg` 이고 하드웨어 날 전에 고정한다.
- **인식 집기 범위(⑧ 의 현장 목록 → ⑩).** `site.yaml` 픽업 항목의 `recognition_range`(중심 자세, 위치 폭, 요 폭, 접근 방향, 개정본, `entry_face: 42`). B 관측 정지 거리·C 정지 거리는 `recognition_bundled.yaml` 의 `b_observe_distance_m`(잠정 **1.75** — 범위 반폭 0.15 m 와 출발 허용 0.10 m 를 더해도 실제 관측 거리가 행 0 의 B 판정 칸 1.50–2.00 m 안에 들게; 8판)·`c_stop_distance_m`(잠정 0.8) — **렌즈에서 팔레트 앞면 중심까지 삽입 방향 거리**. ⑧ 의 C5 합집합 증거는 '범위 안 모든 자세 × (B 관측점 → C 정지점 → 삽입 종점)' 경로로 계산하고 두 거리 값이 바뀌면 개정본이 바뀐 것으로 본다. 차체 정지 자세는 장착 외참(`depth.yaml mount`)으로 낸다.
- **정지 구간(⑩).** 순수 모듈 `src/forklift_core/live/stop_window.py` 의 `StopWindowTracker`(`update(...)` → `stop_id` 또는 None, `covers(stop_id, t0, t1)`). `real_loop` 에는 틱의 update 한 줄과 후보 투입·등록 대조 호출만. ⑤ 의 '구간 안 연속 프레임 N 개' 호출은 같은 호스트 단조 시계.
- **카메라 단일 소유(⑤ → ⑩).** ⑤ 의 소유자가 프레임(깊이 Z16 + `depth_scale`, 깊이 내부 파라미터, 색 원본·내부 파라미터·깊이→색 외부 변환, 호스트 단조 취득 구간 [t0, t1], 장치 시각·시간 영역, 프레임 번호, `camera_generation`, 동시 스트림 프로필 지문, emitter 상태, 장착 보정 세대)를 낸다. 실차-전체-파이프라인 합의(2026-12-03): 창 토큰 = (`camera_generation`, `frame_gen`), 후보 요청은 토큰을 싣고, `real_loop` 는 `ring.commit_if_valid(token, now, commit)` 으로 원자적으로 적용한다(대기열에 들어간 뒤 카메라를 잃으면 등록 거부). `depth.yaml` 의 `mount.record {serial, sha12}`, `FrameWindow.mount_record` = 그 sha12.

**이 문서가 위 문장에 더하는 것(⑥·⑧ 에 알릴 것):** ① `StopWindowTracker.update` 의 실입력은 `(now_ns, still_serial, reloc_key)` 다 — 정지 판정 자체는 `real_loop._still` 을 재사용한다(2 절, Codex 1 회차 P3). ② 출발 기준이 미션마다 정해진다(A: 테이프 출발점, B: `recognition_range.b_observe_rear`, C: B 인계 자세 — 4.4·5.3; 인계 기록은 P4 내구 복구 기록의 `b_handoff` 행에도 남아 재기동 뒤에는 그 기록에서만 읽는다 — ⑥, 합의 2026-12-04). ③ 승인 사례에 `B`·`C` 가 더해진다(6 절). ④ 등록 입력이 두 형태다(자세를 싣는 A, `candidate_id` 를 싣는 B·C — 4.1).

## 2. 정지 구간 — `StopWindowTracker`

`real_loop._still`(1602–1640)이 이미 정지 구간을 정한다: 명령 정산, 링크 신선, 속도 유효, 이동 프레임 MCU 기한 뒤 샘플의 `counts_still`, 승강 변화 ≤ `lift_still_m`, 오도메트리 연속, SLAM 신선. 구간마다 `_still_serial` 이 늘고, `_span_moved` 가 구간 안 오도메트리 움직임(D5_STILL 의 절반)·재위치추정 세대 변화로 구간을 끊는다. 같은 판정을 두 번 만들지 않는다.

- 지금 `_span_note`·`_span_moved` 는 `_d5_confirm_required()` 일 때만 돈다(`real_loop.py` 1643·1657). 인식이 켜진 실행에서는 그 조건과 무관하게 돌게 한다(`_span_active = d5_confirm_required or recognition_on`).
- 트래커는 `update(now_ns, still_serial | None, reloc_key)` 로 구간의 시각 기록만 더한다: `reloc_key` = (`reloc_gen`, `core.relocalize_generation()`) 가 바뀌면 구간을 닫는다(`_span_moved` 가 이미 끊지만 트래커도 따로 본다). `stop_id` = (세션 epoch, `still_serial`). 열린 구간 [t_start, now], 닫힌 구간 [t_start, t_end].
- `covers(stop_id, t0, t1)`: 그 구간이 **지금도 열려 있고** t_start ≤ t0 ≤ t1 ≤ now 일 때만 참.
- 지도 보정은 구간을 끊지 않는다 — 구간은 오도메트리로 본 '차가 서 있음'이고, 보정은 4.3 의 등록 유효성에서 따로 본다.
- 순수 모듈(시계·입출력 없음).

## 3. 후보 작업자 — 정지 관측

### 3.1 시작

콘솔이 `recognize`(stage `B`|`C`, 픽업 항목)를 보낸다. arbiter 에 새 요청 종류로 더하고(지금은 받지 않음 — `arbiter.py` 397–405·1241–1265) 서버가 받는 조건: 리스 유효, 미션 없음, AUTO 권한 없음(`OFF`|`LATCHED`), 정지 구간 열림, 픽업 항목에 `recognition_range`, 운용 승인(6 절), stage C 면 5.1 의 인계 조건. 자동 시작은 12 월에 두지 않는다.

### 3.2 프레임 모으기와 입력 동결(Codex 1 회차 P2-3)

받은 틱에 `stop_id` 만 정하고, 그 뒤 틱마다 ⑤ 고리에 '구간 [max(t_start, 관측 요청 시각), now] 안에 취득 구간 전체가 든 연속 프레임 N 개'를 묻는다(상한 now 를 틱마다 갱신). 하한을 관측 요청 시각으로 두는 까닭(10판): 차가 서 있는 동안 팔레트를 놓고 [관측] 을 누르면, 놓기 전이나 놓는 중의 프레임이 같은 정지 구간에 들어 있다. 정지 구간이 열려 있는지(`covers`)는 정지 시작부터 그대로 본다. N(B `n_b_frames` 10, C `n_c_frames` 15)이 모인 틱에 **입력 전체를 동결**한다: 프레임 N 개와 창 토큰, 그 틱의 오도메트리 자세(정지 구간이라 하나)와 적용 중인 지도 보정(map ← odom), `mount_record`, 동봉 형상·설정 해시, `recognition_range` 개정본, (C) 인계 기록. `observe_timeout_s`(잠정 5 s) 안에 못 모이거나 그사이 구간이 닫히면 `frames_short`/`stop_ended`. 계산 중 지도 보정이 4.3-2 의 투영 허용을 넘게 바뀌거나 재위치추정 세대가 바뀌면 결과를 버린다(계획 0.2). 허용 안의 보정 변화에도 범위 판정(투표·`oversize`)은 경계에서 뒤집힐 수 있으므로 그 판정은 3.3 의 범위 단계로 떼어 적용·등록·4.3 관문마다 지금 보정으로 다시 한다(Codex 3 회차 P2-2). '보정이 조금이라도 바뀌면 폐기'로 하지 않는 까닭: 정지 중 위치추정은 처리한 스캔마다 적용 보정을 새로 내므로(`real_loop.py` 1128–1132) 1.6 s 계산 동안 거의 늘 바뀐다.

### 3.3 계산(틱 밖)

작업자 스레드가 ⑨ 5 절의 `judge_b(frames, mount, spec, range_base, params)` / `judge_c(frames, mount, spec, b_face_base, window, params)` 를 부른다 — 하드웨어 날 재판정 도구와 같은 함수다(범위 안 `oversize` → `b_unresolved`, B 는 범위의 위치·요 폭을 투표 전에 적용, C 는 창 안 후보만·모호 규칙; Codex 1 회차 P2-2). 필요하면 `bundled_candidates` 가 제안기의 `failures`(oversize)도 내도록 넓힌다.

- **범위 단계를 뗀다(Codex 3 회차 P2-2).** `judge_b` 는 두 단계다: ① 프레임별 제안(앞면 후보와 `oversize` 자리, `base_link` — 보정과 무관) ② 범위 단계 `range_stage(proposals_odom, correction, recognition_range)` — 제안을 지도에 옮겨 범위 폭·요 폭 적용, 범위 안 `oversize` → `b_unresolved`, 투표. ② 는 기하 계산뿐이라 틱 안에서 돈다. 작업자는 ① 의 결과를 동결한 오도메트리 자세로 odom 에 옮겨 후보 기록에 싣고(`proposals_odom`), 재판정 도구도 같은 두 함수를 쓴다.
- **범위 검사의 기준점은 팔레트 중심이다(10판).** `recognition_range` 의 중심은 테이프에 놓는 팔레트 중심이다. 그래서 `range_stage`·`range_check_c` 는 앞면 중심이 아니라 앞면에서 삽입 방향으로 `deck_depth_m / 2` 들어간 점(4.1 의 등록 자세와 같은 점)으로 위치 폭을 본다. 앞면으로 보면 깊이 0.30 m·반폭 0.15 m 에서 앞면이 중심보다 0.10 m 앞일 때 통과하지만, 팔레트 중심은 0.25 m 떨어져 승인 범위(B 합집합 장애물·C5 가 전제한 자세 집합) 밖이다. 범위 안 `oversize` 검사는 지금대로 그 물체의 넓이로 본다. C 탐색 창(5.2)은 앞면 기준 그대로다.
- **C 는 투표를 다시 하지 않는다(Codex 4 회차 P2-2).** `judge_c` 의 창·모호 규칙은 인계 앞면(`b_face_base`, 차체 좌표) 기준이라 지도 보정과 무관하므로 그 결과를 그대로 둔다. C 의 범위 재검사 `range_check_c(face_odom, correction, recognition_range)` 는 고른 C 앞면 하나를 지금 보정으로 지도에 옮겨 집기 범위 안·접근 방향(`face_direction`)인지만 본다. 이하 '범위 단계 재판정'은 B 는 `range_stage`, C 는 `range_check_c` 다.
- **다시 돌리는 때.** 적용 보정의 **값**이 마지막 재판정 때와 다를 때만 다시 돌리고(같은 값이면 앞 결과를 씀 — `processed` 응답이 적용됐다고 값이 늘 바뀌는 것은 아니다), 결과를 (후보 ID, 보정 값)으로 기억해 송신 관문에서는 계산 없이 대조한다. 재위치추정 세대(`reloc_key`)가 바뀌면 재판정이 아니라 폐기다(계획 0.2 의 '보정·세대 변경 시 폐기'를 이렇게 읽는다 — 실차-전체-파이프라인에 알림, 12 절).

- **좌표(Codex 1 회차 P1-4).** 판정 함수의 앞면 중심·요는 장착 외참을 이미 적용한 `base_link` 좌표다. 작업자는 외참을 다시 적용하지 않는다. `range_base` 는 `recognition_range` 를 동결한 지도 보정·오도메트리로 `base_link` 에 옮긴 것. 결과 앞면은 동결한 오도메트리 자세로 **odom 좌표**에 한 번 옮겨 저장한다(지도 좌표는 등록 때 그때의 보정으로 낸다, 4.1).
- **차체 원점(독립 검토 P1-2).** 판정 결과는 `base_link` 기준이고 `loop.odom_pose` 는 후륜축 기준이다(둘 사이 0.34 m, `dls08_measured` `rear_axle_x_m`). 관측 변환(`base_link` → odom)·`range_base`·`b_face_base`·C 창 중심은 모두 `base_from_rear(odom_pose, rear_offset)`(= `slam_odom_base()`, `real_run.py` 1232–1233)로 낸 **base 자세**를 쓰고, `end_odom_rear`·출발 기준 비교·`offset_at_face_m` 의 기준점은 **후륜축 자세**를 쓴다. 기록 칸마다 원점을 이름에 붙인다(`end_odom_rear`, `face_odom` 은 앞면 자체의 자세).
- **B 관측 거리(독립 검토 P2-6).** `judge_b` 는 실제 렌즈–앞면 거리(삽입 방향)가 승인된 B 판정 칸의 거리 구간(행 0, 지금 1.50–2.00 m) 밖이면 후보를 내지 않는다(`b_distance_out`) — 그 밖에서는 개구 관통 근거가 없다. 공칭 1.75 m 라도 범위의 위치·요 폭과 출발 허용을 함께 쓰면(가까운 쪽 0.25 m·요 15° → 1.50 × cos 15° ≈ 1.45 m) 구간을 벗어나는 조합이 있으므로, ⑧ 은 승인 때 팔레트 위치·요 × 차체 출발 자세 조합마다 렌즈–앞면 삽입 방향 투영 거리를 계산해 구간 밖 조합을 허용 범위에서 뺀다(독립 재검토 P2-6).
- 요: 판정의 삽입 요(카메라에서 팔레트 쪽)가 `recognition_range` 접근 방향과 90° 넘게 다르면 버린다(`face_direction`) — 요만 180° 뒤집으면 근거를 본 면과 들어갈 면이 달라진다.

### 3.4 적용

결과는 큐로 돌아오고 `real_loop` 가 틱에서 `ring.commit_if_valid(token, now, commit)` 안에서 후보 표에 넣는다. `commit` 은 `covers(stop_id, t0_first, t1_last)`, `reloc_key`·`mount_record` 가 동결 때와 같음, 지도 보정이 동결 때와 투영 허용(4.3-2) 안임을 다시 보고, **범위 단계를 지금 보정으로 다시 돌려** 같은 결론(같은 후보 — 앞면이 `D5_STILL` 안, 범위 안 `oversize` 없음)인지 본다(`range_changed`). 어긋나면 버리고 사유를 콘솔에 보인다. 후보는 기한(`candidate_ttl_s`, 잠정 60 s)을 붙인다.

### 3.5 후보 기록

`{candidate_id, stage, pallet_id, face_odom(x, y, yaw), face: 42, pallet_format: bundled, identity, reasons, evidence(⑨ 후보 요약), proposals_odom(3.3 ① 의 프레임별 제안·oversize 자리), parent_serial(C), token(camera_generation, frame_gen), reloc_key, stop_id, correction_at_observation, deadline_ns, mount_record, spec_hash, config_hash, range_revision}`. 콘솔은 기존 지도 표시에 후보 자리와 ID 를 겹쳐 그린다(전용 화면은 12 월 밖).

## 4. B — 등록·확인·접근 전용 미션·인계

### 4.1 등록 입력과 대조(Codex 1 회차 P2-1)

`pallet_register` 는 두 형태다: A — 지금처럼 `pose`, B·C — `candidate_id`(자세를 싣지 않음; 둘 다 실으면 거부). arbiter 의 등록 입력 검사를 두 형태로 나눈다(지금은 `pose` 없는 등록을 거부 — `arbiter.py` 35–36). 서버는 B·C 등록을 **`ring.commit_if_valid` 안에서** 반영한다(카메라를 잃은 뒤 등록되지 않음, P1-3). 대조(기존 '미션 진행 중'·'모르는 팔레트'에 더해):

| 사유 | 조건 |
|---|---|
| `candidate_unknown` / `candidate_expired` | 후보 표에 없음 / 기한 지남 |
| `candidate_not_registrable` | `identity != confirmed_shape` 또는 사유가 남음(`spec_provisional` 포함 — 형상 실측 전에는 등록 불가) |
| `stop_changed` | 지금 정지 구간이 후보의 `stop_id` 가 아님 |
| `camera_changed` / `mount_changed` / `relocalized` | 카메라 세대·장착 지문·`reloc_key` 가 후보와 다름 |
| `face_not_42` / `face_direction` | 12 월은 42 면만 / 3.3 |
| `outside_recognition_range` / `range_changed` | 범위 밖(개정본 대조 포함) / 지금 보정으로 다시 돌린 범위 단계가 후보와 다른 결론(3.3) |
| `recognition_not_approved` | 6 절 승인 없음 |

통과하면 등록 자세 = **팔레트 중심**: `face_odom` 을 지금 적용 중인 지도 보정으로 지도에 옮기고, 앞면 중심에서 삽입 방향으로 `deck_depth_m / 2` 더한다(계획기는 등록 자세를 팔레트 중심으로 읽음 — `pallet_mission.py` 399–406; 앞면을 그대로 넣으면 삽입이 15 cm 짧아짐, P1-4). `register_pallet(core, pid, pose)` 를 그대로 부르고 targets 의 `basis` 는 **`operator_input` 그대로**(다른 값이면 확인·`freeze_submit` 이 `pallet_not_registered` — `real_assembly.py` 444–459·523–535). 등록본(`_register_region`)에 `stage`, `candidate_id`, `stop_id`, `correction_at_registration`, `token`, `mount_record`, `recognition_proposal`(후보 기록)을 붙인다. 기존처럼 `register_serial` 증가, 이전 확인 무효.

### 4.2 확인(범위)

결속 키를 `(pallet_id, targets_revision, reloc_gen)` 에서 **`(pallet_id, targets_revision, reloc_gen, register_serial, scope)`** 로 넓힌다(`scope` = stage B 면 `approach`, C·A 면 `insert`). `OperatorStart.ok_for`·`_d5_key`·`_d5_refusal` 이 같은 튜플을 쓴다. `approach_only` 가 아닌 제출에 `approach` 확인을 쓰면 `operator_start:scope`. 확인 문구 셋째 줄은 B·C 에서 '팔레트 <번호> 가 화면의 후보 자리에 있고, B 관측부터 삽입이 끝날 때까지 팔레트·통로를 아무도 건드리지 않고, 팔레트 바로 앞에도 다른 물건이 없다 …'(새 칸 없음; 11판: 팔레트 앞 예외 띠, 11 절; 독립 검토 P1-3 — 관측 뒤 팔레트가 밀려도 세대·일련번호·인계는 그대로라 소프트웨어로는 잡지 못한다. 시연 절차로 구역을 통제하고, 사람이 개입하면 운용자가 정지·취소하고 B 부터 한다. 통제는 **B 관측 전에** 시작한다 — 후진 구간·정지 여유까지 든 주행 구역의 출입·적치를 막고, 전 구간을 볼 수 있는 운용자가 즉시 정지할 수 있어야 한다; 확인 문구는 그 절차를 확인할 뿐 이미 찍은 장면을 지키지 못한다, 독립 재검토).

### 4.3 인식 등록본의 유효성(Codex 1 회차 P1-3)

인식 등록본(B·C)은 다음이 모두 참일 때만 유효하고, **확인을 받을 때, 제출(`_operating_submit_refusal_of`), 준비 중 매 틱(SLAM 응답을 적용한 뒤 — `_control_and_output` 의 `_slam_step` 다음), ARM 송신마다, 첫 구동 프레임**에서 본다(10판: 첫 구동 프레임에서의 정지 구간 유효성은 송신 때까지 읽은 STATE 로 본다. 루프의 틱 머리 읽기 버퍼에 숨은 보고 하나의 누락은 송신 뒤 첫 확인 STATE 에서 판정하고, 그 전에는 두 번째 이동 프레임을 내지 않는다 — ⑩b 계획 2.3):

1. 등록본의 `stop_id` 구간이 지금도 열려 있음(관측 뒤 차가 움직이지 않음).
2. **보정 투영 차이**: 등록 때의 보정과 지금 보정으로 같은 odom 점들 — 관측 앞면 중심·등록 팔레트 중심·출발 기준 자세 — 을 지도에 옮긴 차이가 위치 `D5_STILL_M`(10 mm)·요 `D5_STILL_RAD`(0.5°) 안. 보정 변환 자체가 아니라 투영한 점으로 본다(원점에서 3 m 떨어진 팔레트는 회전 0.4° 보정에 횡 21 mm 움직임, Codex 2 회차 P1-1). 11판: 이 차이가 허용을 넘어도 등록본은 무효가 아니다 — 경고 `correction_moved`(성분별 값)를 상태·기록에 싣고, **실제 투영 차이**를 아래 성분별 `registration_drift` 로 5.3 의 물리 판정에 넣는다(허용 10 mm·0.5° 는 그 차이의 하한값으로만 남는다). 이 허용은 **성분마다** 삽입 가능성 판정에 넣는다(Codex 3 회차 P1): 횡 10 mm, 삽입 방향 10 mm, 요 0.5° 를 `recognition_c` 와 별도 항 `registration_drift`(`lateral_m`·`along_m`·`yaw_rad`)로 두고 5.3 의 `fork_trial` 호출에서 각각 더한다 — 깊이 성분을 빼면 명목 삽입 180 mm 에서 기존 오차 25 mm 를 뺀 155 mm 는 하한 150 mm 를 넘지만 9 mm 를 더 빼면 146 mm 로 모자란다.
3. **카메라 전체 토큰**: 등록본의 창 토큰(`camera_generation`, `frame_gen`)이 고리의 현재 시각 판정으로 아직 유효함 — 세대 변경뿐 아니라 수신 공백(`frame_gen` 경계)·최종 상실도 무효(⑤b 고리 조회에 now 를 넘김; IMU 만 들어와도 깊이 공백이면 무효, Codex 2 회차 P1-2).
4. `reloc_key`·`mount_record` 가 등록 때와 같음.
5. **동결한 자세의 범위·방향 관문**(11판, 묶음 3 계획 `docs/plans/2026-12-05-recognition-attempt.md`): 등록본 후보의 `face_odom`(관측 때 그 판정이 정한 자세, 구성 표와 함께 동결)을 지금 보정으로 지도에 옮긴 자세가 범위·방향 관문을 통과함. 전체 범위 단계를 다시 돌리지 않는다(보정은 강체 변환이라 odom 표의 군집을 바꾸지 못한다). 관문을 잃으면 무효(`outside_recognition_range`·`face_direction`).

1·3·4·5 중 하나라도 어긋나면 그 관문의 거부(제출 `recognition_stale`, 준비·ARM·첫 프레임은 `cancelled / recognition_stale`; 2 는 11판부터 경고)이고 운용자는 같은 후보로 다시 등록한다(후보가 odom 좌표라 새 보정으로 다시 낸 자세가 된다; 후보 기한·정지 구간이 살아 있을 때). C 의 재등록은 4.5 의 'C 교체' 단계로 연다. 첫 구동 프레임 뒤에는 미션이 자기 SLAM hold 로 간다(`core.py` 562–568).

### 4.4 B 미션

- **출발 기준(Codex 1 회차 P1-1).** 지금 실차는 테이프 출발점(`start_rear`, `START_TOL_M` 0.10 m·5°)을 제출(`real_loop.py` 2146)·준비(2272)·ARM 송신(3009)·첫 구동 프레임(3072)에서 본다. 이 넷이 **미션의 출발 기준**(`mission_start_rear`, 제출 동결 때 정함)을 쓰게 바꾼다: A → 테이프 출발점(지금 그대로), B → ⑧ 현장 목록의 **B 관측 자리** `recognition_range.b_observe_rear: {x_m, y_m, yaw_deg}`(현장 좌표, 후륜축, 바닥 테이프; `recognition_range` 안이라 같은 개정본·같은 C5 결속, 없으면 그 픽업의 B 제출 거부 `b_observe_missing` — 실차-전체-파이프라인 합의 2026-12-04), C → 내구 인계 기록의 인계 자세(4.5·5.3; 인계 뒤 움직이면 C 가 아니라 B 재관측, 5.1). 허용은 A·B 가 `START_TOL_M`·`START_TOL_RAD`, C 는 `D5_STILL_M`·`D5_STILL_RAD`(인계 뒤 움직이지 않았어야 함).
- **계획(Codex 2 회차 P2-1·P1-4).** `approach_only` 는 **접근 단계만** 계획한다(새 작업 `plan_approach` — `plan_transport` 의 가상 삽입·인출 검사가 실패하면 주행할 접근까지 버리므로). 실차 설정의 `mission_stages == S10A_STAGES` 검사(`real_autonomy.py` 511)는 `approach_only` 미션에서 `("approach",)` 를 받게 한다. 미션 기하의 `approach_gap_m` 을 `gap_c = c_stop_distance_m − lens_to_fork_tip_m`(삽입 방향, 장착 외참과 차체 모형에서)로 바꿔 접근 끝에서 렌즈–앞면이 `c_stop_distance_m` 이 되고, 정렬 직선은 **제출 때의 실제 자리**에서 정한다: `d_now` = 지금 후륜축 자세에서 본 등록 앞면까지의 렌즈–앞면 거리(삽입 방향)일 때 `min(alignment_straight_m, d_now − c_stop_distance_m − 0.10 m)` — 실제 관측 거리는 공칭 1.75 m 에서 범위·출발 허용으로 1.50–2.00 m 사이이고(1 절), 가까운 끝 1.50 m 에서 0.8 m 직선 앞의 `prealign` 은 0.10 m 뒤라 후진이 생긴다(이때 0.60 m, Codex 3 회차 P2-1). 먼 끝 2.00 m 에서는 0.8 m 그대로다. 그 값이 `b_min_straight_m`(잠정 0.30 m)보다 짧으면 `b_too_close`. **B 경로는 전진만**: 채택한 접근에 후진 구간이 있으면 `b_reverse` 로 거부한다(마지막 방어). 전진 경로가 서는지는 ⑧ 의 승인 증거에 넣는다 — `recognition_range` 의 꼭짓점(위치·요 폭 끝)과 B 관측 자리 출발 허용 끝을 엮은 자세마다 `plan_approach` 가 위 직선으로 전진만의 접근을 내야 그 범위를 승인한다(C5 합집합 증거와 같은 묶음).
- **포크 여유(Codex 1 회차 P1-5, 2 회차 P2-2).** B 앞면 추정에는 오차가 있고 여러 프레임에 공통인 편향은 탐색 창으로 막히지 않는다. 그래서 `approach_only` 에서는 ① 접근 끝 근처의 첫 프레임 대기·D5 우회 점유 예외(`core.py` 1563–1591)를 열지 않고 ② 도킹 직선의 '목표 팔레트 칸을 뺀 격자'(`real_assembly.py` 239–243 `docking_occupancy`)를 쓰지 않으며 ③ 목표 팔레트 장애물을 **승인된 `recognition_range` 의 모든 허용 자세에 놓인 팔레트 발자국의 합집합**으로 둔다(B 추정이 어떻게 틀려도 팔레트는 그 범위 안 — 범위 밖 후보는 등록 거부). 그 합집합에서 포크 끝까지 `stop_error_m + 0.05 m`(정지 오차는 행 12b, 잠정 0.05 m) 이상 떨어지지 않는 접근 끝이면 `b_fork_clearance` 로 거부한다(잠정 값: 범위 반폭 0.15 m 라 `gap_c` 약 0.4 m 에서 여유 약 0.25 m).
- **C5.** 채택된 계획의 `approach` 경로 자세만 ⑧ 의 `recognition_range` 합집합 통로에 대조한다. 사례 A 대조(`real_run.py` `_case_a_started`, `real_case_a.path_refusal`)는 인식 미션에 쓰지 않는다.
- 확인 소비: `scope == approach` 확인만.

### 4.5 B 끝 → 인계(Codex 1 회차 P1-2)

- `core.arrive` 의 `approach` 분기 맨 앞에서 `approach_only` 면 종료 단계 `approach_stopped`(결과 `approach_only_done`)로 넘긴다. 실차 루프는 `arrive()` 의 반환을 쓰지 않으므로(`real_loop.py` 2415–2419) 루프가 이 단계를 보고 명령을 **정상 종료**(취소가 아님)로 끝낸다 — 바퀴 0 프레임, `commands` 의 종료, `permit.mission_ended`(모든 미션 끝처럼 AUTO 권한을 래치, `real_autonomy.py` 136–142), `_collect` 의 `end_mission(release_allowed=…)` 로 SLAM hold 해제(`core.py` 9807 `end_reset`; 해제 때 보정이 뛰고 `frame_change` 가 기록됨).
- **인계 기록은 이 모든 것이 끝난 첫 틱에 확정한다**: 정지 구간 열림(명령 정산·바퀴 0 포함), **MCU 의 DISARM 확인**(`_disarm_confirmed()`, `real_loop.py` 683–700 — `LATCHED` 는 DISARM 을 요청할 때 바로 서므로 그것만으로는 이르다, Codex 2 회차 P1-3), SLAM hold 해제됨. 기록: `{pallet_id, b_register_serial, end_odom_rear, b_face_base, stand_since_ns, reloc_key, odom_gen, t}`(`odom_gen` 11판: 인계 뒤 오도메트리 연속을 세대로 대조한다 — 중간 단절 뒤 다시 이어진 것처럼 보이는 경우를 막음). `b_face_base` 는 **hold 중(해제 전)** 접근 끝 틱에 B 등록 앞면을 차체 좌표로 옮긴 것이다 — 도킹은 hold 한 보정 아래 오도메트리로 B 추정에 맞춰 왔으므로, 그 상대 자세가 C 관측과 같은 좌표 계약이다(해제 뒤 지도 보정이 뛰어도 바뀌지 않음).
- 인계가 확정되기 전에 끝난 미션(취소·일시정지·실패)은 인계가 없다 → C 불가, B 부터.
- **hold 를 넘긴 채 대체 자세로 접근을 끝낸 B(11판, Codex 9 회차 P2)**: 종료 경로가 hold 해제가 아니라 `relocalize` 로 가므로 인계를 확정하지 않는다. 경고와 기록을 남기고, 재위치추정 뒤 B 관측부터 이어 간다(5.1 의 움직였을 때와 같은 재출발 절차).
- **인계 뒤 순서**: 운용자가 기존 `rearm`(arbiter `STOPPED → PAUSED`, permit `LATCHED → OFF` — `real_autonomy.py` 430–435, `arbiter.py` 1090–1106)을 같은 연속 정지 안에서 하고, 그 뒤 C `recognize` → C 등록 → 확인 → 제출. `STOPPED` 에서는 지금처럼 제출·시작 확인이 막힌다(`arbiter.py` 1153–1156, `realpanel.js` 45–52). `rearm` 은 차를 움직이지 않으므로 5.1 의 정지 연속을 끊지 않는다.
- **인계 완료 = P4 내구 기록 쓰기 성공**(Codex 3 회차 P2-3; 계획 3.8 합의 1e6bd335). 위 조건이 모두 참인 첫 틱에 인계 기록을 P4 복구 기록의 출발 상태 표 `b_handoff` 행으로 복구 기록과 같은 잠금·쓰기 방법으로 쓰고, 쓰기가 성공해야 인계가 있다(메모리에만 있는 인계는 없음; 쓰기 실패는 `handoff_write_failed` → B 부터). C 의 관측 시작·등록(5.1)과 네 출발 관문(제출·준비·ARM·첫 구동 프레임)은 **그 내구 기록에서만** 출발 기준을 읽는다. 대조는 단계마다 다르다(Codex 4 회차 P2-1):
  - 공통: 기록의 `pallet_id` 가 대상 팔레트, `reloc_key` = 지금.
  - **C 등록 전**(관측 시작·C 등록 대조): targets 의 그 팔레트 등록본이 B 이고 그 `register_serial` = 기록의 `b_register_serial`, 기록 뒤 다른 등록·미션 없음.
  - **C 교체**(독립 검토 P2-5): 현재 등록본이 C 이고 `parent_serial` = 기록의 `b_register_serial` 이며 그 C 를 소비한 미션이 **첫 구동 프레임을 보내지 않고** 끝났거나(준비·ARM 에서 `recognition_stale` 등) 아직 제출 전이면, 같은 인계 아래 새 C 등록으로 바꿀 수 있다(새 `register_serial`, 같은 `parent_serial`). 첫 구동 프레임을 보낸 C 미션 뒤에는 교체 없음 → B 부터.
  - **C 등록 뒤 제출 전**(확인·제출): 현재 등록본이 C 이고 `parent_serial` = 기록의 `b_register_serial`, C 등록 뒤 다른 등록·미션 없음. C 등록은 targets 의 B 자세를 덮으므로(`targets.py` 86–92) B 증거(B 후보 기록·`b_face_base`)는 인계 기록과 C 등록본의 `recognition_proposal` 에 남긴다.
  - **제출 뒤**(준비·ARM·첫 구동): 제출 동결 때 기록한 미션 ID 가 그 C `register_serial` 을 소비한 미션이고 지금 미션이 그것.
  재기동 뒤 기록이 없거나 하나라도 어긋나면 `parent_invalid` → B 부터(실차-전체-파이프라인 합의 2026-12-04). A 전환(7 절)·현장 복구는 그 행을 지운다.
- **P4 잠금 계약(Codex 4 회차 P2-3).** P4 의 상태 잠금은 재진입이 안 되고(`recovery_record.py` 140) 기본 `read_record()` 는 최대 1 s 기다린다. 그래서 틱은 잠금을 직접 잡지 않는다: 인계 쓰기는 기존 P4 쓰기 스레드가 하고 성공 통지로 인계를 연다; 관측 시작·등록·확인·제출·준비 틱은 그 스레드가 마지막으로 읽은 기록 사본(쓰기 성공 뒤 갱신)으로 대조한다; ARM 과 첫 구동 프레임은 이미 잡는 비대기 `send_guard` 가 그 안에서 읽은 `GuardResult.rec` 로 대조한다(`busy` 면 지금처럼 그 프레임을 보내지 않음). 범위 재판정 결과(3.3 기억값)도 송신 관문 안에서는 다시 계산하지 않는다.

## 5. C — 관측·재등록·삽입 미션

### 5.1 인계 조건(C 관측 시작과 C 등록 모두에서)

- P4 `b_handoff` 내구 기록이 있고, **최초 C**(마지막 미션이 parent B 의 `approach_only`, 4.5 'C 등록 전') 또는 **C 교체**(4.5 — 현재 C 의 parent 가 인계 B 이고 그 C 를 소비한 미션이 첫 구동 프레임 없이 끝났거나 제출 전) 중 하나를 통과함. 아래 정지 연속성·`reloc_key`·부모 결속은 둘 모두에 공통이다(독립 재검토 P2-5).
- 인계 뒤 차가 움직이지 않음: MCU 정지(`stand_since_ns` — SLAM 항이 없는 정지, `real_loop.py` 1616–1620)가 인계 기록의 `stand_since_ns` 그대로 이어지고, 오도메트리가 `end_odom_rear` 에서 `D5_STILL` 안이며 `odom_gen` 이 같음. 유예 시간으로 판단하지 않는다.
- **움직였으면(11판, Codex 9 회차 P1-2)**: 시나리오를 멈추지 않는다 — 경고 `parent_moved`(이동량 횡·종·요)를 상태·기록에 남기고 인계를 비운 뒤 **B 관측부터** 이어 간다. 재출발은 기존 B 절차 그대로다(Codex 10 회차 P2): hold 초과로 끝났으면 먼저 기존 재위치추정(`relocalize_required` 해제), 그다음 B 제출이 요구하는 승인된 B 관측 자리(`b_observe_rear`, 출발 허용 `START_TOL`)와 C5 조건을 다시 만족해야 한다. 지금 자리가 B 판정 칸 안이라 관측은 되지만 출발 허용 밖이면, 콘솔은 그 차이를 보여 주고 운용자가 승인된 B 관측 자리로 옮긴다(새 확인 절차 없음). 오도메트리 이동만으로는 C 가 B 와 같은 팔레트를 보는지 보증할 수 없고(미끄러짐, 번갈아 보이는 두 앞면, 가려진 B 대상), C 는 앞면 뒤 판을 보지 못해 B 의 관통 근거를 대신하지 못하므로(⑨ 의 170 mm 반례) 근거를 이동 너머로 물려주지 않는다.
- `reloc_key` 가 인계 때와 같고, parent 뒤로 다른 등록이 없음.
- 기록이 없거나 어긋남, `reloc_key` 바뀜, 다른 등록, 또는 인계 뒤 오도메트리가 끊김(`odom_gen` 이 기록과 다름)이면 `parent_invalid` → B 부터. `parent_moved` 는 거부가 아니라 경고와 B 재관측이다(11판).

### 5.2 관측·등록

`judge_c` 의 창 중심 = 인계 기록의 `b_face_base`(차가 움직이지 않았으므로 지금 차체 좌표 그대로, 5.1), 반폭 `c_search_half_m`·`c_search_half_deg`. 등록은 4.1 의 대조에 더해 `parent_invalid`(5.1), `outside_search_window`, `d7_missing`(`s10a.yaml` 에 `recognition_c` 없음), `fork_trial_not_ready`(5.3)로 거부하고, `d7_budget`(5.3)은 경고로 등록본에 싣는다(11판; 움직였으면 C 등록이 아니라 B 재관측, 5.1). `b_openings_unverified`(parent 후보의 개구 관통이 거짓, ⑨ 3.3)도 거부가 아니라 경고다(2026-12-07): C 관측을 막지 않고, C 는 저신뢰로 등록본·관측 기록·화면에 그 경고를 싣는다. 통과하면 4.1 처럼 팔레트 중심 자세로 targets 갱신(`basis: operator_input`), 등록본 `stage: "C"`, `parent_serial`, `recognition_proposal` = C 후보 기록 + parent B 후보의 개구 근거. 4.3 의 유효성은 C 등록본에도 그대로.

### 5.3 확인·제출·채택

- 새 확인(`scope: insert`, C `register_serial`).
- 출발 기준 = 내구 인계 기록의 `end_odom_rear` 를 지금 보정으로 지도에 옮긴 자세, 허용 `D5_STILL`(4.4) — 네 관문 모두 그 기록을 다시 읽는다(4.5). 인계 뒤 움직였으면 C 미션이 아니라 B 재관측이다(5.1).
- **C 접근 끝의 보수적 간격(11판, Codex 7 회차 P1-2).** 접근 끝의 날 끝–앞면 공칭 간격 0.10 m 는 명목값이다. 등록 앞면이 실제보다 멀게 나왔을 수 있으므로, 접근 끝을 `max(0.10 m, recognition_c.along_m + registration_drift.along_m + e_along + stop_error_m)` 만큼 떨어뜨려 계획한다. `e_along = k_dist × L` 은 C 관측 정지부터 접근 끝까지(후진·재정렬 포함) 이동량의 오차로 아래 깊이 판정과 같은 계수다(Codex 8 회차 P1-1: 105 + 50 mm 만 두면 0.6 m 접근의 2 % 12 mm 로 날이 앞면을 지난다). 그리고 **최종 채택 경로의 접근 끝 자세에서 두 날 바깥 모서리의 최대 전방 도달**(요 상한 = 추종기 요 허용 + e_ψ, 바깥 모서리 횡 거리 × sin(요) 만큼 공칭 날 끝보다 앞선다 — 1.29 m·120 mm·0.02 rad 면 약 2.1 mm)을 위 오차와 함께 넣어도 앞면까지 간격이 `approach_clear_m`(잠정 0.01 m) 이상인지 본다(Codex 9 회차 P1-1). 모자라면 접근 끝을 그만큼 더 물려 다시 계획한다. **경로 전체(Codex 10 회차 P1-1)**: 끝점만이 아니라 C 의 후진·재정렬을 포함한 접근 경로 전체를, 등록 팔레트 발자국을 앞면 위치 오차(인식 + 드리프트 + `e_along`)·C 관측 정지부터 누적한 횡 미끄럼 상한 `e_lat`(⑩b 계획 10 절 ③ 의 같은 항, Codex 11 회차 P1-2)·요 오차·정지 여유만큼 키운 장애물에 대조해 계획·채택한다(B 의 합집합 장애물과 같은 방식). 목표 칸 예외는 단계별로 다르다(Codex 11 회차 P1-1, 12 회차 P2). **계획(미션 준비)**: C 접근 전체는 일반 격자와 키운 발자국에 대조하고, 삽입 경로 검증에는 도킹 격자(`docking_occupancy`)를, 인출 검증에는 기존대로 들어 올린 목표 자체의 칸을 뺀 격자를 쓴다(Codex 13 회차 P2) — 같은 목표 점유를 남긴 채 접근은 우회하고 삽입·인출을 포함한 준비가 성공한다. **실시간**: D5 점유 예외(`_known_first_frame()` 이 최종 접근 직선 전에 거는 `layer.exempt`, `core.py` 2021–2041)는 C 접근 동안 닫아 둔다 — 접근 중 새로 잡힌 점유가 정지 판정에서 빠지지 않는다. C 의 삽입 예외 영역(`c_region`)은 접근용 확장 경계와 다르다(Codex 13 회차 P1, 14 회차 P1): C 등록 팔레트 발자국을 **팔레트 자세의 불확실성(`recognition_c` + 드리프트 허용 하한 10 mm·0.5°)과 실차 격자의 래스터 여유만큼만** 키운 사각형이고(Codex 15 회차 P2-2: 정상 팔레트 앞면의 반사가 경계 칸에 남아 삽입을 막지 않게). 래스터 여유는 실제 격자 규칙으로 등록 때 한 번 정한다(Codex 16 회차 P2-1): 승인된 C 관측·삽입 거리와 장애물 층의 스캔 나이 상한에서의 반사점 팽창 반경 상한(거리·오도메트리 오차, `obstacle_layer_real.yaml`; 12.5 mm 단위로 올림)을 구하고, 그 반경으로 격자 코드의 `_reach_offsets()` 가 점유시키는 칸들의 **반사점에서 가장 먼 칸 모서리까지의 거리**(반사점이 제 칸 안 어디에 있든 최댓값)를 여유로 쓴다. 이 값은 방향과 무관한 거리라 팔레트가 격자 축에 대해 얼마나 돌아 있든 덮는다(Codex 17 회차 P2) — 예를 들어 50 mm 칸·반경 75 mm 면 대각선 두 칸 떨어진 칸의 바깥 모서리까지 약 212 mm 이고, 25 mm 반경이 칸 경계 가까이면 표시 점유가 거의 100 mm 까지 뻗는다(칸은 네 모서리가 다 영역 안일 때만 비워진다). 산식은 손으로 옮기지 않고 등록 때 격자 코드로 계산한다. 정지 오차·`e_along`·`e_lat` 여유와 A 의 D5 예외의 앞 0.60 m 띠는 넣지 않는다. 그래서 그 밖에서 새로 잡힌 점유(팔레트 앞 빈 간격의 물체 등)는 예외를 연 뒤에도 정지 판정에 남는다. 그 좁은 띠(팔레트 자세 오차 폭) 안의 별개 물체는 반사만으로 팔레트와 구분하지 못한다 — 11 절의 남는 위험으로 두고 4.2 의 구역 통제가 막는다. `c_region` 은 등록 때 고정해 C `register_serial` 에 결속하고, 확인 화면의 사각형과 실제 예외 적용에 같은 값을 쓴다. 등록 뒤 보정이 바뀌면 영역은 따라 키우지 않는다 — 전환·첫 삽입 송신의 관문에서 **현재 보정으로 투영한 팔레트 발자국 + 지금 필요한 래스터 여유(현재 거리·스캔 나이)가 고정된 `c_region` 안에 들어오는지** 본다 — 등록 때 넣은 드리프트 허용분(10 mm·0.5°)은 실제 보정 차이와 따로 대조한다. 들어오면 들어오면 보정 이동은 경고(`correction_moved`)로만 남기고, 들어오지 않으면 삽입 프레임을 보내지 않는다(`c_region_exceeded`, 멈추는 쪽 보호; Codex 15 회차 P2-1). 그때는 미션을 끝내고(바퀴 0, 명령 정산) 열린 예외를 해제한 뒤 기존 B 재출발 절차로 돌아간다 — 접근 구동 프레임을 이미 보냈으므로 같은 인계로 C 를 교체하지 않는다(4.5, Codex 16 회차 P2-2). 확인 화면의 사각형도 같은 값이다 — 기존 `d5_region(pose)` 의 사각형을 C 에 쓰지 않는다(쓰면 앞 띠가 다시 열리고, 실행 쪽만 좁히면 `d5_region_mismatch` 로 정상 C 가 멈춘다, Codex 14 회차 P2). 접근 → 삽입 전환 뒤에는 바퀴 0 을 유지한 채 예외를 열고, 그 예외와 삽입 경로에 맞는 장애물 스냅숏이 설치될 때까지 기다린다(`exempt_serial` 이 바뀌면 이전 결과는 무효, 송신 관문은 `snapshot_installing` 으로 대기). 설치된 뒤 hold 와 날 간극을 첫 삽입 프레임 쓰기 직전에 다시 확인하고 보낸다. 끝점은 안전해도 중간에 키운 발자국에 닿는 경로는 채택하지 않는다. **접근 끝은 격자 기준으로도 물린다(Codex 18 회차 P2)**: 예외를 열기 전의 C 접근은 일반 격자의 목표 점유(팔레트 자체 반사가 래스터 여유만큼, 회전 시 앞면에서 0.2 m 남짓까지 나옴)와 실시간 정지 판정을 그대로 받으므로, 접근 끝의 날 끝–앞면 간격은 위 물리 간격과 격자 간격 중 큰 값이다. 격자 간격 = 현재 보정으로 투영한 앞면의 가까운 쪽 경계(인식 + 드리프트 + `e_along`·요 오차를 뺀 자리)에서 `c_region` 래스터 여유 + max(계획기 차체 여유, 실시간 정지 호가 실제로 요구하는 여유 — `DrivePermission` 의 차체 외곽 팽창 `envelope_offset_m` + 경로 표본 사이 이동 여유 + 정지 기본 여유, `obstacle_layer_real.yaml`, Codex 20 회차 P2-1) — 앞면이 허용 오차만큼 가까워도 마지막 직선에서 계획기 여유와 실시간 정지 여유가 둘 다 성립한다(Codex 19 회차 P2-1). 정지 항은 손 산식으로 끝내지 않는다(Codex 21 회차 P2): 준비 단계에서 그 간격 후보로 마지막 직선의 도착 허용 바깥 경계 자세까지 실제 `DrivePermission` 을 돌려(승인된 STATE 지연, 정지 호 표본 간격, `v × 지연 + v²/(2 × 감속도)` 포함) 실차와 같은 분기로 확인한다(Codex 22 회차 P2): 정지 상태의 가능 운동 비교는 실차처럼 `path_end_slack_m`(0.008) 을 적용한 허용 속도가 정지 상태 엔코더 속도 상한(`docs/plans/2026-11-27-real-path-end-hold.md` 의 설정값)을 덮는지 보고, 아니면 접근 끝을 더 물려 다시 본다. 새 구동 명령과 미확인 출력은 기존 경로 끝 감속 제한을 그대로 받는다(이 검사로 바꾸지 않음). 두 제한을 구분한다(Codex 23 회차 P2) — `allowed_speed()` 의 반환값(둘 중 작은 값)만 보지 않고 정지 호 상한과 경로 끝 상한을 **각각** 정지 상태 엔코더 상한과 비교한다(Codex 24 회차 P2). **정지 호 상한이 부족하면**(경로 끝 상한도 함께 부족해도 먼저) 접근 끝을 더 물려 정지 호를 다시 검증한다. **정지 호 상한은 덮고 경로 끝 상한만 부족하며, 그 경로 끝 상한이 끝까지 검증된 경로의 것이면**(`reached_end` 참, `blocked`·`first_unknown_m` 비어 있음; Codex 25 회차 P2 — 점유·미확인 칸으로 검증이 끊겨 낮아진 상한은 지연이 아니라 장애물 증거 부족이므로 이 경고로 분류하지 않고 기존 장애물 증거 처리(대기·정지)를 그대로 따른다)(도착 경계의 남은 8 mm + 여유 8 mm 는 접근 끝을 옮겨도 그대로라, 기존 리그에서 STATE 지연 42 ms 는 진행·45 ms 는 `pocket_stop`) 물려도 소용없으므로 다시 잡지 않는다 — A 경로와 같은 기존 지연 한계이고 C 가 새로 만드는 거부가 아니라서, 사용자 원칙대로 준비는 진행하고 경고 `path_end_latency_bound`(그때의 STATE 지연)를 기록하며, 실행 중 멈춤은 기존 경로 끝 정지 규칙(`pocket_stop`)이 그대로 맡는다. **주행거리와 깊이는 따로 본다(Codex 19 회차 P2-2)**: 늘어난 삽입 구간 주행거리(접근 끝 간격 + 목표 깊이)는 경로·hold 예측·누적 이동 오차(`e_along`·`e_lat` 상한)에만 넣고, `required_line_m`·`max_reach_m` 등 깊이 판정은 지금처럼 팔레트 앞면 기준 목표 깊이에 그 오차를 더해 계산한다 — 접근 끝만 더 물리면 주행거리는 늘어도 명목 목표 깊이는 그대로다. 승인된 접근 경로 범위를 넘으면 그 범위 안에서 다시 계획하고, 못 하면 지금처럼 준비 단계에서 거부한다. 앞면·이동·정지 오차와 요가 모두 가까운 쪽으로 겹쳐도 접근 중 날이 앞면에 닿지 않는다. 명목 배치·도착 요가 모자라도 이 간격을 지킨 경로는 시도한다. 늘어난 간격은 삽입 길이로 넘어가고 hold 누적 길이 계산에 들어간다.
- 제출은 기존 known-pallet 미션. 계획기는 지금 자리(렌즈 0.8 m)에서 접근 끝까지를 계획한다. 접근 끝(포크 끝 앞 0.10 m, 렌즈 약 0.45 m)까지 남은 거리가 정렬 직선(0.8 m)보다 짧으므로 **C 미션은 대개 후진(사례 C: 물러섰다 진입)을 포함한다** — 정렬 직선이 C 의 횡 보정(≤ 탐색 창)을 흡수하는 자리다. 그래서 C 는 `C_reverse` 승인이 사실상 필요하다(6 절).
- **SLAM hold 거리(독립 검토 P1-1).** 미션의 hold 는 접근 단계 시작에서 잡혀 인출까지 가고, 후진을 포함한 누적 이동이 `HOLD_MAX_M`(1.5 m, `real_autonomy.py` 582; `slam_pose.py` 318–327)를 넘으면 위치를 쓰지 않는다. 렌즈 0.8 m 자리에서 0.8 m 정렬 직선이면 후진 0.45 + 전진 0.80 + 포크 앞 0.10 + 삽입 0.18 = 1.53 m 로 삽입 끝 전에 넘는다. 그래서 C 정렬 직선은 `c_alignment_straight_m`(잠정 0.50 m — 후진 0.15 + 0.50 + 0.10 + 0.18 = 0.93 m)로 따로 두고, B·C 모두 채택 전에 **계획 경로의 hold 시작부터 삽입 끝(B 는 접근 끝)까지 누적 길이(후진 포함) + `hold_margin_m`(잠정 0.20 m) ≤ `HOLD_MAX_M`** 인지 보고, 넘으면 경고 `hold_budget`(예측 누적 길이)을 상태·기록에 남긴 채 채택한다(11판, 명목 예측). 실제로 hold 가 `HOLD_MAX_M` 을 넘는 순간은 단계마다 다르다(Codex 7 회차 P1-4). **삽입 단계**: 끝점·`lateral_fits`·`insert_yaw_bound` 를 `face_odom` 기준 오도메트리 상대 자세로만 판정하므로(10판, 아래) hold 초과가 삽입 깊이 기준을 옮기지 않는다 — ⑩b-3 은 C 삽입 끝 판정(`_real_insert_end` 자리)을 지도 경로가 아니라 이 상대 자세로 해야 한다. 차체·주변 장애물 충돌 보호는 그와 별개다: **삽입 중 실제 hold 초과는 지금처럼 멈춘다**(멈추는 쪽 보호; D5 우회의 점유 예외 영역이 옛 좌표에 남는 문제를 열지 않기 위해 대체 자세로 삽입을 잇지 않는다, Codex 8 회차 P1-2·9 회차 P1-3). 그래서 채택 전에 **삽입 구간에서 hold 가 넘을 것으로 예측되면 정렬 직선을 줄여(하한 `b_min_straight_m` 0.30 m) 다시 계획**하고, 그래도 넘으면 경고 `hold_budget` 과 함께 채택하되 삽입 중 실제 초과에서 멈춘다. **접근 → 삽입 전환과 첫 삽입 송신(Codex 10 회차 P1-2)**: 두 순간 각각에서 hold 가 유효해야 한다(초과하지 않음) — 첫 삽입 프레임은 실제 쓰기 직전에 다시 본다. 접근 중에 이미 초과해 대체 자세로 끝점에 왔다면 `lateral_fits` 가 통과해도 삽입 프레임을 보내지 않고 미션을 멈춘다(경고·기록 `hold_expired_before_insert`, 운용자는 재위치추정 뒤 B 부터). **접근 단계**(삽입 전까지): 파이프라인의 SLAM hold 규칙(유효한 대체 자세 = 선언 자세 + 연속 오도메트리, 같은 좌표계 장애물 증거가 있을 때만 경고로 계속)에 더해, 남은 경로·확인 영역·접근 끝점을 대체 자세와 같은 변환으로 옮기고 물리 여유(포크 여유·장애물 간격)를 다시 만족할 때만 계속한다. 대체 자세는 있으나 장애물 증거가 없거나 여유를 다시 못 세우면 멈춘다. ⑧ 의 C5 승인 증거에도 같은 누적 길이를 넣는다.
- 오차 예산: C 등록 때와 채택 전에 P5b 의 `fork_trial`(`tools/bundled_pallet_model.py`)을 부른다(A 의 배치 허용 항과 따로). 인식 등록본에서는 배치 항 자리에 인식 오차를 넣는다: `place_along_m = recognition_c.along_m + registration_drift.along_m`, `place_yaw_deg = recognition_c.yaw + registration_drift.yaw`(도), 그리고 함수가 돌려준 `place_lateral_tol_m` 이 `recognition_c.lateral_m + registration_drift.lateral_m` 이상이어야 한다. `longitudinal.feasible`·`budget.feasible` 이 참이 아니거나(`None` 포함) 횡이 모자라면 `d7_budget`(Codex 3 회차 P1). 11판: 이것은 명목 예산 판정이라 거부가 아니라 경고다 — 모자란 항과 값(횡·종·요, 예산 대비)을 등록본·상태·기록에 싣고 진행한다. 실제 날이 들어가는지는 물리 판정이 맡고, 그것들은 거부로 남는다(Codex 7 회차 P1-1·P2-1): ① **깊이 물리 상한**은 명목 결과와 따로 계산한다 — 두 날의 보수적 최대 도달(`max_reach_m`, 종방향 오차 = 인식 + 실제 드리프트 + 이동량 오차 + 정지 허용)이 실측 사용 깊이를 넘으면 `past_forward_limit`, 들기 직전 보수적 최소 지지 깊이가 들기 하한 밑이면 `short_of_lift_minimum` 으로 **들기 명령을 내지 않고** 삽입을 멈춘다(예: 목표 180 mm·종방향 오차 34 mm·사용 깊이 225 mm 면 최대 214 mm 는 통과, 최소 146 mm < 150 mm 라 들지 않음). 명목 `longitudinal.feasible` 이 거짓이라 모형 도구가 `along_total`·`op_reach` 를 비워도 이 상한은 따로 낸다; 낼 수 없으면 `depth_unknown` 거부. ② 포크 시험 `ready`(아래) — C 의 물리 판정에서는 `FitResult` 의 `max_reach_m` 과 `required_line_m`(깊이 선 요구)을 **①과 같은 독립 도달 상한**에서 낸다. 모형 도구가 명목 사전 종오차로 만든 요구 선을 그대로 쓰면 물리로 통과하는 경우가 `depth_line_short` 로 다시 막힌다(독립 최대 도달 214 mm·실측 선 229 mm·사용 깊이 225 mm 는 통과인데 명목 50 mm 로 만든 요구 선 234 mm 면 `ready=False`, Codex 8 회차 P2-4). ③ 실측 자세의 `lateral_fits`·삽입 중 요 상한(아래).
- **포크 끼워 보기 시험(Codex 4 회차 P1).** 위 계산이 통과해도 그 팔레트의 P5b 포크 시험(`fork_trial.py` `FitResult`)이 `ready` 가 아니면(`depth_short`·`fork_changed`·`lift_height`·`m_eff_negative` 등 — 예: 두 날의 최대 도달 204 mm 가 실측 사용 깊이 200 mm 를 넘음) 실제로는 들어가지 못한다. 그래서 C 등록·채택·최종 삽입 송신 모두 P5b 의 같은 관문 함수 `lateral_fits(result, offset_m, yaw_deg, budget_m)` 를 부른다: `yaw_deg` = **차체 요 항** + `recognition_c.yaw + registration_drift.yaw`(팔레트 자세의 불확실성만으로는 깊이를 따라 커지는 차체 요 오차가 빠진다 — 깊이 선 220 mm 에서 1° 가 3.8 mm, Codex 5 회차 P1), `budget_m` 에 `recognition_c.lateral_m + registration_drift.lateral_m` 을 기존 횡 오차 항과 더해 넣고(오차 기준은 P5b 와 같이 `error_reference: fork_tip` — 행 12b 의 외부 실측은 날 끝 평면의 전체 값이라 SLAM 항을 다시 더하지 않는다; 인식·드리프트 항만 더한다. 오프셋·예산은 팔레트 앞면 평면의 날 값, 후륜축 자세는 `offset_at_face_m` 으로 옮김; 차체 요는 `yaw_deg` 에서만 세고 예산의 heading 항으로 다시 세지 않는다), `ready` 아님(`depth_short`·`fork_changed`·`lift_height`·`m_eff_negative` 같은 물리 판정)은 `fork_trial_not_ready` 거부로 남고, `ready` 인데 등록·채택 때의 명목 항(추종기 요 허용·인식·드리프트 예산)으로 `lateral_fits` 가 거짓이면 경고 `d7_budget` 이다(11판). 최종 삽입 송신과 삽입 단계 매 구동 프레임의 `lateral_fits`(실측 상대 자세)는 날 간극 판정이라 거부(`insert_start_misaligned`·`insert_fit_bound`)로 남는다. 차체 요 항은 등록·채택 때 접근 끝 추종기의 요 허용(`yaw_tolerance_rad` 0.02 rad ≈ 1.15°, `core.py` 4275–4281)이고, 최종 삽입 송신 때는 **등록 앞면에 대한 실측 상대 요의 절댓값**이다. `offset_m` 은 실측 후륜축 자세의 앞면 좌표 횡 편차를 `offset_at_face_m(offset, yaw_deg=부호 있는 실측 상대 요, reference_to_face_m)` 로 앞면 평면에 옮긴 값이다 — 투영에는 **부호 있는** 요를 쓰고(절댓값을 넘기면 −21 mm·−1°·1.20 m 의 −41.9 mm 가 −0.1 mm 로 상쇄돼 통과함, 독립 검토 P1-4), `lateral_fits` 의 `yaw_deg` 에만 크기 + 불확실성을 쓴다. 삽입 송신 쪽은 P5b 가 A 에 거는 같은 자리에 인식 등록본의 값으로 건다.
- **깊이 판정의 요 상한을 삽입 내내 지킨다(Codex 6 회차 P1).** `FitResult` 의 두 날 최대 도달(`max_reach_m(target, *, along_error_m, yaw_max_deg, blades, lateral_offset_m)` — 바깥 날 모서리가 요로 더 들어가고, 관문이 통과시키는 횡 편차 `lateral_offset_m`(필수)도 요를 거쳐 깊이로 들어감 — 여기에 **`abs(자기 앞면 평면 오프셋) + 아직 열린 횡 오차 예산`(인식·드리프트 포함), 또는 승인된 횡 상한 전체**를 넘긴다(부호 있는 오프셋에 예산을 더하면 −20 + 10 → 10 mm 로 상쇄돼 실제 30 mm 를 놓친다 — 독립 재검토 P1); P5b API, feat/p8a2b-fork-trial 8d89a1e8 기준. 모형 도구의 예산에는 오차를 잰 점에서 앞면 평면까지 요가 옮기는 횡 `to_face_m` 항이 있고 횡 상한은 시험 `m_eff` 가 있으면 그것이다)은 만들 때의 요 상한 `yaw_max_deg` = 차체 요 상한(추종기 요 허용 0.02 rad) + SLAM 요 오차 e_ψ + 인식·드리프트 요로 계산한다. e_ψ 를 넣는 까닭(10판): 관문은 **추정** 요를 보고, 첫 송신의 횡 검사는 참 요 구간 [ψ̂ − e_ψ, ψ̂ + e_ψ] 를 쓴다. e_ψ 를 빼면 추정 요 1.1°·e_ψ 0.3°·인식·드리프트 0.7° 에서 참 요가 2.1° 까지 가고, 깊이 상한 202.51 mm 에 가능한 도달 202.81 mm 로 넘는다. **C 의 삽입 판정은 오도메트리 좌표의 상대 자세로 한다**(10판): 상대 요 ψ_rel = ψ_odom(차) − ψ(`face_odom`), 앞면 평면 횡 오프셋도 `face_odom` 기준. 지도 보정은 차분에서 사라지므로 SLAM 요 오차는 들어가지 않는다. 깊이 `yaw_meas` = 0.02 rad + e_rel + Δψ_cmd + 인식·드리프트 요(두 깊이 판정에 같이), e_rel ≤ θ₀ + k_curve × L_obs→end(곡선 주행의 D435i 자이로 연속 로그로 잰 오도메트리 요 오차율의 최댓값 × C 관측 정지부터 삽입 끝까지, θ₀ 는 저이동 회전), 등록 종방향 오차(`recognition_c.along_m` + `registration_drift.along_m`)와 삽입 방향 이동량 오차 e_along = k_dist × L 과 정지 허용 편차(깊은 쪽 8 mm·얕은 쪽 10 mm, 코드 값)를 합해 `along_error_m` 과 최소 들기 깊이에(C 는 `stop_m` 대신), 삽입 단계 매 구동 프레임도 `lateral_fits` 로 끼워 봄(`insert_fit_bound`), Δψ_cmd = ω_max × (STATE 계측부터 송신까지 + 명령 수명 0.10 s + 실제 정지 시간), ω_max·정지 시간은 D435i 자이로로 만료·DISARM 각각 잰 큰 값. 항이 승인 증거에 없으면 `insert_yaw_budget_missing`. 유도는 ⑩b 계획 10 절 ③. 송신 때 실측 요가 그보다 크면 횡 검사가 통과해도 실측 사용 깊이를 넘을 수 있다(198 mm·바깥 모서리 120 mm·2° 에서 차체 0.02 → 0.04 rad 면 204.6 → 207.0 mm, 사용 깊이 205 mm). 그래서 삽입 송신과 **삽입 단계의 매 구동 프레임**에서 등록 앞면에 대한 **추정** 상대 요의 절댓값이 그 차체 요 상한 안인지 보고(그러면 참 요는 차체 상한 + e_ψ 안이라 깊이 상한이 덮는다), 넘으면 그 프레임을 보내지 않고 삽입을 멈춘다(`insert_yaw_bound`, 미션 취소 → 운용자). 더 큰 요는 허용하지 않는다(그 요로 깊이를 다시 판정하는 길은 12 월 밖). 인식 등록본에는 사례 A 의 `placement_refusal`(승인 배치 대비 0.10 m/5°)을 쓰지 않는다.
- **접근 → 삽입 전환(P5b 합의, 계획 80285cad).** 접근 추종기는 8 mm·0.02 rad 안이면 도착으로 보고 `insert` 로 넘기지만, 그 자세의 날 끝은 L·tan(요)만큼 옆이다(1.29 m·0.02 rad ≈ 26 mm). 그래서 C 미션도 P5b 와 같이 접근 → 삽입 전환을 **실제 자세의 `lateral_fits` 통과 때만** 하고(아니면 `insert_start_misaligned`, 재시도는 운용자), 실차 접근의 도착 요 허용을 모형 도구 `budget.start_check.arrival_yaw_room_rad` 이하로 좁힌다(실차 한정, P5b 가 거는 같은 자리; C 채택 때 그 여유가 `None` 이거나 0 이하면 경고 `d7_budget` 을 남기고 추종기에는 기본 요 허용 `yaw_tolerance_rad` 0.02 rad 를 넘긴다 — 11판, 도착 뒤 실측 자세의 `lateral_fits` 가 날 간극을 판정한다). 그 여유는 P5b 와 같은 계산으로 낸다(P8a-2b e3b599aa): `build(place_lateral_m=` 인식 등록본의 채택 허용(인식 + 드리프트 횡) `)`, 배치 요는 절댓값, SLAM 요 오차 `slam_heading_deg` 를 도착 요 여유에서 빼고(없으면 `start_check.missing` → 거부), 채택값이 남은 예산보다 크면 `place_lateral_over_budget` → 경고 `d7_budget`(11판); 첫 송신에서 SLAM 요 오차는 선형 항으로 더하지 않고 각도에 넣는다(P5b 규칙, 계획 41e96204): 참 요 구간 [ψ̂ − e_ψ, ψ̂ + e_ψ] 의 양 끝마다 부호 있는 `offset_at_face_m(오프셋, ψ, 거리)` 와 깊이 선 요 항으로 `lateral_fits` 를 두 번 부르고 둘 다 통과해야 한다(한쪽 끝만 보면 −15 mm 오프셋이 상쇄돼 통과할 수 있음). 인식 등록본에서는 ψ̂ 이 등록 앞면에 대한 실측 상대 요다. **C(10판)**: 이 구간은 [ψ_rel − e_rel − Δψ_cmd, ψ_rel + e_rel + Δψ_cmd](오도메트리 좌표 상대 요, 위 항)로 바뀌고, 예산에 오도메트리 횡 오차 e_lat 를 더한다. 도착 요 여유에서 `slam_heading_deg` 를 빼는 대신 e_rel 을 뺀다.
- C5: `approach`·`insert` 경로 자세를 `recognition_range` 합집합 통로에 대조한다. 후진이 있으면 그 방향의 승인(6 절)도 있어야 한다(`case_reverse_not_approved`).
- 삽입 끝: A 는 기존 `_real_insert_end` 그대로, C 는 `face_odom` 기준 오도메트리 상대 자세로 판정한다(11판, 위 hold 항).

## 6. 운용 승인(Codex 1 회차 P2-3)

지금 사전 조건 기록은 사례 A 만 승인한다(`real_preconditions.py` 38 `APPROVED_CASES = ["A"]`, C4 `port_review`·C9 `s10_speed` 의 `approved_cases`). 인식 경로는 운용에서 **행 0 과 D2 승인 전에는 닫힌다**: 사전 조건 기록에 `recognition` 항(C? 번호는 ⑧·총괄과 맞춤 — binds: `spec_hash`, `config_hash`, D7 `recognition_c.cells_hash`, `range_revision`)이 `pass`|`approved_limited` 이고, C4/C9 의 `approved_cases` 가 `B`(전진만)·`C`·`C_reverse` 를 포함해야 `recognize`·B·C 등록이 열린다. 이 값을 정하는 것은 총괄(D2)이고 ⑩ 은 검사만 만든다. HIL·리그 시험은 시험 기록으로 연다.

## 7. A 대비 경로 전환

B 가 후보를 못 내거나(`no_candidate`·`b_unresolved`), C 가 `c_unresolved`·`c_ambiguous`·창 밖·D7 밖이면 운용자는 A(지도에서 자리를 찍고 줄자·바닥 표시로 놓기, 테이프 출발점에서 시작)로 간다. 전환은 새 등록(`pose` 를 싣는 A 형태)이고 그 자체로 이전 인식 등록본·확인·인계 기록을 무효로 한다. A 등록본의 확인 범위는 `insert`, 제출 검사는 지금 그대로.

## 8. 실패·폐기

| 사건 | 결과 |
|---|---|
| 관측 중 정지 구간 끝(움직임·재위치추정) | `stop_ended`, 다시 `recognize` |
| 카메라 재연결 / 장착 지문 변경 | 고리의 `commit_if_valid` 거부 `camera_changed` / `mount_changed`, 후보 표 비움 |
| 등록 뒤 지도 보정의 투영 차이가 허용을 넘음 | 경고 `correction_moved`(성분별 값), 실제 차이를 물리 판정의 드리프트로(11판) |
| 등록 뒤 깊이 수신 공백·카메라 상실 | 4.3 `recognition_stale`(전체 토큰) |
| B 경로에 후진 / 정렬 직선이 짧음 / 포크 여유 부족 | `b_reverse` / `b_too_close` / `b_fork_clearance` |
| 동결 자세를 지금 보정으로 옮기니 범위·방향 관문을 잃음 | 그 후보 보류 `outside_recognition_range`·`face_direction`, 관문 `recognition_stale`(4.3-5, 11판) |
| 인계 기록 쓰기 실패 / 재기동 뒤 기록 없음·불일치 | `handoff_write_failed` / `parent_invalid` → B 부터 |
| C 의 인식 오차 + 등록 드리프트가 명목 삽입 예산을 넘음 | 경고 `d7_budget`(항·값 기록) 뒤 진행; 날 간극은 송신·삽입 프레임의 실측 `lateral_fits` 가 판정(11판) |
| 포크 시험이 `ready` 아님(물리 판정) | `fork_trial_not_ready` → A |
| 두 날 보수적 최대 도달이 사용 깊이를 넘음 / 들기 직전 최소 지지 깊이 미달 / 물리 상한 산출 불가 | `past_forward_limit` / `short_of_lift_minimum`(들기 명령 없음) / `depth_unknown`(11판) |
| 삽입 중 실측 요가 깊이 판정의 차체 요 상한을 넘음 | `insert_yaw_bound`, 프레임 안 보냄·미션 취소 |
| 계획 경로의 hold 누적 길이 + 여유가 1.5 m 를 넘음(예측) | 삽입 구간이면 정렬 직선을 줄여 재계획, 그래도 넘으면 경고 `hold_budget`(예측 길이 기록) 뒤 채택; 접근 중 실제 초과는 파이프라인 SLAM hold 규칙, 삽입 중은 멈춤(11판) |
| B 실제 관측 거리가 B 판정 칸 밖 | `b_distance_out`(후보 없음) |
| C 미션이 첫 구동 전에 `recognition_stale` 로 끝남 | 같은 인계 아래 C 교체(새 C 등록) |
| 관측 뒤 사람이 팔레트·통로를 건드림 | 운용자 정지·취소 → B 부터(소프트웨어 검출 없음) |
| 후보 기한 지남 | `candidate_expired` |
| B 미션 취소·일시정지·실패 | 인계 없음 → C 불가, B 부터 |
| 인계 뒤 차가 움직임 | 경고 `parent_moved`(이동량 기록), 인계 비우고 B 관측부터(필요하면 재위치추정, 승인된 B 관측 자리에서 재출발, 11판) |
| 인계 뒤 오도메트리가 끊김(`odom_gen` 다름) | `parent_invalid` → B 부터 |
| hold 를 넘긴 채 대체 자세로 끝난 B | 인계 없음, 경고·기록 뒤 재위치추정 → B 관측부터(11판) |
| 접근 중 hold 초과 뒤 대체 자세로 접근 끝 도착 | 삽입 송신 없음 `hold_expired_before_insert`, 미션 멈춤(11판) |
| 삽입 중 실제 hold 초과 | 멈춤(지금처럼) |
| 등록 뒤 보정으로 투영한 팔레트 발자국 + 여유가 고정된 `c_region` 밖 | 삽입 프레임 없음 `c_region_exceeded`, 미션 종료·예외 해제 → B 재출발(11판) |
| 링크 끊김·현장 복구 | 기존처럼 확인 무효, 후보 표·인계 기록 비움 |

## 9. 시험(먼저 씀)

- 단위 `test_stop_window.py`: 구간 열림·닫힘, 재위치추정으로 닫힘, `covers` 는 열린 구간만, 경계 시각.
- 단위 `test_recognition_worker.py`: N 개가 모일 때까지 상한 갱신, 모인 틱에 동결(뒤의 보정·자세 변화를 안 씀), 적용 대조 각각 폐기, 외참 한 번만(이중 적용 회귀), 앞면 → 팔레트 중심(깊이/2), `face_direction`, 범위 밖 후보 표시만, 범위 단계 분리(11판: 동결 자세를 보정으로 옮겨 범위 관문만 다시 봄, 재군집 없음), 운용 경로에 참 자세 없음(서명), `judge_b`·`judge_c` 가 재판정 도구와 같은 함수.
- `real_loop` 리그(`tests/unit/live/real_loop_rig.py`): B 등록 거부 표 전부, arbiter 의 두 입력 형태, 확인 범위(`approach` 확인으로 삽입 제출 거부), 4.3 의 관문(정지 구간·토큰·`reloc_key`·장착·동결 자세의 범위 관문을 등록 뒤 다음 틱에 깨서 준비·ARM·첫 프레임에서 거부; 깊이 공백만 있는 토큰 무효; 평행이동 0·회전 0.4° 보정이 3 m 팔레트에서는 경고 `correction_moved` 이고 그 21 mm 가 드리프트로 물리 판정에 들어감, 11판), 출발 기준 셋(A 테이프·B 관측 자리·C 인계 자세 — 네 관문 모두), `approach_only` 에서 D5 예외·도킹 격자 없음·키운 장애물, `approach_stopped` 정상 종료 → 래치 → DISARM 확인 전에는 인계 없음 → 해제 → 인계 기록 → `rearm` 뒤 C, B 접근만 계획(`plan_approach`)·실제 자리에서 정한 정렬 직선(1.35 m 자리에서 후진 없음)·`b_too_close`·후진 거부·합집합 장애물 여유, 인계 기록 쓰기 실패 시 인계 없음·네 관문이 내구 기록만 읽음(메모리 값을 바꿔도 결과 같음)·일련번호 불일치 거부, `fork_trial` 성분별 드리프트(명목 예산 미달·물리 통과 → 경고 `d7_budget` 뒤 진행; 깊이 9 mm 로 최소 지지 깊이가 하한 밑 → 들기 명령 없음 `short_of_lift_minimum`; 목표 180·오차 34·사용 깊이 225 mm 반례; 물리 상한 산출 불가 → `depth_unknown`, 11판), C 접근 끝 간격(앞면 오차·이동량 오차·정지 오차와 요 상한의 바깥 모서리 전진이 함께 가까운 쪽으로 작용해도 간격 ≥ `approach_clear_m`; 끝점은 안전하지만 후진·재정렬 중간에 키운 발자국에 닿는 경로, 횡 미끄럼 `e_lat` 만으로 닿는 경로는 채택 안 됨), 명목 미달·물리 통과(독립 최대 도달 214·실측 선 229·사용 깊이 225 mm)가 `depth_line_short` 없이 진행, 도착 요 여유 0 이하 → 경고와 기본 요 허용으로 접근, 도착 뒤 `lateral_fits` 가 판정, 포크 시험 `depth_short` 면 횡·깊이가 통과해도 `fork_trial_not_ready`(등록·채택·삽입 송신), 삽입 송신의 요 = 실측 상대 요 + 인식·드리프트 요(깊이 선 220 mm·여유 10 mm·요 상한 2° 에서 차체 1° 가 더해지면 거부), 삽입 중 실측 요가 0.02 → 0.04 rad 로 커지면 횡이 통과해도 `insert_yaw_bound` 로 멈춤, 원점 혼동 회귀(base 와 후륜축을 섞으면 앞면이 0.34 m 어긋남 — 관측·`b_face_base`·C 창 중심은 base, 출발 비교는 후륜축), 앞면 투영에 부호 있는 요(−21 mm·−1°·1.20 m → −41.9 mm), `hold_budget`(0.8 m 직선 C 경로 1.53 m 는 정렬 직선을 줄여 재계획, 0.30 m 로도 넘으면 경고 뒤 채택; 삽입 중 실제 hold 초과 → 멈춤; 접근 중 초과 → 대체 자세로 도착 → 횡 간극 통과 → 삽입 송신 없음; 전환 때는 유효하고 첫 삽입 프레임 쓰기 직전에 초과 → 첫 바이트 없이 `hold_expired_before_insert`; C 접근 직선 진입 직전 예외 영역 안의 새 점유 → 정지(예외는 전환 뒤에만 열림); 전환 뒤 스냅숏 워커 결과를 한 틱 늦추면 대기 중 송신 없음 → 설치 뒤 정상 송신; 전환 뒤 대기 중 팔레트 앞 빈 간격(`c_region` 밖이지만 접근용 확장 경계 안)에 새 점유 → 첫 삽입 바이트 없음; 확인한 `c_region` 으로 첫 삽입 프레임까지 정상 송신(`d5_region_mismatch` 없음) — 팔레트 앞면 원시 스캔을 칸 경계에 걸치게 넣어 실차 격자 계산을 거친 뒤에도(팔레트를 격자 축에 대해 45° 돌리고 반사점을 칸의 반대쪽 모서리 가까이 둔 배치 포함) — 전환 자세에서 시작하지 않고 C 미션 준비부터 예외 없이 접근을 끝내고(일반 격자·실시간 정지 판정에 걸리지 않음, 앞면이 허용 오차만큼 가까운 쪽으로 치우친 배치 포함) 첫 삽입 프레임까지; 정지 여유가 계획기 여유보다 큰 구성에서도 예외 없이 접근 끝(도착 허용 안)에 도달 — 승인된 STATE 지연·정지 호 표본 간격·정지 상태 속도 상한을 넣은 리그에서 실차와 같은 `path_end_slack_m` 분기로 도착 허용 밖 대기가 없고, 새 명령·미확인 출력은 기존 제한 그대로; 정지 호가 묶는 경우 → 접근 끝을 더 물려 도달, 경로 끝 상한만 부족한 경우(STATE 지연 45 ms) → 다시 잡지 않고 경고 `path_end_latency_bound` 뒤 기존 `pocket_stop`; 두 상한이 동시에 부족한 경우 → 먼저 접근 끝을 물려 정지 호를 다시 검증(경고만으로 진행하지 않음); 정지 호는 통과하지만 마지막 직선에 미확인 칸이 남아 경로 끝 상한이 낮은 경우 → `path_end_latency_bound` 로 넘어가지 않고 기존 장애물 증거 처리; 접근 끝만 더 물렸을 때 삽입 주행거리는 늘고 명목 목표 깊이는 그대로, 늘어난 누적 이동 오차로 `max_reach_m` 이 물리 상한(사용 깊이)을 넘으면 삽입 보류(`past_forward_limit`, Codex 20 회차 P2-2); 바로 옆 별개 점유는 보존된 채; 등록 뒤 횡 21 mm 보정에서 투영 발자국 + 여유가 `c_region` 안이면 경고 뒤 송신, 밖이면 `c_region_exceeded` 로 첫 삽입 바이트 없음 → 미션 종료·예외 해제 → 재위치추정 필요 여부를 거쳐 승인된 B 관측 자리에서 새 B 제출까지; 목표 점유를 남긴 채 접근은 우회하고 삽입·인출을 포함한 미션 준비가 성공; 접근 중 대체 자세는 있으나 장애물 증거 없음, 또는 그 반대 → 멈춤; hold 를 넘긴 채 끝난 B → 인계 없음 → 재위치추정 → 승인된 B 관측 자리에서 새 B 제출까지, 11판), `b_distance_out`(1.25 m), C 교체(첫 구동 전 `recognition_stale` 뒤 새 C 등록 허용, 첫 구동 뒤 거부), 인계 대조 단계 셋(C 등록 전 B 일련번호, 뒤 C 의 parent, 제출 뒤 미션 ID), 틱이 P4 잠금을 잡지 않음(ARM·첫 프레임은 `send_guard` 의 `rec`, `busy` 면 송신 없음), C 는 투표 재실행 없이 고른 앞면만 범위 재검사, 같은 보정 값이면 재판정 안 함, 인계 조건(11판: 인계 뒤 움직임 → 경고 `parent_moved`·인계 비움·B 관측부터, 출발 허용 밖이면 콘솔이 차이를 보이고 승인 자리에서 새 B 제출까지; `odom_gen` 단절 → `parent_invalid`; 유예 안 재정지; 재위치추정), C 등록 → 삽입 미션, A 전환 무효화, 기존 A 경로 회귀 없음.
- 재생 게이트(러너·임무 코어 변경이므로 필수 — `_span_*` 를 D5 조건과 무관하게 돌리는 변경도 러너 동작 변경, 실차-전체-파이프라인 합의), 운영 HIL(B 접근 전용 확인으로 접근이 열리고, C 등록본 확인 전에는 삽입이 거부됨), Isaac live smoke(조립 변경 — GPU 는 총괄에 먼저 물음).

## 10. PR 나눔

- ⑩a: `stop_window.py` + 후보 작업자 + ⑨ `judge_b`·`judge_c`(재판정 도구 `operate` 와 공용) + 시험. 게이트 없음.
- ⑩b: `real_loop`·`core`·arbiter·콘솔(등록 두 형태, 확인 범위, 유효성 관문, 출발 기준, `approach_only`, 인계, C), 사전 조건 검사, 리그·HIL 시험, 재생 게이트·Isaac smoke. ⑤b·⑥·⑧ 중 먼저 들어간 것 뒤에 main 을 병합해 맞춘다.

## 11. 남는 위험

- **C 삽입 예외 띠(11판, Codex 14 회차 P1).** `c_region` 은 팔레트 자세 오차 폭과 격자 래스터 여유(5.3, 반경에 따라 0.1–0.2 m 남짓)만큼 팔레트 밖을 포함한다 — 관측 전 확인과 구역 통제가 적용되는 범위는 콘솔에 표시되는 `c_region` 사각형 전체다(Codex 17 회차 P3). 그 띠 안에 놓인 별개 물체는 깊이·LiDAR 반사로 팔레트와 구분하지 못해 삽입 때 지워진다. 4.2 의 구역 통제(B 관측 전부터 주행 구역의 출입·적치 금지, 이미 놓인 물체가 없는지 그때 확인, 운용자 즉시 정지)가 막는다. 띠의 폭은 위 식으로 고정되고 등록 뒤 보정으로 넓어지지 않는다(Codex 15 회차).
- 인계 뒤 차가 움직이면 B 관측부터 다시 한다(시간 비용, 안전 쪽; 11판은 경고·기록 뒤 이어 감).
- **관측 뒤 팔레트가 밀리는 것은 소프트웨어가 보지 못한다**(독립 검토 P1-3): D5 우회는 등록 영역 안 변화를 검사하지 않고, 관측·인계·등록의 결속은 차·지도·카메라의 변화만 본다. B 관측 전부터 삽입 끝까지 구역 통제(후진·정지 여유까지 든 주행 구역, 전 구간을 보는 운용자의 즉시 정지)와 운용자 정지·취소에 기댄다 — 이 조건에서 삽입 중 추적을 12 월에 넣을 필요는 없다고 독립 재검토가 판단. 삽입 중 추적(7e-2b)은 12 월 밖.
- C 미션은 렌즈 0.8 m 자리에서 시작해 정렬 직선이 짧다. 계획기가 후진을 고르면 시간이 늘고 그 방향 승인과 C5 통로가 필요하다.
- B 접근의 포크 여유는 잠정 오차(탐색 창, 정지 오차 0.05 m)에 기댄다 — 행 12b 의 실측 정지 오차가 오면 다시 본다.
- 후보 표시는 기존 지도 위 겹침뿐이다. 후보가 둘 이상이면 ID 로 고른다.
- ⑨ 10 절의 판정 위험(포크 높이 깊은 곳의 막힘 등)은 그대로 이어진다.

## 12. 정할 것(⑥·⑧·총괄)

- (정함, 2026-12-04) B 관측 자리 = `recognition_range.b_observe_rear`, 출발 허용은 A 와 같은 값, 인계 기록은 P4 `b_handoff` — ⑧·⑥.
- D7 에 `registration_drift`(횡 10 mm·깊이 10 mm·요 0.5°) 항을 더하고 인식 등록본에서 `fork_trial` 의 배치 항 자리에 넣는 것 — ⑥ 의 예산 함수.
- `recognition_range` 승인 증거에 '꼭짓점 × 출발 허용 끝에서 전진만의 접근'을 넣는 것 — ⑧.
- 계획 0.2 '계산 중 보정 변경 시 폐기'를 '재위치추정 세대 변경 시 폐기, 같은 세대 안 보정 값 변화는 범위 재판정'으로 읽는 것 — 실차-전체-파이프라인(계획 문장).
- 인식 등록본의 값을 P5b `lateral_fits` 의 삽입 송신 관문에 거는 자리 — P5b/⑥.
- `b_observe_distance_m` 잠정 1.5 → 1.75(범위 반폭 + 출발 허용이 B 판정 칸 1.50–2.00 m 안), C5 승인 증거에 hold 누적 길이, 승인 때 위치·요 × 출발 자세 조합별 렌즈–앞면 투영 거리가 B 칸 구간 밖이면 그 조합 제외 — ⑧.
- ⑤b 고리 조회가 `now` 를 받아 공백·상실까지 판정하는 호출(`ring.token_valid(token, now)`) — ⑤b.
- 승인 기록의 `recognition` 항 번호와 `approved_cases` 값 — 총괄(D2)·⑧.
- `StopWindowTracker.update` 서명 변경(1 절 ①) — ⑥·⑧ 에 알림.

## 13. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex 1 회차(스레드 01a23c9c) | 두 미션 선택은 계획과 양립 | 0 절 |
| 11판(2026-12-05, 사용자 원칙·총괄 배정) | `d7_budget`·`hold_budget`·`parent_moved` 가 명목 미달로 시나리오를 멈춤 | 명목 예산 초과는 경고·기록, 물리 판정(`fork_trial_not_ready`, 실측 `lateral_fits`, `insert_yaw_bound`)·오도메트리 끊김(`parent_invalid`)은 거부 유지(5.1·5.2·5.3·8) |
| 11판 Codex 26 회차 | 새 P1/P2 없음(수렴) | — |
| 11판 Codex 25 회차 | P2 경로 끝 상한이 낮아진 원인 | `path_end_latency_bound` 는 `reached_end` 참·`blocked`·`first_unknown_m` 비었을 때만, 미확인 칸 사례 리그 |
| 11판 Codex 24 회차 | 경고 + 기존 정지 유지는 수용; P2 두 상한 동시 부족의 우선순위 | 두 상한을 각각 비교, 정지 호 부족이면 먼저 더 물림, `path_end_latency_bound` 는 정지 호가 덮었을 때만; 동시 부족 리그 사례 |
| 11판 Codex 23 회차 | P2 경로 끝 상한이 묶으면 더 물려도 해결 안 됨 | 정지 호 제한 → 다시 잡음, 경로 끝 제한 → 기존 A 와 같은 지연 한계라 새 거부 없이 경고 `path_end_latency_bound`·기존 `pocket_stop` 이 멈춤을 맡음(사용자 원칙), 리그 두 경우 |
| 11판 Codex 22 회차 | P2 새 명령 상한과 정지 상태 가능 운동 상한 구분 | 준비 검사·리그는 실차와 같은 `path_end_slack_m` 분기, 새 명령·미확인 출력은 기존 제한 |
| 11판 Codex 21 회차 | P2 정지 호 속도 상한(지연·감속·표본 간격)으로 도착 허용 밖 대기 | 준비 단계에서 실제 `DrivePermission` 을 도착 허용 바깥 경계까지 돌려 허용 속도 > 정지 상태 속도 상한 확인, 아니면 더 물림; 그 조합 리그 시험 |
| 11판 Codex 20 회차 | P2 정지 여유에 외곽 팽창 / 깊이 회귀 기대값 | 실제 정지 호 여유(외곽 팽창 + 표본 간 이동 + 기본 여유), 정지 여유 우세 구성 도달 시험; 명목 깊이 불변 + 늘어난 오차로 물리 상한 넘으면 보류 |
| 11판 Codex 19 회차 | P2 격자 간격에 앞면 위치 오차 / 주행거리와 깊이 구분 | 격자 간격은 투영 앞면의 가까운 쪽 경계에서 래스터 + max(계획기, 실시간 정지) 여유; 주행거리는 경로·hold·누적 오차에만, 깊이 판정은 앞면 기준 목표 깊이 + 오차 |
| 11판 Codex 18 회차 | P2 정상 팔레트 점유가 예외 전 C 접근을 막음 | 접근 끝 간격 = max(물리 간격, 래스터 여유 + 계획기 차체 여유), 늘어난 길이를 삽입·인출·도달 대조·hold 에 반영, 준비부터 첫 삽입 프레임까지 이어지는 원시 스캔 시험 |
| 11판 Codex 17 회차 | P2 회전한 팔레트에서 반경 + 칸 둘이 점유 칸을 못 덮음; P3 11 절 띠 범위 | 여유 = `_reach_offsets()` 점유 칸의 반사점에서 가장 먼 모서리까지 거리(방향 무관, 등록 때 격자 코드로 계산), 45°·모서리 배치 시험; 11 절은 표시된 `c_region` 전체 |
| 11판 Codex 16 회차 | P2 등록 때 고정할 래스터 여유 상한 / `c_region_exceeded` 뒤의 종료·복귀 | 승인 거리·스캔 나이 상한의 팽창 반경(12.5 mm 올림) + 칸 둘, 관문은 지금 여유와 드리프트 허용분을 따로; 미션 종료·예외 해제 → B 재출발 |
| 11판 Codex 15 회차 | 띠는 폭이 고정되고 관측 전 확인·통제가 있으면 남는 위험으로 가능; P2 고정 영역과 등록 뒤 드리프트 / 팔레트 자체 반사가 경계 칸에 남음 | `c_region` 등록 때 고정, 관문에서 투영 발자국 + 여유 ⊂ `c_region` 아니면 `c_region_exceeded` 보류; 격자 팽창·칸 반올림만큼 키움, 원시 스캔 경계 시험; 4.2 확인 문구에 팔레트 앞(새 칸 없음) |
| 11판 Codex 14 회차 | P1 키운 발자국 여유 안의 별개 장애물; P2 좁힌 영역과 확인 결속 | `c_region` = 팔레트 자세 불확실성만큼만 키운 발자국(접근 확장과 분리), 남는 띠는 11 절 위험·4.2 통제, C `register_serial` 에 결속해 확인·적용 같은 값 |
| 11판 Codex 13 회차 | P1 삽입용 예외가 새로 잡힌 별개 장애물까지 지움; P2 인출 검증 격자 | C 예외 영역은 키운 목표 발자국으로만(앞 0.60 m 띠 없음), 인출은 들어 올린 목표 칸을 뺀 격자, 두 시험 |
| 11판 Codex 12 회차 | P2 예외를 연 뒤 스냅숏 대기 / 준비 때 삽입 경로 검증에 도킹 격자 필요 | 전환 뒤 바퀴 0·예외 열기·스냅숏 설치 대기·쓰기 직전 재확인 순서, 준비는 접근에 일반 격자 + 키운 발자국·삽입 검증에 도킹 격자 |
| 11판 Codex 11 회차 | P1 C 접근 중 실시간 D5 점유 예외 / 발자국 확장에 `e_lat` 빠짐; P2 전환과 첫 송신 사이의 hold 만료 시험 | 계획용·실시간 예외 모두 첫 삽입 송신에서만 열림, 확장에 `e_lat`, 첫 프레임 쓰기 직전 재확인과 그 시험 |
| 11판 Codex 10 회차 | P1 접근 경로 중간의 간격 / 접근 중 hold 초과 뒤 첫 삽입 송신; P2 B 재관측 뒤 재출발 조건 | 경로 전체를 키운 발자국에 대조(도킹 예외는 삽입 전까지 없음), 전환·첫 삽입 송신에서 hold 유효 확인(`hold_expired_before_insert`), 재위치추정·승인된 B 관측 자리·C5 를 다시 만족하는 기존 B 재출발 |
| 11판 Codex 9 회차 | P1 C 접근 간격이 오차 상한에서 0·모서리 전진 / 확장 창의 C 결과 하나로 B 근거 상속 / 삽입 중 hold 전환의 점유 예외; P2 hold 를 넘긴 B 의 인계 | 접근 끝 자세의 바깥 모서리 도달 + `approach_clear_m`; 움직였으면 상속 대신 B 재관측(근거를 이동 너머로 안 넘김); 삽입 중 hold 초과는 멈춤 + 채택 전 정렬 직선 재계획; hold 를 넘긴 B 는 인계 없이 B 재관측 |
| 11판 Codex 8 회차 | P1 C 접근 간격에 이동량 오차 빠짐 / 삽입 중 hold 초과의 공통 보호; P2 창 영역에 요 오차의 거리 효과 / `required_line_m` 이 명목 사전값; P3 `_real_insert_end`·출발 기준 문구 | 간격에 `e_along`, 삽입 중에도 대체 자세+장애물 증거 둘 다, 후륜축→base→앞면 전파 영역, 같은 독립 상한에서 `max_reach_m`·`required_line_m`, 4.5·5.3 문구 |
| 11판 Codex 7 회차 | P1 깊이 하한이 `d7_budget` 과 함께 경고로 내려감 / C 접근 중 접촉 / 이동 뒤 C 가 같은 팔레트인지 / hold 초과 뒤 삽입 기준 이동; P2 물리 상한이 명목 결과에 기댐·도착 요 허용 / 이동 뒤 출발점·`odom_gen` / 4.3·8·9 정리 | 5.3 물리 깊이 상한 따로(`past_forward_limit`·`short_of_lift_minimum`·`depth_unknown`), C 접근 끝 보수 간격, 5.1 창 유일성으로만 B 근거 상속, 삽입은 odom 상대·접근은 대체 변환 결속, 도착 요 기본 허용, C 출발 = C 관측 정지 자세·`odom_gen`, 4.3-2 경고·4.3-5 동결 자세, 8·9 갱신 |
| | P1-1 C 는 B 정지점에서 제출·출발 못 함(테이프 출발점 관문 넷) | 4.4 미션별 출발 기준, 네 관문 모두 |
| | P1-2 B 끝 → 인계 전이 없음(종료 반환 무시, 래치, SLAM 해제 때 보정 증가, 유예 판정) | 4.5 정상 종료·래치·해제 뒤 인계 확정, hold 중 `b_face_base`, 5.1 MCU 정지 연속 |
| | P1-3 등록 뒤 관측 무효에도 삽입 제출이 살아남음 | 4.1 등록도 `commit_if_valid` 안, 4.3 다섯 관문의 유효성 |
| | P1-4 외참 이중 적용·앞면을 중심으로 등록 | 3.3 외참 한 번·odom 저장, 4.1 팔레트 중심, `face_direction` |
| | P1-5 B 접근에서 포크가 실제 앞면을 넘을 수 있음 | 4.4 D5 예외·도킹 격자 없음, 장애물 키움, `gap_c` 하한 |
| | P2-1 `basis` 값·arbiter 입력 형태 | 4.1 `operator_input` 그대로, 두 입력 형태 |
| | P2-2 `bundled_candidates` 만으로는 ⑨ 판정 규칙이 안 됨, C 창 기준 | 3.3 `judge_b`·`judge_c` 공용, 5.2 `b_face_base` |
| | P2-3 프레임 대기 동결 시점, 승인 범위 | 3.2, 6 절 |
| | P3 `update` 서명, `_span_*` 가 D5 조건에 묶임 | 1 절 ①, 2 절 `_span_active` |
| Codex 2 회차(같은 스레드) | 두 미션 양립, 출발 관문·중심 변환·고리 잠금 반영 확인 | — |
| | P1-1 보정 변환 비교는 먼 점의 회전 효과를 못 봄(3 m·0.4° → 21 mm) | 4.3-2 투영 차이(앞면·팔레트 중심·출발 자세), 허용을 D7 항으로 |
| | P1-2 깊이만 끊기면 C 등록본이 살아남음 | 4.3-3 전체 토큰·공백·상실을 현재 시각으로 |
| | P1-3 인계에 DISARM 확인·rearm 필요 | 4.5 `_disarm_confirmed()`, 인계 뒤 `rearm` → C 순서 |
| | P1-4 공칭 B 자리에서 계획기가 후진(prealign 0.8 m) | 4.4 B 정렬 직선 줄임·전진만(`b_reverse`), C 는 대개 후진 → `C_reverse` 승인 |
| | P2-1 실행 안 할 삽입이 B 계획을 실패시킴 | 4.4 `plan_approach`(접근만) |
| | P2-2 탐색 창은 B 공통 편향의 상한이 아님 | 4.4 장애물 = 승인 범위 전체의 발자국 합집합, `b_fork_clearance` |
| | P2-3 계산 중 보정 변경에도 범위 판정이 옛 보정 | 3.2·3.4 투영 허용 넘으면 폐기 |
| 실차-전체-파이프라인(2026-12-04) | 넷 수용, `b_observe_rear`·`b_observe_missing`·P4 `b_handoff`·재생 게이트 | 1 절 ②, 4.5, 9·12 절 |
| Codex 3 회차(같은 스레드) | 전체 토큰·DISARM 뒤 rearm·접근 전용 계획 해소 확인 | — |
| | P1 등록 드리프트가 횡에만 들어감(깊이 155 → 146 mm < 150) | 4.3-2·5.3 성분별(횡·깊이·요)로 `fork_trial` 에, `d7_budget` |
| | P2-1 범위 가까운 쪽(1.35 m)에서 고정 0.60 m 직선도 후진 | 4.4 제출 때 실제 거리로 직선, `b_too_close`, ⑧ 승인 증거에 꼭짓점 전진 경로 |
| | P2-2 허용 안 보정 변화로도 범위 판정이 뒤집힘 | 3.3 범위 단계 분리, 3.4·4.1·4.3-5 에서 지금 보정으로 재판정(`range_changed`) — 정지 중 보정이 스캔마다 바뀌어 '변하면 폐기'는 쓰지 않음 |
| | P2-3 C 출발 기준이 내구 기록에서만 와야 함 | 4.5 인계 완료 = P4 쓰기 성공, 네 관문이 그 기록만 읽고 팔레트·일련번호·현재성 대조 |
| Codex 4 회차(같은 스레드) | 성분별 드리프트·실제 출발점 직선·P4 쓰기 뒤 인계 반영 확인 | — |
| | P1 횡·깊이 예산이 통과해도 포크 시험이 `ready` 아니면 못 들어감 | 5.3 등록·채택·삽입 송신에 P5b `lateral_fits`(`ready` 포함), `fork_trial_not_ready` |
| | P2-1 인계 대조가 C 정상 경로와 맞지 않음(관측 시작엔 C 등록 없음 등) | 4.5 단계별 대조 셋, B 증거 보존 |
| | P2-2 C 에 B 투표 재판정을 그대로 못 씀, 적용과 값 변화 구분 | 3.3 C 는 고른 앞면만 `range_check_c`, 값이 바뀔 때만 재판정·기억, 세대 변경은 폐기 |
| | P2-3 관문에서 P4 잠금을 다시 잡으면 대기·재진입 예외 | 4.5 잠금 계약(쓰기 스레드·사본·`send_guard` 의 `rec`) |
| Codex 5 회차(같은 스레드) | 4 회차 넷 반영 확인, 새 P2 없음 | — |
| | P1 `lateral_fits` 요에 차체 요 오차가 빠짐(220 mm·2°+1° → 7.7 vs 11.5 mm) | 5.3 요 = 차체 요 항(등록·채택: 추종기 요 허용, 송신: 실측 상대 요) + 인식·드리프트, 예산 heading 항과 이중 계산 안 함 |
| Codex 6 회차(같은 스레드) | 횡 P1 해소, 새 P2 없음 | — |
| | P1 삽입 중 요가 커지면 `FitResult` 의 최대 도달이 낡음(204.6 → 207.0 mm > 205) | 5.3 최대 도달의 요 상한을 삽입 송신·삽입 매 프레임에서 실측 요로 지킴, 넘으면 `insert_yaw_bound` |
| Codex 7 회차(같은 스레드) | **새 P1/P2 없음 — 수렴**(취소는 기존 정지 경로, 포크가 들어간 뒤면 `recovery_required` 유지 확인) | — |
| 새 스레드 독립 검토(적히지 않은 전제, de59fe78) | P1-1 C 명목 경로가 hold 1.5 m 를 넘음(1.53 m) | 5.3 C 정렬 직선 0.50 m, B·C `hold_budget`, C5 증거 |
| | P1-2 판정(base_link)과 오도메트리(후륜축) 원점이 섞이면 0.34 m 어긋남 | 3.3 원점 규약, 시험 |
| | P1-3 관측 뒤 팔레트가 밀려도 결속이 그대로 | 4.2 확인 문구·시연 절차, 11 절 남는 위험(소프트웨어 검출은 12 월 밖) |
| | P1-4 앞면 투영에 절댓값 요를 쓰면 편차가 상쇄; `max_reach_m` 의 횡 편차 | 5.3 부호 있는 요로 투영(횡 편차는 a943cf10 에서 반영) |
| | P2-5 C 가 한 번 등록되면 재등록 경로가 막힘 | 4.5 'C 교체' 단계 |
| | P2-6 B 실제 관측 거리가 1.25 m 까지 내려가 B 판정 칸 밖 | 1 절 B 거리 1.75 m, 3.3 `b_distance_out` |
| 독립 재검토(같은 독립 스레드, 86852f4c) | P1-3 현장 통제는 B 관측 전에 시작하면 학교 시연에 충분, 삽입 중 추적 불필요 | 4.2·11 절 |
| | P1 `max_reach_m` 횡 입력에서 부호 상쇄(−20 + 10) | 5.3 `abs(offset) + 예산` 또는 승인 상한 |
| | P2-5 C 교체가 5.1 공통 조건(마지막 미션 = B)에 막힘 | 5.1 최초 C 또는 C 교체, 공통 검사 |
| | P2-6 1.75 m 에서도 위치·요 조합이 1.45 m 로 구간 밖 | 3.3·12 절 ⑧ 승인 때 조합별 투영 거리로 제외 |
| 독립 재검토 3(같은 독립 스레드, 28231828) | **새 P1/P2 없음 — 수렴** | — |
| 원자료 재계산(자체) | 반례 수치(hold 1.53 / 0.93 m, 원점 0.34 m, −41.9 mm 투영, 1.45 m 투영 거리)를 코드 값(`HOLD_MAX_M`, `rear_axle_x_m`, `offset_at_face_m`, `max_reach_m`)으로 다시 계산해 확인 | — |
| ⑩b 계획 독립 검토(새 스레드, 2026-12-04) P1-1 | 범위 중심은 팔레트 중심인데 범위 검사는 앞면 | 3.3 범위 기준점 = 팔레트 중심, C 창은 앞면 그대로(10판) |
| P1-2 | 깊이 요 상한에 SLAM 요 오차가 빠짐(202.51 vs 202.81 mm) | 5.3 `yaw_max_deg` 에 e_ψ, 삽입 중 관문은 추정 요 ≤ 차체 상한(10판) |
| P2-1 | 정지 시작부터의 프레임은 팔레트를 놓기 전 장면을 담을 수 있음 | 3.2 프레임 하한 = 관측 요청 시각(10판) |
| 그 재검토 P1-1·재검토 3·4·5 P1 | 지도 요로 판정하며 SLAM 오차를 더하는 길에서 항이 거듭 빠짐(도착·중간·관측·횡) | 5.3: C 는 `face_odom` 기준 오도메트리 상대 자세, e_rel = k_curve × L, Δψ_cmd 는 자이로(10판) |
