# ⑩b 계획 — 인식 B·C 를 실차 루프·arbiter·콘솔에 잇기 (2026-12-04)

담당: 실차-인식. 설계 정본은 `docs/design/2026-12-04-real-recognition-bc.md`(이하 '설계', 9판)이고, 이 문서는 그 설계를 **어떤 PR 순서로, 어떤 계약으로** 넣는지만 정한다. 설계와 다르면 설계가 이긴다. ⑩a(#725, aec2e04a)의 `stop_window`·`bundled_decision`·`recognition_worker` 는 main 에 있다.

총괄 지시(2026-12-04): P5b 에 기대지 않는 부분(콘솔 배선, arbiter 계약)부터 계획으로 준비하고, 구현·Isaac 은 P5b 머지 뒤, Isaac GPU 는 그때 총괄에 묻는다.

## 0. 선행 조건과 지금 상태(main aec2e04a 기준)

| 선행 | 무엇을 쓰나 | main 에 있나 | ⑩b 쪽 처리 |
|---|---|---|---|
| ⑤b(실차-전체-파이프라인) | 프레임 고리: 구간 안 연속 N 프레임 조회, 창 토큰 `(camera_generation, frame_gen)`, `ring.commit_if_valid(token, now, commit)`, 현재 시각 토큰 유효 판정 | 없음(`commit_if_valid` 는 ⑩a 문서 문자열에만) | ⑩b-1 은 2.1 의 `FrameRing` 프로토콜만 쓰고 시험은 가짜 고리. ⑤b 머지 뒤 실 고리를 꽂는다 |
| ⑥ P4b-2(실차-전체-파이프라인) | `Ownership.write_beside("b_handoff.json", body, *, still_valid=None, timeout_s=1.0) -> bool`·`read_beside(paths, "b_handoff.json") -> dict | None`(P4b-2 설계 b2d5a667 §2; 허용 이름에 `b_handoff.json` 을 더하고 삭제 대신 무효 본문 `{"cleared": true, "why", "t"}` 덮어쓰기 — 2026-12-04 합의), `send_guard` 의 `GuardResult.rec` | P4a 모듈(#722, 966d94ef)만. P4b-1 은 2026-12-04 머지 예정, P4b-2 는 그 뒤 | ⑩b-2 가 기다린다 |
| ⑥ P5b(실차-전체-파이프라인) | main 에 있음(#734): `fork_trial.lateral_fits(result, *, offset_m, yaw_deg, budget_m) -> bool`(준비 안 됨·판정 불가도 False — `fork_trial_not_ready` 는 ⑩ 이 `not result.ready` 로 붙이고 세부는 `result.not_ready`), `max_reach_m(target_m, *, along_error_m, yaw_max_deg, blades, lateral_offset_m)`, `offset_at_face_m(offset_m, *, yaw_deg, reference_to_face_m)`(부호 있음). P5b 에서 생김: `s10a.yaml` 의 `budget.start_check.arrival_yaw_room_rad` 를 읽는 함수(이름은 P5b — ⑩ 제안 `d7_arrival_yaw_room_rad`), 접근→삽입 관문 `insert_start_misaligned`, 첫 송신 판정 함수(이름 미정, SLAM 요 구간 양 끝 `lateral_fits` — 계획 41e96204). `insert_yaw_bound` 는 ⑩ 의 정지 사유(설계 5.3)이고 P5b 이름이 아님 | P5b 착수 전(P4b-2 다음, 날짜 미정) | ⑩b-3 이 기다린다 |
| ⑧ P6b(실차-전체-파이프라인) | `config/real/site.yaml` 픽업 항목의 `recognition_range`(중심·위치 폭·요 폭·접근 방향·개정본·`entry_face: 42`·`b_observe_rear`), C5 합집합 통로, 사전 조건 기록의 `recognition` 항·`approved_cases` | 없음 | ⑩b-1 은 2.2 의 `RangeSource` 프로토콜과 시험용 범위. 범위가 없으면 `recognize` 는 `no_recognition_range` |

P5b·P4b 의 이름은 실차-전체-파이프라인의 답(2026-12-04)대로 적었다. P5b 설계 문서가 올라오면 거기서 고정한 이름으로 다시 맞춘다. ⑤b 고리 API 와 ⑧ `recognition_range` 로더 이름은 아직 묻는 중이다.

## 1. PR 나눔

설계 10 절의 ⑩b 하나를 넷으로 나눈다. 각 PR 은 인식이 꺼진 실행(기본)에서 지금 동작을 바꾸지 않는다.

| PR | 범위 | 선행 | 게이트 |
|---|---|---|---|
| ⑩b-1 | arbiter 계약(3 절), `real_loop` 요청 처리·후보 작업자 연결·정지 구간 트래커 틱 한 줄·후보 표, `real_status` 칸(4 절), 콘솔 배선(5 절) — **등록은 B 만, 제출은 아직 거부**(`recognition_mission_not_ready`) | ⑩a. ⑤b·⑧ 은 프로토콜로 대신 | ws1 변경 시험 → 전체 pytest. `real_loop` 의 `_span_active` 가 인식 켬일 때만 바뀌므로 재생 게이트는 꺼짐 동일성 확인 한 번(설계 9 절) |
| ⑩b-2 | B 미션: 출발 기준 `mission_start_rear`, `approach_only`·`plan_approach`, 포크 여유·합집합 장애물, `hold_budget`, `approach_stopped` 정상 종료, 인계 기록(P4 `b_handoff`), 4.3 유효성 관문 다섯 | ⑩b-1, ⑤b, P4b, ⑧ | 재생 게이트(임무 코어 변경) + 운영 HIL |
| ⑩b-3 | C: 인계 조건, C 관측·재등록·교체, D7·`fork_trial` 관문, 삽입 요 상한, 접근→삽입 전환, 첫 송신 규칙 | ⑩b-2, P5b | 재생 게이트 + 운영 HIL + Isaac live smoke(GPU 는 총괄에 먼저 물음) |
| ⑩b-4 | 운용 승인 검사(설계 6 절)와 확인 문구 셋째 줄의 B·C 판, 통합 리허설 시험 | ⑩b-3, ⑧ 사전 조건 항 | ws1 전체 pytest |

⑩b-1 을 먼저 두는 까닭: 콘솔·arbiter·후보 표는 P5b·P4b 와 무관하고, 하드웨어 날 전에 B 관측과 후보 표시까지는 실차에서 미리 볼 수 있다(제출은 닫힘).

## 2. 선행 PR 과의 프로토콜(이름은 답을 받은 뒤 확정)

### 2.1 `FrameRing`(⑤b)

```
window(t0_ns, t1_ns, n) -> (frames, token) | None   # 구간 [t0, t1] 안에 취득 구간 전체가 든 연속 프레임 n 개
commit_if_valid(token, now_ns, commit) -> bool       # 토큰이 지금 유효할 때만 commit() 을 원자적으로 부름
token_valid(token, now_ns) -> bool                   # 4.3-3 의 전체 토큰 판정(세대·frame_gen 경계·상실)
```

`frames` 는 `bundled_decision.read_frame` 이 받는 장면 형태다. 시각은 `real_loop` 의 호스트 단조 시계와 같은 영역이어야 한다(설계 1 절 '정지 구간').

### 2.2 `RangeSource`(⑧)

```
recognition_range(pallet_id) -> (Range, revision, b_observe_rear) | None
```

`Range` 는 ⑩a 의 `bundled_decision.Range`(지도 좌표 중심·반폭·요 반폭)이고 접근 방향 요는 중심 요다(42 cm 면 180° 정규화는 그쪽으로). 개정본은 후보 기록·등록본에 실려 4.1 의 개정본 대조에 쓰인다.

### 2.3 P4 인계(⑥ P4b-2, ⑩b-2 부터)

```
Ownership.write_beside("b_handoff.json", row, still_valid=..., timeout_s=1.0) -> bool   # P4 쓰기 스레드에서
read_beside(paths, "b_handoff.json") -> dict | None                                    # 스레드가 읽어 둔 사본
```

- 틱은 P4 잠금을 잡지 않는다(설계 4.5): 쓰기는 P4 쓰기 스레드가 하고 성공 통지로 인계를 연다. 관측 시작·등록·확인·제출·준비 틱은 스레드가 마지막으로 읽은 사본으로, ARM·첫 구동 프레임은 `send_guard` 안에서 읽은 값으로 대조한다(`send_guard` 가 곁 파일을 함께 돌려주는지는 P4b-2 에 확인 — 아니면 그 관문도 사본을 쓰고 사본 갱신 시각을 남김).
- 무효화(A 전환·현장 복구)는 같은 이름에 `{"cleared": true, "why", "t"}` 를 쓴다. 읽는 쪽은 그것을 '행 없음'으로 본다. 그 쓰기가 실패해도 옛 행은 단계별 대조(B 일련번호·`parent_serial`·미션 ID·`reloc_key`)에서 걸리므로 A 전환을 거부하지 않고 실패만 기록한다.

## 3. arbiter 계약(⑩b-1)

### 3.1 새 요청 `recognize`

- `REAL_LEASED` 에 더한다(리스·신뢰 응답, `ArbiterConfig.real_requests` 일 때만 — 지금 다섯 종과 같은 규칙).
- 입력 검사 `_real_payload_ok("recognize")`: `stage in ("B", "C")`, `pallet_id` 비지 않은 문자열. 다른 칸은 무시하지 않고 거부하지도 않는다(지금 다른 종류와 같음).
- `RELOC_REFUSED`·`START_REFUSED`·`POSE_REFUSED` 에는 넣지 않는다 — `recognize` 는 차를 움직이지 않고, 재위치추정 중 거부는 루프가 `relocalize_required` 로 한다(서버 판단을 한 곳에 둠).
- 응답: 받음 `ack {observe_id, stage, stop_id:[session, serial], n}` 또는 거부 사유(3.3). 결과는 응답이 아니라 `real_status.recognition`(4 절)으로 나온다 — 관측이 수 초 걸리므로.

### 3.2 `pallet_register` 두 형태

- `_real_payload_ok("pallet_register")` 를 둘로: A = 지금 그대로(`pallet_id` + 유한 `pose` 셋), B·C = `pallet_id` + `candidate_id`(양의 정수). **둘 다 있거나 둘 다 없으면 `invalid`**.
- 응답 칸은 지금의 `targets_revision`·`register_serial`·`region` 에 `stage`(`A`|`B`|`C`)와 `scope`(`approach`|`insert`)를 더한다. 콘솔은 `scope` 로 확인 문구를 고른다(5.3).
- ⑩b-1 에서 C 형태(후보의 stage 가 C)는 `recognition_stage_not_ready` 로 거부한다(⑩b-3 에서 연다).

### 3.3 거부 사유(콘솔 `REJECT` 표에 모두 문구 — `tests/unit/console/test_reject_reasons.py` 가 강제)

`recognize`: `mission_active`, `armed`, `relocalize_required`, `not_still`, `slam_stale`, `unknown_pallet`, `no_recognition_range`, `recognition_off`(설정에서 인식 꺼짐), `recognition_busy`(관측·계산 중 하나 더), `recognition_not_approved`(⑩b-4 전에는 시험 기록으로만 열림 — 6 절), `recognition_stage_not_ready`(⑩b-1 의 C).

관측 결과 상태(`real_status.recognition.status`): `observing`, `computing`, `candidate`, `several`, `none`, `b_unresolved`, `b_distance_out`, `frames_short`, `stop_ended`, `camera_changed`, `mount_changed`, `relocalized`, `correction_moved`, `range_changed`, `worker_failed`.

`pallet_register`(B·C 형태, 설계 4.1 표 그대로): `candidate_unknown`, `candidate_expired`, `candidate_not_registrable`, `stop_changed`, `camera_changed`, `mount_changed`, `relocalized`, `face_not_42`, `face_direction`, `outside_recognition_range`, `range_changed`, `recognition_not_approved`, `recognition_stage_not_ready`.

`mission_submit`: ⑩b-1 에서 B 등록본이 현재 등록이면 `recognition_mission_not_ready`(⑩b-2 가 연다).

## 4. `real_status` 칸(⑩b-1)

```
"recognition": null | {                     # 인식이 꺼진 실행은 null(콘솔은 패널을 숨김)
  "enabled": bool, "approved": bool,
  "observe": null | {"observe_id", "stage", "pallet_id", "stop_id", "n", "have", "status", "reason"},
  "candidates": [{"candidate_id", "stage", "pallet_id", "face_map": [x, y, yaw],   # 지금 보정으로 지도에 옮긴 값
                  "face": 42, "identity", "votes", "registrable": bool, "why": str | null,
                  "expires_in_s", "stop_id"}],
  "registration": null | {"stage", "candidate_id", "register_serial", "scope", "valid": bool, "why": str | null}
}
```

- `face_map` 은 상태를 낼 때의 보정으로 계산한다(후보는 odom 에 저장 — 설계 3.3). 화면 표시용이고 등록 자세는 서버가 등록 때 다시 낸다.
- `registration.valid` 는 설계 4.3 의 다섯 조건을 상태 시각에 본 값(표시용, 관문은 서버가 따로 본다).
- `statusSig`(콘솔의 다시 그리기 키)에 `recognition` 의 `observe_id`·후보 ID 목록·`registration.register_serial` 을 더한다.

## 5. 콘솔 배선(⑩b-1, `console/web/js/realpanel*.js`)

### 5.1 표시

- `real_status.recognition` 이 null 이 아니면 실차 패널에 '인식' 묶음을 보인다: 단계 선택(B|C — ⑩b-1 은 C 비활성), 팔레트 선택(기존 `rp-pallet` 재사용), [관측] 버튼, 관측 상태 한 줄(`observe.status` 를 `REJECT`·상태 문구 표로), 후보 표(ID, 단계, 지도 x·y·yaw, 표 수, 등록 가능/사유, 남은 기한).
- 지도에는 후보 앞면을 기존 등록 사각형 그리기와 같은 층에 ID 와 함께 겹쳐 그린다(전용 화면은 12 월 밖 — 설계 3.5). 등록 가능하지 않은 후보는 회색.

### 5.2 등록

- 후보 줄의 [등록] 은 `pallet_register {pallet_id, candidate_id}` 를 보낸다. 성공 응답이면 `panel.registered` 에 `{…, candidate_id, stage, scope}` 를 더해 둔다(`pose` 는 응답의 `region` 중심이 아니라 `targets_request` 로 받은 targets 자세를 표시에 쓴다).
- A 등록(지금의 x·y·yaw 입력)은 그대로 둔다. A 로 바꾸면 인식 등록·확인이 무효가 된다는 한 줄을 등록 응답 뒤 보인다(설계 7 절).

### 5.3 확인 문구

- `palletConfirmTexts(status)` 는 `status.recognition.registration.scope` 가 `approach` 일 때 셋째 줄을 '팔레트 <번호> 가 화면의 후보 자리에 있고, B 관측부터 삽입이 끝날 때까지 팔레트·통로를 아무도 건드리지 않는다'로 바꾼다(설계 4.2, 새 칸 없음). 넷째·여섯째 줄은 그대로. 승강 목표 줄은 B 접근 전용에서도 남긴다(접근 중 승강 변화 없음을 확인하는 뜻).
- `startFields` 는 지금 그대로(`register_serial`·`still_serial` 결속). 서버가 `scope` 를 결속 키에 더한다(설계 4.2).

### 5.4 콘솔 시험

- `tests/unit/console/` 의 기존 JS 시험 틀로: 인식 null 이면 묶음 숨김, 후보 표 그리기, [등록] 이 `candidate_id` 형태만 보냄, `scope: approach` 문구, `statusSig` 변화.
- `test_reject_reasons` 가 3.3 의 모든 사유에 문구가 있는지 본다.

## 6. 운용 승인

설계 6 절의 승인 항(⑧·총괄)이 오기 전 ⑩b-1 은 `recognition_not_approved` 로 `recognize` 를 닫는다. 예외: 시험 기록(리그·HIL·재생)과 설정 `recognition.observe_only: true` 인 실행에서는 **관측·후보 표시까지만** 연다(등록은 승인 전 거부). 하드웨어 날 전 실차에서 B 관측을 미리 보려면 이 모드를 쓴다. 이 예외는 운용 승인 없이 차를 움직이지 않는다(등록·제출이 닫힘).

## 7. 시험(먼저 씀, ⑩b-1)

- arbiter: `recognize` 리스·신뢰 응답·입력 검사, `pallet_register` 두 형태(둘 다·둘 다 없음 `invalid`), `real_requests` 꺼짐이면 응답 없음.
- `real_loop` 리그(`tests/unit/live/real_loop_rig.py`, 가짜 고리·범위): 3.3 의 각 거부, 관측 → N 프레임 → 작업자 → `commit_if_valid` 안 `commit_check` → 후보 표, 동결 뒤 보정·자세 변화가 결과에 안 들어감, 관측 중 정지 구간 끝 `stop_ended`, 재위치추정 `relocalized`, 카메라 토큰 무효 `camera_changed`, B 등록 → 등록 자세 = 앞면 + 깊이/2(지금 보정), `register_serial` 증가·이전 확인 무효, C 형태 `recognition_stage_not_ready`, B 등록본 제출 `recognition_mission_not_ready`, 인식 꺼짐 실행에서 상태·틱이 지금과 같음(`_span_*` 조건 포함).
- 콘솔: 5.4.

## 8. 남는 위험·정할 것

- ⑤b 고리의 시각 영역과 `window` 의 의미가 2.1 과 다르면 ⑩b-1 의 연결부를 고친다(프로토콜 뒤라 작업자·판정은 그대로).
- `observe_only` 예외(6 절)는 총괄 확인이 필요하다 — 승인 전 실차 관측을 허용하는 운용 결정이라서.
- `recognize` 를 arbiter `REAL_LEASED` 에 더하면 콘솔-실차자율의 arbiter 시험(`test_arbiter_real_requests.py`)이 새 종류를 보게 된다 — 그 세션에 알린다.

## 9. 자체 검토

(Codex 적대적 검토·새 스레드 독립 검토·원자료 재확인을 거친 뒤 지적과 처리를 여기에 적는다.)
