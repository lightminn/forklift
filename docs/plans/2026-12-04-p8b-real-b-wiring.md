# ⑩b 계획 — 인식 B·C 를 실차 루프·arbiter·콘솔에 잇기 (2026-12-04)

담당: 실차-인식. 설계 정본은 `docs/design/2026-12-04-real-recognition-bc.md`(이하 '설계', 9판)이다. 이 문서는 그 설계를 **어떤 PR 순서와 어떤 계약으로** 넣는지만 정한다. 설계와 다르면 설계가 이긴다. ⑩a(#725, aec2e04a)의 `stop_window`·`bundled_decision`·`recognition_worker` 는 main 에 있다.

총괄 지시(2026-12-04): P5b 에 기대지 않는 부분(콘솔 배선, arbiter 계약)부터 계획으로 준비한다. 구현·Isaac 은 P5b 머지 뒤에 하고, Isaac GPU 는 그때 총괄에 묻는다.

2판: Codex 1 회차(P1 2·P2 7·P3 3) 반영. 3판: Codex 2 회차(P1 1·P2 5) 반영, P4b-2 의 `send_guard(beside=…)` 꼴(실차-전체-파이프라인 2026-12-04). 4판: Codex 3 회차(P1 1·P2 2) 반영. 5판: Codex 4 회차(P2 1) 반영, P4b-2 의 `verify` 훅과 P4b-1 의 거부 경로(실차-전체-파이프라인 2026-12-04). 6판: Codex 5 회차(P1 1·P2 1) 반영 — 대조와 거부 전달을 실차 자율 송신 경로에 둠. 7판: Codex 6 회차(P2 1)와 P4b-2 의 자율 gate `verify` 자리(실차-전체-파이프라인 2026-12-04) 반영. 8판: Codex 7 회차(P2 1) 반영, 같은 스레드 8 회차에서 새 P1/P2 없음. 9판: 새 스레드 독립 검토(P1 3·P2 4·P3 2) 반영, 정본 설계 개정 셋(10 절). 10판: 같은 독립 스레드 재검토(P1 2·P2 5·P3 1)와 실차-전체-파이프라인의 `approved_cases` 지적 반영. 11판: 재검토 3(P1 1·P2 3) 반영. 12판: 재검토 4(P1 3·P2 1) 반영 — 깊이 요 예산의 항을 다시 정의(10 절 ③). 13판: 재검토 5(P1 2·P2 2) 반영 — C 의 상대 자세를 오도메트리 좌표에서 계산해 SLAM 요 오차 항을 없앰(10 절 ③). 14판: 재검토 6(P1 2·P2 2·P3 2) 반영 — 삽입 중 매 프레임 끼워 보기, 이동량 오차를 깊이에, 연속 로그의 오차율. 15판: 재검토 7(P1 1·P2 1) 반영 — 정지 허용 편차를 깊이에, 첫 구동은 수신 시각 기준 창. 16판: 재검토 8(P1 1·P2 1·P3 1) 반영 — 등록 종방향 오차 합산, 첫 구동은 그 틱에 새로 읽은 연속 STATE 에만. 17판: 재검토 9(P2 1) 반영 — 첫 구동 뒤 감시를 그 프레임 수명까지 늘림. 18판: 재검토 10(P2 1) 반영 — 확인 STATE 전에는 두 번째 이동 프레임을 막음, 노출을 한 프레임으로. 19판: 총괄 결정 넷(2026-12-04) 반영 — 첫 프레임 위험 수용, `observe_only` 열림, `approved_cases` 닫힌 집합(⑩b-1 로 앞당김), 측정 묶음은 표에만·실측 전 가정값. 지적과 처리는 9 절에 있다.

## 0. 선행 조건과 지금 상태(main aec2e04a 기준)

| 선행 | 무엇을 쓰나 | main 에 있나 | ⑩b 쪽 처리 |
|---|---|---|---|
| ⑤b(실차-전체-파이프라인) | 프레임 고리: 구간 안 연속 N 프레임 조회, 창 토큰 `(camera_generation, frame_gen)`, `ring.commit_if_valid(token, now, commit)`, 지금 시각 토큰 유효 판정 | 없음(`commit_if_valid` 는 ⑩a 의 문서 문자열에만 있음) | ⑩b-1 은 2.1 의 `FrameRing` 프로토콜만 쓰고 시험은 가짜 고리로 한다. ⑤b 머지 뒤 실제 고리를 꽂는다 |
| ⑥ P4b-2(실차-전체-파이프라인) | `Ownership.write_beside("b_handoff.json", body, *, still_valid=None, timeout_s=1.0) -> bool`, `read_beside(paths, "b_handoff.json") -> dict \| None`(P4b-2 설계 b2d5a667 §2). 허용 이름에 `b_handoff.json` 을 더하고, 삭제 대신 무효 본문을 덮어쓴다(2026-12-04 합의). **`send_guard(actor, …, beside="b_handoff.json")` 이 같은 비대기 잠금 아래 곁 파일을 읽어 `GuardResult.beside`(dict 또는 None, 깨졌으면 `beside_error`)로 돌려주는 것**(2.3 — P4b-2 가 받음, 2026-12-04) | P4a 모듈(#722, 966d94ef)만 있음. P4b-1 은 2026-12-04 머지 예정이고 P4b-2 는 그 뒤 | ⑩b-2 가 기다린다 |
| ⑥ P5b(실차-전체-파이프라인) | main 에 있음(#734): `fork_trial.lateral_fits(result, *, offset_m, yaw_deg, budget_m) -> bool`, `max_reach_m(target_m, *, along_error_m, yaw_max_deg, blades, lateral_offset_m)`, `offset_at_face_m(offset_m, *, yaw_deg, reference_to_face_m)`(부호 있음). `lateral_fits` 는 준비 안 됨이나 판정 불가도 False 를 낸다. `fork_trial_not_ready` 는 ⑩ 이 `not result.ready` 를 보고 붙이고, 세부는 `result.not_ready` 다. P5b 에서 새로 생기는 것: `s10a.yaml` 의 `budget.start_check.arrival_yaw_room_rad` 를 읽는 함수(이름은 P5b 가 정함, ⑩ 제안 `d7_arrival_yaw_room_rad`), 접근→삽입 관문 `insert_start_misaligned`, 첫 송신 판정 함수(이름 미정 — SLAM 요 구간 양 끝에서 `lateral_fits`, 계획 41e96204). `insert_yaw_bound` 는 ⑩ 의 정지 사유이고(설계 5.3) P5b 의 이름이 아니다 | P5b 착수 전(P4b-2 다음, 날짜 미정) | ⑩b-3 이 기다린다 |
| ⑧ P6b(실차-전체-파이프라인) | `config/real/site.yaml` 픽업 항목의 `recognition_range`(중심·위치 폭·요 폭·접근 방향·개정본·`entry_face: 42`·`b_observe_rear`), C5 합집합 통로, 사전 조건 기록의 `recognition` 항과 인식 승인 사례 | 없음 | ⑩b-1 은 2.2 의 `RangeSource` 프로토콜과 시험용 범위를 쓴다. 범위가 없으면 `recognize` 는 `no_recognition_range` 로 거부 |

P5b·P4b 의 이름은 실차-전체-파이프라인의 답(2026-12-04)대로 적었다. P5b 설계 문서가 올라오면 거기서 고정한 이름으로 다시 맞춘다. ⑤b 고리 API 와 ⑧ `recognition_range` 로더 이름은 그쪽이 정하는 대로 받는다.

## 1. PR 나눔

설계 10 절의 ⑩b 하나를 넷으로 나눈다. 각 PR 은 인식이 꺼진 실행(기본)에서 지금 동작을 바꾸지 않는다.

| PR | 범위 | 선행 | 게이트 |
|---|---|---|---|
| ⑩b-1 | ⑩a 고침 둘(10 절 ①·②: 프레임 하한을 관측 요청 시각으로, 범위 검사를 팔레트 중심으로); `approved_cases` 닫힌 집합 검사(6 절, 총괄 결정 ③); 운영 실행의 `observe_only`(6 절, 총괄 결정 ②); arbiter 계약(3 절); `real_loop` 의 요청 처리·후보 작업자 연결·정지 구간 트래커·후보 표; **B 등록과 등록 출처 결속, 그 등록의 확인(서버 결속)**; **인식 등록본의 제출을 모든 실행에서 거부**(3.4); `real_status` 칸(4 절); 콘솔 배선(5 절). C 형태 등록은 거부 | ⑩a. ⑤b·⑧ 은 프로토콜로 대신 | ws1 변경 시험 → 전체 pytest. 재생 게이트 한 번: 인식 꺼짐에서 러너 동작이 같은지 본다. 응답·상태의 새 칸(`recognition: null` 등)은 의도한 스키마 추가로 따로 적는다 |
| ⑩b-2 | B 미션: 출발 기준 `mission_start_rear`, `approach_only`·`plan_approach`, 포크 여유·합집합 장애물, `hold_budget`, `approach_stopped` 정상 종료, 인계 기록(P4 `b_handoff`, 2.3), 설계 4.3 의 유효성 관문 다섯 | ⑩b-1, ⑤b, P4b-2, ⑧ | 재생 게이트(임무 코어 변경) + 운영 HIL |
| ⑩b-3 | C: 인계 조건, C 관측·재등록·교체, D7·`fork_trial` 관문, 삽입 요 상한, 접근→삽입 전환, 첫 송신 규칙 | ⑩b-2, P5b | 재생 게이트 + 운영 HIL + Isaac live smoke(GPU 는 총괄에 먼저 물음) |
| ⑩b-4 | 운용 승인 검사(설계 6 절), 통합 리허설 시험 | ⑩b-3, ⑧ 사전 조건 항 | ws1 전체 pytest |

⑩b-1 을 먼저 두는 까닭: 콘솔·arbiter·후보 표는 P5b·P4b 와 무관하다. 리그·HIL 에서 관측 → 후보 → B 등록 → 확인까지를 먼저 굳히고, 제출은 닫아 둔다.

**운영 실행은 ⑩b-4 까지 인식 경로가 닫힌다**(Codex 1 회차 P2-6). ⑩b-1–⑩b-3 동안 운영 실행(`self.operating`)에서는 B·C 등록·제출이 `recognition_not_approved` 로 거부된다. `recognize`(관측·후보 표시)는 `observe_only` 로 받는다(총괄 결정 ②, 6 절). 리그·HIL·재생은 실행기가 판별한 시험 종류로만 연다.

**⑩b-4 의 승인 대조**(Codex 2 회차 P2-3, 독립 검토 P2-4). 공통 조립은 두 실행 방식 모두에서 C4·C9 의 `approved_cases` 가 `A` 를 **포함**하는지 본다. 지금의 `["A"]` 완전 일치(`real_preconditions.py` 331·453)를 포함 검사로 바꾼다. 그래야 현장 기록이 `["A","B","C","C_reverse"]` 로 갱신된 뒤 인식을 끈 실행도 A 로 조립된다. 추가 사례(`B`·`C`·`C_reverse`)는 인식 경로를 여는 데만 쓴다. **포함 검사에는 조건 셋이 붙는다**(실차-전체-파이프라인 2026-12-04). 지금의 완전 일치는 S10 C4(포트 검토)·C9(속도 결속)가 승인한 범위를 그대로 대조하는 장치라, 단순 포함으로 바꾸면 C4 검토가 보지 않은 사례 이름이 든 기록도 통과한다. 그래서 ① 사례 이름은 닫힌 집합 `{A, B, C, C_reverse}` 만 받고 모르는 이름이 하나라도 있으면 조립을 거부한다. ② A 의 증거 대조는 지금 그대로다. ③ 인식 사례는 아래 `recognition` 항과 그 결속으로 따로 승인 증거를 확인한다. ④ 지금 C4 는 `approved_limited` 일 때만 `approved_cases` 를 본다(`real_preconditions.py` 453). 이 해석을 유지한다: `pass` 인 C4 는 그 칸이 없어도 지금처럼 A 로 읽고, 칸이 있으면 목록 꼴(문자열 목록)·닫힌 이름 집합·A 포함을 본다(재검토 P2-5). 기존 `pass` 기록을 이관하지 않는다. 이것은 승인 기록의 뜻을 바꾸는 일이라 **총괄 결정**으로 올린다(6 절). 결정 전까지 ⑩b-1–3 은 이 검사를 건드리지 않고, 결정이 '완전 일치 유지'면 현장은 인식 운용 기록을 A 전용 기록과 따로 둔다. 인식 운용을 여는 실행은 설계 6 절대로 별도 대조를 한다. 조건은 셋이다:
- `recognition` 항이 `pass`|`approved_limited`.
- C4·C9 **둘 다** `approved_cases` 에 `A` 와 `B`·`C`·`C_reverse` 를 포함.
- 그 항의 결속(`spec_hash`·`config_hash`·`cells_hash`·`range_revision`)이 지금 값과 같음.
- **P4 가 이 실행에서 켜져 있고 지금 링크의 claim 이 있음**(독립 검토 P2-3). P4b-2 는 꺼진 채 머지되고, 켜기 전에는 `ownership=None` 으로 guard 전체를 건너뛴다(P4b 설계 9). 그러면 B 뒤 내구 인계를 쓸 수 없고 C 송신 대조도 없다. 그래서 P4 가 꺼진 실행에서는 인식 경로를 열지 않는다(`recognition_not_approved`, 세부 `p4_inactive`). `b_handoff.json` 이 P4b-2 의 허용 목록에 있고 자율 gate 의 `verify` 자리가 있는 것도 ⑩b-4 의 받아들임 조건이다. 리그·HIL 에서 인계를 쓰는 시험은 P4 를 켠 가짜 claim 으로 한다.

어긋날 때의 처리는 무엇이 빠졌는지에 따라 다르다(Codex 3 회차 P2-1). A 는 지금처럼 공통 사전 조건을 통과하고 C4·C9 **둘 다** `A` 를 승인한 경우에만 열린다.
- `recognition` 항, B·C·C_reverse 승인, 결속 중 하나만 어긋남: 인식 경로만 닫는다(`recognition_not_approved`). A 는 그 실행에서도 쓸 수 있다.
- C4·C9 중 하나라도 `A` 가 빠짐: 지금처럼 조립이 거부된다(`real_preconditions.py` 442, `real_run.py` 1024). 인식 승인으로 A 를 대신하지 않는다.

조립 검사는 이 둘을 갈라 본다. A 승인 여부가 조립을 여는 조건이고, 인식 승인 여부는 인식 경로의 문만 정한다.

## 2. 선행 PR 과의 프로토콜(이름은 답을 받은 뒤 확정)

### 2.1 `FrameRing`(⑤b)

```
window(t0_ns, t1_ns, n) -> Window | None      # 구간 [t0, t1] 안에 취득 구간 전체가 든 연속 프레임 n 개, 없으면 None
Window = (frames, token, t_first_ns, t_last_ns, mount_record)   # 한 번의 조회에서 나온 것을 묶음으로 보존
commit_if_valid(token, now_ns, commit) -> bool # 토큰이 지금 유효할 때만 commit() 을 원자적으로 부름
token_valid(token, now_ns) -> bool             # 설계 4.3-3 의 전체 토큰 판정(세대·frame_gen 경계·상실)
```

- **`Collector` 와의 연결**(Codex 1 회차 P2-2, 독립 검토 P3-1). `Collector.tick(*, now_ns, covers, frames_in)` 은 키워드 전용이고 `frames_in(t0, t1, n)` 을 부른다. 그래서 루프는 어댑터를 넘긴다: `frames_in` 이 `ring.window(t0, t1, n)` 을 한 번 부르고 그 `Window` 를 틱 안에 보관한 뒤 `frames` 만 돌려준다(None 이면 빈 튜플). `Collector` 가 프레임을 모았다고 답한 틱에, 보관한 같은 `Window` 의 `token`·`t_first_ns`·`t_last_ns`·`mount_record` 를 그대로 `Frozen` 에 넣는다. 프레임 묶음과 토큰을 서로 다른 조회에서 섞지 않는다. 시험은 가짜 고리와 실제 `Collector` 로 한다.
- **프레임 하한은 관측 요청 시각이다**(독립 검토 P2-1, 10 절 ①). 지금 ⑩a `Collector` 는 정지 구간 시작부터의 프레임을 받는다. 차가 서 있는 동안 팔레트를 놓고 구역을 통제한 뒤 [관측] 을 누르면, 놓기 전이나 놓는 중의 프레임이 같은 `stop_id` 로 들어올 수 있다. 그래서 프레임 조회 구간을 `[max(t_start, requested_ns), now]` 로 바꾼다. `covers` 의 구간 열림 검사는 정지 시작부터 그대로 본다. C 는 인계 확정 뒤에만 `recognize` 를 받으므로 요청 시각이 인계 시각보다 늦다.
- `frames` 는 `bundled_decision.read_frame` 이 받는 장면 형태다. 시각은 `real_loop` 의 호스트 단조 시계와 같은 영역이어야 한다(설계 1 절 '정지 구간').

### 2.2 `RangeSource`(⑧)

```
recognition_range(pallet_id) -> (Range, revision, b_observe_rear) | None
```

- `Range` 는 ⑩a 의 `bundled_decision.Range`(지도 좌표의 중심·반폭·요 반폭)다. **`Range.yaw` 는 접근 요**다(42 cm 면 180° 정규화는 그쪽으로). 관측 요가 그와 90° 넘게 다르면 `face_direction` 으로 버린다(설계 3.3 — ⑩a `range_stage`·`range_check_c` 가 이미 그렇게 함).
- **범위 기준점은 팔레트 중심이다**(독립 검토 P1-1, 10 절 ②). ⑧ 의 `recognition_range` 중심은 S10-A 테이프에 놓는 팔레트 중심이다(실차-지도와 합의 2026-12-04). 지금 ⑩a 의 범위 검사는 **앞면 중심**을 상자에 넣는다(`bundled_decision.py` `range_check_c`·`range_stage`). 깊이 0.30 m·반폭 0.15 m 에서 앞면이 중심보다 0.10 m 앞이면 통과하지만, 팔레트 중심은 0.25 m 떨어져 승인 범위 밖이다. 그러면 B 의 합집합 장애물과 C5 가 전제한 자세 집합 밖의 팔레트를 등록하게 된다. 그래서 `range_stage`·`range_check_c` 는 앞면을 삽입 방향으로 깊이/2 옮긴 팔레트 중심으로 상자를 본다(깊이는 `Frozen` 의 사양 깊이). 앞면 기준인 C 탐색 창(`b_face_base` 기준)은 바꾸지 않는다.
- **`Frozen` 의 나머지 입력**(Codex 1 회차 P2-2):
  - 팔레트 깊이: 동봉 형상 `spec.deck_depth_m`(없으면 ⑩a 가 거부).
  - `start_ref_odom`: B 는 `b_observe_rear`(지도, 후륜축)를 **동결 틱의 보정의 역변환**으로 odom 에 옮긴 값이다. C 는 인계 행의 `end_odom_rear` 다. 둘 다 유한 셋이어야 한다(⑩a 가 거부).
- 개정본은 후보 기록과 등록본에 실린다. 적용·등록 때 지금 개정본과 따로 대조한다(3.2 의 `range_revision_changed`). ⑩a 의 `commit_check` 는 동결한 범위로 재판정하므로 개정본 대조는 하지 않는다.

### 2.3 P4 인계(⑥ P4b-2, ⑩b-2 부터)

```
Ownership.write_beside("b_handoff.json", row, still_valid=..., timeout_s=1.0) -> bool   # P4 쓰기 스레드에서
read_beside(paths, "b_handoff.json") -> dict | None                                    # 쓰기 스레드가 읽어 둔 사본
send_guard(...) -> GuardResult  (P4b-2 에서 곁 파일 b_handoff.json 을 같은 잠금 아래 읽어 돌려줌)
```

- **틱은 P4 잠금을 잡지 않는다**(설계 4.5). 쓰기는 P4 쓰기 스레드가 하고, 성공 통지로 인계를 연다. 관측 시작·등록·확인·제출·준비 틱은 스레드가 마지막으로 읽은 사본으로 대조한다.
- **C 미션의 ARM 과 첫 구동 프레임은 `send_guard(…, beside="b_handoff.json")` 이 같은 비대기 잠금 아래 읽은 `GuardResult.beside` 로 대조한다**(Codex 1 회차 P1-2, 2 회차; P4b-2 가 받음). B 미션은 아직 인계 행이 없으므로 이 `beside` 대조를 하지 않는다(토큰 `verify` 는 B 도 필수, 아래). `busy` 면 지금처럼 그 프레임을 보내지 않는다. `beside` 가 None 이거나 `beside_error` 가 있거나 `cleared` 본문이면 '행 없음'이고, 그 프레임을 보내지 않고 미션을 끝낸다(`parent_invalid`). 사본으로 대신하지 않는다 — 사본을 읽은 뒤 무효화된 것을 송신 순간에 알 수 없기 때문이다. **ARM·첫 구동 프레임은 첫 조각부터 끝 조각까지 조각마다 `beside` 를 대조한다**(Codex 3 회차 P1). P4 잠금은 한 조각을 쓰는 동안만 잡히기 때문이다(`recovery_record.py` 452). 첫 조각을 승인한 뒤 인계 행이 무효가 되거나 읽을 수 없게 되면, 나머지 조각이 그대로 나가 프레임을 완성하면 안 된다. - **대조 자리: P4b-2 가 실차 자율 gate 에만 `verify` 자리를 둔다**(Codex 5 회차 P1, 실차-전체-파이프라인 결정 2026-12-04, P4b-2 22판; 도구 링크는 `recovery:verify_unsupported`, 아래 거부 결과). 실차 자율은 도구 링크 `_under_guard` 를 거치지 않고, `real_loop.py` 의 `gate` 가 `own.send_guard(gargs[0], **gargs[1])` 를 직접 열어 `check()` 안에서 `_ranked(verdict, guard.reason, …)` 로 판정한다(P4b-1 4a9621ca, 3198). 그래서 꼴은 이렇다(잠정, P4b-2 Codex 검토에서 확정):
  - `gargs = (actor, kwargs, verify | None)`.
  - 자율 `gate` 의 `check()` 안, 같은 잠금 아래, 기존 STOP·리스·마감 판정과 `guard.reason` 순위 매김 **뒤**에 `verify(guard)` 를 부른다. 단 **기존 판정이 그 조각의 쓰기를 허용했을 때만** 부른다(Codex 7 회차 P2). P4 잠금이 `busy` 면 `beside` 를 읽지 못한 결과가 돌아오는데, 그때 `verify` 를 부르면 `beside=None` 을 행 없음으로 읽어 `parent_invalid` 경보를 낸다. 첫 조각의 `recovery_busy / keep` 같은 보류 판정에서는 훅을 부르지 않고 지금처럼 다음 기회에 다시 시도한다.
  - 조각마다(첫 조각과 이어 쓰기 모두) 부른다.
  - ⑩b-3 은 C 미션의 ARM·첫 구동 프레임에 `beside="b_handoff.json"` 과 `verify` 함수만 넘긴다. 시험은 자율 송신 경로(가짜 전송 + `RealLoop`)에서 한다. 도구 링크 시험만으로는 통과로 보지 않는다.
- **카메라 토큰도 같은 자리에서 본다**(독립 검토 P1-3). 8판까지는 틱에서 `token_valid` 를 보는 것만 적었다. 카메라 고리는 다른 스레드에서 무효가 될 수 있어, 틱에서 본 유효가 조각을 쓸 때까지 이어진다는 보장이 없다. 그래서 B·C 인식 미션의 ARM·첫 구동 프레임은 조각마다 쓰기 직전에 `verify` 안에서 `ring.token_valid(token, now)` 를 다시 본다. 무효면 사유 `recognition_stale`(alarm 등급, 거부 경로는 아래와 같음)이다. **`token_valid` 는 기다리지 않는다**(재검토 P2-2): 고리는 `(gen, valid_until_ns, invalid)` 를 바꿀 때마다 불변 튜플 하나로 통째로 갈아 끼우고, `token_valid` 는 잠금 없이 그 튜플을 한 번 읽는다. 그리고 `verify` 가 허용을 돌려준 **뒤** gate 는 시계를 다시 읽어 **기존 최종 판정 전체**를 한 번 더 적용한다(재검토 3 P2-2): 리스·프레임 마감, 운용 마감, `run_stopping()`, 센서 근거의 사용 시한(`real_loop.py` 3095 의 판정). 하나라도 걸리면 기존 판정 그대로(그 조각 보류 또는 지금의 사유)다. 이 재확인은 P4b-2 의 gate 에 들어가야 하므로 실차-전체-파이프라인에 알렸다. B 의 `verify` 는 토큰과 첫 구동 감시(아래)를 보고 `beside` 는 넘기지 않는다. C 의 `verify` 는 그 둘과 인계 행을 함께 본다. 남는 틈은 조각 하나를 쓰는 시간이다(8 절).
- **첫 구동 프레임의 정지 구간 조건은 큐에 넣는 틱에서 본다**(독립 검토 P3-2). 이동 프레임은 큐에 들어갈 때부터 MCU 기한을 늘려 `_still` 을 끊는다. 그래서 설계 4.3-1(정지 구간이 열려 있음)은 그 프레임을 큐에 넣는 틱에 보고, 그 뒤 재시도·이어 쓰기 조각에서는 다시 보지 않는다. 조각마다 다시 보는 것은 토큰과 (C) 인계 행이다. 첫 쓰기가 0 바이트로 다음 틱에 넘어가도 **자기 프레임이 만든 명령 미정산** 때문에 정지 구간이 닫혔다는 이유로는 끝내지 않는다. 다만 실제 움직임은 계속 본다(재검토 P2-1): 그 프레임을 큐에 넣은 틱부터 첫 구동 프레임의 마지막 조각이 다 쓰일 때까지, 틱마다 STATE 의 오도메트리·승강 변화와 STATE 연속성(빠진 일련번호·끊긴 수신)이 정지 구간 판정의 허용(`StopWindowTracker` 와 같은 값) 안인지 본다. 넘으면 그 미션의 남은 조각을 `verify` 가 거부하고(사유 `stop_ended`, alarm), 거부 경로는 아래와 같다. 이 상태는 루프의 `_first_drive_watch` 에 미션 ID 와 함께 두고 B·C 의 `verify` 가 모두 읽는다(재검토 3 P2-1). 감시의 기준은 큐에 넣을 때의 새 자세가 아니라 **관측 정지 구간의 기준 자세와 승강 범위**다(`real_loop.py` 1631 의 정지 구간 기준과 같은 값). 연속성은 두 가지로 본다: STATE 헤더 일련번호의 빠짐과 MCU 시각 간격(펌웨어가 송신 자체를 빠뜨리면 일련번호는 늘지 않으므로, `firmware/core/src/app.c` 70). MCU 시각 간격의 문턱은 STATE 주기 10 ms(`firmware/boards/weact_h743/src/main.c` 18)의 1.5 배인 **15 ms** 다(재검토 4 P2). 다음 표본이 아직 없을 때도 덮기 위해, 첫 구동 프레임의 조각을 쓸 때마다 마지막 STATE 의 계측 나이(수신 뒤 경과 + 계측→수신 지연 상한)를 본다(재검토 5 P2-2). 첫 구동 허용은 이 나이 문턱과 **따로**, 정지 연속성을 **새로 확인한** STATE 에 묶는다(재검토 7 P2, 재검토 8 P2). 수신 시각 창(15판)은 고정 지연 6 ms·지터 0 이면 10 ms 보고가 빠져도 경과 10 ms 로 통과한다. 그래서 15판의 수신 창을 버리고 다음으로 바꾼다: 첫 구동 프레임의 조각은 **그 틱 머리의 읽기에서 새 STATE 를 하나 이상 받았고, 그 새 STATE 들이 앞 STATE 와 모두 일련번호 연속·MCU 시각 간격 15 ms 이하일 때만** 쓴다. 실차는 틱 머리에서 한 번 읽고 같은 읽기의 STATE 에 같은 수신 시각을 붙이므로(`real_loop.py` 3204), 보고가 하나 빠지면 그 틱에는 새 STATE 가 없거나(→ 첫 바이트 전이면 보류) 다음 틱에 간격 20 ms 로 보인다(→ `stop_ended`). 어느 쪽이든 빠진 보고 뒤로 첫 구동이 나가지 않는다. 이어 쓰기 조각은 같은 조건을 마지막 조각 이후 새로 읽은 STATE 로 보고, 못 맞추면 poison + `link_stuck` 이다. 남는 위험으로 두었던 '지터 2 ms 초과' 줄은 지운다. **다만 이 규칙만으로는 버퍼에 남아 있던 누락 전 표본을 '새 표본'으로 읽는 경우를 못 막는다**(재검토 9 P2: −10 ms 표본을 앞 틱에서 읽고, 0 ms 표본이 6 ms 에 와서 16 ms 틱에 읽히고, 10 ms 보고가 빠지면 16 ms 에 읽은 0 ms 표본은 연속·간격 10 ms 다). 루프에는 MCU 시각과 호스트 시각의 대응이 없어(`real_loop.py` 1509 의 지연 상한은 수신 시각 기준) 쓰기 직전에 '이미 왔어야 할 다음 보고'를 판정할 수 없다. 대응을 새로 만드는 대신 **감시를 확인 STATE 가 올 때까지 늘리고, 그 전에는 두 번째 이동 프레임을 막는다**(재검토 10 P2): 첫 구동 프레임을 다 쓴 뒤에도 `_first_drive_watch` 를 닫지 않는다. 첫 구동 프레임의 MCU 적용 뒤에 계측된 STATE 가 새로 읽히고, 그것과 그 사이 STATE 들이 모두 연속(일련번호·MCU 간격 15 ms)이며 정지 구간 기준 대비 움직임이 첫 프레임이 낼 수 있는 양 안일 때 감시를 닫는다(확인). 그 전까지는 **이동 DRIVE 를 더 내지 않는다**: 새 STATE 가 없는 틱에는 바퀴 0 의 유지 프레임만 낸다. 어긋나면 alarm(`stop_ended`)으로 기존 비상 정지 경로에 보내 바퀴 0·DISARM 한다. 확인 STATE 가 첫 프레임 수명 안에 오지 않으면 그 프레임은 MCU 에서 만료되고 루프는 같은 alarm 으로 끝낸다. 그러면 누락이 숨은 경우의 노출은 **첫 구동 프레임 하나**다: 그 목표 속도는 정지 출발 가속 0.30 m/s² × 20 ms = 0.006 m/s(`config/real/autonomy.yaml` 6)이고, DISARM 쓰기가 막혀도 MCU 만료 상한 150 ms 안에 끝나므로 약 0.9 mm 에 제동 이동(0.006 m/s 에서 0.1 mm 미만)이 더해진다(재검토 10 의 계산 방식, 명령·시간으로 낸 예시이지 실측이 아님). 송신 전에 막는 길(재검토 10 이 든 `DelayBound` 로 쓰기 시점 계측 나이 상한)은 쓰지 않는다: 그 상한은 틱 머리 읽기의 버퍼 대기(최대 한 틱 20 ms)를 포함하므로 정상 흐름에서도 주기 10 ms 문턱을 늘 넘어 첫 구동이 영영 보류된다. 누락과 '아직 오는 중' 을 가르려면 지연의 하한이 필요한데 루프에는 없다. 이 경우 나가는 것은 '정지 확인 공백 10 ms 를 품은 첫 구동 한 프레임'이지 확인 없는 구동이 아니다(정지 구간은 그 전 수 초 동안 확인됨). 계측 나이 문턱(1.5 주기 + 지연 상한 + 판단 여유)은 Δψ_cmd 의 시간 항 상한으로만 쓴다. 넘었을 때의 처리는 쓴 바이트에 따라 다르다: **첫 바이트 전이면 경보 없이 보류**하고 다음 기회에 다시 본다. **일부를 쓴 뒤면** 기존 이어 쓰기 거부대로 반쪽 프레임을 버리고 poison 을 보내며 루프는 `link_stuck` 으로 멈춘다(`real_loop_transport.py` 174, `real_loop.py` 3156). 기존 링크 신선도 50 ms·오도메트리 단절 200 ms(`real_run.py` 44·1218)는 한 주기 누락을 허용하므로 이 감시에 쓰지 않는다. 지금 실차 콜백에는 헤더 일련번호가 오지 않으므로(`mcu_host.py` 298) ⑩b-2 가 실차 수신 경로에서 일련번호와 MCU 시각을 루프로 넘긴다. B 의 기존 출발점 검사(`real_loop.py` 3072)는 정지 구간 허용보다 넓어 이것을 대신하지 않는다.
- C 의 `verify` 는 인계 행이 다음이면 `parent_invalid` 를 돌려준다:
  - `g.beside` 가 None, `beside_error` 가 있음, cleared 본문.
  - 행의 `run_id`·`pallet_id`·`b_register_serial`(C 등록본의 `parent_serial`)·`reloc_key`·`handoff_gen` 중 하나가 지금 값과 다름. `handoff_gen` 은 동결값이 아니라 **루프의 현재 세대**와 대조한다(무효화를 요청한 틱에 이미 올라 있음). 재기동은 새 `run_id` 로 옛 행을 거부한다(P4b-2 20판).
- **거부 결과(경로별, Codex 5·6 회차 P2).** 사유 `parent_invalid` 는 verdict 의 **alarm 등급**으로 들어가 `self._cause` 에 남는다. 순위: 기존 alarm 이 OWNER_LOST 보다 앞이고, `verify` 거부는 기존 판정이 통과한 뒤에만 나오는 alarm 이다(P4b-2 20판).
  - **자율 경로, 첫 조각:** 지금 transport 는 `gate` 가 거짓이면 그 ARM 을 `host.unsent` 로 큐에 되돌린다(`real_loop_transport.py` 203). 그래서 `verify` 거부는 '보류'가 아니라 alarm 이고, alarm 은 루프를 기존 비상 정지 경로로 보낸다. 되돌려진 ARM·DRIVE 는 그 경로가 버린다. 그 전까지는 아래 차단이 다시 나가지 못하게 막는다.
  - **자율 경로, 이어 쓰기 조각:** 기존대로 alarm `parent_invalid` + `link_stuck` 이고 `continuation_refused:parent_invalid` 가 기록된다(`real_loop.py` 3214–3219). 반쪽 프레임은 전송 계층이 poison 으로 버린다.
  - **도구 링크 경로:** `verify` 는 자율 gate 에만 있다(P4b-2 22판). 텔레옵·벤치·bringup 링크는 셋째 값을 받으면 그 조각을 `recovery:verify_unsupported` 로 거부한다(텔레옵에는 STOP 직렬화가 없고 ARM 리스를 쓰기 직전에 다시 보지 않으므로). B·C 인식 미션은 자율 경로로만 보낸다.
- **차단은 정지·DISARM 경로가 넘겨받을 때까지 유지한다**(Codex 6 회차 P2). 같은 송신 호출에만 두지 않는다.
  - 거부한 순간 `gate` 가 그 미션 ID·프레임 종류·사유를 루프의 `_handoff_refusal` 에 남긴다.
  - 그 값이 있는 동안 `gate` 는 그 미션의 모든 ARM·DRIVE 를 거짓으로 돌려준다. 되돌려진 ARM 도 포함한다. 바퀴 0 정지 프레임과 DISARM 은 막지 않는다.
  - 루프는 다음 틱 머리에서 `_handoff_refusal` 을 읽고 C 미션을 `cancelled / parent_invalid` 로 끝낸다. 끝내는 길은 기존 정지·DISARM 경로다(설계 4.3 의 `recognition_stale` 과 같은 길).
  - `_handoff_refusal` 은 미션이 끝나고 DISARM 확인(`_disarm_confirmed()`)이 난 뒤에야 지운다.
  운용자는 B 부터 다시 한다. 그 밖의 프레임의 guard 는 `beside` 없이 지금처럼 부른다.
- **인계 행 본문**: `{run_id, pallet_id, b_register_serial, b_candidate_id, end_odom_rear, b_face_base, b_openings_through, stand_since_ns, reloc_key, t, handoff_gen}`. `b_openings_through` 는 C 의 `Frozen.handoff` 가 요구하는 B 개구 관통 근거다(Codex 1 회차 P2-7).
- **무효화**: A 전환, 현장 복구, 새 B 등록, 링크 끊김(설계 8 절)이 계기다. 같은 이름에 `{"cleared": true, "why", "t"}` 를 쓰고, 읽는 쪽은 그것을 '행 없음'으로 본다. 무효화를 **요청하는 그 틱에** 쓰기 결과를 기다리지 않고 두 가지를 한다(Codex 1 회차 P2-7, 2 회차 P2-5):
  - `handoff_gen` 을 올린다.
  - 루프 안의 사본과 진행 중인 인계를 무효로 한다.

  인계 쓰기 요청도 `handoff_gen` 을 싣고, 완료 통지의 `handoff_gen` 이 지금 값이 아니면 인계를 열지 않는다. 늦은 쓰기 완료가 무효화된 인계를 다시 열지 못하게 하려는 것이다.
- **무효 본문 쓰기 실패**: 결과마다 인계는 닫힌 채로 두고 결과를 기록한다(Codex 2 회차 P2-5).
  - `False`(소유권이 지금 것이 아님), `RecordWriteError`(교체 전 쓰기 실패), `LockTimeout`: A 전환 등 그 계기 동작은 거부하지 않는다. 옛 본문이 파일에 남아도 C 를 열지 못한다. 같은 실행 안에서는 단계별 대조(B 일련번호·`parent_serial`·미션 ID·`reloc_key`)에서 걸리고, 다른 실행에서는 `run_id` 대조에서 걸린다.
  - **`RecordUncertain` 은 P4 계약대로 소유 핸들이 무효가 된다.** 로그만 남기고 송신을 계속하지 않는다. P4 의 그 처리(실행 종료)를 따른다.
- **재기동**: 등록 일련번호와 정지 구간은 실행마다 새로 시작한다. 그래서 행의 `run_id` 가 지금 실행이 아니면 C 는 `parent_invalid` 로 닫히고 B 부터 한다(재기동 뒤 B 근거·정지 연속성을 증명할 길이 없음).

## 3. arbiter 계약(⑩b-1)

### 3.1 새 요청 `recognize`

- `REAL_LEASED` 에 더하고 `_on_recognize → _real` 로 잇는다. 리스·세션·제어 세대·요청 원장 검사를 그대로 받는다(`ArbiterConfig.real_requests` 일 때만 — 지금 다섯 종과 같은 규칙).
- 입력 검사 `_real_payload_ok("recognize")`: `stage in ("B", "C")`, `pallet_id` 는 비지 않은 문자열.
- `RELOC_REFUSED`·`START_REFUSED`·`POSE_REFUSED` 에는 넣지 않는다. 이 셋은 구동을 여는 요청을 막는 집합이고 `recognize` 는 차를 움직이지 않는다. 재위치추정 중 거부는 루프가 `relocalize_required` 로 한다.
- 응답: 받으면 `ack {observe_id, stage, stop_id: [session, serial], n}`, 아니면 거부 사유(3.5). 결과는 응답이 아니라 `real_status.recognition.observe`(4 절)로 나온다. 관측이 수 초 걸리기 때문이다.

### 3.2 `pallet_register` 두 형태

- 형태는 **키가 있는지로** 가른다(Codex 1 회차 P2-1). A 는 `pose` 키만 있고 `pallet_id` + 유한 `pose` 셋이다(지금 그대로). B·C 는 `candidate_id` 키만 있고, 값은 ⑩a 작업자가 만드는 **문자열**(`B<n>`·`C<n>`, 비지 않음)이다. 두 키가 다 있으면(한쪽이 `null` 이어도) `invalid`, 둘 다 없어도 `invalid` 다.
- 서버 대조(설계 4.1 표에 더해):
  - `candidate_pallet_mismatch`: 후보의 `pallet_id` 가 요청의 `pallet_id` 와 다름. 다른 팔레트의 관측 근거를 쓰지 못하게 한다.
  - `range_revision_changed`: 후보의 범위 개정본이 지금 개정본과 다름(2.2).
- **등록 전체를 `ring.commit_if_valid(token, now, commit)` 안에서 한다**(설계 4.1, Codex 1 회차 P2-3). `commit` 안의 순서:
  1. 후보 대조(설계 4.1 표 + 위 둘). **⑩a `commit_check` 는 다시 부르지 않는다**(Codex 2 회차 P2-2). `commit_check` 는 관측 때 동결한 보정과 지금 보정을 비교하므로, 후보가 살아 있고 범위 결론이 같아도 보정이 15 mm 바뀌면 `correction_moved` 로 막는다. 설계 4.3 은 이 경우 같은 후보를 지금 보정으로 다시 등록하게 한다. 그래서 등록은 고리 잠금 안에서 후보의 현재성만 본다:
     - 정지 구간이 후보의 `stop_id` 로 열려 있음(`covers`).
     - `reloc_key`·`mount_record` 가 같음.
     - 토큰이 유효함(`commit_if_valid` 가 봄).
     - ⑩a `recheck(cand, res, 지금 보정)` 로 범위 결론이 같음.
     - **등록할 팔레트 중심 자체가 범위 안**(재검토 P2-4): 저장 후보의 앞면을 지금 보정으로 옮겨 낸 팔레트 중심(2 단계에서 쓸 바로 그 점)에 `outside_recognition_range`·`face_direction` 을 직접 적용한다. `recheck` 는 재투표 군집과 저장 후보가 10 mm 안이면 같은 결론으로 보므로, 재투표 중심이 148 mm 여도 저장 후보 중심이 151 mm(반폭 150 mm)로 밖일 수 있다. 4.3 의 유효성 관문(준비·ARM·첫 프레임)도 등록 자세에 같은 검사를 한다.

     그 뒤 등록의 기준 보정(`correction_at_registration`)은 **지금 보정**이다. `commit_check` 는 작업자 결과를 후보 표에 넣을 때만 쓴다.
  2. 지금 보정으로 팔레트 중심을 낸다(앞면 + 깊이/2).
  3. `register_pallet` 를 부른다.
  4. targets 가 그 자세를 받았을 때만 `register_serial` 을 올리고 이전 확인을 무효로 하며, 등록 출처를 기록한다(3.4).

  어느 단계든 실패하면 targets·일련번호·확인은 그대로다.
- 응답 칸: 지금의 `targets_revision`·`register_serial`·`region` 에 `stage`(`A`|`B`|`C`)·`scope`(`approach`|`insert`)·`candidate_id` 를 더한다.
- ⑩b-1 에서 C 형태(후보의 단계가 C)는 `recognition_stage_not_ready` 로 거부한다(⑩b-3 에서 연다).

### 3.3 확인(`operator_start`)의 서버 결속

- 지금은 `register_serial`·`register_region` 발행과 팔레트별 확인이 `_d5_confirm_required()` 에 묶여 있다(`real_loop.py` 592–645·722). 그래서 인식 등록본이 현재 등록이면 그 조건과 **별개로** U3c 필드를 발행하고 검증한다(Codex 1 회차 P2-4): `_pallet_confirm_required = _d5_confirm_required() or 현재 등록이 인식 등록본`.
- 확인 요청에서 `still_serial` 을 검사하고, 서버가 그 등록의 `register_serial`·`stage`·`scope` 를 결속 기록에 넣는다(콘솔이 보낸 값이 아니라 서버의 등록 출처에서).
- 확인 소비(제출·준비): **실행할 미션이 요구하는 scope** 와 결속의 scope 를 대조한다. ⑩b-2 이후 `approach_only` 미션은 `approach`, 그 밖은 `insert` 다. 어긋나면 `operator_start:scope`.
- **세션 우회와 무관하다**(Codex 2 회차 P1). 지금 서버는 `_d5_confirm_required()` 가 거짓이면 `check_bypass` 로 `operator_start` 우회를 켤 수 있고(`real_loop.py` 656), 켜져 있으면 준비에서 확인 소비를 건너뛴다(2276). 그래서 제출 대상의 출처가 B·C 이면 이미 켜진 우회와 대기 중인 우회(`_bypass_pending`) 모두와 무관하게 확인을 요구하고 소비한다. 그 확인은 유효한 `register_serial`·`scope` 에 결속된 것이어야 한다. 인식 등록본이 현재 등록인 동안 `check_bypass("operator_start")` 는 `not_bypassable` 로 거부한다. 우회가 이미 켜진 뒤 B·C 를 등록해도 확인 없는 제출·준비는 막힌다. B·C 의 확인 검사를 기존 우회 분기 **밖**, 우회 판정보다 먼저 둔다.

### 3.4 등록 출처 결속과 제출 차단(Codex 1 회차 P1-1)

- 루프는 팔레트마다 등록 출처를 둔다: `reg_origin[pallet_id] = {stage, register_serial, targets_revision, candidate_id}`. A 등록은 `stage: A` 로 덮고, 인식 등록은 B·C 로 덮는다. 등록이 무효가 되어도(설계 4.3) 출처는 지워지지 않는다 — 인식 자세가 A 자세로 읽히지 않게.
- **제출 검사를 모든 실행에서 건다.** 지금 `submit_check` 는 운영 실행에서만 걸린다(`real_loop.py` 1891). 인식이 켜진 실행이면 운영이든 리그·HIL·재생이든 같은 대조를 건다. 대조는 두 단계다(Codex 2 회차 P2-1):
  1. 먼저 분류한다. 대기열 제출의 `pallet_id` 출처가 B·C 면 등록 개정본과 제출 개정본이 같은지와 **무관하게** 인식 제출로 분류한다. 다른 팔레트를 고쳐 목록 개정본만 오른 경우에도 그 팔레트의 B 자세와 출처는 그대로이고, `TargetsBook.check_submit` 은 목록 전체 개정본만 보므로 그 제출을 통과시킨다(`targets.py` 187). ⑩b-1 에서 인식 제출은 `recognition_mission_not_ready` 다. ⑩b-2 가 B 를 `approach_only` 로, ⑩b-3 이 C 를 삽입 미션으로 연다.
  2. 요청 개정본과 지금 목록 개정본이 같은지는 그와 별도로 기존 검사가 본다.
- **제출에 등록을 찍는다**(독립 검토 P2-2). 콘솔·arbiter 의 `mission_submit` 은 등록 일련번호를 싣지 않는다. 같은 자세로 다시 등록하면 `targets_revision` 이 그대로일 수 있고, 한 배치 안에서 등록·확인 요청이 제출 검사보다 먼저 처리된다. 그래서 'B 제출이 먼저 대기열에 들어가고 같은 자세의 A 등록·A 확인이 뒤따름' 이면, 지금 출처를 읽는 검사가 앞선 B 제출을 A 삽입 제출로 읽을 수 있다. 서버 쪽에서 찍는 것으로는 부족하다(재검토 P2-3): arbiter 는 제출을 `pending` 에 넣고(`arbiter.py` 1141) 같은 배치의 다른 요청을 처리한 뒤 미션 큐로 옮기므로(`arbiter.py` 900) 찍는 자리가 모호하고, 콘솔이 본 B 요청이 서버에 처음 닿기 전에 같은 개정본의 A 등록이 적용되면 서버는 A 를 찍는다. 그래서 **콘솔이 화면에서 본 등록을 제출에 싣는다**: `mission_submit` 에 선택 칸 `register_serial` 을 더한다(arbiter 가 `Submit` 의 기본값 None 인 새 칸으로 그대로 넘김). 루프의 제출 검사·승인(`freeze_submit`)·준비 관문은 다음을 본다:
  - 그 팔레트의 출처가 B·C 이면 제출의 `register_serial` 이 있어야 하고 출처의 일련번호와 같아야 한다. 없거나 다르면 `registration_changed`.
  - 출처가 A 인데 제출에 `register_serial` 이 있고 출처의 일련번호와 다르면 `registration_changed`. 없으면 지금 A 그대로다.
  - **인식이 켜진 실행에서는 성공한 A 등록도 D5 확인과 무관하게 새 `register_serial` 을 발급하고 그 번호를 A 출처에 적는다**(재검토 3 P2-3). 지금 A 등록은 D5 확인이 필요 없는 실행이면 일련번호를 올리기 전에 돌아간다(`real_loop.py` 600). 같은 자세면 `targets_revision` 도 그대로다(`targets.py` 86). 그래서 A 출처에 지금 전역 번호를 복사하면, 늦게 닿은 B 제출의 번호가 A 와 같아져 삽입 제출로 읽힌다. 인식이 꺼진 실행은 지금 그대로다(재생 게이트로 확인).
  - 같은 요청의 재전송은 arbiter 원장이, 실행기 재시작 뒤 옛 요청은 세션 epoch 가 이미 막는다(`arbiter.py` 363). 새 요청 ID 로 다시 낼 때는 콘솔이 그때 화면의 등록을 다시 싣는다.
  `Submit` 에 칸을 더하는 것은 미션 코어 변경이라 ⑩b-1 의 재생 게이트에 포함된다(칸이 None 이면 동작이 같아야 함).
- 승인(`freeze_submit`) 때도 같은 출처를 다시 본다. 출처가 B·C 면 `FrozenSubmit` 에 출처를 실어 준비·ARM·첫 프레임 관문(⑩b-2)의 근거로 쓴다. ⑩b-1 에서는 제출 단계에서 이미 막히므로 여기서도 거부한다(이중 방어).

### 3.5 거부·상태 사유와 PR 배정(Codex 1 회차 P3-3)

콘솔 `REJECT` 표에는 응답 거부 사유를 모두 문구로 넣는다(`tests/unit/console/test_reject_reasons.py` 가 강제). 관측 상태 문구는 그 시험이 보지 않으므로 콘솔 시험에서 따로 확인한다(5.4).

| PR | 요청 | 사유 |
|---|---|---|
| ⑩b-1 | `recognize` | 상속: `no_lease`, `mission_active`, `armed`, `relocalize_required`, `not_still`, `slam_stale`, `unknown_pallet`. 새로: `no_recognition_range`, `recognition_off`, `recognition_busy`, `recognition_not_approved`, `recognition_stage_not_ready` |
| ⑩b-1 | `pallet_register`(B·C) | 상속: `mission_active`, `unknown_pallet`. 설계 4.1: `candidate_unknown`, `candidate_expired`, `candidate_not_registrable`, `stop_changed`, `camera_changed`, `mount_changed`, `relocalized`, `face_not_42`, `face_direction`, `outside_recognition_range`, `range_changed`, `recognition_not_approved`. 새로: `candidate_pallet_mismatch`, `range_revision_changed`, `correction_moved`, `recognition_stage_not_ready`, `pallet_not_registered` |
| ⑩b-1 | 제출 | `recognition_mission_not_ready`, `registration_changed`(제출이 실은 등록 일련번호와 지금 출처가 다르거나, 출처가 B·C 인데 일련번호가 없음) |
| ⑩b-2 | 제출·확인·관문 | `operator_start:scope`, `recognition_stale`(송신 `verify` 포함), `stop_ended`(첫 구동 프레임을 다 쓰기 전의 실제 움직임), `b_observe_missing`, `b_reverse`, `b_too_close`, `b_fork_clearance`, `hold_budget`, `handoff_write_failed` |
| ⑩b-3 | C 관측·등록·관문 | `insert_yaw_budget_missing`, `insert_fit_bound`, `parent_invalid`, `parent_moved`, `outside_search_window`, `d7_missing`, `d7_budget`, `fork_trial_not_ready`, `b_openings_unverified`, `insert_start_misaligned`, `insert_yaw_bound`, `case_reverse_not_approved` |

관측 상태(`real_status.recognition.observe.status`)는 이렇게 옮긴다:
- 진행: `observing`(프레임 모으는 중), `computing`(작업자 계산 중).
- 결과: `candidate`, `several`, `none`, `b_unresolved`, `b_distance_out`(⑩a `range_stage` 상태 그대로), C 는 `c_decide` 상태 그대로.
- 폐기:
  - `Collector` 의 `stop_ended`·`frames_short` 는 그대로.
  - `commit_check` 의 `stop_changed`·`relocalized`·`mount_changed`·`correction_moved`·`range_changed` 도 그대로.
  - `commit_if_valid` 가 거짓이면 `camera_changed`.
  - 작업자의 `error:<종류>` 는 `worker_failed`(종류는 `reason` 칸).

## 4. `real_status` 칸(⑩b-1)

```
"recognition": null | {                     # 인식이 꺼진 실행은 null(콘솔은 묶음을 숨김)
  "enabled": bool, "approved": bool,
  "observe": null | {"observe_id", "stage", "pallet_id", "stop_id", "n", "have", "status", "reason"},
  "candidates": [{"candidate_id", "stage", "pallet_id", "face_map": [x, y, yaw],   # 지금 보정으로 지도에 옮긴 값
                  "face": 42, "identity", "votes", "registrable": bool, "why": str | null,
                  "expires_in_s", "stop_id"}],
  "registration": null | {"pallet_id", "stage", "candidate_id", "register_serial", "targets_revision", "scope",
                          "valid": bool, "why": str | null}
}
```

- `face_map` 은 상태를 낼 때의 보정으로 계산한다(후보는 odom 에 저장 — 설계 3.3). 화면 표시용이고, 등록 자세는 서버가 등록 때 다시 낸다.
- `registration.valid` 는 설계 4.3 의 다섯 조건을 상태 시각에 본 값이다(표시용, 관문은 서버가 따로 본다).
- 콘솔의 `statusSig`(누르기 시작과 클릭 사이에 상태가 바뀌었는지 보는 키)에 `recognition.observe.observe_id`·후보 ID 목록·`registration.register_serial` 을 더한다.

## 5. 콘솔 배선(⑩b-1, `console/web/js/realpanel*.js`)

### 5.1 표시

- `real_status.recognition` 이 null 이 아니면 실차 패널에 '인식' 묶음을 보인다:
  - 단계 선택(B|C — ⑩b-1 은 C 비활성)과 팔레트 선택(기존 `rp-pallet` 재사용), [관측] 버튼.
  - 관측 상태 한 줄(3.5 의 상태를 문구 표로).
  - 후보 표: ID, 단계, 지도 x·y·yaw, 표 수, 등록 가능 여부와 사유, 남은 기한.
- 지도에는 후보 앞면을 기존 등록 사각형 그리기와 같은 층에 ID 와 함께 겹쳐 그린다(전용 화면은 12 월 밖 — 설계 3.5). 등록할 수 없는 후보는 회색이다.

### 5.2 등록과 그 뒤 버튼(Codex 1 회차 P2-5)

- 후보 줄의 [등록] 은 `pallet_register {pallet_id, candidate_id}` 만 보낸다(`pose` 키 없음).
- 성공 응답이면 `panel.registered = {session_epoch, revision, pallet, serial, stage, scope, candidate_id, pose: null}` 로 두고 곧바로 `targets_request` 를 보낸다(Codex 2 회차 P2-4). `pallet_register` 응답에는 targets 가 붙지 않는다(`link.py` 132). 수동 등록도 응답 뒤 따로 요청한다(`realpanel_dom.js` 118).
  - 응답의 `targets_revision` 과 같은 개정본의 targets 가 오면 그 팔레트 자세로 `pose` 를 채운다. 그 전에는 확인·제출 버튼이 '등록 자세를 받는 중'으로 기다린다.
  - 그보다 **새 개정본**이 오면 기다리지 않는다. '등록이 바뀌었습니다 · 다시 등록하세요' 를 보이고 `panel.registered` 를 비워 다시 등록할 수 있게 한다.
- 확인·제출 버튼이 수동 x·y·yaw 입력과 `panel.registered.pose` 를 비교하는 지금 검사(`realpanel_dom.js` 131·162)는 A 등록에만 쓴다. 인식 등록은 그 등록(팔레트·개정본·`register_serial`·`candidate_id`)과 지금 `real_status.recognition.registration` 이 같은지만 본다.
- A 등록(지금의 x·y·yaw 입력)은 그대로 둔다. A 로 바꾸면 인식 등록·확인·인계가 무효가 된다는 한 줄을 등록 응답 뒤에 보인다(설계 7 절).

### 5.3 확인 문구(여섯 줄, 새 칸 없음)

문구는 `scope` 가 아니라 **등록 단계**로 고른다. C 와 A 는 둘 다 `insert` 라 scope 로는 구분되지 않는다.

- A: 지금 그대로.
- B: 셋째 줄을 다음으로 바꾼다(설계 4.2): '팔레트 <번호> 가 화면의 후보 자리에 있고, 그 앞 통로에 다른 물체가 없으며, B 관측부터 삽입이 끝날 때까지 팔레트·통로를 아무도 건드리지 않는다'.
- C: 셋째 줄은 '팔레트 <번호> 가 화면의 C 후보 자리에 있고, ' 로 시작하고(독립 검토 P2-1, 설계 4.2 의 후보 자리 확인), 기존 '팔레트 윗면과 등록 사각형 안에 다른 물체 없음' 을 **그대로 두고**, 끝에 ', B 관측 뒤 팔레트·통로를 아무도 건드리지 않았음' 을 붙인다. C 는 삽입하므로 처음부터 있던 물체를 확인해야 하고, D5 우회를 쓰면 그 사각형은 점유 검사에서 빠진다(`core.py` 1971).
- 넷째·여섯째 줄(승강 목표·C11 시험 팔레트)은 그대로다.
- `startFields` 는 지금 그대로 `register_serial`·`still_serial` 을 보낸다. 결속의 scope 는 서버가 등록 출처에서 넣는다(3.3).
- 인식 등록의 [제출] 은 `mission_submit` 에 `panel.registered.serial` 을 `register_serial` 로 싣는다(3.4, 재검토 P2-3). A 의 [제출] 은 지금처럼 싣지 않는다.

### 5.4 콘솔 시험

- `tests/unit/console/` 의 기존 JS 시험 틀로 본다:
  - 인식이 null 이면 묶음 숨김.
  - 후보 표 그리기.
  - [등록] 이 `candidate_id` 형태만 보냄.
  - 등록 뒤 `targets_request` 를 보내고, targets 가 오기 전에는 확인·제출 대기. 더 새 개정본이 오면 '등록이 바뀌었습니다' 를 보이고 다시 등록할 수 있음.
  - 단계별 셋째 줄(B·C·A).
  - `statusSig` 변화.
  - 3.5 의 관측 상태가 모두 문구를 가짐.
- `test_reject_reasons` 가 3.5 의 모든 응답 거부 사유에 문구가 있는지 본다.

## 6. 운용 승인과 `observe_only`

- 설계 6 절의 승인 항(⑧·총괄)이 오기 전에는 운영 실행에서 `recognize`·B·C 등록이 `recognition_not_approved` 다(1 절). 리그·HIL·재생은 실행기가 판별한 시험 종류로만 연다. 설정이나 콘솔 값으로는 열지 않는다.
- **`observe_only` 는 연다**(총괄 결정 2026-12-04 ②). 인식 승인 전의 운영 실행에서도 `recognize`(관측·후보 표시)는 받는다. 등록(B·C 형태 `pallet_register`)·제출·구동은 지금처럼 `recognition_not_approved` 다. 서버가 `recognize` 에만 적용하고, 콘솔을 거치지 않은 등록도 같은 사유로 거부한다. 콘솔은 후보 영역 위에 '관측만 — 인식 승인 전이라 등록·구동은 막혀 있음' 을 늘 보인다(`real_status.recognition.observe_only: true` 일 때). 시험: 운영 실행·승인 전에 `recognize` 통과, 같은 상태에서 B 등록 거부, 콘솔 문구 표시.
- **`approved_cases` 는 닫힌 집합 안의 A 포함으로 읽는다**(총괄 결정 2026-12-04 ③, 1 절 끝의 조건 ①–④). 이 검사 변경은 **⑩b-1 에 넣는다**(실차-전체-파이프라인의 S10 대조는 ⑩b-1 머지 뒤에 이 정의로 바꿈). 총괄이 붙인 조건 둘을 시험으로 고정한다(7 절):
  - (a) `B`·`C`·`C_reverse` 는 이름만 허용할 뿐, 각자의 증거 대조(⑩b-4 의 `recognition` 항)가 생기기 전에는 아무것도 열지 않는다.
  - (b) 기존 `["A"]` 기록과 칸이 없는 C4 `pass` 는 지금과 같게 읽는다(회귀).

## 7. 시험(먼저 씀, ⑩b-1)

- arbiter:
  - `recognize` 의 리스·신뢰 응답·입력 검사.
  - `pallet_register` 두 형태: 키로 가름, 둘 다 있으면(`null` 포함) `invalid`, 둘 다 없어도 `invalid`, 정수 후보 ID 는 `invalid`.
  - `real_requests` 가 꺼져 있으면 응답 없음.
- `real_loop` 리그(`tests/unit/live/real_loop_rig.py`, 가짜 고리와 범위):
  - 관측 흐름: 3.5 의 각 거부. 관측 → `window` 묶음 → 작업자 → `commit_if_valid` 안의 `commit_check` → 후보 표. `window` 가 None 인 틱은 기한만 봄. 동결 뒤 보정·자세가 바뀌어도 결과에 안 들어감. 관측 중 정지 구간이 끝나면 `stop_ended`. 재위치추정이면 `relocalized`. 토큰이 무효면 `camera_changed`.
  - B 등록:
    - 등록이 `commit_if_valid` 안에서만 반영되고, 고리가 거부하면 targets·일련번호·확인이 그대로임.
    - 등록 자세 = 앞면 + 깊이/2(지금 보정).
    - `candidate_pallet_mismatch`, `range_revision_changed`.
    - targets 가 거부하면 일련번호를 올리지 않음.
    - C 형태는 `recognition_stage_not_ready`.
  - 확인 결속: `_d5_confirm_required()` 가 거짓인 실행에서도 인식 등록의 확인이 `register_serial`·`still_serial`·`scope` 에 묶임.
  - 우회: 인식 등록 중 `check_bypass("operator_start")` 는 `not_bypassable`. 우회를 먼저 켠 뒤(대기 중 포함) B 를 등록하면 서버의 확인 상태가 '필요'로 바뀌고 결속이 등록에 묶임(상태·확인 응답으로 직접 봄). ⑩b-1 에서는 B 제출이 확인과 무관하게 `recognition_mission_not_ready` 라 제출로는 확인 검사를 검증할 수 없다(Codex 3 회차 P2-2). 제출·준비 쪽 검증은 ⑩b-2·⑩b-3 시험에 둔다(아래).
  - 개정본 반례: P1 을 B 로 등록한 뒤 P2 만 고쳐 목록 개정본이 오른 상태에서, 지금 개정본으로 P1 을 제출하면 `recognition_mission_not_ready`.
  - 재등록: 후보가 살아 있고 범위 결론이 같은데 보정만 15 mm 바뀐 뒤 같은 후보를 등록하면 통과함. 기준 보정은 지금 보정.
  - 범위 기준점: 깊이 0.30 m·반폭 0.15 m 에서 앞면이 범위 중심보다 0.10 m 앞(팔레트 중심 0.25 m)이면 `outside_recognition_range`. 앞면이 범위 중심보다 0.15 m 앞(팔레트 중심이 범위 중심)이면 통과.
  - 프레임 하한: 정지 구간이 관측 요청보다 먼저 시작했을 때 요청 전 프레임은 쓰지 않고, 요청 뒤 프레임 N 개로만 판정함. 어댑터를 거친 실제 `Collector` 로 시험.
  - 등록 찍기: B 형태 제출이 대기열에 들어간 뒤 같은 배치에서 같은 자세로 A 등록·A 확인을 하면, 그 제출이 거부되고 A 삽입 제출로 읽히지 않음.
  - 제출 차단:
    - B 등록본 제출은 운영·리그 모두 `recognition_mission_not_ready`.
    - 인식 등록이 무효가 된 뒤에도 그 자세로 제출하면 거부됨.
    - A 로 다시 등록하면 제출이 열림.
    - 승인 단계에서도 거부됨.
  - 운영 실행에서 `recognize`·등록이 `recognition_not_approved` 이고, 사례 A 승인 기록은 그대로 통과함.
  - 꺼짐 동일성: 인식 꺼짐 실행에서 틱·상태가 지금과 같음. `_span_note`·`_span_moved` 두 조건을 함께 `d5_confirm_required or recognition_on` 으로 바꾼 것 포함.
- 콘솔: 5.4.

⑩b-2·⑩b-3 시험에 미리 정해 두는 것(Codex 3 회차 P2-2·P1):
- 우회를 켠 상태(켜짐·대기 중 각각)에서 B(⑩b-2)·C(⑩b-3) 제출이 확인 없이는 거부되고, 같은 조건에서 올바른 확인(`register_serial`·`scope`)을 주면 통과함. 준비 단계의 확인 소비도 같은 짝으로 본다.
- C 의 ARM·첫 구동 프레임 부분 송신:
  - 자율 경로 첫 조각에서 P4 잠금이 `busy`(`recovery_busy / keep`)이면 `verify` 를 부르지 않고 경보·DISARM 없이 다음 송신에서 다시 시도함. 잠금이 풀리고 행이 유효하면 그 ARM 이 나감.
  - 자율 경로 첫 조각에서 `verify` 가 거부하면 alarm `parent_invalid`. 되돌려진 ARM 이 다음 틱·다음 송신 호출에서도 나가지 않음.
  - 자율 경로에서 첫 조각 뒤 인계 행을 무효 본문으로 바꾸면 뒤 조각이 나가지 않음. alarm `parent_invalid` + `link_stuck`, `continuation_refused:parent_invalid` 기록, 반쪽 프레임 poison.
  - 도구 링크에 `verify` 를 넘기면 `recovery:verify_unsupported`(P4b-2 쪽 시험). ⑩ 쪽은 인식 미션이 도구 링크로 나가지 않음만 본다.
  - 인계 파일이 깨진 경우(`beside_error`)와 `handoff_gen` 불일치도 같음.
  - 어느 경우든 C 미션이 `parent_invalid` 로 끝남. 시험은 자율 송신 경로(가짜 전송 + `RealLoop`)에서 다음을 함께 본다:
    - poison(뒤 조각 거부 때).
    - 차단 유지: 같은 송신 호출과 그 뒤 호출에서 그 미션의 ARM·DRIVE 가 나가지 않음, 정지 프레임·DISARM 은 나감.
    - 다음 틱의 미션 종료 사유.
    - DISARM 확인 뒤 차단 해제.
  - B 미션의 프레임은 `beside` 없이 보내되, ARM·첫 구동 프레임에는 토큰과 첫 구동 감시를 보는 `verify` 를 **반드시** 넘긴다(재검토 P1-2, 재검토 3 P2-1).

⑩b-4 시험(Codex 4 회차 P2). 새 승인 분기를 검증하는 조립 시험이다. 아래 셋 가운데 앞의 둘은 지금의 `["A"]` 일치 검사만으로는 생기지 않는 결과라, 새 검사를 넣어야 통과한다:
- C4·C9 모두 A·B·C·C_reverse 승인이고 유효한 `recognition` 항이 있음 → A 와 인식 둘 다 열림.
- 위에서 인식 결속(`spec_hash`·`config_hash`·`cells_hash`·`range_revision`) 하나만 틀림 → A 만 열림, `recognize` 는 `recognition_not_approved`.
- 인식 승인은 그대로 두고 C4 또는 C9 에서 A 만 뺌 → 조립 거부.
- 확장 승인 기록(`["A","B","C","C_reverse"]`) + 인식 끔 → A 로 조립됨(독립 검토 P2-4). **⑩b-1 로 앞당김**(총괄 결정 ③).
- (⑩b-1, 총괄 결정 ③-a) 확장 승인 기록만 있고 `recognition` 항이 없음 → A 만 열리고 `recognize` 는 `observe_only`, B 등록·제출은 `recognition_not_approved`. B·C 이름이 아무것도 열지 않음.
- (⑩b-1, 총괄 결정 ③-b) 지금의 `["A"]` 기록 → 지금과 같은 조립 결과(회귀). 칸이 없는 C4 `pass` → 지금처럼 A.
- 모르는 사례 이름이 든 기록(`["A","D"]`) → 조립 거부(⑩b-1).
- 인식 승인이 다 맞아도 P4 가 꺼져 있거나 claim 이 없음 → A 만 열림, `recognize` 는 `recognition_not_approved`(`p4_inactive`).
- 인식이 꺼진 실행에서 지금 A 승인 기록(`["A"]`) → 지금처럼 열림(회귀).
- `pass` 인 C4 에 `approved_cases` 칸이 없음 → 지금처럼 A 로 열림(재검토 P2-5). 칸이 문자열 목록이 아님 → 조립 거부.

⑩b-2·3 송신 시험(자율 경로: 가짜 전송 + `RealLoop`, B·C 각각):
- 카메라 토큰: ARM 첫 조각 직전에 토큰 무효 → 그 조각이 안 나가고 alarm `recognition_stale`. **ARM 이 다 나간 뒤 첫 구동 프레임 송신 전**에 무효 → 첫 구동 프레임이 안 나감(재검토 P1-2). 이어 쓰기 조각 직전에 무효 → `link_stuck` 과 poison.
- 첫 구동 재시도: 첫 쓰기가 0 바이트로 다음 틱에 넘어가 `_still` 이 자기 프레임 때문에 끊겨도 끝내지 않음. 그 사이 STATE 에 오도메트리 변화(허용 초과)나 빠진 일련번호를 넣으면 남은 조각이 `stop_ended` 로 거부됨(재검토 P2-1).
- 마감 재확인: `verify` 안에서 시계를 리스 마감 뒤로 옮기면 그 조각이 쓰이지 않음(재검토 P2-2). 리스는 유효하고 **운용 마감만** 넘기도록 옮겨도, `run_stopping()` 을 참으로 바꿔도 쓰이지 않음(재검토 3 P2-2).
- 첫 구동 감시 기준·연속성: 첫 구동 프레임 재시도 중 STATE 일련번호가 하나 빠지면 `stop_ended`. **일련번호는 연속인데 MCU 시각만 20 ms 벌어져도** `stop_ended`(재검토 4 P2). 다음 STATE 가 아직 안 온 경우: 마지막 계측 0 ms·10 ms 보고 빠짐·16 ms 에 첫 구동 조각을 쓰려 함 → 그 틱에 새로 읽은 STATE 가 없으므로 첫 바이트 전이면 경보 없이 보류. **버퍼에 남은 누락 전 표본을 그 틱에 읽는 위상**(재검토 9 P2)에서는 첫 구동이 나갈 수 있으나, 확인 STATE 전에는 이동 DRIVE 가 더 나가지 않고(새 표본 없는 틱 36·56 ms 포함, 재검토 10 반례) 확인 STATE 의 20 ms 간격으로 `stop_ended` alarm·바퀴 0·DISARM. **DISARM 쓰기를 지연시킨 경우**에도 첫 프레임이 MCU 에서 만료되어 멈춤(리그에서 DISARM 송신 지연을 넣어 확인). **고정 지연 6 ms·지터 0·10 ms 보고 누락**에서도 실제 바이트가 나가지 않음(재검토 8 P2), 다음 틱에 20 ms 간격이 보이면 `stop_ended`, 일부를 쓴 뒤의 이어 쓰기 조각이면 poison + `link_stuck`(재검토 6 P2-2). 그리고 정상 10 ms STATE 흐름(50 Hz 틱과 위상이 어긋나도)에서는 첫 구동이 실제로 나감. 큐에 넣은 뒤 자세가 아니라 정지 구간 기준 자세에서 잰 변화로 판정함(B·C 각각).
- 제출 결속(⑩b-1 리그): B 화면 제출(`register_serial`=B 의 번호)이 서버에 닿기 전에 같은 개정본의 A 등록을 적용 → `registration_changed`. **D5 확인 꺼짐·같은 자세**에서도 같음(재검토 3 P2-3). 출처가 B 인데 `register_serial` 없는 제출 → `registration_changed`. A 제출(칸 없음) → 지금 그대로.
- 등록 중심(⑩b-1 리그): 재투표 중심 148 mm·저장 후보 중심 151 mm(반폭 150 mm)인 경우 등록이 `outside_recognition_range`.
- 삽입 요 관문(⑩b-3, 재검토 P3): 승인 경계의 C 자세(횡·요 최대)에서 삽입 전 구간을 추종기로 돌려 `insert_yaw_bound`·`insert_fit_bound` 가 걸리는지 본다. 지도 보정을 허용 안(예: 횡 8 mm)에서 움직인 경우도 넣어 전환 거부가 어느 여유에서 생기는지 본다(재검토 6 P3). 걸리면 운용 가능성 문제로 총괄에 올린다.
- 삽입 중 끼워 보기(⑩b-3, 재검토 6 P1-1): 첫 송신은 통과(요 ±0.002 rad, 횡 12.4 mm)한 뒤 상대 요를 0.01 rad 로 키우면, 요 관문은 통과해도 다음 구동 프레임이 `insert_fit_bound` 로 안 나감.
- 깊이의 이동량 오차(⑩b-3, 재검토 6 P1-2): e_along 을 넣으면 사용 깊이를 넘는 목표가 `d7_budget` 으로 막힘.
- 정지 허용(⑩b-3, 재검토 7 P1): 사용 깊이까지 4 mm 남는 목표는 깊은 쪽 정지 허용 8 mm 를 넣으면 `d7_budget`. 얕은 쪽 10 mm 를 넣으면 최소 들기에 모자라는 목표도 `d7_budget`.
- 오도메트리 세대(⑩b-3, 재검토 6 P3): 삽입 도중 `odom_gen` 이 바뀌면 옛 `face_odom` 으로 판정하지 않고 멈춤.

## 8. 남는 위험·정할 것

- ⑤b 고리의 시각 영역과 `window` 의 의미가 2.1 과 다르면 ⑩b-1 의 연결부를 고친다. 프로토콜 뒤라 작업자와 판정은 그대로다.
- `observe_only` 를 열지는 총괄이 정한다(6 절).
- 첫 구동 직전 한 보고가 빠지고 그 앞 표본이 버퍼에 남아 있던 위상에서는 **정지 연속성을 확인하지 못한 첫 구동 프레임 하나**가 나간다(2.3, 약 1 mm, 명령·시간 계산). 그 뒤 이동 프레임은 확인 STATE 전에는 나가지 않는다. 송신 전에 막으려면 지연 하한이 필요해 받아들인다. 독립 재검토 10·11 은 이 경로가 '확인 없는 구동' 이라 P2 로 보고, 송신 전에 막으려면 첫 이동에만 MCU 무구동 확인 요청·즉시 응답을 두라고 했다. **총괄 결정 ①(2026-12-04)으로 받아들인 위험**이다: PCB V1.0 이 최종판이라 통신 규격을 바꾸지 않고, 사용자 원칙이 '학교 수준·안전은 기본 보호만' 이며, 노출이 명령 속도 0.006 m/s 의 프레임 하나다. 약 1 mm 는 실측이 아니라 명령·시간 계산이고, 실제 정지 거리는 ④ 의 정지 시간을 재면 갱신한다.
- C 의 삽입 판정(10 절 ③)은 곡선 주행 몇 번에서 잰 오도메트리 오차가 운용 중 오차를 덮는다고 둔다. 바닥·하중이 바뀌면 다시 잰다.
- 삽입 중 `insert_yaw_bound` 는 추종기가 횡 오차를 줄이려 곡률을 내는 동안 걸릴 수 있다(재검토 P3, `path_tracking.py` 655). 정지는 안전 쪽이지만 운용률이 떨어질 수 있다. 7 절의 경계 자세 시험으로 본다.
- 카메라 토큰은 조각을 쓰기 직전에 본다(2.3). 그 조각 하나를 쓰는 사이 카메라가 끊기는 틈은 남는다. 이미 찍은 근거 장면이 바뀌는 사건이 아니므로 받아들인다.
- `send_guard(beside=…)`(2.3)는 P4b-2 설계 잠정안이다. 그쪽 Codex 검토에서 바뀌면 2.3 을 맞춘다.
- `recognize` 를 arbiter `REAL_LEASED` 에 더하면 콘솔-실차자율의 arbiter 시험(`test_arbiter_real_requests.py`)이 새 종류를 보게 된다. 그 세션에 알린다.

## 9. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex 1 회차(적대적, 새 스레드) P1-1 | B 등록 자세가 기존 `operator_input` 으로 들어가 기존 삽입 제출로 넘어감. 운영 제출 검사에만 막으면 리그·HIL·재생에 연결되지 않음 | 3.4: 팔레트별 등록 출처, 모든 실행의 제출 검사, 승인 단계 이중 방어, 무효 뒤에도 출처 유지 |
| P1-2 | ARM·첫 구동에서 사본 대안은 송신 순간의 무효화를 모름 | 2.3: `send_guard` 의 잠금 아래 곁 파일 읽기를 P4b-2 선행 조건으로, 없으면 송신 거부 |
| P2-1 | 후보 ID 형식(문자열)·키 존재로 형태 구분·팔레트 불일치 | 3.2 |
| P2-2 | `FrameRing` 반환과 `Collector` 입력, `Frozen` 의 깊이·`start_ref_odom`, `face_direction` | 2.1·2.2 |
| P2-3 | 등록 자체를 `commit_if_valid` 안에서, 개정본 따로 대조, 일련번호는 targets 반영 뒤 | 3.2 |
| P2-4 | U3c 결속이 `_d5_confirm_required()` 에 묶임, scope 를 서버가 기록·미션 scope 와 대조 | 3.3 |
| P2-5 | 후보 등록 뒤 버튼의 자세 비교, 문구는 단계로, C 의 사각형 확인 보존 | 5.2·5.3 |
| P2-6 | `observe_only` 는 관측에만·⑩b-4 까지 운영 거부·A 승인 보존 | 1 절 끝·6 절 |
| P2-7 | 무효화 즉시 사본·진행 중 인계 무효, 늦은 완료 통지, 재기동 `run_id`, `RecordUncertain`, 행에 개구 근거 | 2.3 |
| P3 | arbiter 분류 적절, 꺼짐 동일성은 두 `_span_*` 함께, 사유·상태의 PR 배정과 `statusSig` 뜻 | 1 절 게이트 칸·3.5·4 절·7 절 |
| Codex 2 회차 P1 | B·C 확인이 기존·대기 중 `operator_start` 우회를 건너야 함 | 3.3 끝: 출처가 B·C 면 우회와 무관하게 요구·소비, 인식 등록 중 우회는 `not_bypassable`, 우회 판정보다 먼저. 시험 7 절 |
| P2-1 | 다른 팔레트 수정으로 목록 개정본만 오르면 B 출처 제출이 `check_submit` 을 통과 | 3.4: 출처로 먼저 분류, 개정본 일치는 별도 |
| P2-2 | 등록에서 `commit_check` 를 다시 부르면 보정만 바뀐 재등록이 막힘 | 3.2 1: 등록은 현재성 + `recheck` 만, 기준 보정은 지금 보정 |
| P2-3 | ⑩b-4 에서 C4·C9 를 `["A"]` 일치로 두면 인식 승인이 거부됨 | 1 절 끝: A 실행은 지금 검사, 인식 실행은 C4·C9 둘 다 B·C·C_reverse 포함 + `recognition` 항 결속 |
| P2-4 | 후보 등록 응답 뒤 `targets_request` 가 빠짐, 새 개정본 처리 | 5.2 |
| P2-5 | 무효화 실패의 `RecordWriteError`·`LockTimeout`, 요청 때 `handoff_gen`, 링크 끊김 | 2.3. 아울러 `beside` 대조는 C 미션에만(B 는 행 없음) |
| 실차-전체-파이프라인(2026-12-04) | `send_guard(…, beside="b_handoff.json")` → `GuardResult.beside`·`beside_error`, cleared 본문은 그대로 넘김, (P4b-2 20판: 캐시 없음, 잠금 안에서 매번 4 KiB 상한으로 읽음, 넘거나 JSON 객체가 아니면 `beside_error`) | 0 절·2.3: None·`beside_error`·cleared → `parent_invalid`, `handoff_unverifiable` 삭제 |
| Codex 3 회차 P1 | C 의 ARM·첫 구동 프레임 뒤 조각에서 인계 대조가 빠지면 무효화 뒤에도 프레임이 완성됨 | 2.3: 두 프레임은 조각마다 `beside` 대조. 시험은 7 절 ⑩b-2·3. 거부 경로는 5판에서 P4b-1 의 `frame_refused`/`frame_abandoned` 로 고침 |
| P2-1 | 인식 승인 실패 뒤 A 를 여는 조건에 A 자체의 승인이 빠짐 | 1 절 끝: A 는 C4·C9 둘 다 A 승인일 때만, 인식 항목만 어긋나면 인식만 닫음, 조립 검사에서 갈라 봄 |
| P2-2 | ⑩b-1 의 우회 반례는 제출이 늘 거부되어 확인 검사를 검증하지 못함 | 7 절: ⑩b-1 은 우회 거부·결속 상태를 직접 보고, 확인 없음 거부·올바른 확인 통과 짝은 ⑩b-2·3 시험으로 |
| Codex 4 회차 P2 | 승인 분리의 조립 시험이 ⑩b-2·3 에 있어 새 분기를 검증하지 못함 | 7 절: ⑩b-4 시험 넷(둘 다 열림·결속만 틀리면 A 만·A 빠지면 조립 거부·꺼짐 회귀) |
| 실차-전체-파이프라인(2026-12-04, 둘째) | 조각마다 부르는 것은 걸림 없음. 대조는 P4b-2 의 `verify(g)` 훅, 뒤 조각 거부는 `link_stuck` 이 아니라 `frame_abandoned` + poison | 2.3·7 절 |
| Codex 5 회차 P1 | `verify` 를 도구 링크 `_under_guard` 에만 넣으면 실차 자율 송신(`RealLoop._transmit` 의 `gate`)에서는 불리지 않음 | 2.3: 자율 `gate` 가 기존 검사를 지키며 같은 잠금 아래 조각마다 대조, P4b-2 자리 없으면 ⑩b-3 이 넣음, 시험은 자율 경로 |
| P2 | `frame_refused`/`frame_abandoned` 로는 `parent_invalid` 가 루프에 오지 않음 | 2.3: `gate` 가 사유를 루프에 남기고 같은 호출의 뒤 구동을 막고, 다음 틱에 기존 정지·DISARM 으로 미션 종료. 시험은 7 절 |
| Codex 6 회차 P2 | 자율 transport 는 첫 조각 거부 때 ARM 을 되돌려 큐에 넣음, 차단이 같은 호출에만 있음 | 2.3: `parent_invalid` 는 alarm 등급(비상 정지 경로가 되돌려진 ARM 을 버림), 차단은 DISARM 확인까지 유지. 시험은 7 절 |
| 실차-전체-파이프라인(2026-12-04, 셋째) | P4b-2 가 자율 gate 에도 같은 `verify` 자리를 둠(`gargs` 셋째 값, 기존 판정 뒤, 조각마다), 사유는 alarm, 자율 경로 이어 쓰기는 `link_stuck` 그대로 | 2.3: 자리·사유·경로별 결과 |
| Codex 7 회차 P2 | 기존 판정이 `busy` 보류인데 `verify` 를 부르면 `beside=None` 이 행 없음으로 읽혀 `parent_invalid` 경보 | 2.3: 기존 판정이 쓰기를 허용했을 때만 훅 호출, 7 절에 `busy` 재시도 시험 |
| 새 스레드 독립 검토(적히지 않은 전제) P1-1 | 범위 중심은 팔레트 중심인데 ⑩a 범위 검사는 앞면 중심 | 2.2·10 절 ②: 팔레트 중심으로 검사(⑩a 고침, ⑩b-1), C 창은 앞면 그대로. 시험 7 절 |
| P1-2 | C 깊이 요 상한에 SLAM 요 오차가 빠짐(202.51 vs 202.81 mm 반례) | 10 절 ③: `yaw_max_deg` 에 e_ψ, 삽입 중 관문은 추정 요 ≤ 차체 상한. 설계 5.3 개정, 실차-전체-파이프라인에 알림 |
| P1-3 | 토큰 유효 판정과 실제 쓰기 사이 틈 | 2.3: B·C 의 ARM·첫 구동 조각마다 `verify` 안에서 `token_valid`. 남는 틈(조각 하나)은 8 절 |
| P2-1 | 정지 시작부터의 프레임(배치 전 장면), C 확인 문구에 후보 자리 없음 | 2.1·10 절 ①: 하한 = 관측 요청 시각. 5 절: C 셋째 줄에 후보 자리 |
| P2-2 | 대기열의 제출이 클릭 당시 등록을 가리키지 않음 | 3.4: 대기열에 들어올 때 등록 일련번호·단계를 찍고 이후 대조(`registration_changed`) |
| P2-3 | P4b-2 는 꺼진 채 머지, 꺼지면 guard 전체를 건너뜀 | 1 절 끝: 인식 개방 조건에 P4 켜짐·claim. 시험 ⑩b-4 |
| P2-4 | 확장 승인 기록 + 인식 끔이면 `["A"]` 완전 일치가 A 를 막음 | 1 절 끝: 공통 조립은 A 포함 검사, 닫힌 이름 집합·A 증거 그대로·인식 증거 따로(실차-전체-파이프라인 지적), 총괄 결정으로 올림. 시험 ⑩b-4 |
| P3-1 | `Collector.tick` 은 키워드 전용이고 `frames_in` 을 부름 | 2.1: 어댑터, 실제 `Collector` 로 시험 |
| P3-2 | 첫 구동 재시도가 자기 정지 구간을 닫음 | 2.3: 정지 구간 조건은 큐에 넣는 틱에서만, 조각마다는 토큰·인계만. 시험 7 절 |
| 원자료 재확인(Claude, 2026-12-04) | 계획이 인용한 코드 줄을 main aec2e04a 에서 다시 읽음 | 인용 맞음. `check_submit` 이 목록 전체 개정본만 본다는 것(2 회차 P2-1 의 전제)도 확인 |
| 독립 재검토 2(같은 독립 스레드, af4210f0 기준) P1-1 | e_ψ 는 접근 도착 때 값이라 삽입 중 요 오차를 덮지 않음, 두 깊이 판정이 갈라질 수 있음 | 10 절 ③: e_ψ = 삽입 끝까지의 상한(`slam_heading_insert_deg`, 행 12b 확장), 같은 `yaw_meas` 로 두 판정. 실차-전체-파이프라인에 알림 |
| P1-2 | B 의 토큰 `verify` 를 본문은 요구, 시험·7 절은 생략 | 2.3·7 절: B 도 토큰 `verify` 필수, ARM 다 나간 뒤 첫 구동 전 무효화 시험(B·C) |
| P2-1 | 첫 구동 재시도 중 실제 움직임을 놓침 | 2.3: 자기 명령 미정산만 예외, STATE 움직임·연속성은 끝 조각까지 봄(`stop_ended`). 시험 7 절 |
| P2-2 | `verify` 뒤 기존 마감 재확인 없음 | 2.3: `token_valid` 무대기(불변 튜플), `verify` 뒤 리스·프레임 마감 재확인(P4b-2 에 알림). 시험 7 절 |
| P2-3 | 서버에서 찍는 자리가 모호, 서버 도착 전 등록 교체를 못 봄 | 3.4·5.3: 콘솔이 본 `register_serial` 을 제출에 실음, 출처가 B·C 면 필수. 시험 7 절 |
| P2-4 | `recheck` 10 mm 허용 때문에 저장 후보 중심이 범위 밖일 수 있음(148 vs 151 mm) | 3.2: 등록할 중심에 범위 검사 직접 적용, 4.3 관문도. 시험 7 절 |
| P2-5 | `pass` 인 C4 에 `approved_cases` 가 없는 기존 기록 | 1 절 끝 ④: `approved_limited` 일 때만 보는 지금 해석 유지, 칸이 있으면 꼴·이름 검사. 총괄 결정 |
| P3 | `insert_yaw_bound` 가 추종 중 걸릴 수 있음 | 7 절 경계 자세 시험, 8 절 남는 위험 |
| 실차-전체-파이프라인(2026-12-04) | `approved_cases` 를 단순 포함으로 바꾸면 C4 검토가 안 본 이름도 통과 | 1 절 끝: 닫힌 이름 집합·A 증거 그대로·인식은 따로, 총괄 결정 |
| 독립 재검토 3(같은 독립 스레드, 13c5fbf5 기준) P1 | 양 끝 최댓값은 삽입 중간을 덮지 않고, 송신 사이 회전도 빠짐(203.24 vs 204.35 mm) | 10 절 ③: e_ψ 를 누적 상한(e_ψ,도착 + k_odom × L_ins,max)으로, `yaw_meas` 에 Δψ_cmd(설정값 계산). 실차-전체-파이프라인에 알림 |
| P2-1 | B `verify` 의 감시 계약 어긋남, 감시 기준·연속성 근거 | 2.3: B·C 모두 감시를 읽음, 기준 = 관측 정지 구간 기준 자세·승강 범위, 일련번호 + MCU 시각 간격(⑩b-2 가 수신 경로에서 넘김). 시험 7 절 |
| P2-2 | 훅 뒤 재확인이 리스·프레임 마감만 | 2.3: 기존 최종 판정 전체(운용 마감·`run_stopping`·센서 시한) 재적용. 운용 마감만 넘기는 시험 |
| P2-3 | D5 확인이 없는 실행에서 A 등록이 번호를 안 올림 | 3.4: 인식이 켜진 실행에서 A 등록도 새 번호 발급. D5 꺼짐 시험 |
| 독립 재검토 4(같은 독립 스레드, 6b111df4 기준) P1-1 | 직선의 k_odom 은 곡선의 조향 비례 오차를 못 봄(0.58°) | 10 절 ③: k_curve 를 승인 조향 범위의 곡선 주행으로 잼 |
| P1-2 | 도착 때 지도 요 오차는 등록 앞면 대비 상대 오차가 아님, 거리 시작점이 늦음 | 10 절 ③: e_rel ≤ 2 e_ψ + k_curve × L_obs→end(관측 정지부터 삽입 끝까지) |
| P1-3 | Δψ_cmd 가 계측 나이·실제 정지를 빠뜨림 | 10 절 ③: ω_max × (STATE 나이 상한 + 명령 수명 + 실제 정지 시간), ω_max·t_stop 은 로그에서 잼 |
| P2 | 한 주기 송신 누락을 잡을 문턱이 없음 | 2.3: MCU 시각 간격 15 ms, 일련번호 연속·시각만 빠진 시험 |
| 독립 재검토 5(같은 독립 스레드, 37fb7c5d 기준) P1-1 | 깊이는 고쳤지만 횡 판정은 여전히 ψ̂ ± e_ψ | 10 절 ③: C 는 오도메트리 좌표 상대 자세, 횡 판정도 같은 요 구간 + e_lat |
| P1-2 | STATE 로는 제동 중 차체 회전·정지를 못 잼 | 10 절 ③: ω_max·t_stop 은 D435i 자이로, 만료·DISARM 둘 다 |
| P2-1 | 끝에서만 잰 k_curve 는 굽이 사이 오차가 상쇄됨 | 10 절 ③: 방향 전환·정지 지점마다 오차/거리의 최댓값 |
| P2-2 | 다음 STATE 가 오기 전 송신, 계측 나이 상한 없음 | 2.3·10 절 ③: 조각마다 마지막 STATE 계측 나이 ≤ 15 ms, 아니면 보류. 시험 7 절 |
| 재검토 5 덧붙임 | `face_odom` 과 적용 보정을 쓰면 공통 지도 요 편향이 차분에서 사라짐 | 받아들임: C 판정에서 SLAM 요 오차 항을 없앰(10 절 ③) |
| 독립 재검토 6(같은 독립 스레드, 53344ac1 기준) P1-1 | 삽입 중에는 요 관문만이라 횡 여유를 넘을 수 있음(12.4 → 22.2 mm) | 10 절 ③: 삽입 단계 매 프레임 `lateral_fits`(`insert_fit_bound`). 시험 7 절 |
| P1-2 | 이동량 오차가 깊이 예산에 없음, `stop_m` 이 C 경로를 덮는 근거 없음 | 10 절 ③: e_along = k_dist × L 을 최대 도달·최소 들기 양쪽에, 횡 미끄럼도 e_lat 에 |
| P2-1 | 전환점·정지점만으로는 굽이 안 최대 오차를 놓침, 단위 | 10 절 ③: 자이로 연속 로그로 시점마다 오차/거리 최댓값, 저이동 회전은 θ₀, rad 단위 |
| P2-2 | 15 ms 보류는 첫 바이트 전에만, 정상 흐름의 지연 | 2.3: 문턱 = 1.5 주기 + 지연 상한 + 판단 여유, 첫 바이트 전 보류·이후 poison/`link_stuck`, 정상 흐름 시험 |
| P3 | 지도 추종과 odom 관문의 어긋남, `odom_gen` | 7 절 경계 시험에 보정 이동, `face_odom` 을 `odom_gen` 과 동결 |
| 독립 재검토 7(같은 독립 스레드, 7472655c 기준) P1 | `stop_m` 을 빼며 정지 허용 편차(지나침 8 mm·얕음 10 mm)가 빠짐 | 10 절 ③: 깊은 쪽·얕은 쪽 정지 허용을 e_along 과 따로 두 판정에, 값은 코드에서 읽음. 시험 7 절 |
| P2 | 계측 나이 문턱은 한 주기 누락을 통과시킴(16 < 22 ms) | 2.3: 첫 구동은 수신 기준 창(주기 + 지터 상한)과 연속성 확인 STATE 에 묶음, 지터가 크면 남는 위험(8 절). 시험에 실제 값 |
| 독립 재검토 8(같은 독립 스레드, 7589d1a3 기준) P1 | 새 깊이 산식에서 등록 종방향 오차가 빠짐(191.4 → 201.4 mm) | 10 절 ③: 등록 종방향 오차 + e_along + 방향별 정지 허용을 두 깊이 판정에 합산 |
| P2 | 수신 창은 고정 지연 6 ms 에서 한 주기 누락을 통과, 남는 위험 처리에 반대 | 2.3: 첫 구동은 그 틱에 새로 읽은 연속 STATE 가 있을 때만, 남는 위험 줄 삭제. 시험에 지연 6 ms·지터 0·누락 |
| P3 | 2.3 첫 설명에 두 경로 같은 훅 문장이 남음 | 2.3: 자율 gate 에만 |
| 독립 재검토 9(같은 독립 스레드, 3fe8da23 기준) P2 | 버퍼에 남은 누락 전 표본은 '새 표본'으로 읽혀 첫 구동이 나갈 수 있음 | 2.3: 감시를 첫 구동 프레임 수명까지 늘려 다음 표본에서 alarm 정지(약 1 mm), MCU–호스트 시각 대응은 두지 않음. 8 절 남는 위험. 시험 7 절. P1·P3 은 닫힘 |
| 독립 재검토 10(같은 독립 스레드, 1a632ddd 기준) P2 | 사후 감시만으로는 새 표본 없는 틱에 이동 DRIVE 가 더 나감(36·56 ms), 한 프레임이 상한이 아님 | 2.3: 확인 STATE 전에는 이동 DRIVE 를 막고 바퀴 0 유지만, 노출 = 첫 프레임 하나(약 1 mm). `DelayBound` 사전 보류는 정상 흐름도 막아 쓰지 않음. 리그에 새 표본 없는 틱·DISARM 지연. **'확인 없는 첫 프레임 하나' 를 받아들일지는 Codex 와 갈릴 수 있어 총괄 판단으로 올림** |
| 독립 재검토 11(같은 독립 스레드, c9352d6c 기준) | 후속 이동 DRIVE 반례는 닫힘. '정지 연속성을 확인 못 한 첫 프레임 하나' 는 P2 유지. `DelayBound` 는 상한이라 보류에 쓸 수 있으나 정상 흐름이 열린다는 보장 없음. 송신 전에 막으려면 첫 이동에만 MCU 무구동 확인 요청·즉시 응답(다음 사이클 계측·보고 번호·다음 보고까지 남은 시간)이 필요. 그 밖의 새 P1/P2 없음 | **의견이 갈림 → 총괄 판단**: (가) 18판대로 첫 프레임 하나(명령 기준 약 1 mm + 실제 정지 거리)를 남는 위험으로 받음, (나) 첫 이동 확인 요청을 펌웨어·통신 규격에 더함(규격 변경). 결정 전 ⑩b-1 은 영향 없음(⑩b-2 의 송신부) |
| 총괄 결정(2026-12-04) | ① 첫 구동 프레임 하나: Codex(독립 재검토 10·11)는 P2 유지·MCU 무구동 확인 요청 추가 제안, Claude 는 (가) 남는 위험 권고 | **(가) 받아들인 위험**(기각 아님). 근거: PCB V1.0 최종·규격 불변, 학교 수준 원칙, 노출 0.006 m/s 한 프레임. 약 1 mm 는 실측 아님, 정지 시간 실측 뒤 갱신. 8 절 |
| | ② `observe_only` | 연다. `recognize` 에만, 콘솔에 등록·구동 막힘 표시. 6 절 |
| | ③ `approved_cases` | 닫힌 집합 {A,B,C,C_reverse} 안의 A 포함, 모르는 이름 거부, ⑩b-1 로 앞당김, 시험 (a) 이름만으로 아무것도 안 열림 (b) 기존 기록 회귀. 6·7 절 |
| | ④ 곡선 주행 측정 | 하드웨어 날 표에만, 지금 요청 안 함, 실측 전 보수적 가정값(`assumed: true`). 10 절 ③ |

## 10. 정본 설계 개정

독립 검토에서 나온 것 가운데 정본 설계(`docs/design/2026-12-04-real-recognition-bc.md`) 자체를 고친 셋이다. 설계 10판에 같은 내용이 있다.

1. **프레임 하한**(설계 3.2): 프레임 조회 구간은 `[max(정지 구간 시작, 관측 요청 시각), now]` 다. ⑩a `Collector` 를 ⑩b-1 에서 고친다.
2. **범위 기준점**(설계 3.3): 범위 검사는 앞면이 아니라 앞면에서 깊이/2 들어간 팔레트 중심으로 한다. ⑩a `bundled_decision` 을 ⑩b-1 에서 고친다. C 탐색 창은 앞면 기준 그대로다.
3. **C 의 삽입 판정은 오도메트리 좌표의 상대 자세로 한다**(설계 5.3; 독립 검토 P1-2, 재검토 P1-1, 재검토 3 P1, 재검토 4 P1 1–3, 재검토 5 P1 1–2·P2 1–2). 9–12판은 지도 좌표의 추정 요로 판정하면서 SLAM 요 오차를 예산에 더하는 길을 갔고, 회차마다 빠진 항이 나왔다(도착 때 값 → 삽입 중간 → 관측 시점 → 횡 판정). 재검토 5 가 짚은 대로, C 앞면은 관측 때 **오도메트리 좌표**(`face_odom`, `recognition_worker.py` 175)에 있다. 그러니 관문과 판정이 차의 오도메트리 자세와 `face_odom` 의 상대 자세를 쓰면 지도 보정(SLAM)은 차분에서 사라지고, 오차는 관측 이후 오도메트리가 쌓은 것뿐이다. 그래서:
   - **상대 자세**: 첫 송신·접근 → 삽입 전환·삽입 단계의 매 구동 프레임에서 상대 요 ψ_rel = ψ_odom(차) − ψ(`face_odom`), 앞면 평면 횡 오프셋도 `face_odom` 기준으로 계산한다. `face_odom` 은 채택 때 그 `odom_gen` 과 함께 미션에 동결하고, 세대가 바뀌면 옛 앞면을 쓰지 않고 멈춘다(재검토 6 P3; 오도메트리 단절은 지금도 구동 중 비상 정지, `real_loop.py` 1806). 추종기는 지금처럼 지도 경로를 따른다. 그 사이 지도 보정이 움직이면 추종기와 이 관문이 어긋날 수 있는데, 그때는 관문이 멈춘다(`insert_yaw_bound`·`insert_start_misaligned`, 안전 쪽). 보정 이동 자체는 4.3-2 가 이미 0.5° 안으로 묶는다.
   - **오차 e_rel**(요)·**e_lat**(횡): 관측 정지 이후 오도메트리 오차뿐이다.
     e_rel ≤ θ₀ + k_curve × L_obs→end,
     e_lat ≤ θ₀ × L + k_curve × L² / 2 + 횡 미끄럼 상한 (k_curve·θ₀ 는 rad 단위로 넣음),
     e_along ≤ k_dist × L (삽입 방향 이동량 오차).
     여기서 L = L_obs→end 다.
     - k_curve 는 곡선 포함 오도메트리 요 오차율(°/m)이다. 실차 요 적분이 '이동량 × 실측 조향 곡률'이라(`wheel_odometry.py` 90) 직선에서는 조향 보정 오차가 드러나지 않는다(재검토 4 P1-1). 그래서 승인 조향 범위의 곡선 주행(C 재정렬·삽입과 같은 곡률·속도, 그 바닥)을 몇 번 하고, D435i 자이로 적분을 참 요로 삼아 **주행 내내 연속으로** 오도메트리 요와의 차이를 본다(재검토 6 P2-1: 전환점·정지점만 보면 한 굽이 안의 최대 오차를 놓침). k_curve 는 이동량이 충분한 구간(출발부터 거리 ≥ 0.1 m)에서 '그 시점까지 오차 / 그 시점까지 거리' 의 최댓값이다. 이동량이 거의 없는 전환·정지에서 생긴 회전은 따로 각도 여유 θ₀ 로 잡는다(같은 로그에서 이동량 < 0.1 m 구간의 최대 오차). 자이로 적분의 드리프트는 주행 앞뒤 정지 구간의 자이로 평균으로 빼고, 바닥 표시로 끝 각도를 맞춘다.
     - L_obs→end 는 C 관측 정지부터 삽입 끝까지의 경로 길이 상한이다(후진·재정렬 + 앞면까지 + 삽입 + 정지 여유; `pallet_mission.py` 2014).
     - k_dist 는 같은 주행에서 바닥 표시로 잰 **삽입 방향** 이동과 오도메트리 이동의 비율 오차다. 횡 미끄럼 상한은 같은 바닥 표시에서 읽은 횡 변위 가운데 요 오차로 설명되지 않는 부분의 최댓값이다(요 변화 없이 옆으로 미끄러지는 것, 재검토 6 P1-2).
     - **e_along 을 깊이에 넣는다**(재검토 6 P1-2): 바퀴 이동량을 작게 읽으면 요 오차가 0 이어도 포크가 더 들어간다(0.93 m 경로·1 % 면 9.3 mm). 그래서 e_along 을 `max_reach_m` 의 `along_error_m` 과 얕은 쪽 최소 들기 깊이 판정 양쪽에 더한다. 기존 삽입 끝 판정(`_real_insert_end`, `core.py` 741)은 지도 자세를 지도 경로 끝에 대조하고 그 외부 실측 `stop_m` 은 A 의 직진 접근에서 잰 값이라, C 의 후진·재정렬을 거친 정지까지 덮는다는 근거가 없다. 그래서 C 는 `stop_m` 대신 e_along 을 쓴다. **정지 허용 편차도 따로 넣는다**(재검토 7 P1): e_along 은 오도메트리가 잘못 읽는 양이고, 오도메트리가 정확해도 제어는 삽입 목표를 추종기 도착 허용 8 mm(`position_tolerance_m`, `core.py` 7279) 지나서 멈출 수 있고, `_real_insert_end` 는 목표보다 최대 10 mm 얕은 정지도 받는다(`core.py` 751, `REAL_INSERT_SETTLE_M` 포함). 그래서 최대 도달 판정의 `along_error_m` = **등록 종방향 오차**(`recognition_c.along_m` + `registration_drift.along_m`, 설계 4.3-2·5.3) + e_along + 깊은 쪽 정지 허용(8 mm), 얕은 쪽 최소 들기 판정의 깊이 부족 = 등록 종방향 오차 + e_along + 얕은 쪽 정지 허용(10 mm)이다(재검토 8 P1: `max_reach_m` 에는 등록 오차를 따로 받는 인자가 없어, 이 합에서 빠지면 191.4 mm 판정이 등록 차이 10 mm 로 201.4 mm 에 닿음). 두 허용값은 코드에서 읽어 판정에 넘기고 상수로 복사하지 않는다.
   - **판정 뒤의 회전 Δψ_cmd**: Δψ_cmd = ω_max × (t_state + `DRIVE_LIFE_S` + t_stop).
     - t_state 는 그 요를 계산한 STATE 의 **계측부터 송신까지**다. 수신 뒤 경과 + 계측→수신 지연 상한이다(재검토 5 P2-2; 실차 루프의 표본별 지연 상한 선례 `real_loop.py` 1509). 송신 때 이 값이 승인 상한을 넘으면 그 조각은 보류한다(경보 아님).
     - ω_max·t_stop 은 STATE 가 아니라 **D435i 자이로**로 잰다(재검토 5 P1-2: STATE 의 요 속도는 바퀴 속도 차라 제동 중 미끄러져 도는 것을 못 봄). STATE 는 명령·만료 시각을 맞추는 데만 쓴다. 명령 만료와 DISARM 의 정지 경로가 펌웨어에서 다르므로(`drive.c` 1396·2285) 둘 다 재고 큰 쪽을 쓴다.
   - **삽입 중에도 매 프레임 끼워 본다**(재검토 6 P1-1). 전환과 첫 송신의 `lateral_fits` 만으로는 부족하다. 그 뒤 상대 요가 0.02 rad 관문 안에서 커지면 횡 사용량이 늘어 횡 여유를 넘을 수 있고(10 mm·1 m·깊이 선 220 mm 에서 요 ±0.002 rad 면 12.4 mm, 0.01 rad 면 22.2 mm; `m_eff` 20 mm), 추종기의 경로 이탈 기준 350 mm(`core.py` 4699)는 이 여유를 지키지 않는다. 그래서 삽입 단계의 매 구동 프레임에서 지금의 odom 상대 횡 오프셋·상대 요로 아래와 같은 `lateral_fits` 를 다시 부르고, 통과하지 못하면 그 프레임을 보내지 않고 멈춘다(`insert_fit_bound`, 미션 취소 → 운용자). 0.02 rad 요 관문(`insert_yaw_bound`)은 깊이 판정의 전제라 그대로 둔다.
   - **두 판정에 같이**: 깊이 `yaw_meas` = 0.02 rad + e_rel + Δψ_cmd + 인식·드리프트 요를 `max_reach_m` 과 `longitudinal.feasible` 에 같이 넘긴다(`tools/bundled_pallet_model.py` 455). **횡 판정**(`lateral_fits`, 전환과 첫 송신)도 같은 요 구간을 쓴다(재검토 5 P1-1): 참 상대 요 구간 [ψ_rel − e_rel − Δψ_cmd, ψ_rel + e_rel + Δψ_cmd] 의 양 끝마다 부호 있는 앞면 투영(`offset_at_face_m`)과 깊이 선의 횡 이동으로 `lateral_fits` 를 부르고, 예산에 e_lat 를 더한다. 설계 5.3 의 '[ψ̂ − e_ψ, ψ̂ + e_ψ]' 는 C 에서는 이 구간으로 바뀐다.
   - 승인 증거에 k_curve·θ₀·k_dist·횡 미끄럼·ω_max·t_stop·지연 상한 중 하나라도 없으면 C 첫 송신을 `insert_yaw_budget_missing` 으로 거부한다. C 에는 SLAM 요 오차(`slam_heading_deg`)가 들어가지 않는다.
   - **측정 비용**: 곡선 주행 한 묶음(몇 번)에서 바닥 표시·줄자·D435i 자이로 연속 로그로 k_curve·θ₀·k_dist·횡 미끄럼·ω_max·t_stop(만료·DISARM 각각)을 함께 얻는다. A 와 C 가 같이 쓰므로 한 번이다. **총괄 결정 ④(2026-12-04)**: 하드웨어 날 표에 한 묶음으로 올리기만 하고 지금 측정을 요청하지 않는다(사용자: 지금은 SW 만). 시행은 적게(곡선 몇 번, 정지 시간 각 2–3 번), 차 센서와 줄자로 cm·도 단위.
   - **실측 전 가정값**(보수적, `config/real/recognition_bundled.yaml` 의 `insert_budget` 에 `assumed: true` 로 둠; 판정 기록·콘솔에 '가정값' 표시): k_curve 2 °/m, θ₀ 0.5°, k_dist 2 %, 횡 미끄럼 5 mm, ω_max = 삽입 최대 속도 × 삽입 단계 최대 곡률 × 1.5, t_stop 0.3 s(만료·DISARM 공통), STATE 지연 상한은 기존 `DelayBound`. 실측이 오면 그 값으로 바꾸고 `assumed` 를 뗀다. 가정값이 커서 C 가 `d7_budget` 으로 막히는 것은 안전 쪽이라 받아들인다.
   - **12판까지의 '관측 때 SLAM 오차 분포' 전제는 없어졌다.** 남는 전제는 곡선 주행 몇 번이 운용 중 오도메트리 오차를 덮는다는 것이다(바닥·하중이 같을 때).
   - A 는 등록 기준이 지도의 테이프라 SLAM 항이 남는다. A 쪽은 실차-전체-파이프라인이 P5b 에서 정한다. C 를 이렇게 바꿨다는 것은 알렸다.
