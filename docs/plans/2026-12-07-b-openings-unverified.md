# B 개구 미확인: B 는 접근 등록, C 는 저신뢰로 삽입까지 (2026-12-07)

## 결정과 범위

총괄 결정(2026-12-07, 사용자 답 반영, 선택 (i-b)·(가)):

- 사용자가 42 cm 면 포켓 안을 들여다본 결과, 입구에서 15–25 cm 안쪽에 포켓을 가로지르는 부재는 없다. 구멍은 끝까지 비어 있고 양옆 가운데 줄 다리는 정상이다. 그래서 실 기록의 B 막힘·관통 실패는 센서 경계 섞임으로 본다.
- **B**: 관통 미확인이어도 **접근 등록**은 한다. SCOPE 는 B = approach 그대로다.
- **C**: B 인계로 관측을 연다. 저신뢰 C(`b_openings_unverified`)도 경고와 기록을 남기고 삽입까지 시도한다. 사용자 원칙은 '끝까지 시도'다.
- 'C 가 B 미확인을 무시하고 높은 신뢰로 확정'은 하지 않는다.
- 개구 행 수는 진단(`diag_open.py`)에서만 보고 판정에 쓰지 않는다.

진단 근거(ws1 잡 25748, 2026-10-16 기록, 실측 반영 spec, ROI 제안, level 장착): 모형은 개구마다 74–163 시선의 관통을 허락하는데 관측 관통은 0 이다. 막힘으로 센 반환은 앞면 뒤 9–17 cm(p90 16–22)·바닥 위 약 1.5 cm 에 몰려 있다(모형 기대 25–30 cm). 관통 띠는 상판 모서리 아래 약 7 영상 행이다. 0.5 m C 는 개구 막힘 검사를 통과한다.

## 1. 바꾸는 것

1. **B 결정(`bundled_decision._cluster_of`).** 구성원의 등록 막힘은 GATE 가 아니라 flag `b_opening_blocked` 다. 클러스터 `openings_through` = 모든 표의 관통 ∧ 막힌 구성원 0(Codex 2 회차 P1: 확정 표 아홉과 막힌 구성원 하나가 C 에 확인된 개구를 넘기지 않게). 거짓이면 flag `b_openings_unverified`. `GATES` 는 `outside_recognition_range`·`face_direction` 만 남는다. 투표 규칙(엄격·저신뢰 단계)은 그대로다.
2. **B 등록 문(`recognition_worker.b_gate`).** 범위·방향만 본다. 두 경고는 `ACCURACY_GATES` 밖이라 행·등록 경고로 나온다.
3. **C 관측 문(`real_recognition._c_request_why`).** `b_openings_not_through` 거부를 뺀다(콘솔 문구도 뺌).
4. **C.** worker 는 인계의 `b_openings_through` 를 `read_frame` 에 넘기고(그대로), C 후보의 `openings_through` 를 고정 True 대신 인계에서 받는다. `rw.c_warnings` 는 거짓 인계의 C 결과에 `b_openings_unverified` 를 더한다. 그래서 관측 끝 기록(`recognition_observed.warnings`)·행·등록(`recognition_registered.warnings`)에 그 경고가 실린다. C 판정 규칙·`c_gate`·범위·맞춤 사전검사·삽입 상한 0.06 m/s 는 그대로다.
5. **콘솔.** `WARN_TEXT` 에 `b_opening_blocked`("B 에서 포켓 막힘 관측")·`b_openings_unverified`("B 에서 포켓 관통 미확인").
6. **문서.** 설계 `2026-12-03-p8b…` 3.3·10 절, `2026-12-04-real-recognition-bc.md` 의 C 개구 조건.

인계 형식(`real_loop` handoff dict, `rw.Handoff`)은 바꾸지 않는다.

## 2. 남는 위험

- **숨은 가로판.** 겉은 동봉과 같고 날 높이 깊은 곳만 막힌 받침은 B 가 접근 등록하고 C 가 판을 못 보면 저신뢰 C 로 삽입을 시도한다. 합성 짝으로 고정한 결과는 3 절 (c).
- **C 결손이 보이는 좁은 판을 가림**(Codex 3 회차 P1) — 총괄 (가)로 남는 위험.
- **C 막힘으로 진짜 팔레트를 거부할 수 있음.** 렌즈가 낮으면 포켓 가장자리 깊이가 섞여 빈 포켓을 막힘으로 읽는다(노트북 0.74 m 장면, 렌즈 0.14 m: 관통 180–470 화소인데 막힘 몫 0.03–0.09, 막힌 구성원 10–14 로 `c_gate` 거부). C 막힘 거부는 그대로 둔다. 막힘 몫 문턱을 넣을지는 실차 렌즈 높이에서 찍은 하드웨어 날 C 기록의 막힘 몫 분포를 보고 정한다(사용자 2026-12-07; 설계 6 절 5 항).
- **완화.** 삽입 0.06 m/s, 옆 사람 STOP, 현장에는 동봉 팔레트만 둔다. 저신뢰·미확인 경고는 등록 기록과 화면에 남는다.

## 3. 통과 조건

- **(a) 실 양성 / (b) 실 음성.** `docs/validation/2026-12-07-real-d435i-bundled-offline/decision_offline.py` 가 10-16 기록을 실제 결정 경로(기하 제안기 → `read_frame` → B `range_stage` / C `c_decide`, C 는 `b_openings_through=False`)로 돌린다. 창은 연속 프레임의 모든 창이다(B 10 프레임 21 개, C 15 프레임 16 개). 고정 범위는 테이프 거리 + 상판 깊이/2 · ±0.15 m · ±15° 다. spec 은 실측 파일(`--measurements`, 2026-12-07 측정 반영본)로 짓고 그 값·임시 항목·파일 해시를 결과에 남긴다(Codex 4 회차 P2-2). B 창 통과 = 등록 가능 클러스터의 앞면이 기준 앞면 6 cm·15° 안이고 C 창이 그 앞면을 덮음. C 는 B 없이 기준 앞면에 창을 둔 독립 C 관측으로 표기한다. 양성은 42 cm 면(`toy`)만이고, 벽과 30 cm 면(`toy30`)은 음성이다(등록 가능 B·삽입 C 는 모두 오인, 4 회차 P2-3).
  - **합격**: 운용 프로필(지금 `config/real/depth.yaml` 의 640×480)의 1.5 m 에 통과 창이 있고, 음성의 오인이 0 이다. 848×480 도 같은 조건으로 판정해 함께 적는다. 640 이 불합격이고 848 이 합격이면, 운용 프로필을 848 로 바꾸는 것이 실차 B 의 선행 조건이다(총괄의 프로필 결정으로 넘김). 2.0 m 는 보고만 한다.
- **(c) 합성 B→C 짝(worker 경로).** B 프레임을 `rw.compute` → `b_gate`, 등록 가능 행의 앞면과 `openings_through` 를 인계로 C 프레임을 `rw.compute` → `c_gate`. 결과(시험이 그대로 단언):
  - 동봉 팔레트: B 확인(경고 없음), C 0.5·0.8 m 높은 신뢰 삽입.
  - 막는 판 30·60·120·170 mm, 좁은 판 170 mm, 날 높이 가로판 50·170 mm: B 는 모두 저신뢰 접근 등록(`b_opening_blocked`·`b_openings_unverified`, 인계 거짓).
  - C 가 거부: 판 30·60·120 mm, 가로판 50 mm(0.5·0.8 m), 판 170 mm·좁은 판(0.8 m).
  - **남는 위험**: 판 170 mm·좁은 판은 0.5 m 에서, 가로판 170 mm 는 두 거리에서 저신뢰 삽입 등록.
  - 넓은 받침·다리 둘은 B 후보 없음, 후퇴 없는 받침은 B 확인·C 미해결(이번 변경과 무관, 탐색 기록).
  - 혼재(BX, `tools/bundled_scenes.py` 의 두 종류, 4 회차 P2-4): 옆 0.60 m 에 후퇴 없는 받침 → B 등록 가능 행은 팔레트 하나, C 는 팔레트를 삽입 등록. 상자가 앞면 절반을 가림 → 삽입 등록 0(B 행이 없거나 C 거부).
- **(d)** B 판독 규칙(`judge_evidence`)과 기존 `test_bundled_evidence` 는 그대로 통과한다.

## 4. 시험

- `test_bundled_decision_attempt.py`: 막힌 구성원 → registrable, `b_opening_blocked`·`b_openings_unverified`, 인계 거짓. 범위 밖·방향은 비등록.
- `test_recognition_worker*.py`: `b_gate` 가 막힘으로 거부하지 않음, C 후보의 `openings_through` 가 인계 값, `c_warnings` 의 `b_openings_unverified`.
- `test_real_loop_recognition_attempt.py`: 막힌 B 행이 경고와 함께 접근 등록.
- `test_real_loop_c_observe.py`: 거짓 인계 → C 관측 열림, 저신뢰, 관측·등록 기록과 응답에 경고, scope insert. 실제 B 미션(막힌 구성원) → real_loop 가 낸 인계 거짓 → C 등록(통합).
- `test_bundled_pairs.py`: 3 절 (c).

## 5. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex 1 회차(v1) | P1 숨은 가로판 — C 가 못 보는 판으로 삽입 | 사용자 확인 뒤 남는 위험으로 명시(2 절) |
| | P2 행 수를 판정에 쓰지 말 것 | 진단만(`diag_open.py`) |
| Codex 2 회차(v2) | P1 확정 표 + 막힌 구성원이 관통 참을 넘김 | 막힌 구성원 있으면 인계 거짓(1-1) |
| | P2 경고 경로(C 결과·등록·콘솔), C 후보 고정 True | `c_warnings`·`WARN_TEXT`·인계 값(1-4·5) |
| | P2 합성 짝은 worker 경로로, 통합 시험 하나 | 4 절 |
| | P2 BH 깊이별·BN 단계별 단언 | 3 절 (c) |
| Codex 3 회차(v3) | P1 C 결손이 좁은 판을 가림 | 총괄 (가) 남는 위험 |
| | P2 640 도 볼 것 | 3 절 (a)(b) |
| Codex 4 회차(구현) | P2 보정 소실·결과 없는 C 끝에서 미확인 경고가 빠짐 | `rw.handoff_warnings` 를 보정과 무관하게, `_end` 가 모든 C 끝에 싣음 |
| | P2 재판정이 추정 spec 으로 돎, 640 합격 조건 불명 | `--measurements`·spec 기록, 운용 프로필 합격 조건(3 절 a) |
| | P2 창 일부만, 30 cm 면이 양성으로 셈 | 모든 연속 창, `toy` 만 양성, 독립 C 표기 |
| | P2 BX 짝 없음 | 짝 시험에 옆 받침·가림 추가 |
| Codex 5 회차(구현) | P2 25813 결과의 재현 기록(JSON 위치·실행 리비전·측정 파서) | 결과 JSON 을 assets 에 보관, 실행 트리·측정 브랜치 명시 |
| | P3 '기준을 덮음'은 통과 창만 | 640 17/21·848 21/21 로 한정 |
| Codex 6 회차(새 스레드) | 새 P1/P2 없음. P3 노트북 막힌 구성원 10–14, 재현 기준 794a7ac5 | 둘 다 반영 |
