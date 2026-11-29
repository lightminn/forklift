# S10 선행 조건 — 결정으로 채운 두 건 (2026-11-29)

총괄 결정(2026-11-29, 사용자 승인 배정). 실 하드웨어 작업 없이 기록만 채운다. 기록 파일은 `config/real/s10_preconditions.yaml` 이고, 판정은 `src/forklift_core/live/real_preconditions.py` 의 `operating_preconditions` 다. 채우기 표는 [`docs/plans/2026-11-27-s10-precondition-fill-order.md`](../plans/2026-11-27-s10-precondition-fill-order.md) #13·#26 이다.

결과: 저장소 기본값으로 판정하면 31 건이 29 건이 된다. 빠지는 것은 `precondition:C4:port_review:unset` 과 `precondition:C13:budget:overdue_end:unmeasured` 둘뿐이고, 새 사유는 없다(`tests/unit/live/test_real_preconditions.py` 가 정확한 목록 차이로 고정).

## #13 C4 `port_review` — `approved_limited`

- **decision_id**: `lead-2026-11-29-c4-port-review-limited`
- **기록**: `status: approved_limited`, `binds: {approved_max_speed_mps: 0.15, approved_cases: [A]}`. 판정(`_limits`)이 C4 에서 읽는 bind 는 이 둘뿐이다. 실행기는 기록의 숫자가 아니라 판정을 통과한 `s10a.max_speed_mps` 를 받는다.
- **0.15 m/s 는 지금 설정을 허용하는 가장 낮은 상한이지, 위험이 작다는 근거가 아니다.**
  - 판정식은 `s10a.max_speed_mps ≤ C4 승인`(허용 오차 1e-9)이고, 지금 `config/real/s10a.yaml` 의 `max_speed_mps` 가 잠정 0.15 다. 0.14 로 잡으면 C9 가 비어 있어도 `precondition:C9:s10_speed:over_approved` 가 새로 생긴다.
  - 더 낮은 상한을 원하면 `s10a.max_speed_mps` 를 같이 낮춘다. 0.12 아래로 가면 `config/real/autonomy.yaml` 의 단계 속도에 `speed_over_cap` 이 붙는다.
  - C9 규칙과의 관계: `s10a.max_speed_mps ≤ min(C4 승인, C9 승인)`, `C9 승인 ≤ S5 시험 속도`.
- **이 승인이 기대는 운용 조건**
  - 사례 A 만이다. 코드가 배치·시작점(0.10 m·5°), `approach`·`insert` 만, 후진 구간 거부, 후축 경로 표본의 좌우 0.10 m 통로를 강제한다(`src/forklift_core/live/real_case_a.py`). 이것은 후축 경로만 본다 — 통로 길이, 실차 추종 편차, 차체·포크 점유 폭, 저상 장애물 여유는 보장하지 않는다.
  - 이식 검토표([`docs/design/real-vehicle-port-review.md`](../design/real-vehicle-port-review.md))의 접근 정렬 직선 허가 공백(1 행)과 저상 장애물(4 행)은 남는다. 지금 깊이 원천이 없는 S10 은 D5 우회와 팔레트별 확인이 필수이고, 그 우회 중 후축 지령 속도는 0.06 m/s 로 묶인다(`src/forklift_core/live/real_loop.py`).
  - 사람이 감시한다. 차체·포크가 지나가는 전체 공간에 추종·위치 오차 여유를 더한 범위(후축 좌우 0.10 m 선이 아님)에 **장애물이 없어야** 하고, 이를 현장에서 확인한다. 최종 이미지 S5 를 통과해야 한다.
  - S8 이 최종 S5·S10 보다 앞이므로, S8 에서 풀리지 않은 이식 검토 항목은 S10 전에 총괄이 다시 판단한다.
- **유효 범위**: S10 사례 A, 0.15 m/s 이하. 다른 사례는 승인하지 않는다.
- **되돌릴 조건**
  - (a) S8 실측으로 이식 검토 7 항목이 풀리면 `status: pass` 로 바꾸고 근거 문서를 그 실측으로 바꾼다.
  - (b) S8 뒤 남은 항목을 S10 전에 다시 판단해 계속·하향·취소한다.
  - (c) 사례 A 강제 코드나 통로 폭이 바뀌면 다시 결정한다.
  - (d) D5 우회 중 0.06 m/s 지령 상한이 달라지는 운용 변경이 있으면 다시 결정한다(C4 의 두 bind 는 그 변경을 감지하지 못한다).
  - S5 통과 속도가 0.15 보다 낮으면 코드가 요구하는 것은 `s10a.max_speed_mps ≤ C9 승인 ≤ S5 시험 속도` 이고, C4 를 같이 낮출지는 따로 정한다.

## #26 C13 `overdue_end` — 총괄 예외(S8 까지)

- **decision_id**: `lead-2026-11-29-overdue-end-until-s8`
- **기록**: `config_exceptions: [{file: budget, key: overdue_end, decision_id: lead-2026-11-29-overdue-end-until-s8}]`. 이 스키마는 세 키만 받는다. 그래서 `until: S8` 은 `config/real/obstacle_layer.yaml` 의 그 항목 provenance(이미 `until: S8`)와 이 문서에 둔다. 값 1.0 s 와 설정 파일은 그대로이고, 정지 설정 해시(`stop_files`)도 그대로다.
- **근거**: 첫 정지 요구와 정지 거리 계산은 그대로다(이 두 설정값 가운데 정지 모델에 들어가는 것은 지연 예산 B = 0.10 s 뿐이다; 정지 지연에는 그 밖에 기본 지연과 스캔 주기가 들어간다). 감시견이 overdue 를 연속으로 본 시간이 1.0 s 이하면 루프는 바퀴 0·승강 유지로 기다린다. 지연이 풀리고 다른 준비 조건이 맞으면 같은 미션을 이어 갈 수 있다. 1.0 s 를 넘으면 비상 래치로 DISARM 을 요청하고 미션을 끝낸다. 이 값은 대기에서 DISARM 래치로 넘어가는 시점을 정하는 정책값이다.
- **유효 범위**: S8 전까지. `latency_budget`(B)은 이 예외 밖이다(S5 측정 대상, 거부 유지).
- **되돌릴 조건**: 판정 코드는 `until` 도, 승인 때의 값 1.0 s 도 대조하지 않는다. 그래서 **S8 에 이르거나 값을 바꿀 때 총괄이 이 예외를 지우거나 다시 승인한다.**
  - S8 때는 그 결정만 기록한다. 이 감시견은 REAL 자율층(`RealLayer`)에서만 돌고 S8 텔레옵 경로(`ScanPermit`)에는 없다.
  - overdue 구간의 횟수·최장 길이는 감시견이 실제로 도는 실행에서 모은다. 7r 재생 실행(재생 결과로 표시)이나 S10-A 첫 실행의 기록(`run.jsonl` 의 틱별 `overdue_since`·정지 사유)이다. `layer_timing` 우회를 켠 재생은 연속 지연 판정을 건너뛰므로 '미관측'이다. 못 모으면 '미관측'으로 남긴다.
  - 정상 주행 중 이 사유로 끝나는 경우가 있거나 짧은 끊김이 잦으면, 값을 측정 근거로 다시 정한다.

## 검토

- 권고안은 Codex 적대 검토 3 회차에서 '새 P1/P2 없음'으로 수렴했다. 지적과 반영은 다음과 같다.
  - 1 회차: 0.15 를 '위험이 작음'이 아니라 '현 설정의 최저 상한'으로 정정했다. 운용 조건·S8 재판단을 추가하고, `overdue_end` 근거(대기·이어 가기와 래치)를 정정했다. 시험 범위도 넣었다.
  - 2 회차: S8 에서 이 감시견을 관측할 수 없음을 반영했다. 현장 확인 범위를 차체·포크 전체로 넓히고, 0.06 지령 상한 변경을 되돌릴 조건에 더했다. 경계값(1.0 s 이하 대기·초과 래치)을 고쳤다.
  - 3 회차: `layer_timing` 우회를 켠 재생은 미관측이라고 적었다.
- Codex 는 두 기록을 메모리에서 적용해 31 → 29 건을 따로 확인했다(근거 문서가 없으면 `C4:port_review:evidence` 가 생겨 30 건).
