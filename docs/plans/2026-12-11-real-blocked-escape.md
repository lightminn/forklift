# 실차 8.1 재계획 개정: 출발 무효면 검증된 짧은 탈출 (2026-12-11)

총괄 승인(2026-12-11): 8.1 재계획(`docs/plans/2026-12-07-real-blocked-replan.md`)이 `invalid_start` 로 닫히면, 원본 격자에서 전체 쓸림과 정지거리를 검증한 짧은 탈출을 한 번 한 뒤 다시 계획한다. 사용자 방침('실차는 거부 말고 끝까지 시도, 멈추는 보호만 유지')을 따른다. 시험 장면은 옮기지 않고 회귀 확인용으로 둔다. 탈출 판정은 실차-지도의 자율 조사 귀환(PR-2c)도 같이 쓰도록 공용으로 둔다.

## 1. 왜

- HIL 전체 운반 시험의 return_home 이 자주 정체한다(2026-12-10 짝 실행 6번 중 5번). 2026-12-07 의 `keep_81_b3` 도 같은 자세 (1.90, 0.36, 0.21) 였다.
- 보존 기록(ws1 잡 27494, `test_runs/20261211_133317_3657046/kept_rt0`)으로 확인한 기전:
  - 차는 귀환 2번째 구간에서 후진하다 후륜축 (1.837, 0.317, yaw 0.212) 에 선다.
  - 고정 장애물 (2.6, 1.4) 의 반환점을 층이 반경 약 0.13–0.15 m 와 칸 단위 규칙으로 칠해, 칸 (2.825, 0.975) 이 점유가 된다. 차체와는 4.56 cm 떨어져 있다.
  - 405 s 부터 기한까지 허가는 0 이다. 이유는 후진 정지 원호(`stop_arc`)가 그 칸에 걸린 것이고, 경로는 끝까지 비어 있다.
  - 8.1 재계획 5회는 모두 `invalid_start` 다. 재계획 출발 검사가 현재 자세에 계획 여유 0.10 m 를 둘러 그 칸과 겹친다.
- 오프라인 재현: 정지 자세의 정확한 합성 스캔을 실제 `ObstacleGrid` 에 넣으면 같은 칸이 점유로 나오고, 상자를 빼면 사라진다(Codex 도 재현).
- 결론: 장애물 옆에서 일단 서면 운영 코드에 빠져나갈 수단이 없다. 실차에서도 같은 일이 날 수 있다.

## 2. 설계

실차 운반 코어(`real_transport_core()`)의 8.1 blocked need 에만 적용한다. Isaac 러너와 다른 경로는 바꾸지 않는다.

**D1 계기.** blocked need 의 계획 답이 `invalid_start` 일 때만이다. `no_path`·`same_path`·timeout·drop 등 다른 닫힘은 지금처럼 닫는다. 한 need 안에서 탈출은 한 번이다.

**D2 후보 판정 (공용, 순수).**
- 판정은 기존 순수 모듈 `forklift_core/control/escape.py` 의 `evaluate()`·`choose()` 를 그대로 쓴다.
  - 후보: 앞·뒤 직선 0.3/0.6/1.0/1.5 m
  - 검사: ① 쓸림 ② 허가 경로(길이 + 정지거리, 여유 램프) ③ 지금·절반·0 곡률의 정지 원호 ④ 끝 지점 여유
- 같은 모듈에 층 객체를 받지 않는 순수 함수를 더한다(실차-지도 요청 (a)).
  - `find_escape_on(snapshot, permission_config, pose, footprint, own_footprint, *, kappa_now, speed_mps, sweep_occupancy=None, end_free=None, lengths=LENGTHS_M)` → `(고른 Candidate 또는 None, 전체 후보)`
  - snapshot: `GridSnapshot`. 내부에서 `DrivePermission(permission_config)` 를 만들어 `check_path`·`check_arc` 를 쓴다.
  - sweep_occupancy: 계획 격자. None 이면 snapshot 의 점유로 쓸림을 검사한다.
  - end_free: 끝 자세 영역 → (통과, 여유 m). None 이면 sweep_occupancy(없으면 snapshot)로 계획기 여유를 잰다.
- 실차 코어 어댑터: `forklift_core/live/real_escape.py` 의 `find_real_escape(layer, occupancy, pose, *, loaded, kappa_now, speed_mps, end_free)` 가 `layer.snapshot`·`layer.permission.config`·`layer.footprints(loaded, d)` 로 `find_escape_on` 을 부른다.
  - 쓸림: 재계획이 받는 계획 격자(`grid_kwargs`)
  - 끝 여유: 끝 지점 영역마다 다시 만든 계획 격자에서 계획기 검사기의 여유가 0 이상인지(기존 `find_escape` 와 같은 방식)
- 실차-지도의 조사 귀환은 자기 탐사 격자에 `state.permit` 의 막은 칸을 더한 GridSnapshot 으로 `find_escape_on` 을 직접 부른다(D6).
- 허가 칸은 지우지 않는다. 판정은 원본(허가) 스냅숏 그대로 한다.
- **정지 원호 곡률(확인됨).** 27494 정지 자세의 재현 격자에서 실제 `DrivePermission` 으로 확인했다.
  - 탈출 속도 0.06 m/s 에서는 정지 원호가 0.104 m 로 짧다. 그래서 지금 곡률(조향 −0.232 rad → κ −0.36)·절반·0 의 원호가 앞뒤 모두 비었다.
  - 후진 직선 0.3/0.6/1.0/1.5 m 는 경로·여유 램프 검사를 모두 통과했다. 전진은 램프 검사에서 occupied 로 막혔다.
  - 그러므로 `evaluate()` 의 원호 규칙은 바꾸지 않는다. 끝 지점 여유(④)는 구현 단위 시험에서 같은 재현으로 확인한다.

**D3 실행.**
- 후보가 있으면 같은 need 안에서, 고른 직선의 끝 자세를 출발점으로 두 번째 계획 요청을 한다(`retry_on=()`, 같은 격자 규칙).
- 성공하면 '탈출 직선 + 새 경로'를 한 경로(방향 전환 포함)로 설치한다. 설치는 기존 `_stop_replan_finish` 경로를 따른다.
- 실패하면 `escape_no_path` 로 닫는다.
- 후보가 없으면 지금처럼 `invalid_start` 로 닫는다.
- 미션 예산(`real_blocked_replans` 5)은 첫 submit 에서 1 차감 그대로다. 탈출의 두 번째 요청은 따로 차감하지 않는다.
- 탈출은 차가 서 있을 때만 판정한다. need 의 기존 정지 조건(`_stop_standing`)을 그대로 쓴다.

**D4 안전.**
- 탈출을 모는 동안에도 허가는 매 틱 그대로 작동한다. 설치된 경로의 경로 검사와 정지 원호가 막으면 선다.
- 탈출 속도 상한은 `backoff_speed_mps` 다.
- 판정에서 쓴 스냅숏보다 새 스냅숏에서 막히면 지금처럼 다시 8.1 계기로 간다.

**D5 기록.**
- `blocked_replans` 행에 `escape` 를 넣는다: 후보 기록(방향·길이·각 검사 결과), 고른 것, 끝 자세, 두 번째 요청 결과.
- 경고 `obstacle_replan` 에 `stage: "escape"` 줄을 더한다. 콘솔 문구는 realpanel 의 기존 `obstacle_replan` 처리에 한 갈래를 더한다.

**D6 공용 계약 (실차-지도).** 탐사기는 콘솔 클라이언트(별도 프로세스, teleop 허가 BundlePermit)라 러너 층 객체가 없다. 같은 기전으로 막히면 순수 `find_escape_on` 을 자기 격자 + `state.permit` 막은 칸 + `state.pose` + 외곽 + 허가 설정으로 부르고, 고른 직선을 teleop 으로 몬 뒤 자기 재계획을 한다. 러너 허가가 그래도 막으면 다음 후보로 넘어간다. 따로 만들지 않는다(2026-12-11 실차-지도와 합의, (a)안).

**D7 시험 대기 정리.** withdrawn 시험은 840 s 에서 기다림을 끝내 러너의 900 s 자체 종료보다 먼저 실패를 확정한다. 두 운반 시험 모두 러너 종료(`FULL_DURATION_S`)를 기준으로 기다리게 맞춘다. 판정 결과는 바뀌지 않는다.

## 3. 시험

- **단위 (`real_escape`):** 27494 정지 자세를 재현한 스냅숏(합성 스캔 + 실제 층 설정)에서 후보 판정이 기대대로 나오는지 본다. 막힌 방향은 탈락, 비어 있는 방향은 채택이어야 한다.
- **단위 (코어 rig):** blocked need 의 답이 `invalid_start` 이면 다음이 일어나는지 본다.
  - 탈출 판정 → 끝 자세로 두 번째 submit → 성공하면 이어 붙인 경로가 설치된다.
  - 실패면 `escape_no_path` 로 닫히고, 후보가 없으면 `invalid_start` 로 닫힌다.
  - need 당 1회, 예산 차감 1회.
- **HIL:** `test_real_run_hil_transport.py` 전체. 실패 조각은 래퍼가 보존한다.
- **재생 게이트:** mission core 를 건드리므로 runs29 재생 게이트를 돈다(러너 PR 규칙).
- ws1 잡은 측정 체인 뒤로 의존성을 걸고, 제출 직전 squeue 를 확인한다.

## 4. 범위 밖

- B: 계획 채택 조건에 첫 구간의 정지 원호와 추종 편차 몫을 넣는 것. 범위가 커서 따로 한다.
- 장면 옮기기(C): 하지 않는다.
- 층 표시 반경이나 허가 여유 자체의 변경.

## 5. 자체 검토

(Codex 회차별 지적과 처리를 여기에 적는다.)
