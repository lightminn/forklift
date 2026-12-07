# 원격조종 스캔 허가의 층 계산을 작업자 스레드로 (2026-12-07)

총괄 결정(2026-12-07): 라이다를 켜고 무장하면 `loop_slow` 로 곧바로 멈추는 상태라 다른 일보다 먼저 한다. 스캔 투입과 refresh 를 층 작업자로 옮기고, 주기는 최신 snapshot 만 읽고, 나이 상한을 넘으면 판정 불가로 처리한다. 허가가 최대 한 스캔 늦어지는 것은 받아들이고, 그 늦음은 정지 모델의 나이 계산에 넣는다. 검증은 머지 전에 Jetson 실측으로 한다.

## 1. 관측 (Jetson `~/teleop_runs`, 읽기만)

- 스캔이 없던 세션(18:51)은 40 ms 를 넘는 주기가 0 이었다. 스캔이 붙은 세션은 모두 주기의 42–49 % 가 40 ms 를 넘었고, `cycle_gap` p99 는 65–69 ms, 1 s 창 안의 40 ms 초과는 13–14 회다(`loop_slow` 는 3 회).
- 스캔을 받은 주기의 결정 단계는 p50 60 ms · p90 64 ms · 최대 76 ms 이고(나머지 주기 p50 1.6 ms), 바로 다음 주기 간격이 p50 62 ms 다. 느린 주기 수와 새 스캔 주기 수가 거의 같다.
- 194808 세션에서 40 ms 초과가 0 이던 3.5–7 분은 스캔 자체가 끊긴 구간이다(새 스캔 0). 표시 꺼짐(`display_off` 깊이 0.4 s, 컬러 1012 s)과는 시각이 겹치지 않는다. 표시 실패가 허가를 끈 흔적은 없다.
- 노트북에서 `ScanPermit.poll` 을 나눠 재면 `add_scan` 은 0 ms, `layer.refresh` 가 p50 21 ms 다(`snapshot` 안의 `_ray_mask`·`_erode`·`_clear_group` 등 numpy 배열 연산; refresh 한 번에 파이썬 호출 약 3000 회).
- 같은 노트북에서 50 Hz 루프(20 ms 예정, 파이썬 일 약 1 ms)를 15 s 돌리면: 혼자 최대 20.4 ms, 옆 스레드가 100 ms 마다 refresh 할 때 최대 20.7 ms(40 ms 초과 0), 지금처럼 다섯 주기마다 주기 안에서 refresh 하면 p99 40.2 ms·40 ms 초과 68 회. 스레드 refresh 는 GIL 로 주기를 밀지 않는다. 그래서 프로세스 대신 스레드로 간다(Jetson 실측으로 다시 확인한다, §4).

## 2. 바꾸는 것 (`tools/bridge_scan.py`, `tools/teleop_bridge.py`)

- 주기 쪽(`poll`): 지금처럼 스캔을 받아 거르고(hold·stamp_kind·late·이력 밖) 자세를 보간해 `ObstacleScan` 을 만든다. 층은 건드리지 않고 `(층, 세대, 스캔, 투입 시각)` 을 작업자에게 넘긴다. `shown_scan`·`last_used_s`·`scans_used` 는 넘긴 시점에 갱신한다.
- 작업자(`LayerThread`, 데몬 스레드 하나): 쌓인 스캔을 모두 꺼내 가장 최근 세대의 것만 `add_scan` 하고 `refresh` 한 번, 그 결과 `(세대, snapshot, last_scan_s 사본, 투입 시각, refresh 시간)` 을 잠금 아래 게시한다. 바쁠 때 들어온 스캔은 버리지 않고 다음 refresh 에 함께 넣는다.
- 주기는 매번 최신 게시물을 읽어 현재 세대와 같을 때만 쓴다. 허가(`__call__`)·`health`·`status`·`record_view`·표시(`teleop_media` 의 snapshot)가 모두 게시된 snapshot 과 그 `last_scan_s` 를 읽는다. 층이 새로 만들어지면(세대 증가) 옛 세대의 게시물은 쓰지 않는다.
- 허가 0 사유(`health`):
  - `layer_worker_dead`: 작업자 스레드가 죽음(예외). 라이다 기능을 잃은 것이라 DEGRADE 에서는 `no_scan` 처럼 판정 불가(운전자 상한)로 둔다(`real_teleop.UNJUDGEABLE`).
  - `layer_pending`: 넘긴 스캔이 계산 중인데 쓸 snapshot 이 없음(시작·새 층 직후), 또는 게시된 snapshot 의 스캔이 센서 시간 초과(0.35 s)를 넘겼는데 더 새 스캔이 계산 중. DEGRADE 에서도 0 이다(판정 불가 목록에 넣지 않음). 계산 중인 스캔이 장애물을 보일 수 있으니 운전자 상한으로 열지 않는다(Codex 계획 P2-1·P2-2).
  - `layer_lag`: 넘긴 가장 오래된 미반영 투입이 `layer_budget_s` 넘게 반영되지 않음, 또는 최신 결과를 처음 읽은 때가 그 투입에서 `layer_budget_s` 를 넘김(운영 층처럼 예산은 첫 사용 기준, Codex 계획 P2-3). 기한 안에 읽힌 결과가 오면 풀린다. DEGRADE 에서도 0.
  - 기존의 `no_snapshot`(넘긴 스캔도 없음)·`scan_stale`·`scan_period`·센서 시간 초과는 그대로.
- 정지 모델(총괄 조건): 새 설정 `bridge.layer_budget_s: 0.15`(Jetson refresh 최대 관측 약 125 ms 위). ScanPermit 이 층 설정의 `permission.latency_s` 와 `grid.free_use_age_s` 에 더한다(`obstacle_layer.worker_config`, 운영 `RealLayer` 가 `budget_s` 를 더하는 것과 같은 자리). 허가는 최대 한 스캔과 그 계산 시간만큼 옛 격자로 판정되고, 그만큼 정지 거리가 커지며 그만큼 오래된 FREE 증거까지 쓴다. 나이 오차표의 `dt`(2 × 스캔 주기 + STATE 지연)는 스캔을 놓는 자세의 불확실성이라 더하지 않는다. 스캔은 지금처럼 주기 안에서 자기 시각의 자세로 보간되고, 작업자는 그 배치를 바꾸지 않는다. 처음에 dt 에도 더해 보니 뒤 10° 가림에서 전진이 unknown 으로 닫혔다(격자 부풂).
- 기본은 스레드다. 결정적인 단위 시험과 오프라인 도구(`tools/hwday/scan_permit_check.py`)는 같은 자리에서 바로 계산하는 `InlineLayer` 를 넘긴다.
- 기록: `record_view` 에 게시된 snapshot 의 투입 뒤 경과(`lag_ms`)와 refresh 시간, `status` 에 `layer_lag`·`layer_worker_dead` 횟수와 refresh 시간 분포. Jetson 실측이 이것을 읽는다.

## 3. 하지 않는 것

- 층 계산 자체(`obstacle_grid`·`obstacle_layer`)는 바꾸지 않는다. 비용 줄이기는 별건.
- 운영 `real_run` 의 층(`RealLayer` + `ThreadWorker`)은 이미 작업자에서 돌고 `budget_s` 를 정지 모델에 넣는다. 이 PR 은 운영 경로를 바꾸지 않고, Jetson 실측에서 운영 쪽 refresh 여유를 한 줄 적는다(§4).

## 4. 검증

- 단위 시험(먼저): 작업자가 스캔을 넣고 게시한 뒤에만 허가가 열림; 바쁠 때 들어온 스캔이 버려지지 않음; 옛 세대 게시물은 무시; 작업자 예외 → `layer_worker_dead`, 허가 0; 투입이 `layer_budget_s` 넘게 반영되지 않으면 `layer_lag`, 허가 0; `latency_s`·`free_use_age_s` 에 예산이 더해지고 `dt` 는 그대로; 주기 쪽 `poll` 이 refresh 를 부르지 않음(스레드 경로에서 주기 시간이 refresh 와 무관).
- 기존 시험은 `InlineLayer` 로 같은 결과.
- Jetson 실측(머지 전, 총괄이 브랜치를 풀어 줌): 무장하지 않은 원격조종 세션(라이다·카메라 켬)에서 `cycle_gap` p99·최대와 1 s 창 40 ms 초과 수. 기준: 1 s 창 40 ms 초과 최대 < 3(`loop_slow` 미만), p99 ≤ 25 ms, 기록의 `layer_lag` 0. 같은 실행의 refresh 시간 분포로 운영 층(`RealLayer.budget_s`) 여유를 한 줄 적는다. 무장 해제 상태에서는 허가(`BundlePermit`)가 새 snapshot 마다 호 묶음을 다시 계산하는 비용이 주기에 들어가지 않을 수 있다(Codex r1 P3). 그래서 바퀴 출력을 막은 상태에서 허가 경로를 도는 실측을 총괄에 제안한다.

## 5. 자체 검토

- Codex 계획 r1(P1 없음):
  - P2-1(첫 결과 전 `no_snapshot` 이 DEGRADE 상한으로 열림) → `layer_pending` 0.
  - P2-2(계산 중 게시본 만료가 `sensor_silent` 로 DEGRADE 상한) → `layer_pending` 0.
  - P2-3(마감 뒤 게시된 결과가 바로 열림) → 첫 사용 시점 검사, 기한 안 결과로만 해제.
  - P3(Jetson 검증에 허가 계산 부하 포함) → §4 에 무장 해제 실측 뒤 출력 차단 상태의 허가 경로 실측을 총괄에 제안.
  - P3(최종 출력 기준 회귀 시험) → `test_bridge_scan_worker.py` 의 plan_p2 시험 셋.
- 나이 오차표 `dt` 에 예산을 더하지 않는 수정은 r1 이 맞다고 확인했다.
- Codex 구현 r2(P1 없음, 83–100 ms 스캔·60–76 ms 갱신에서 0 고착 없음 확인):
  - P2-1(DEGRADE 에서 계산 중인 스캔이 있는데 `scan_stale` 이 먼저 상한으로 열림) → 이 층의 스캔이 계산 중이면 `no_scan_yet`·`scan_stale` 검사를 건너뛰고 `layer_pending`·`layer_lag` 가 먼저 판정한다.
  - P2-2(첫 사용 시각을 주기 시작 시각으로 재서, 주기 안에서 늦게 읽은 결과가 기한 안으로 보임) → `now_ns` 에 그 poll 이 지금까지 쓴 시간(`perf_counter_ns`)을 더한 읽은 시각으로 잰다. 미반영 투입의 지연 검사도 같은 시각.
  - P2-3(죽은 작업자에 스캔이 계속 쌓임) → 예외로 끝나면 큐를 비우고 이후 투입을 버린다. 허가 쪽도 작업자가 죽었으면 넘기지 않는다.
  - P3(DEGRADE 우선순위를 `RealTeleop._permit` 까지 거쳐 고정) → r2 P2-1 시험이 `health()` 와 `real_teleop.unjudgeable` 을 함께 본다.
- Jetson 3e29279a 실측(teleop_20261207_205459_13809)과 Codex 구현 r3:
  - 무장 해제·속도 0 무장 모두 허가 이유가 50–100 ms 마다 `occupied` → `layer_pending` → `layer_lag` 로 바뀌었다. 게시된 스캔은 처음 쓸 때 이미 290–330 ms(최대 420 ms) 묵었다(스캔 시각 = 스탬프 − 주기, 수신·투입 지연, 작업자 지연). 그래서 파일의 0.35 s 시간 초과에 다음 결과 전마다 걸렸고, 첫 사용이 0.15 s 를 넘긴 8 건은 `layer_lag` 로 닫혔다. Codex r3 P2-1 도 같은 경우(게시 시점 360 ms → `scan_stale`)를 재현했다.
  - 총괄 결정에 따라 바꾼다. 게시된 snapshot 은 가장 새 스캔이 나이 상한(`sensor_timeout_s + layer_budget_s`) 안이면 판정에 쓴다. 0 은 첫 결과 전(`layer_pending`)과, 상한을 넘었는데 더 새 스캔이 계산 중일 때(`layer_pending`)에만 낸다. 늦은 첫 사용과 작업자 지연은 `lag_events` 로 기록만 한다. 그래서 Codex r3 P2-2(시각 채취 순서)는 판정에 들어가지 않는다.
  - 예산 0.15 → 0.20 s: 투입부터 첫 읽기까지 p99 84 ms, 최대 182 ms(같은 실행). 상한 0.55 s 는 관측 최대 나이 420 ms 보다 130 ms 여유가 있다. 정지 모델 지연은 0.50 s 이고, 원격조종 상한 0.13 m/s 에서 0.05 s 가 늘면 6.5 mm 를 더 간다.
  - 같은 실행의 STOPPED(9187.19 s)는 `loop_slow` 였다. 0.34 s 안에 40 ms 를 넘은 주기가 셋(55.4·71.3·65.8 ms) 있었고, 셋 다 앞 주기의 판정(dec)이 52–68 ms 였다. 바로 새 snapshot 에 허가 호 묶음을 다시 설치한 주기다(`BundlePermit.limit` 이 snapshot 마다 `DrivePermission.update`). 노트북 측정으로는 곡률 0.29 근처 양방향 2호에 55 ms, 여유 0.05 를 넣은 4호에 103 ms, 같은 snapshot 재사용은 8 ms 였다. 작업자 전 구조에서도 있던 비용이고 이 PR 범위 밖이다. 설치를 작업자로 옮기는 안은 총괄에 따로 올린다.
- 총괄(2026-12-07): `layer_worker_dead` 의 DEGRADE 판정 불가(운전자 상한) 동의. 비DEGRADE 에서는 허가 0 으로 닫히고(`test_a_dead_worker_closes_the_permit`), 그 이유는 콘솔의 구동 허가 줄과 기록의 `permit.reason`·`status.layer.worker_error` 에 남는다.
