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
- 판정 불가(허가 0, 이유는 `health` 로):
  - `layer_worker_dead`: 작업자 스레드가 죽음(예외). 한 번 기록한다.
  - `layer_lag`: 넘긴 가장 오래된 미반영 투입이 `layer_budget_s` 넘게 snapshot 에 반영되지 않음.
  - 기존의 `no_snapshot`·`scan_stale`·`scan_period`·센서 시간 초과는 그대로.
- 정지 모델(총괄 조건): 새 설정 `bridge.layer_budget_s: 0.15`(Jetson refresh 최대 관측 약 125 ms 위). ScanPermit 이 층 설정의 `permission.latency_s` 와 `grid.free_use_age_s` 에 더한다(`obstacle_layer.worker_config`, 운영 `RealLayer` 가 `budget_s` 를 더하는 것과 같은 자리). 허가는 최대 한 스캔과 그 계산 시간만큼 옛 격자로 판정되고, 그만큼 정지 거리가 커지며 그만큼 오래된 FREE 증거까지 쓴다. 나이 오차표의 `dt`(2 × 스캔 주기 + STATE 지연)는 스캔을 놓는 자세의 불확실성이라 더하지 않는다. 스캔은 지금처럼 주기 안에서 자기 시각의 자세로 보간되고, 작업자는 그 배치를 바꾸지 않는다. 처음에 dt 에도 더해 보니 뒤 10° 가림에서 전진이 unknown 으로 닫혔다(격자 부풂).
- 기본은 스레드다. 결정적인 단위 시험과 오프라인 도구(`tools/hwday/scan_permit_check.py`)는 같은 자리에서 바로 계산하는 `InlineLayer` 를 넘긴다.
- 기록: `record_view` 에 게시된 snapshot 의 투입 뒤 경과(`lag_ms`)와 refresh 시간, `status` 에 `layer_lag`·`layer_worker_dead` 횟수와 refresh 시간 분포. Jetson 실측이 이것을 읽는다.

## 3. 하지 않는 것

- 층 계산 자체(`obstacle_grid`·`obstacle_layer`)는 바꾸지 않는다. 비용 줄이기는 별건.
- 운영 `real_run` 의 층(`RealLayer` + `ThreadWorker`)은 이미 작업자에서 돌고 `budget_s` 를 정지 모델에 넣는다. 이 PR 은 운영 경로를 바꾸지 않고, Jetson 실측에서 운영 쪽 refresh 여유를 한 줄 적는다(§4).

## 4. 검증

- 단위 시험(먼저): 작업자가 스캔을 넣고 게시한 뒤에만 허가가 열림; 바쁠 때 들어온 스캔이 버려지지 않음; 옛 세대 게시물은 무시; 작업자 예외 → `layer_worker_dead`, 허가 0; 투입이 `layer_budget_s` 넘게 반영되지 않으면 `layer_lag`, 허가 0; `latency_s`·`free_use_age_s` 에 예산이 더해지고 `dt` 는 그대로; 주기 쪽 `poll` 이 refresh 를 부르지 않음(스레드 경로에서 주기 시간이 refresh 와 무관).
- 기존 시험은 `InlineLayer` 로 같은 결과.
- Jetson 실측(머지 전, 총괄이 브랜치를 풀어 줌): 무장하지 않은 원격조종 세션(라이다·카메라 켬)에서 `cycle_gap` p99·최대와 1 s 창 40 ms 초과 수. 기준: 1 s 창 40 ms 초과 최대 < 3(`loop_slow` 미만), p99 ≤ 25 ms. 같은 실행의 refresh 시간 분포로 운영 층(`RealLayer.budget_s`) 여유를 한 줄 적는다.

## 5. 자체 검토

(Codex 계획 검토 뒤 채움)
