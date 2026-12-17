# 실차: ARM 이 나가기 전의 일시적 실패는 선 채로 다시 시도한다 (10)

기준 코드: `feat/operator-loss-pause` 52822ede5 (PR #971). 총괄 결정 2026-12-17: 세우는 것은 그대로, 작업을 끝내는 것만 바꾼다.

## 1. 동작

차는 서 있고 보드는 DISARMED 이며, ARM 은 한 바이트도 나가지 않은 때만 다룬다.

| 이유 | 언제 | 이 PR 뒤 |
|---|---|---|
| `arm_wait:wait:*` | ARM 의 첫 바이트를 쓰는 순간 대기 사유가 새로 보임(지도 설치, 스캔 나이 등) | ARM 을 거두고 다시 시도 |
| `arm_slam_stale` | 같은 순간 위치 답이 0.5 s 보다 오래됨 | 같음 |
| `not_still`, `outstanding` | ARM 을 묻기 전: 아직 안 섰거나 앞 명령의 기한이 안 지남 | 맞을 때까지 기다림 |
| `imu_wait_expired`, `imu_no_baseline`, `imu_not_still`, `imu_backlog`, `imu_generation` | ARM 을 묻기 전: IMU 기준이 0.5 s 안에 안 모임 | 같음 |

첫 실패부터 30 s(`PARENT_READ_HOLD_S`, 같은 자리의 기존 값)가 지나면 마지막 이유로 지금처럼 끝난다.

**`arm_failed` 는 그대로 끝낸다.** ARM 이 나간 뒤라 보드가 켜졌을 수 있다. 다시 시도하려면 그 사이 사람이 차를 옮긴 경우의 시작 확인,
IMU 기준, 새 허가 상태가 모두 필요하고(Codex 1차 P1 셋), 보드의 명시적 거부와 시간 초과도 갈라야 한다(P2). 0.3 s 안에 답이 없는 일은
링크 문제라 보이는 편이 낫다.

그 밖에 그대로 끝나는 것: STOP·DISARM, 조종권 상실, 래치되는 준비 사유, `not_at_start`, `operator_start_moved`, `run_deadline`,
`run_stopping`, `mcu_not_disarmed`, IMU 기울기·이상 판정, 복구 기록의 거부, `arm_blocked:*`.

## 2. 구현

1. 첫 바이트 판정: ARM 은 래치 사유 → 조종권 → 위 두 이유 순으로 본다. 위 두 이유는 `"retry"` 이고, 그 틱의 전송 뒤 기존 `cancel_arm` 으로
   교환을 버리고 `AutoPermit.withdraw_arm` 이 ARMING → OFF 로 되돌린다(ARM 이 써졌으면 하지 않는다). 조각이 나간 ARM 은 지금처럼 `link_stuck`.
2. `adopted_for` 와 IMU 기준을 풀면 다음 틱의 기존 `arm_due` 길이 모든 시작 점검을 처음부터 다시 한다. D5 시작 확인은 ARM 이 써질 때까지
   살아 있으므로 그대로 이어진다.
3. 기한은 매 틱 `arm_due` 앞에서 본다(다른 대기가 ARM 을 막고 있어도 흐른다).
4. 첫 실패부터 성공한 ARM 까지 작업 시계와 승강 경사를 멈춘다(클록 대기와 같은 방식).
5. `arm_retry` 행(이유, 몇 번째, 걸린 시간)은 시작, 이유가 바뀔 때, 끝에 남긴다. 경고는 작업마다 한 번.

## 3. 시험

- 이유마다: 한 번 실패한 뒤 ARM 되고 `s10_lifted`. 실패한 시도에서 ARM·DRIVE 바이트 없음.
- 계속 실패 → 30 s 뒤 그 이유로 끝. 다른 대기가 ARM 을 막는 동안에도 기한이 흐름.
- 시도 중 STOP, 조종권 상실, 래치 사유 → 바로 끝. 래치 사유와 위 이유가 겹치면 래치.
- 재시도 시간은 작업 시간에 안 들어가고 승강 목표가 안 움직임.
