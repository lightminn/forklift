# 실차: 출발 순간의 일시적 실패는 선 채로 다시 시도한다 (10)

기준 코드: `feat/operator-loss-pause` 52822ede5 (9a). 총괄 결정 2026-12-17: 세우는 것은 그대로, 작업을 끝내는 것만 바꾼다.
차는 아직 한 번도 움직이지 않았다(그 작업의 첫 주행 DRIVE 전).

## 1. 지금 작업이 끝나는 경우

| 이유 | 언제 | 이 PR 뒤 |
|---|---|---|
| `arm_wait:wait:*` | ARM 의 첫 바이트를 쓰는 순간 대기 사유가 새로 보임(지도 설치, 스캔 나이 등) | ARM 을 쓰지 않고 다시 시도 |
| `arm_slam_stale` | 같은 순간 위치 답이 0.5 s 보다 오래됨 | 같음 |
| `arm_failed` | ARM 이나 첫 0 프레임이 0.3 s 안에 확인되지 않음 | DISARM 확인 뒤 다시 시도 |
| `imu_wait_expired`, `pre_arm:not_still`, `pre_arm:outstanding`, `pre_arm:mcu_not_disarmed`(ARMED·STOPPING 일 때만) | ARM 을 묻기 전 조건이 잠깐 안 맞음(IMU 는 0.5 s 만 기다림) | 조건이 맞을 때까지 기다림 |

그대로 끝나는 것: STOP·DISARM, 조종권 상실, 래치되는 준비 사유(층·링크·고장), `operator_start_moved`, `not_at_start`, `run_deadline`,
`run_stopping`, 복구 기록 훅의 거부, `arm_blocked:*`, 보드의 고장·비상정지.

## 2. 구현

1. **기한 하나.** 작업마다 첫 실패부터 `PARENT_READ_HOLD_S`(30 s, 같은 자리의 기존 값). 지나면 마지막 이유로 지금처럼 끝난다.
   `_imu_wait_until` 의 0.5 s 는 이 기한으로 바꾼다(`baseline_wait_s` 는 기준선을 모으는 창의 뜻으로만 남는다).
2. **허가** `AutoPermit.give_up_arm(now_ns, reason)`: ARMING 에서만. `latch` 의 (1) 새 제어 세대와 (2) DISARM 까지 하고, 중재기 정지와
   작업 수거는 하지 않는다. 상태 `REARMING` → 그 DISARM 이 확인되면 `OFF`. 확인이 안 되면 기존 `DISARM_DEADLINE_S` 의 정지로 끝난다.
   `REARMING` 은 `armed` 로 친다(감시·축·IMU 가 보는 값).
3. **루프** 첫 바이트 판정에서 위 두 이유는 `("...", "retry")` 를 낸다. 같은 틱에 `give_up_arm`. `arm_failed` 는 `permit.tick` 이
   `give_up_arm` 을 부른다(루프가 준 `retry_arm()` 이 참일 때: 기한 안, 작업 `running`, 주행한 적 없음, 중재기 AUTO, 조종권 유효).
   `adopted_for` 를 비우고 IMU 기준을 푼다. 다음 틱부터 기존 `arm_due` 길이 처음 점검을 모두 다시 하고 ARM 을 묻는다.
4. **시계** 연 ARM 대기(`_arm_wait`)는 다시 묻는 동안 열어 둔다. 두 번 열지 않는다. 작업 시간에 들어가지 않는다.
5. **정지 판정** 루프에서 `STOPPED`·조종권 상실·`mission_end` 를 보는 상태 목록에 `REARMING` 을 더한다.
6. **기록·표시** `arm_retry` 행(이유, 몇 번째, 처음부터 걸린 시간)과 경고 하나. 콘솔의 기존 대기 문구(`_ready` 사유)로 보인다.

## 3. 시험

- 네 이유 각각: 한 번 실패한 뒤 이어서 ARM 되고 `complete`. 실패한 시도에서 움직이는 바이트 없음, 재시도 전 DISARM 이 확인됨.
- 계속 실패 → 30 s 뒤 그 이유로 끝. 시도 중 STOP·DISARM·조종권 상실·래치 사유 → 바로 끝.
- ARM 은 나갔는데 확인이 늦게 옴(보드는 ARMED) → DISARM 확인 전에는 새 ARM 이 없음.
- 작업 시계: 재시도 시간이 빠지고 이중으로 세지 않음. 취소 → 깨끗이 끝남.
- HIL: ARM 확인을 한 번 잃게 하고 `lifted` 까지.
