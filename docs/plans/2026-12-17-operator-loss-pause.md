# 실차: 조종자 연결이 끊기면 작업을 끝내지 않고 멈춰 둔다 (9a)

기준 코드: `fix/observer-connection` c94edf9ab (PR #967 다음의 1 번 PR). 총괄 결정 2026-12-17.

## 1. 지금

| 일어난 일 | 지금 | 이 계획 뒤 |
|---|---|---|
| 조종자 화면이 끊김·응답 0.3 s 초과·새로고침 (`_lose_lease`: expired, disconnected, reconnected, released) | 중재기 STOPPED → `_emergency` → DISARM → `_end_now` 가 작업을 끝냄 | DISARM 까지 같다. 접근·운반·귀환이면 작업은 `paused` 로 남는다 |
| 사람이 누른 STOP, 콘솔 DISARM | 작업 끝 | 그대로 |
| 그 밖의 모든 래치 (스캔, STATE, IMU, 오도메트리, 링크, 감시) | 작업 끝 | 그대로 (2·4·10 번은 뒤 PR) |
| 삽입·들기·내리기·빼기 중 조종자 끊김 | 작업 끝 | 그대로 끝내고, 콘솔이 팔레트·포크 상태와 다음 할 일을 보인다 |

실차 화면(`body.operating`)에는 [일시정지]·[이어가기] 가 없다: 그 버튼이 든 `.detail` 이 숨겨진다.

## 2. 바꾸는 것

새 상태나 새 명령을 만들지 않는다. 코어의 `paused → resuming → running` 과 중재기의 `rearm`, `mission_resume` 을 쓴다.

1. **멈춤** — `RealLoop._end_now` 한 곳. 래치의 순서(허가 닫기, DISARM, 중재기 STOPPED, 작업 정리)는 그대로이고
   마지막 정리만 갈린다. 다음이 모두 참이면 `terminate` 대신 `commands.pause_at(t)`(`_stop_boundary` + `paused`):
   - STOPPED 의 원인이 조종자 끊김이다. 중재기가 마지막 STOP 의 이유를 `stop_reason` 으로 남기고, 그 사이에 다른 STOP 이 오면
     그 이유로 덮는다(사람의 STOP 이 이긴다). 첫 바이트에서 걸린 `lease_expired`·`first_byte:lease_expired` 도 같다.
   - 작업이 `running` 이고 ARM 을 받은 뒤다. 단계가 `approach`, `transport`, `return_home` 이고 근접 추적 전이다.
     접근 중 포크가 이미 포켓에 들어갔으면(`cargo.pocket_entered`) 끝낸다.
   - D7 hold 나 복구, 자율 물러서기(backoff) 중이면 끝낸다.
2. **멈춰 있는 동안** — `_unsupported` 가 이 멈춤에서는 거부하지 않는다. 루프에 이미 있는 `paused_` 가지(`core.paused_tick`)가 돈다.
   허가는 LATCHED 라 아무 DRIVE 도 나가지 않는다. 시간 제한 없음(작업 시계는 멈춤 동안 서 있다: `pauses`).
   `paused` 중에 사람이 STOP·취소를 누르거나 다른 래치가 나면 그때 끝낸다.
3. **이어가기** — 화면의 한 번 누름이 `rearm` 다음 `mission_resume` 을 보낸다(확인 단계 추가 없음). `rearm` 은 지금의 조건
   그대로다(DISARMED 확인, 앞 명령 정리, 정지 확인). `resume_step` 이 다음을 본다.
   - 위치 답·지도·주행 허가가 **멈춘 뒤에** 새로 온 것이어야 한다(멈춘 시각보다 새 세대). 안 오면 `resuming` 으로 기다린다.
   - 들고 있던 팔레트: 포크 높이가 멈출 때 높이에서 `LIFT_RESUME_TOL_M` 안. 지금은 들기·내리기 단계에만 있는 검사라 운반
     단계를 더한다. 벗어났으면 이어가지 않고 이유를 보인다.
   - **경로는 멈춘 자리에서 다시 세운다.** 운반·귀환은 이미 있는 `blocked_replan` 을 쓴다. 접근은 새 경로를 세우는 길이 복구에 없어
     접근 계획(`_plan_approach`)을 지금 자리에서 한 번 더 부른다. 경로가 없으면 `paused` 로 되돌리고 이유를 보인다.
4. **다시 ARM** — 멈출 때 `adopted_for` 를 비운다. `arm_due` 의 `phase == "approach"` 조건을 '이어가는 작업이면 멈춘 단계'로 넓힌다.
   ARM 앞의 검사(`_pre_arm_refusal`, IMU 정지 기준, 시계 속도)는 처음과 똑같이 다시 거친다. 2·4·10 번 PR 이 이 길을 쓴다.
5. **끝내는 단계의 안내** — 결과의 `detail` 에 단계, 포크가 포켓 안인지, 팔레트를 들고 있는지를 넣는다. 다음 할 일은 이미 있는
   [포크 빼기] 또는 원격조종이다.

화면(새 배치 화면의 [이어가기]·[일시정지] 와 5 의 문구)은 #956·#957·#959 와 같은 파일이라 콘솔-실차자율이 만든다. 이 PR 은 루프와
`console/1` 상태에 `mission.pause = {reason, phase, can_resume, why}` 를 넣는 데까지다. 사람이 누르는 [일시정지] 도 같은 길로
가되, 삽입~빼기에서는 `near_tracking_active` 로 거부하고 이유를 보인다(단계가 끝난 뒤 멈추는 예약은 만들지 않는다).

## 3. 시험

- 루프 시험대(`real_loop_rig`): 접근·운반·귀환에서 연결 끊김·만료·새로고침 → DRIVE 0, DISARM, `paused`. 다시 연결하고 이어가기
  → 새 ARM → `running` → 끝. 같은 틱에 STOP 이 겹치면 끝. 삽입·들기에서는 지금처럼 끝.
- 이어가기 거부: 멈춘 뒤 새 스캔·위치 답이 없으면 기다림, 포크 높이가 달라짐, 경로 없음, 조종권 없음.
- 차를 옮긴 뒤 이어가기: 새 자리에서 세운 경로로 간다.
- 모의 실행(ws1): 운반 중 화면을 끊고 다시 연결해 이어 가서 `complete`.
- HIL 묶음과 재생 게이트(코어를 바꾸므로).

## 4. 실차 날 확인 항목

- DISARM 뒤 승강축이 처지는가(팔레트를 든 채 1 분, 포크 높이 전후). 처지면 3 의 높이 검사가 이어가기를 막는다.

## 5. 정해 둔 것과 남은 것

- 안전 다섯 보호는 바뀌지 않는다: 끊기면 곧바로 DISARM 하는 것은 같다.
- 자동으로 다시 움직이지 않는다: `rearm` 과 `mission_resume` 은 조종권을 가진 사람의 요청에서만 나온다.
- 9b(삽입 중 멈춤)는 이 계획에 없다.
