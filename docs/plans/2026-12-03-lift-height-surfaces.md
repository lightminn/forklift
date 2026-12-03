# 승강 높이 — 작업별 집는 면·놓는 면 높이 (계획)

작성 2026-12-03 · 17판(Codex 1–13차 수렴·독립 검토 셋 반영; 15판 = 콘솔-실차자율 승강 계약 5판 동기; 16판 = A1 구현 리뷰 ⑰ 반영; 17판 = `2026-12-03-lift-multiturn-homing.md` 15판 동기: STATE v5 122 B·`lift_reading` 취득 나이·`lift_stop` 적용 확인·세 필드 `CalibrationEvidence`, 실차-전체-파이프라인 Codex 15 회차 P1-1 요청) · 총괄 배정(사용자 지적 2026-12-03: "높이 조절 기능 있어야 한다고 전부터 말했잖아", 리보틱스 시나리오 ② 컨베이어 간 이송) · 관련: [리보틱스 장면](../../tools/riibotics_isaac_scenes.py), [운영 REAL 조립](2026-11-26-real-operating-assembly.md) 2.10·C11, [시운전 계획](2026-11-11-sim-to-real-bringup.md) 3.5, [ADR 0004](../decisions/0004-simulation-engine-and-insertion-depth.md) D3

## 0. 목적과 결론

지금 미션은 팔레트가 늘 바닥(면 높이 0)에 있다고 보고 승강을 상수 두 개(0, 0.20 m)로만 움직인다. 이 계획은 **작업마다 집는 면 높이 `pick_m` 과 놓는 면 높이 `drop_m`** 을 받아 승강 목표·판정·인식 높이 띠를 그 면에서 계산하게 한다. 바닥·컨베이어·선반 칸이 같은 경로를 탄다. 면 높이 0 은 지금 동작과 **완전히 같다**(재생 게이트 29/29, 6.3 의 규칙).

시험 장면은 둘이다. 리보틱스 ② 컨베이어 A → B(면 0.13 m), 랙 높은 칸 하역(받침 0.13 m; 처음 0.14 였다가 Isaac 처짐 보정으로 낮춤 — 2.1). **실물 0.7 m 컨베이어를 재현하는 것이 아니다.** 우리 차의 승강 범위 안에서 높은 면 집기·놓기 동작을 확인한다.

**두 단계로 나눈다.** 1 단계(이 계획): 미션 코어의 높이 규칙·판정, Isaac 배치 러너(`--layout scene`, truth·slam), 두 시험 장면, 실차 승강 환산(바닥 작업). 2 단계(별도 계획, 3.7 — **1 단계 PR 이 머지되는 즉시 시작**, 총괄 결정 2026-12-03): 라이브·콘솔 — 대상 목록의 받침 높이, 콘솔 "놓는 면" 칸, 운용자 취소·STOP·복구와 높은 포크. 나누는 이유: 라이브의 취소·STOP·재무장·복구 상태마다 높은 포크를 누가 언제 내리는지가 별도 설계 크기이고(Codex 4차 4–8), 리보틱스 덱의 높은 면 집기·놓기 확인에는 배치만 있으면 된다.

1 단계에서 **높은 면 작업이 받지 않는 조합**은 시작 전에 이유와 함께 거부한다(7 절 표): 라이브(`--live`·콘솔), 근접 연속 추적(`--near-tracking`), D5 포켓 검사(`--pocket-check`), 밑판 검사(`--bottom-deck-check` ≠ off), **실차의 높은 면 작업 전부**. 실차는 승강 카운트 → 높이 환산과 바닥 작업의 C11 범위만 들어간다(5 절).

## 1. 지금 코드 (main b4fdeec6)

| 항목 | 지금 | 근거 |
|---|---|---|
| 승강 목표 | lift·extract·transport 단계 `settings["lift_target_m"]`(0.20), 그 밖 0 | `mission/core.py` `lift_and_timers` 745–763 |
| 들림·내림 시간 | lift·lower 단계 4.5 s 고정 뒤 판정 | core 767·783 |
| 들림 판정(시뮬) | `pallet_z() > 0.06` 절대 z | core 779 |
| 내림 판정(시뮬) | `abs(pallet_z()) < 0.008`, `lift_position() < 0.012` | core 794–800 |
| 실차 승강 확인 | 들림 `abs(lift − lift_target_m) ≤ 0.005`, 내림·빼기 `lift < 0.012`, 도달 한계 10 s | core 770·786·806·6602 |
| 적재 출발 대기(라이브) | `abs(lift − (lift_target_m − sag)) > tol` | core 10078–10110 |
| 복구 | `recover_lower` 목표 0, `recover_withdraw` 는 `lift < 0.012` 와 바닥 팔레트 요구 | core 749·1253–1274·6173–6178 |
| 하역 판정 | `delivery_verdict` 의 `abs(pallet[2]) < 0.008` | `mission/delivery.py` 33 |
| 러너 안착·낙하 검사 | 시작 `abs(z) < 0.005`(배치 5028, 세션 8847), 운반 중 `ppos[2] > 0.04`(10564) | `run_transport.py` |
| 원거리 참값 | 평가용 참값의 z 를 버리고 0 | `run_transport.py` 7380, `far_recognition_runtime.py` 409 |
| 촬영 | 캐리지 카메라의 원거리·근접 캡처는 승강 0 에서만(`lift_not_zero`) | `run_transport.py` 4913–4921 |
| 원거리 인식 | `fork_fit` 이 승강 0 의 날 높이로 수직 맞춤을 보고 아니면 `lift_alignment_needed` → `pickable=False` → 선택 거부 | `fork_fit.py` 167–169, `instance_fit.py` 900, `target_selection.py` 80 |
| 근접 캡처 | `pocket_detector` 의 작업 공간·포켓·윗판·광선 띠가 모두 바닥 기준 z | `pocket_detector.py` 332·497–499·553·621–629·711–715 |
| 근접 추적·D5 | 카메라 z·포크 상자에 승강을 더하지만 팔레트 솔리드·인증 체적·`optical_from_insertion`·지붕 높이는 바닥 고정. 높은 면에서는 카메라(0.27)가 팔레트 윗면(0.284)보다 낮아 `camera_not_above_roof` | `pocket_check.py` 136–206·369–421, `run_transport.py` 6073–6161, `roof_tracking.py` 228 |
| 밑판 검사 | 받침이 0.03 m 를 넘으면 `not_on_floor` | `bottom_deck_evidence.py` 56·229 |
| 팔레트·표시(Isaac) | 미션 팔레트 z 0.015, 장면 팔레트 z 0, 하역지 링 z 0.006 | `scene.py` 266·317·459 |
| 콘솔 작업 | `mission_submit{pallet_id, destination_id, targets_revision}`, `TargetsBook` 에 높이 없음, 실차 `FrozenSubmit` 은 두 자세만 동결 | `arbiter.py` 1153–1160, `mission/targets.py` 114, `mission/commands.py` 206, `real_assembly.py` 444 |
| 수동 승강 한계 | `ArbiterConfig.lift_limit_m` 기본 0.20 | `safety/arbiter.py` 81 |
| 텔레옵 승강 표시 | 측정 `lift_m` 을 mm 로, 텔레옵 한계와 같이 | `console/web/js/ui.js` 407·443 |
| 실차 승강 측정 | 펌웨어 `abs_axis` 는 한 바퀴 미만(`abs_axis_config_valid`), 보드 상한 0.25 m·0.02 m/s. 사용자 결정(2026-12-02): 승강 KTH 는 모터축 다회전, 켤 때마다 바닥까지 내려 원점. 벤치 호밍 #712(`plant/bench_home.py`, CPR 4096). 운용 경로의 다회전 누적·환산은 없음. `autonomy.yaml` 승강 속도 0.06 m/s 는 보드 0.02 와 어긋남(기존 문제, 5 절) | `abs_axis.c` 18–29, `board_config.c` 59–68, `config/real/vehicle.yaml`, `config/real/s10_preconditions.yaml` 30 |

## 2. 높이 규칙

### 2.1 기하 (원자료에서 다시 계산)

- 포크(`dls08_measured/parameters.yaml`): 승강 0 에서 날 중심 0.040, 두께 0.025 → 날 바닥 `b₀` = 0.0275, 윗면 `t₀` = 0.0525. 승강 범위 `L_max` 0.28(URDF `fork_lift` limit 0–0.28). 자동 미션 승강 끝 여유 `e` 0.01(수동 승강 한계와는 별개 — 3.5).
- 형상(`config/pallet_geometry_*.yaml`)의 포켓 띠 (`f`, `c`): EPAL 6 (0.022, 0.100), T11 ×0.6 (0.015, 0.060). 계획은 상수 0.0475 를 쓰지 않고 형상에서 읽는다.
- 처짐: `sag(m) = (m_eff + m) × 9.81 / k_eff`, Isaac 에서 잰 평형 둘에 맞춘 **유효값** `m_eff` 3.70 kg·`k_eff` 3838 N/m(A2a 스모크 2026-12-04: 빈 포크 9.45 mm 잡 24087, EPAL 6 4.93 kg 22.05 mm 잡 24088 — 옛 바닥 런 gyro cb `0.20 → 0.17795` 와 0.01 mm 안). 빈 포크 0.0095 m, EPAL 6 0.0221 m, T11 ×0.6 2.49 kg 0.0158 m(외삽, 미측정). 구동 강성은 4000 N/m 그대로(`scene.py`)이고, 처음 쓴 URDF 캐리지 1.6 kg·4000 N/m(3.9·16.0 mm)는 도달 허용 2 mm 를 넘어 두 스모크가 `raise_timeout`·`lift_timeout` 으로 멈췄다. 엔진은 승강에 3.6 kg 을 싣고(임포터가 질량 없는 날 끝 링크마다 1.0 kg) 질량만으로도 0.6–1.1 mm 가 남아 경험식이다 — 그래서 **그 구성에만** 쓴다: Isaac 전 URDF 의 `fork_lift` 아래 링크가 캐리지 1.6 kg·질량 없는 날 끝 둘(보정한 기본 장면의 manifest URDF sha256 `517e8260…` — 저장소 URDF 의 0.0001 kg 날 끝은 다른 구성), 기동 뒤 USD 관절이 실제로 매다는 물체가 그 셋(전체 경로)이고 엔진의 그 질량 합 3.6 kg·구동 4000/400/180 이 아니면 거부(7 절). 하중 `m` 은 미션의 팔레트 질량 + 화물 질량(인식의 `load` 와 같은 출처). 실차는 위치 제어라 처짐 항을 0 으로 두고 C11 기록으로 대신한다(5 절). 0.040·1.6 kg 은 `dls08_measured` 의 추정값이다 — 실측 전까지 시뮬 가정.
- 들기 시작: 받침 `s` 위 팔레트의 포켓 천장 `s + c` 에 날 윗면이 닿는 승강 = `s + c − t₀`(EPAL 6 `s + 0.0475`, T11 `s + 0.0075`).
- 팔레트 바닥 높이(적재): `L − sag(m) − (c − t₀)`.
- **명령과 실측**: Isaac `hold_lift()` 는 관절 목표(명령)를 쓰고 `lift_position()` 은 관절 실측을 읽는다(`isaac_plant.py` 29·54). 실측 = 명령 − 처짐. 이 계획의 높은 면 판정은 모두 **실측**으로 하고, 명령은 실측 목표 + 처짐 보정이다.
- 기존 빼기 경로 끝은 접근 끝과 다르다: 명목 빼기 끝에서 포크 끝과 팔레트 앞면 사이는 `0.55 − 0.33 = 0.22 m`(`pallet_mission.py` 399–405, 시험 설정), 접근 끝은 `approach_gap_m` 0.10 m.

### 2.2 단계별 승강 목표 (`LiftPlan`, 순수 함수 `mission/lift_plan.py`)

| 단계 | 실측 목표(명령 = 실측 + 처짐) | 면 0 일 때 |
|---|---|---|
| 관측·접근(원거리·근접 캡처) | 0 | 0 |
| **서서 올림**(새 단계 `raise_pick`, 접근 끝, 면 > 0 만) | `pick`(명령 `pick + sag(0)`) | 없음 |
| 삽입 | `pick` — 날의 받침 상대 높이가 바닥 삽입과 같다(날 바닥 = 면 + 0.0275) | 0 |
| 들기·빼기·운반·하역 진입 | `carry = max(L₀, min(L_max − e, max(pick + L₀, need(drop))))`, `need(d) = d + (c − t₀) + sag(m) + 0.065` (명령) | 0.20 |
| 내림 | `drop`(명령 `drop + sag(0)`) | 0 |
| 빼기 | 내림 높이 유지 | 0 |
| 정리(`settle`) | 면 > 0: 빼기 끝에서 정지한 채 0 으로(2.4) | 0 |
| 복귀 | 0 | 0 |

- `L₀` = `settings["lift_target_m"]`(0.20). `sag(0)` 은 시뮬 빈 포크 처짐, 실차 0. 면 0 은 **코드가 지금 분기를 그대로 탄다**(목표 0·0.20, 시간 4.5 s, 판정 식 모두) — 면 > 0 일 때만 새 분기로 간다.
- `pick`·`drop` 은 **받침 상면**이다(3.1): 장면 `supports` 의 `top_m`(2 단계에서 현장 기록). 작업에 숫자를 따로 적지 않으므로 등록 오차가 제어 높이에 들어가지 않는다(Codex 3차 5).
- **운반 높이는 들기 단계부터 한 값**이다(들기 목표 = 운반 목표). `extract → transport` 사이에 높이를 바꾸는 단계가 없다. 바닥 → 랙 0.13: 0.2646, 컨베이어 0.13 → 0.13: 0.27.
- **들림 여유** `rise(s) = carry − sag(m) − (s + c − t₀)`. `rise(pick)`·`rise(drop)` 둘 중 하나라도 **0.065 미만**(실행 판정의 엄격한 `> 0.06` 에 5 mm 여유)이면 **시작 전 거부** `surface_too_high`(어느 면이, 이 형상·하중으로 몇 m 까지 되는지). 음수·비유한 면은 `surface_invalid`.
- 시뮬 상한: EPAL 6(4.93 kg) `0.27 − 0.0221 − 0.0475 − 0.065 = 0.1355 m`, T11 ×0.6(2.49 kg) `0.27 − 0.0158 − 0.0075 − 0.065 = 0.1817 m`. → 두 장면 0.13 m(EPAL 6 `rise` 컨베이어 0.0704, 랙 하역 0.065).
- 높은 운반(0.27)의 전복 여유는 시뮬에서만 본다 — Isaac 결과에 운반 중 차체 roll·pitch 와 팔레트 기울기 최대값을 기록하고(7 절), 실차는 거부한다(5 절).
- 시간(면 > 0 만): 들기·내림 단계의 판정 시작 = `|Δ| / lift_rate_mps + 1.17 s`, 판정 한계 = 그 + 3 s(넘으면 들기 `lift_timeout`, 내림·빼기 허가 실패는 높이를 유지한 채 `recovery_required`, 2.5). 서서 올림·정리 내림의 한계 = `|Δ| / rate + 3 s`, 넘으면 `raise_timeout`·`lower_timeout`. 면 0 은 지금의 4.5 s 상수 분기(새 식에 0.20 을 넣으면 4.503 s 라 식으로 대신하지 않는다).
- **도달 판정은 둘로 나눈다**: 명령 램프가 최종 목표에 닿았는가, 그리고 실측이 실측 목표 ± 2 mm 안에서 속도 < 2 mm/s 로 0.2 s 머물렀는가. 실차 `LIFT_REACH_M` 은 바닥 실차 경로에만 남는다.

### 2.3 서서 올림 (`raise_pick`)과 정지 승강의 공통 조건

- 접근 도착(`arrive`, approach 분기)에서 면 > 0 이면 `insert` 대신 `raise_pick` 으로 간다. **`loaded_start_wait` 와 같은 꼴의 정지 대기**다: follower·도착·cusp·stall 계수를 건너뛰고 바퀴 명령 0, 기존 픽업 위치·팔레트 이동 감시는 돈다. 화물 상태는 `free` 그대로다.
- **정지 창**(서서 올림·정리 내림 공통): arbiter 적용 뒤 **실제로 보낸** 바퀴 출력이 0 이고, 신선한 오도메트리 속도·yaw rate 의 창 평균이 `StopDetector`(`slam_pose.py` 344)와 같은 문턱 아래일 때 승강 램프를 연다. 창이 깨지면 승강을 다시 멈춘다(Codex 3차 7). **truth 실행**(SLAM 오도메트리 없음)은 같은 창을 물리 실측으로 세우되, 러너가 **현재 물리 스텝의 선속도·yaw rate 를 한 쌍으로** 코어에 넘기고(지금 `safety_speed()` 의 `tick_vars.truth_speed` 는 `lift_and_timers()` 뒤에 갱신돼 한 tick 늦다, `run_transport.py` 7511·10364·11032), 창의 '보낸 출력 0' 은 **직전 물리 스텝에 실제 적용된** 바퀴 출력으로 갱신한다(Codex 7차 4). 시험: 직전 표본 정지·현재 표본 움직임의 경계에서 승강이 열리지 않는지.
- **정지 창의 표본과 누적 이동**(독립 검토 4): 창은 **서로 다른 시각의 표본**으로만 채우고, 표본이 빠지거나(오도메트리 신선도 실패) 세대가 바뀌면(SLAM 해제·리셋) 비운다. 휠 정지 판정은 순간 이동·횡 미끄럼의 상한을 주지 않으므로, 승강 중 누적 이동(창이 열린 때의 자세 대비 XY 5 mm, yaw 0.3°)을 넘으면 승강을 멈추고 창을 다시 세운다. 이 허용 이동을 수직 스윕 여유 검사에 더한다. Isaac 에서는 참값 XY·yaw 이동을 같이 기록해 휠 정지 판정과 대조한다.
- **수직 스윕 여유**(승강을 움직이기 전): 포크 두 날의 현재 → 목표 높이 스윕이 팔레트·받침과 겹치지 않는다. 서서 올림에서는 날 끝이 팔레트 앞면 밖(접근 끝 0.10 m)이고 받침이 앞면보다 0.05 m 넘게 나오지 않는다는 현장 가정(2.4)으로 성립하는지 계산해 확인한다. A2a 구현(Codex A2a 1–5차): 러너는 장면의 받침마다 두 날의 승강 전 행정 스윕을 차체의 실제 자세(위치·롤·피치)로 옮겨 받침 윗면(월드 높이)에서 자른 바닥 투영과 받침 사각형의 간격을 재고, 정지 창이 열릴 때는 앞면 0.05 m 와 별도로 받침 간격 0.015 m 를(윗면도 0.015 m 올려 자름), `raise_pick`·`settle` 의 매 틱에는 요구 간격 m = 0.003 + (선속도 + 3 축 각속도 × 날의 최대 거리) × 다음 검사까지의 시간을 구해, 윗면을 m 만큼 올려 자른 스윕의 간격 ≥ m 을 요구한다(옆·아래 같은 몫, Codex A2a 6–8차; 밑돌거나 NaN 이면 `recovery_required:support_sweep_close` — 기록의 `raised_support_gaps_m` 은 그 틱의 절단 높이로 잰 값).
- STOP·일시정지(1 단계는 코어 단위 시험, Isaac·운용자 STOP 은 2 단계 — 2.5): 그 tick 의 **최종 승강 출력**도 멈춘다. 실측 높이를 재개 기준으로 저장하고, 유지 명령은 그 실측 + 처짐(빈 포크 `sag(0)`, 적재 `sag(m)`)이다 — 실측을 그대로 명령하면 Isaac 에서 3.9 mm 더 내려앉는다. 재개하면 정지 위치(저장 대비 0.01 m·1°), SLAM 보류 상태, 실측 승강을 다시 확인하고, 정지 창을 다시 세운 뒤 이어간다. 단계 목록(core 1545·5994·6310·6449 등)에 `raise_pick` 을 넣는 것은 필요조건이고, 위 출력 조건이 따로 있어야 한다.
- 들어가기 전: 접근 도착에서 3.3 의 받침 증거를 확인한다(공통 삽입 진입점). 끝: 2.2 의 실측 도달. 그때 채택 대상 XY 검사(`adoption_check`), 정지 위치 검사, 날 끝이 앞면 밖(≥ 0.05 m)을 다시 확인하고 `insert` 로 간다. SLAM 보류·근접 에피소드는 그대로 둔다.
- 서서 올림 뒤 삽입을 못 하게 되면(재관측·재정렬·재접근) 날 끝이 앞면 밖이므로 그 자리에서 정지 창을 지키며 0 으로 내리고, 실측 `|lift| ≤ 0.001` 뒤에 캡처·종료한다. **1 단계에는 이 경로가 없다**(근접 추적·두 번째 근접 캡처를 Isaac 전에 거부, 7 절) — 그래서 1 단계 코어는 `raise_pick`·`insert` 에서 `observe`·`approach` 로 가려는 전이를 높이 유지·`recovery_required:reobserve_from_<단계>` 로 끝내고, 0 으로 내린 뒤 캡처하는 경로는 2 단계에서 그 경로와 같이 만든다(⑰ P3).
- **정지 창의 가장자리**(⑰ P2-2, ⑰-2 P2-4): 창이 **열릴 때마다**(승강이 움직이기 전) 두 날 끝이 앞면 밖 `0.05 m + 창의 이동 허용`(XY 5 mm + yaw 0.3° 의 바깥 날 모서리 횡 0.25 m 몫 1.3 mm) 인지 보고, 모자라면 높이 유지·`tips_inside_face`. 창이 **닫힐 때** 승강 명령은 직전 명령이 아니라 실측 + 빈 포크 처짐으로 바꾼다(관절이 남은 목표를 따라 계속 움직이지 않게). 서서 올림 끝(실측 도달)에서는 날 끝 0.05 m 와 삽입 스윕 여유 2 mm 를 다시 본다.
- **시간 한계의 범위**(⑰ P3): 서서 올림·정리 내림의 `|Δ| / rate + 3 s` 는 **단계 시작부터** 센다. 정지 창이 열리기까지의 대기와 실측 도달 확인 0.2 s 가 3 s 여유에 들어간다 — 접근 끝에서 차가 이미 서 있으므로 창은 0.2 s 남짓에 열린다. 창이 3 s 가까이 안 열리는 것은 이상으로 보고 같은 한계로 끝낸다.
- **비유한 표본**(⑰-4 P2-2): 시각·속도·yaw rate·자세 중 하나라도 비유한인 표본은 창을 비우고 기준 자세가 되지 않는다.
- **표본 신선도**(⑰-2 P2-3): 코어는 정지 창에 제어 시각을 같이 넘기고, 표본 시각이 그보다 0.05 s 넘게 오래되면 창을 비운다(마지막 표본 반복은 정지 증거가 아니다). A2 훅 `stand_sample(t)` 의 시각은 제어 시각과 같은 시계여야 한다.
- **재개**(⑰ P2-5): 높은 정지 승강 단계(서서 올림, 내려가는 중의 높은 `settle`)의 재개는 정지 자세 대비 0.01 m·1° 를 넘으면 `state_verified:raised_moved` 로 거부하고, 통과하면 정지 창을 새로 세운다.

### 2.4 판정은 면 기준

| 판정 | 면 0(지금 식 그대로) | 면 > 0 |
|---|---|---|
| 들림(시뮬) | `pallet_z > 0.06` | `pallet_z − pick > 0.06` |
| 내림 도달·안착(시뮬) | `abs(pallet_z) < 0.008`, `lift < 0.012` | 실측 도달(2.2) + 하중 이전: `abs(pallet_z − drop) < 0.008`, 팔레트 roll·pitch < 2° |
| **빼기 허가**(면 > 0) | — | 안착 + **3D 포켓 여유**: 기존 포크–팔레트 상자 검사(`insertion_geometry.py` 747, 15 축 SAT, `clearance_m` 0.002)를 실측 승강·팔레트 3D 자세로 돌려 두 날 전체가 닿지 않음, 0.2 s 지속. 허가의 0.2 s 는 실측 도달이 유지되는 동안만 센다 — 도달이 깨지면 처음부터(⑰-2 P2-5). 빼기 중에도 같은 검사를 매 tick 돌려(러너가 `arrive()` 를 먼저 부르므로 **빼기 끝 `withdraw → settle` 직전 틱에도**) 걸리면 정지·`recovery_required`. 여유·날 끝 비교는 NaN 이 통과하지 못하는 꼴(`not x >= 한계`)로 쓴다(⑰ P2-6) (Codex 3차 2: 원점 높이 띠로는 상대 피치 1° 가 깊이 0.33 m 에서 5.8 mm 차이를 놓친다) |
| 하역 | `delivery_verdict` | `delivery_verdict(..., support_z_m=drop)` 같은 식 + 기울기 2° |
| 운반 중 적재(러너) | `ppos[2] > 0.04` | 포크–팔레트 상대 z: `abs(pallet_z − (lift − (c − t₀))) < 0.02` |
| 시작 안착(러너) | `abs(z) < 0.005` | `abs(z − 그 팔레트의 받침) < 0.005` |

- **정상 높은 하역의 전이**(새 단계를 끼우지 않는다 — Codex 3차 3): `lower`(내림·안착) → `withdraw`(빼기 허가 뒤 빼기, 내림 높이 유지) → **`withdraw → settle` 전이에서 지금처럼 화물 `free` 확정** → `settle` 안에서: 정지 창, 날 끝 검사(두 날 끝이 팔레트 앞면 선 밖 ≥ 0.05 m, 받침 사각형을 알면 그 밖도 — 명목 빼기 끝은 0.22 m 라 통과), 수직 스윕 여유, 0 으로 내림, 실측 `|lift| ≤ 0.001` 까지 `settle` 이 끝나지 않는다(그 뒤 해제를 기다리는 동안 다시 1 mm 를 넘으면 `recovery_required:settle_lift_rose` — 해제 관문 `release_gate()` 도 해제를 실행하기 직전에 같은 것을 본다, ⑰-2 P2-6·⑰-3 P2-4) → 복귀·완료. 높은 `settle` 의 순서(Codex 4차 7): SLAM 보류를 그대로 둔 채 정지 창·날 끝·스윕 검사 → 0 으로 내림 → 실측 `|lift| ≤ 0.001` → **그다음은 실행 형태별**(Codex 5차 5·6차 1; 기존 1 s 는 `settle` 진입부터 세므로 내림 중에 이미 지난다): **SLAM 되먹임 실행**은 SLAM 해제를 한 번 예약하고 **해제 완료까지 `settle` 유지**, 해제가 복귀 재계획을 낸 경우(지금 `core.py` 8357 조건 그대로 — 점프 > 0.02 m 또는 > 0.02 rad, 또는 도킹 보정 채택)에만 그 재계획의 채택까지 더 유지하고, 내지 않았으면 남은 복귀 트래커로 → `return_home`(내림은 차체를 움직이지 않으므로 작은 점프에서 남은 복귀 계획이 그대로 맞다 — 높은 하역이라고 재계획을 따로 강제하지 않는다); **truth 실행**(SLAM 되먹임 없음 — 리보틱스 truth 는 `--return-home` 만, `riib_scene.sbatch` 551·583)은 해제 이벤트가 없으므로 물리 실측 속도·yaw rate 로 같은 정지 창을 세우고 해제 조건을 충족한 것으로 본다 → `return_home`. 복귀가 없는 미션은 (해제가 있으면 그 완료 뒤) 최종 판정. 시험: truth + 복귀, SLAM + 작은 점프 + 복귀, SLAM + 큰 점프 + 복귀, SLAM + 복귀 없음. `refresh_targets()` 의 목적지 자세 유지는 지금처럼 `settle` 에서. 바닥 `settle` 은 지금 순서 그대로. 하역 팔레트의 안착 높이와 `at` 은 최종 하역 판정이 성공할 때 같이 갱신한다. 날 끝 검사가 안 서면 추가 경로를 깔지 않고 높이를 유지한 채 `recovery_required`(배치 실행 종료, 2.5).
- 현장 가정: 받침은 팔레트 앞면보다 0.05 m 넘게 앞으로 나오지 않는다(나오면 승강 0 의 날 끝이 받침에 닿는다). 시험 장면은 받침을 0.10 m 안쪽에 둔다(4 절).
- 받침의 빈 포크 아래 여유: 실측 승강을 확인된 받침 높이에 맞추므로 날 바닥은 받침 + 0.0275 ± 0.002 — 밑판 위 EPAL 6 5.5 mm, T11 12.5 mm 로 바닥 삽입과 같다.

### 2.5 실패·취소 (1 단계 = 배치)

1 단계는 **배치 실행(Isaac 러너, 운용자 없음)** 만 높은 면 작업을 받는다(0 절). 배치에는 운용자 취소·STOP·재무장·수동 복구가 없고, 실패는 실행을 끝낸다. 그래서 높은 면 작업의 실패 처리는 하나다:

- **유지 목표는 단계 이름이 아니라 포크가 지금 든 것으로 정한다**(⑰ P2-4, ⑰-3 P2-1): 날이 포켓 안에 있는 단계(`insert`·들기·`extract`·`transport`·내림·`withdraw`, ⑰-4 P2-1)에서는 높이 일치가 아니라 **러너의 접촉 증거** 훅 `fork_load_state()`(A2: 팔레트가 날과 닿고 어느 받침과도 안 닿으면 `loaded`, 받침과 닿고 날과 안 닿으면 `empty`, 그 밖은 `unknown`)로 정한다 — 높이만 같아서는 누가 팔레트를 받치는지 모른다. 하중 이전 중이거나 실측이 비유한이면 **모름** — 이때 `hold_command_m` 은 없고(None) 러너의 종료 경계가 시뮬레이션을 그 자리에서 멈춘다. 포켓 밖 단계(`raise_pick`·`settle`·`approach`·`observe`)는 단계로 빈 포크. STOP 유지도 같은 판정을 쓰되, 모름이면 실측 그대로를 유지한다. **승강 실측 자체가 비유한이면** 위치 목표로 쓰지 않고 승강을 허용하지도 않는다 — 서서 올림·높은 `settle`·들기·내림의 매 틱(들기·내림은 램프가 명령을 움직이기 전, ⑰-4 P3)과 STOP·정지 창 닫힘에서 명령을 그대로 두고 `recovery_required:lift_reading_invalid`(⑰-2 P2-2, ⑰-3 P2-2). STOP 은 시간 증거(실측 도달 0.2 s, 빼기 허가 0.2 s)를 끊는다 — 재개 뒤 첫 표본부터 다시 센다(⑰-3 P2-3).
- 높은 면 작업에서 실패·복구가 필요한 어느 경우든(삽입 중단, 들림·내림·빼기 허가 실패, `settle` 의 날 끝 검사 실패, 시간 한계, 코어가 `recover_*` 로 가려는 경우, 그리고 러너의 `scene_require` 예외·루프 예산 소진·조기 `break`) **높은 면 전용 종료 경계**를 지난다(Codex 5차 1): 원래 원인을 보존하고, **다음 물리 스텝 전에** 바퀴 0 과 확인된 유지 목표(실측 + 처짐)를 직접 적용한 뒤, 정상 판정 경로(시간 초과 분류 등)를 거치지 않고 `recovery_required:<원인>` 으로 끝낸다. 하중 이전 중이거나 승강 읽기가 무효라 유지 목표를 정할 수 없으면 시뮬레이션을 그 자리에서 멈춘다. 높은 포켓 안에서 0 으로 내리는 경로(`recover_lower` 목표 0)를 높은 면 작업은 타지 않는다. 시험: 충돌 예외와 루프 예산 소진을 각각 주입해 마지막 출력과 종료 사유를 확인.
- 배치의 예약 명령과 STOP 시험(Codex 5차 2): 높은 면 작업에는 `--mission-commands` 의 `cancel`·`preempt` 와 `--estop-probe`(주행 중에만 쓸 수 있다)를 **시작 전에 거부**한다. 정지 승강 단계의 STOP·재개(2.3)는 1 단계에서 코어 단위 시험으로 보고, Isaac 에서의 STOP 은 2 단계에서 본다.
- 예외는 포크가 비었고 날 끝이 앞면 밖인 두 경우뿐이다: `raise_pick` 뒤 재관측·재정렬(2.3, 정지 창을 지키며 0 으로 내린 뒤 캡처)과 높은 `settle`(2.4).
- D7 재접근은 `carry` 를 유지한다(1판 8 절 정정).
- 면 0 은 지금 경로 그대로.
- 라이브의 취소·STOP·재무장·복구·적재 재등록과 높은 면의 조합(Codex 4차 4–6·8)은 **2 단계 계획**에서 정한다(8 절 끝). 1 단계에서 라이브 경로(`--live`, 콘솔 세션)는 높은 면 작업을 시작 전에 거부한다(`surface_unsupported:live`). 콘솔 거부 표(`profile.js` REJECT)에 운용자가 바로 알 수 있는 문구를 둔다: "높은 면 작업은 아직 배치 실행에서만 됩니다"(총괄 2026-12-03).

## 3. 높이의 출처 (1 단계)

1. **장면 파일**(`riibotics_isaac_scene_v1`): 선택 필드 `supports: [{name, x, y, yaw, length, width, top_m}]`(Isaac 충돌 상자, 계획기 지도 밖)와 미션의 `surfaces: {pick_support, drop_support}`(받침 이름, 없으면 바닥). 높이는 받침의 `top_m` 에서만 온다 — 작업에 숫자를 따로 적지 않으므로 등록값과 물리 받침이 어긋날 수 없다. 둘 다 없으면 옛 파일의 바이트·해시는 그대로다. 정적 팔레트(`pallets[]`)에 선택 `z_m`.
2. **동결**: 러너가 장면에서 받침 이름과 높이를 풀어 코어에 넘기고, 코어는 그 값으로 `LiftPlan` 을 만들어 미션에 동결한다. 실패하면 Isaac 을 띄우기 전에 거부한다. `LiftPlan`(frozen dataclass, `mission/lift_plan.py`, 기록에는 `record_omit_default`) 필드 — 실차-전체-파이프라인 P6a–c 와 맞춘 이름(2026-12-03):
   - 입력: `pick_surface_m`, `pick_source`, `drop_surface_m`, `drop_source`(1 단계 출처는 `scene_support:<name>` 또는 `floor`), `shape`, `load_kg`.
   - 계산된 목표(실측 기준, 명령은 `+ sag`): `insert_m`(집기 진입·삽입), `carry_m`(들기·운반·하역 진입, 명령값), `drop_m`(하역 놓기·빼기), `empty_return_m` = 0(빈 포크 복귀 = 승강 원점), `sag_empty_m`, `sag_loaded_m`, `rise_pick_m`, `rise_drop_m`.
   - 실차 대조 자리(1 단계는 비워 둠): `c11_evidence_id: str | None`, `stroke_measured_m: float | None` — 첫 ARM 전에 대조한다.
   - 거부 이유: `surface_too_high`(들림 여유 부족), `lift_target_exceeds_stroke`(목표 > 승강 행정 − 여유), `surface_invalid`, `surface_unsupported_real`; PR C 의 `lift_target_outside_c11`(C11 승인 범위 밖), `lift_evidence_stale`(판정 중 승강·정지 증거가 깨짐 → 열린 판정·빼기 허가 취소).
3. **수직 증거는 수평 자세와 같은 출처** (Codex 3·4차): 지금 바닥 작업도 포켓 수직 경계를 재지 않는다 — "팔레트는 높이 0 의 바닥에 바로 놓였다" 는 알려진 받침에 기댄다(`pocket_detector` 의 출력 z 는 prior 에서 복사, `pocket_detector.py` 542·756). 높은 면 작업은 그 받침을 장면의 받침 높이로 바꿀 뿐 새 측정을 주장하지 않는다. 팔레트가 그 받침 위에 있다는 증거만 자세와 같은 출처에서 요구한다:
   - 자세가 **원거리 인식**(slam)에서 오면: `instance_fit` 이 앞면 모양을 맞춰 낸 **최종 채택한 면·형상 가설의 받침 보정 전 배치 높이**(앞면 점 높이 2 백분위에서 시작, 5 mm 칸 `bin_m`). `visible` 이면 관측 받침으로 다시 맞추고, 그 뒤 **다른 면을 고를 수 있으며**(`instance_fit.py` 882, 회귀 `test_instance_fit.py` 296), 원거리 추적이 융합에서 다시 바꾼다(`candidate_tracking.py` 744). 그래서 첫 패스 1 위의 값이 아니라 **보정 전 결과를 면·가설별로 보존하고 최종 채택 가설의 것**을 쓴다(Codex 6차 3). 넘기는 것은 그 가설의 원시 앞면 기준점 `(x, y, z)`(`placement_raw_ref_m`, 받침 보정·융합 전)과 그 캡처의 3D 자세다. 지금 원거리 브리지는 캡처 자세를 평면 값으로 넘기므로(`run_transport.py` 7380) 롤·피치를 중력 방향에서 따로 넘긴다(Isaac: 캡처 시점 차체 자세의 롤·피치, 실차: D435i IMU 가속도 — 위치추정 참값이 아니라 차에서 관측되는 기울기). 받침 상면 평면을 같은 시점·좌표계로 옮겨 **기준점의 `(x, y)` 에서** 높이를 비교한다. Isaac 의 롤·피치는 프레임 시각에 맞춘 **모의 IMU 입력**으로 기록한다(SLAM 의 x·y·yaw 는 그대로). 중력만으로는 `base_link` 원점이 바닥에서 얼마나 높은지 알 수 없으므로(지금 원거리 평면 변환은 z 이동 0, `far_recognition_runtime.py` 118, `perception_adapter.py` 476) z 는 **명시적 기준** — 평탄한 시험장 바닥 위 차체 원점 높이(차체 모델의 정지 높이, 기록에 값과 출처를 남김) — 을 쓰고, 기준이 없으면 `support_unverified`(Codex 7차 3). 허용 0.02 는 A2 시험(차체 피치 ±0.5° — 2.5 m 에서 약 22 mm — 와 마스크 번짐 포함)에서 잰 퍼짐으로 다시 정하되 0.03 을 넘기지 않는다. 이 대조는 **높은 면이 하나라도 있는 미션(pick > 0 또는 drop > 0)의 공통 삽입 진입점 — 접근 도착(`arrive` approach 분기), 서서 올림·삽입 전 —** 에서 채택 대상과 함께 확인한다 — 바닥 → 랙(`pick` 0)도 집는 팔레트가 바닥(0)에 있는지 본다(Codex 5차 4). **근접 재캡처의 증거 승계**(Codex 6차 2·7차 1–2): 근접 캡처는 별도 탐지로 `planning_pickup` 을 다시 쓴다(`core.py` 4199). SLAM 실행은 `NEAR` 와 무관하게 첫 원거리 관측 뒤 근접 관측을 설치하고(`core.py` 4355), 예상 위치 제한은 `--near-capture-expected on` 일 때만 걸린다(`riib_scene.sbatch` 595, `core.py` 5818). 그래서 **높은 SLAM 미션은 `--near-capture-expected on` 을 사전 조건으로 둔다**(아니면 Isaac 전 거부, 7 절) — 예상 위치 검사 없이 근접 자세를 채택하는 경로가 없다. 증거는 원거리에서 승인된 대상에 묶인다(**원거리 기준 자세를 따로 고정**하고, 두 번째 근접 재캡처도 이 최초 기준에 대조). 고정은 지도 좌표 숫자가 아니라 **관측 당시 `odom` 좌표와 그 오도메트리 세대**로 한다 — 원거리 관측과 근접 관측 사이에도 SLAM 보정이 계속 적용되므로(`core.py` 4355·5755, `slam_pose.py` 244) 지도 좌표로 고정하면 같은 팔레트가 보정 변화만으로 0.20 m·15° 판정을 달리 받는다. 근접 후보도 `odom` 으로 옮겨 비교하고, **근접 검출의 첫 필터부터** 이 기준을 쓴다: 높은 미션에서는 `_near_expected_site()`(`core.py` 4990, 지금은 지도 좌표에 저장된 `planning_pickup` 을 현재 제어 자세로 변환)가 아니라 고정한 원거리 `odom` 자세를 근접 캡처 시점의 `base_link` 로 옮겨 첫 `ExpectedSite` 의 중심으로 쓴다 — 그렇지 않으면 지도 보정만 0.16 m 바뀌어도 같은 팔레트가 0.15 m 채택 필터(`core.py` 5818, `pocket_detector.py` 974)에서 `no_expected_candidate` 로 버려진다(Codex 9차 1). 0.15 m 채택·0.20 m 유일성 반경은 그대로, 오도메트리 연속성이 끊기면(세대 변경·리셋) 증거를 폐기한다(`support_unverified`, Codex 8차 3). 채택은 지금 규칙 그대로(`NEAR=on` 기본의 `waive` 는 첫 호출부터 0.15 m·15°, `core.py` 4999·5822)이고, **유일성은 별도로** 판정한다: 검출기가 돌려주는 전체 후보 기록(`pocket_detector.py` 960 — 팔레트가 아니라 평면별 포켓 패턴 행)을 같은 앞면 평면·중심 간격 ≤ 0.05 m·축 차 ≤ 15° 로 묶어 대상 가설로 만들고, 원거리 기준 자세에서 0.20 m·15° 안에 대상 가설이 **정확히 하나**이고 그것이 채택된 후보일 때만 근접 자세로 갱신하면서 증거를 유지한다 — 자세 보정은 증거를 잃지 않는다. 0.20 m 안 가설이 둘 이상이면(예: 0.12 m 와 0.18 m) 승계하지 않고 `support_unverified` 로 삽입 전에 멈춘다(채택 0 은 지금의 근접 실패 경로). 밑판 검사의 완화 경로는 높은 미션에서 사전 거부(7 절)라 겹치지 않는다. 팔레트 중심 간격은 물리적으로 반 폭 합(EPAL 6 ≥ 0.24 m 의 두 배) 이상이라 구역 반경 0.20 m 안에 이웃만 홀로 드는 경우는 원거리 오차가 그만큼 클 때뿐이고, 그 경우는 지금 바닥 근접 캡처와 같은 위험이다. 시험: 같은 팔레트 자세 보정(유지), 같은 앞면의 중복 패턴 여러 행(유지 — 한 가설), 0.15 m 안 하나·0.20 m 안 둘(거부), 두 번째 재캡처가 첫 근접이 아니라 원거리 기준에 대조되는지, 같은 팔레트에서 원거리–근접 사이 SLAM 보정만 바꾼 회귀(0.16 m 포함 — **검출 채택과 증거 승계 모두** 통과), 오도메트리 세대 변경(폐기), `--near-capture-expected off` 높은 SLAM 의 사전 거부. 인식 자세를 쓰는 높은 배치는 `--recognition far` 가 사전 조건이다(러너 기본은 `off`, `run_transport.py` 1049). 바닥만인 미션은 이 대조를 하지 않는다(재생 동등성). `support_state` 가 `uncertain` 이면 `support_unverified`, 어긋나면 `support_mismatch` 로 접근 도착 때(서서 올림·삽입 전) 멈춘다. `visible`·`coplanar`·`physical_edge` 는 모두 받는다 — 0.10 m 후퇴 받침은 `physical_edge` 로 읽히기 쉽고(Codex 4차 1), 그 상태에서도 배치 높이는 앞면 모양에서 나온다. 0.02 는 **어느 면인지**(0 인지 0.14 인지)를 가르는 값이다.
   - 자세가 **참값**(truth 모드)에서 오면 참값 받침 높이를 쓴다.
   - 근접 재캡처(NEAR=on)는 높이 띠를 받침만큼 올려 포켓 열을 찾을 뿐이고 수직 증거로 쓰지 않는다.
   - **남는 위험(바닥과 같음)**: 팔레트가 받침 위의 얇은 물체(예: 10 mm)에 얹혀 있으면 0.02 대조는 통과하고 EPAL 6 날 바닥이 밑판보다 4.5 mm 낮아진다(Codex 4차 2). 바닥 작업도 바닥 위 10 mm 물체에 대해 같은 결과다 — 이 위험은 높이 기능이 새로 만든 것이 아니라 지금의 "알려진 받침에 바로 놓임" 가정이다. 이 계획은 그것을 없애지 않고 그대로 적는다. 포켓 수직 경계를 재는 근접 측정은 2 단계 이후의 별도 인식 작업이다.
   - 시험: 받침 0.10 m 후퇴 장면의 명목 관측 후보와 오차를 준 후보(차체 피치 ±0.5°, 차체 원점 z ±5 mm, 받침 보정 뒤 채택 면 전환)의 합성 깊이에서 **기준점 `placement_raw_ref_m` 과 변환한 받침 평면 사이의 수직 잔차**(기준점 z 자체가 아니라)와 `support_state` 분포를 먼저 본다(A2 의 첫 시험; Codex 의 읽기 전용 합성 확인은 이상적 마스크 축상 후보 넷 모두 `physical_edge`, 0.1368–0.1425 m, 팔레트만 10 mm 올리면 0.1488, 30 mm 면 0.1699). prior 는 두고 실제 높이만 바꾼 팔레트가 `support_mismatch` 를 내는지.
4. **배치 실행**: 계획 거부·조합 거부(7 절)는 Isaac 을 띄우기 전에 멈춘다.
5. **수동 승강 한계는 바꾸지 않는다**: Isaac 라이브는 URDF 0.28, 그 밖은 `ArbiterConfig.lift_limit_m` 그대로. 자동 미션의 끝 여유 `e` 는 `LiftPlan` 안의 값이다.
6. **미션 소유 상태**: `LiftPlan`, 서서 올림·정리 래치는 미션 소유로 두고 종료에서 초기화한다(`MissionBaseline`, `baseline.py` 107). 새 이유 단어(`surface_too_high`·`surface_invalid`·`surface_unsupported:*`·`support_mismatch`·`support_unverified`·`raise_timeout`·`lower_timeout`·`lift_timeout`)를 `failures.py` 에 등록한다.

### 3.7 2 단계 (라이브·콘솔)

총괄 결정(2026-12-03): 나중이 아니라 **1 단계 PR 이 머지되는 즉시** 2 단계 계획을 시작한다. 실차 운용은 라이브 경로라서 2 단계가 끝나야 실차에서 높은 면 작업이 된다 — 사용자가 원한 상태가 그것이다. 의존 방향: **1 단계(A1·A2·C, 바닥 면)는 실차-전체-파이프라인 P6a 의 선행**이고, 실차-전체-파이프라인 P6a–c 뒤에 오는 것은 **0 아닌 면 작업(2 단계, 높은 하역 면)만**이다(거꾸로 걸면 순환). Codex 2–4차가 이미 짚은 요구를 그대로 넘긴다:

- 대상 목록 `TargetsBook` 의 팔레트 받침·하역지 받침(id·높이), 하역 결과의 안착 높이 승계, revision.
- 콘솔 "놓는 면(cm)" 칸 = 새 요청 `targets_edit`(권한·중복 방지·기대 revision·ACK), 제출 보류는 `revision ≥ r` 이고 그 대상의 승인값이 같을 때 풀기(Codex 4차 8), `_submit` 경계의 물리 대조·동결, 실차 패널 편집 끔.
- 라이브 취소·STOP·재무장·복구 중 STOP 각각에서 정리 명령을 누가 언제 내는가(Codex 4차 5), 정리 미완료를 재제출·텔레옵·SLAM 해제를 막는 세션 상태로(4차 4), 운반 중 취소는 높이 유지·`recovery_required`(4차 6), 포크 상태별 취소 표, scene 적재 재등록.
- 라이브의 자세 출처: 기본 런처는 `--use-perception --planning-target perception` 이라 등록 자세가 아니라 깊이 검출 자세를 채택한다(Codex 4차 3) — 그 경로의 받침 증거.
- 라이브 스모크.
- **승강 원점 어긋남 검출(별도 PR 항목, 담당 컨베이어-시나리오, 착수 시기는 총괄)**: 사용자 결정(2026-12-03, 콘솔-실차자율 경유)으로 승강 자동 호밍은 남는 위험 — 전류를 먹는 걸림이 바닥 위상·전류 문턱·백오프 풀림을 모두 만족하면 원점이 그만큼 높게 잡힌다(안 A) — 을 받아들이고 운용을 연다. 그 후속 완화로, 바닥에 놓인 팔레트를 집을 때(집는 면 0) 카메라가 잰 포켓 높이와 `lift_m`(L3 의 `lift_reading`)을 대조해 원점 어긋남(대략 한 바퀴 높이 단위)을 검출하면 미션을 멈추고 재호밍을 요구한다. 실차 카메라 입력 경로는 실차-전체-파이프라인과 맞춘다. 대조 허용치는 한 바퀴 높이와 깊이 포켓 높이 오차로 정하고, 이 항목의 계획에서 원자료로 계산한다.

## 4. 시험 장면

### 4.1 `conveyor_raised` (리보틱스 ②)

- 원래 `conveyor` 는 회귀용으로 그대로 둔다. 새 장면은 같은 배치에 면 0.13 m(2.2 상한 0.1355 를 cm 로 내림). 승강: 삽입·내림 실측 0.13, 운반 0.27(포크 중심 0.31), 들림 여유 0.0704 m. 0.521 축척으로 실물 약 0.25 m.
- 계획기 지도(props)는 지금 `conveyor` 처럼 팔레트 칸 + 옆 0.25 m · 뒤 0.25 m 를 비워 둔다(총괄 결정). Isaac 에는 `supports` 로 0.13 m 받침을 둔다. **받침 앞면은 팔레트 앞면보다 0.10 m 안쪽**(팔레트가 0.10 m 내밀림)이다: 고정 마스트(앞끝 x 0.566, 아래끝 z 0.05)는 팔레트 앞면 약 0.04 m 앞에서 멈추므로, 집기 오차 ±0.04 와 하역 오차 0.08 을 넣어도 마스트–받침 간격이 0.02 m 이상 남는다(1판의 앞면 맞춤은 1.4 cm 까지 줄었다 — agy). 내밀림 0.18 m 까지도 무게중심(앞면에서 0.31 m)이 받침 위다.
- **계획기가 칸 안으로 차체를 보내지 않는 근거**(문서에 남길 한 줄): 접근·삽입·빼기 직선이 팔레트 축에 고정되고 캐리지 삽입 한계에서 멈추므로 차체 앞(캐리지 앞, 뒤차축에서 0.944 m)은 받침 앞면 0.10 + 0.016 m 앞에 선다. 이동 구간은 단위 시험으로 본다: CPU 계획(`plan_scene`)의 모든 자세에서 차체 직사각형(뒤끝 ~ 0.944 m, 반폭 0.315)이 받침과 겹치지 않고, **승강 0 인 구간(관측·접근·정리 뒤·복귀)에서는 포크 끝(1.29 m)까지** 받침과 겹치지 않는다.
- 실행 검사: 러너의 차체–장애물 검사에 `supports` 를 **차체 사각형에만** 더하고(계획기·저상 가드에는 넣지 않는다), Isaac 에서 받침 prim 의 PhysX 접촉을 기록해 팔레트 말고 차 링크(차체·마스트·캐리지·포크)와의 접촉을 결과 `support_contacts` 로 남긴다. 합격은 0 건.
- 받침 0.13 m 는 LiDAR 평면(1.05 m) 아래 — SLAM 지도에 없다. 받침 색은 팔레트와 다르게 둔다(제안기 마스크 번짐 위험, 8 절).
- 하역지 링은 `drop + 0.006` 에 그린다.

### 4.2 `aisle_rack_level` (선반 높은 칸)

- `aisle_rack` 사본에서 하역 칸 하나에 높이 0.13 m 의 **통판 받침**(선반 데크)을 둔다(앞·뒤 빔 두 개 대신: 하역 오차 0.08 안에서 지지 치수를 따로 증명할 필요가 없다). 받침 앞면은 하역 목표 팔레트 앞면보다 0.10 m 안쪽, 뒤는 칸 끝까지. 집기 바닥(면 0), 놓기 0.13 — 한 미션에서 두 높이를 다 지난다.
- 런처 기본값은 `aisle_rack` 이름에만 붙으므로(KEEPOUT 0.15, SHORT_CUSP_ARC 0.6,1.0) 이 장면은 **두 값을 명시해** 돌리고 결과에 그렇게 적는다. 허용 목록에 넣지는 않는다(짝 비교 없이 승격하지 않는 규칙).
- 장면 하나 더(선택): `conveyor_raised` 를 거꾸로(높은 면 → 바닥) 하는 미션은 4.1 장면의 B → 바닥 하역지로 단위·Isaac 각 1 회.

## 5. 실차 (PR C — 이번에는 바닥 작업과 환산까지)

- **`config/real/vehicle.yaml` 의 `lift` 절과 헤더 매크로는 '콘솔-실차자율' 의 PR L1 이 만든다**(그 세션과 합의 2026-12-03, 계획 `2026-12-03-lift-multiturn-homing.md`): `lift.turns_per_m`, `lift.count_sign`(+1 = 올라갈 때 카운트 증가), `lift.travel_m`(min, max), `lift.max_motor_rps`, `lift.calibration_id`(문자열, 측정 전 null), 모두 `measured: false`. 헤더는 `FW_LIFT_COUNTS_PER_M` 등. PR C 는 같은 절을 읽기만 한다. 하드웨어 날 측정 칸: 바닥(원점)과 최고에서의 누적 카운트와 줄자 cm, 중간 두 점(선형성).
- 호스트 환산 모듈 하나(PR C): 입력은 STATE v4 꼬리의 **다회전 누적 카운트 `lift_count` + 호밍 원점 `lift_origin_count`**(i32 모듈러, 차는 32비트 부호 차), `lift_m = (count − origin) × count_sign / (4096 × turns_per_m)` 과 그 역(총괄 2026-12-03). `lift_status` 비트(lift-multiturn 15판 2 절): 0 homed, 1 count_valid, 2 count_tentative, 3 current_fresh, 4 homing, 5 current_limited, 6–7 마지막 상실 원인. 잠정 구간은 비트가 아니라 STATE 꼬리의 **누적 계수 `lift_zero_frames`**(u16 모듈러, 부팅 뒤 잠정으로 센 0x0000 프레임 수, 틱마다 ≤ 1, 부팅 때만 0)로 온다 — 같은 부팅 두 STATE 의 부호 없는 차로 읽으므로 STATE 가 빠져도 사이 구간이 남는다(인접 STATE 간격 65 s 초과면 차를 믿지 않음). STATE v4 107 B(꼬리에 `lift_peak_step` u16, `vehicle_calibration` u32, `state_slot` u16 = **예정 보고 주기 번호**(송신 성공과 무관하고 틱 정체로 건너뛴 주기도 셈), `lift_interval_max_us`), v5 **122 B**(v4 꼬리 뒤 `home_run_id` u16·`home_result` u8·`origin_gen` u8·`home_t_off_us` u64·`lift_stop_seq` u16·`lift_stop_state` u8; 코덱은 길이가 다른 프레임을 거부한다, `messages.py` 674) — lift-multiturn 15판. **단위**: DRIVE/STATE 의 `lift_m` 은 미터(L2 부터 원점 기준, 위 +)이고 카운트↔미터 환산은 보드 안에서만 한다 — 아래 호스트 환산은 대조용이다. (STATE.flags bit2 의 옛 `zero_seen`(zero-first)과 이름이 겹치므로 이 계획은 그 이름을 쓰지 않는다.) 호스트는 **homed·count_valid 이고 count_tentative·homing 이 꺼져 있고, 앞 읽기 뒤 `lift_zero_frames` 차가 0 이며, 같은 부팅 인접 STATE 의 `state_slot` 차가 1 이고 `mcu_time_us` 차가 0 초과 15 ms(1.5 × 10 ms 주기) 이하일 때만** 유한값으로 본다(펌웨어 `lift_m` 은 tentative 에서도 유한일 수 있으나 호스트는 무효; current_limited 는 값은 유효, 판정 기록에 남김). 더한 무효 조건: 오래된 판독 — **취득 나이**(수신 뒤 경과 + 표본별 지연 상한)가 0.05 s 를 넘거나 지연 상한이 없으면 무효(수신 경과만 보면 링크에 밀렸다 한꺼번에 온 프레임이 통과한다, lift-multiturn 15판 4 절), 같은 부팅의 앞 읽기 없음(재부팅 첫 STATE), 보드 승강 결함인데 값이 유한. 원점은 별도 메시지가 아니라 L2 의 펌웨어 호밍 실행이 확정하고 STATE v5 에 `origin_gen`(u8)이 붙는다 — **`lift_epoch` 또는 `origin_gen` 이 미션 중 바뀌면** 그 미션의 승강 판정 무효(`lift_evidence_stale`). L1(v4 필드, **다회전은 관측만** — 제어·범위·`STATE.lift_m` 은 지금 abs_axis 그대로, homed 늘 0) → L2(v5 호밍·`origin_gen`) → L3(운용 연결) 순서다. 그래서 PR C 환산은 **L2(v5) 뒤에야 유한값**을 낸다(L1 뒤에는 계약 벡터로 단위 검증만), `origin_gen` 검사는 v5 를 고른 세션에서만 켠다. 운용 경로가 쓰려면 펌웨어 다회전 누적, 부팅별 호밍 유효(`not_homed` 아님), 보드 위치·속도 한계, 보정 ID 일치가 모두 있어야 한다. **지금 경로(유한 `lift_m` + fault 플래그, `real_run.py` 1177)는 세션 시작 때 확인한 옛 보드 구성(STATE v4 꼬리 없음)에만 쓴다** — v4 를 고른 세션에서 원점·카운트·epoch·보정 검증이 깨지면 승강 증거를 바로 무효로 하고, 그 미션은 옛 값으로 돌아가지 않는다(Codex 3차 8).
- 보드 헤더의 승강 축 연동은 PR C 에 넣지 않는다: 지금 `abs_axis_config_valid` 가 반 바퀴 미만을 요구해 다회전 값을 넣으면 부팅 검사가 깨진다(agy). L1 에서 펌웨어와 같이 간다.
- C11: 한 높이가 아니라 **승인 범위**(높이 상한·하중·보정 ID·펌웨어 빌드에 묶임)로 바꾼다. 보정 ID 는 보드 보정 ID 해시(`vehicle.yaml lift` 절이 들어감) + `lift.calibration_id` 다. 범위는 C11 기록의 하중 유지 시험 높이와 STOP 시험에서 나온다. 미션의 `carry` 가 범위 밖이면 `lift_target_outside_c11`. 판정 중 승강·정지 증거가 깨지면 `lift_evidence_stale` 로 열린 판정·빼기 허가를 취소한다.
- **영점과 단위**(독립 검토 6, L2·L3·C11 쪽 — 콘솔-실차자율에 넘김): 호밍 영점이 바닥 삽입 영점과 같은 자세라는 것은 측정 전 가정이다(벤치 호밍은 하강 속도·전류로 끝단을 판별해 장애물·하중 걸림도 같은 신호를 낸다, `bench_home.py`). C11 에 무부하·하강 경로 확보, 반복 호밍 뒤 실제 날 바닥 높이와 영점 반복 오차, 실측 상승 방향을 기록하고, `DRIVE.lift_m` 은 미터 단위·보드 안 역환산 책임을 L1/L2 계약에 적는다. 마지막 승인은 같은 보정값·이미지로 왕복 명령을 대조한다. 시험: 오래된 STATE, 재부팅 직후 첫 STATE, 보드 lift fault 와 유한 환산값이 같이 온 경우.
- **실차의 높은 면 작업(pick 또는 drop > 0)은 이번에 거부한다**(`surface_unsupported_real`): 실차 자율은 D5 포켓 검사가 필수인데(`real_autonomy.py` 455) D5 가 아직 면 기준이 아니고, 다회전 계측·S9a(높은 운반 전복)도 없다.
- **승강 유효성 판정은 하나, 우회 불가**(Codex 8차 1 — P1): PR C 가 판정 함수 하나 `lift_reading(state, prev, calibration: CalibrationEvidence, acquisition_age_s: float | None) -> LiftReading`(`src/forklift_core/plant/lift_reading.py`, 서명은 lift-multiturn 15판 4 절; `acquisition_age_s` 가 None 이거나 0.05 s 초과면 무효)를 낸다. `prev` 로 `lift_zero_frames` 차·누락을 판정하고, 결과는 유한 `lift_m` 또는 무효+이유다. **보정 대조는 두 쪽**(Codex 11차 1·12차 1): STATE 는 **보드가 보고한 ID** — v4 꼬리 끝 `vehicle_calibration`(u32, 이미지에 구운 `FW_VEHICLE_CALIBRATION_ID_U32` = 차량 헤더 `calibration_id`(lift 절 포함 해시)의 앞 8 hex, 한 부팅 동안 같은 값) — 를, 조립은 **대조할 기준 ID** `CalibrationEvidence(calibration_u32: int, calibration_id: str, source: "c12" | "hil_image")`(L3 와 같은 세 필드 타입, lift-multiturn 15판 4 절; `calibration_id` 는 대조를 마친 전체 ID, `calibration_u32` 는 그 앞 8 hex) 를 준다. 기준은 실행에 실제로 로드한 호스트 설정과 묶여야 만들어진다: 실차는 C12 가 `firmware_vehicle_calibration_id` 와 로드한 `prep.vehicle.calibration_id` 를 대조한 뒤(`real_preconditions.py` 322, `real_run.py` 1132) 그 앞 8 hex, HIL 은 빌드 메타데이터 `<model>.build.json`(모델 SHA-256 + 전체 보정 ID)의 SHA 가 실행기 기록(`tools/real_autonomy.py` 919)과 같고 그 **전체** 보정 ID 가 로드한 `prep.vehicle.calibration_id` 와 같을 때만(`--hil-model` 과 `--vehicle` 은 독립 입력이라, 864·907) 그 앞 8 hex — 둘 다 `real_run.py` 1024 의 REAL/HIL 조립 분기에서. 유한 조건에 `state.vehicle_calibration == calibration.calibration_u32` 를 넣는다. 기준을 못 만들거나(증거 없음·이미지와 설정 불일치) STATE 의 ID 가 다르면 무효(`lift_calibration_unverified`) — HIL 에서도 우회하지 않는다. 시험: 증거 없음, STATE ID 다름, HIL 이미지 A + 설정 B, 메타데이터 없음·SHA 불일치 → 거부. **판독이 무효가 되면 진행 중 승강 이동은 DRIVE flags bit1(0x02) `lift_stop` 으로 멈춘다**(lift-multiturn 15판, 옛 `lift_freeze` 대체): 보드가 목표·기준·PI 를 자기 실측 위치로 맞춰 그 자리를 유지하고, 그 프레임은 바퀴 0·`lift_m` 0.0 이어야 하며 `lift_hold` 와 동시·예약 비트는 `bad_value` 다. 최종 송신 관문의 예외로 보내고 **적용을 확인한다**: 같은 `boot_id`·`arm_gen` 의 STATE 에서 `lift_stop_state` = 2 이고 `lift_stop_seq` = 보낸 정지 프레임의 헤더 `seq`(둘 다 ARM 과 래치 해제 때 0; `last_rx_seq`·`reject_reason` 은 확인에 쓰지 않는다). 적용되지 않거나 보낼 수 없으면 DISARM, 적용 뒤 다음 승강 위치 목표는 유효 판독 연속 3 회 뒤에만 낸다. 시험: 다른 `arm_gen`·다른 `seq` 의 `lift_stop_state` = 2 는 확인이 아님, 122 B 가 아닌 v5 프레임 거부, 취득 나이 None·0.05 s 초과. `keep`(`LIFT_HOLD`)은 보드가 이미 받은 `lift_target` 을 보존해 그 목표까지 램프를 계속하므로 멈춤이 아니다(`drive.c` 1847·2497, 독립 검토 1). 포트의 출력 분류 `_movable()`(`port.py` 121)도 원시 `STATE.lift_m` 대신 `lift_reading` 결과를 읽고, 원시 `lift_m` 직접 읽기가 없음을 grep 시험으로 고정한다. HIL: 보드가 상승 목표를 받은 뒤 잠정 STATE 가 들어올 때 실제 출력과 이동이 멈추는지. L3 의 공용 측정 경로(`RealPlantPort.sample()`)는 자기 사본이 아니라 이 함수를 부른다(L3 계획 4 절도 같은 함수·같은 누적 계수 규칙을 적었다). 무효는 **수신한 STATE 마다** 기록해 같은 읽기의 다음 정상 프레임이 가리지 못하게 한다(무효가 하나라도 있었던 읽기는 무효, 정상 판정은 새 읽기 창에서 다시 시작). 제출·채택·자율 ARM·최종 출력과 정지·유지 경로(`_measured_lift`·`_hold_sample` → `control_stop`·`hold_frame`, `real_loop.py` 1500·1509·2828) 모두가 이 결과를 읽는다 — 지금처럼 유한한 원시 `STATE.lift_m` 으로 위치 목표를 만드는 길을 남기지 않는다. 무효면 대기 중인 승강 위치 목표를 버리고 L3 의 `keep`·DISARM 규칙을 따른다. 준비 검사의 `measurement` 우회(`real_autonomy.py` 637)는 이 판정에 걸리지 않는다. **보고 연속성**(Codex 9차 2): 잠정 구간 표시가 한 STATE 에만 실리면 그 STATE 가 빠질 때 구간이 사라진다(100 Hz 에서 한 장 빠져도 50 ms 신선도 검사는 통과, `mcu_host.py` 431). 그래서 (가) 잠정 구간은 누적 계수 `lift_zero_frames` 의 차로 읽고(위), (나) 연속 승강 증거(정지 창·도달·판정 창)는 **보드 시각 연속성**도 본다 — 헤더 `seq` 는 보드 송신 큐 적재가 실패하면 오르지 않고 밀린 보고는 건너뛰므로(`firmware/core/src/app.c` 70·177) 누락의 근거가 못 된다(Codex 10차 1). 계약(lift-multiturn 15판): 같은 부팅 인접 STATE 의 `state_slot` 차 ≠ 1(예정 보고 주기 번호 — 송신 성공과 무관하고 건너뛴 주기도 셈) 또는 `mcu_time_us` 차가 0 이하이거나 15 ms 초과(벤치의 간격 검사와 같은 꼴, `bench_session.py` 398)면 누락 — 진행 중인 판정 창을 취소하고, 같은 읽기에 정상 프레임이 뒤따라도 단절을 유지하며, 새로 받은 정상 표본부터 다시 세운다. 빈 읽기는 새 표본이 아니므로 창을 진행시키지 않고, 무효 뒤 빈 읽기는 무효를 유지한다. HIL(L3 완료 조건에도 있음): 유한 `lift_m` 에 `count_tentative` 가 붙은 프레임과 직후 정상 프레임, 잠정 프레임이 든 STATE 누락(전송 중 유실), **보드 송신 큐 실패 주입**, 무효 직후 빈 읽기.
- **완료 조건은 셋으로 나눈다**(Codex 8차 2): ① PR C — L1 이후 환산·판정 단위 검증(계약 벡터; 유한값은 L2 뒤라 비활성 경로). ② v5 S10-A 통합 HIL(집기·들기, 바닥) — L2 호밍·L3 운용 연결 뒤, PR C 와 별도 완료 조건; 기록에 실제 계약 버전과 C11 보정 ID. ③ 옛 보드 회귀 — 호환 호스트·펌웨어 짝을 고정해 지금 경로(유한 `lift_m` + fault). L1 의 v4 이미지는 다회전을 관측만 하고 `homed=0` 만 내므로 새 경로로는 S10-A 를 못 하고, 디코더가 헤더 버전·길이를 엄격히 보므로(`messages.py` 648) 버전은 세션 시작의 계약 선택으로만 정한다.
- 바닥 S10-A HIL(②)의 범위는 집기·들기까지다. 그 HIL 은 승강 속도 설정 충돌(아래)이 풀린 승인 설정에 의존하므로, 그 설정(또는 그것을 고치는 선행 PR)을 완료 조건에 적는다. 실차 운반·내림·빼기·하역은 그 실행 경로가 연결된 뒤 따로 검증한다.
- `autonomy.yaml` 승강 속도 0.06 m/s 가 보드 0.02 m/s·C11 속도 검사와 어긋난다 → 실차-전체-파이프라인 P5 가 받음(S4 실측 전 0.02, 먼저 머지되는 쪽이 고치고 겹치면 그쪽이 뺀다). v5 S10-A 통합 HIL(②)은 0.02 기준.

## 6. PR 나누기와 순서

### 6.1 PR

| PR | 내용 | 검증 |
|---|---|---|
| A1 코어 | `mission/lift_plan.py`(2.2, 형상·하중 입력) · 코어: 단계 목표(명령·실측), `raise_pick`·높은 `settle`(정지 창·스윕 여유·STOP 유지·SLAM 해제 순서), 시간·한계, 면 기준 판정, 빼기 허가(3D 상자 검사 훅), 높은 면 실패 = 높이 유지·`recovery_required`(2.5), D7 유지, 라이브 높은 면 거부, 미션 소유 상태·이유 단어 등록 · `delivery_verdict(support_z_m, 기울기)` | 단위 시험 먼저, 재생 게이트 29/29, ws1 전체 pytest 1 회 |
| A2 러너·인식·장면 | 장면 `supports`·`surfaces`·정적 팔레트 z · 러너: 동결 높이 입력(`options.lift_plan`, 기록 dataclass 필드는 `record_omit_default` — 코어는 A1 에서 `getattr(options, "lift_plan", None)` 으로만 읽는다), `raise_pick_wait` 호출(follower 미호출), 코어 훅(`stand_sample`·`tips_outside_face_m`·`surface_evidence`·`insert_sweep_clearance_m`·`fork_pocket_clearance_m`·`pallet_tilt_rad`·`fork_load_state`), 높은 면 종료 경계(`raised_end.hold_command_m` None 이면 시뮬레이션 정지), 계획·조합 거부(Isaac 전), 받침 위 생성, 안착·낙하 검사 면 기준, 원거리 참값 z, 차체–받침 검사, 받침 접촉 기록, 운반 기울기 기록, 하역지 링 · 인식: `fork_fit(lift_m=)`, 가설별 보정 전 기준점 `placement_raw_ref_m`·캡처 3D 자세·`support_state` 를 작업 관측까지 전달(근접 승계 규칙 포함)·`support_mismatch`·`support_unverified`, `pocket_detector(support_z_m=)`(띠 이동만) · 운반 중 포크–팔레트 상대 z · 장면 `conveyor_raised`·`aisle_rack_level` | 단위 시험 먼저(높이별 합성 깊이 검출, 계획 자세 겹침), 재생 게이트, 전체 pytest, Isaac(7 절 1·2) |
| (2 단계) 라이브·콘솔 | 3.7 — 1 단계 결과 뒤 별도 계획 | — |
| (2 단계) 승강 원점 어긋남 검출 | 3.7 끝 항목 — 바닥 집기에서 깊이 포켓 높이 ↔ `lift_reading` 대조, 어긋나면 정지·재호밍 요구 | 착수 시기는 총괄 |
| C 실차 환산 | 호스트 환산(L1 의 `vehicle.yaml lift` 절을 읽음, L1 머지 전 비활성) · `lift_reading` 단일 판정·보고 연속성 · C11 승인 범위 · 실차 높은 면 거부 | **PR C 완료 = 단위 시험·전체 pytest** — L1 계약 벡터(모두 `homed=0` → 원점 거부)에 더해 **호밍된 합성 `state, prev` 쌍**으로 정상 환산, 15 ms 경계(유효), 20 ms 단절(창 취소), `lift_zero_frames` 차, 보정 증거 없음·불일치를 검증(Codex 11차 2). v5 S10-A 통합 HIL 은 L2·L3 뒤 별도 완료 조건(5 절), 옛 보드 회귀는 고정 짝 |
| D 결과 문서 | `docs/validation/`, 덱 문구·영상 후보 | — |

### 6.2 시험 (먼저 쓰는 것)

- `lift_plan`: 면 0 이 지금 상수와 같은 값, 두 형상·하중별 상한, `surface_too_high`·`surface_invalid`.
- 코어: `raise_pick` 의 정지 창(보낸 바퀴 출력 0·창 평균 정지 전 승강 안 함, 창이 깨지면 다시 멈춤, follower 미호출), 명령·실측 도달 분리, 시간 한계, STOP 유지 명령(실측 + 처짐)·재개 재확인, 재관측 전 0 내림, 빼기 허가(코어는 훅 값으로: 여유 < 2 mm·NaN 거부, 0.2 s 유지; 러너 쪽 3D 상자 검사는 `tests/unit/sim/test_raised_job.py` — 이 EPAL 6 모델은 밑판이 날 사이로 지나가 승강이 낮아도 팔레트 상자에 닿지 않고(밑판 y 0·±0.35, 날 ±0.186), 걸리는 쪽은 뒤꿈치–앞면 16 mm 와 위 스트링거다: 승강 = 면에서 여유 17 mm, 날 윗면이 스트링거 1 mm 아래면 거부·3 mm 아래면 통과. 1판의 'EPAL 6 `drop − 0.011` 거부'는 이 모델에서 성립하지 않아 바꿨다), 높은 `settle` 의 `free` 확정 순서·날 끝 조건·`recovery_required`, 높은 `settle` 의 종료 분기(truth + 복귀, SLAM + 작은 점프 + 복귀, SLAM + 큰 점프 + 복귀, SLAM + 복귀 없음), 높은 면 종료 경계(충돌 예외·루프 예산 소진 주입 → 마지막 출력·종료 사유), 예약 `cancel`·`preempt`·`--estop-probe` 의 사전 거부, 높은 면 실패가 모두 높이 유지·`recovery_required` 인지(코어가 `recover_lower` 로 가려는 경우 포함), D7 중 `carry` 유지, 바닥 → 랙에서 들기 목표 = 운반 목표, 높은 작업 실패 뒤 같은 프로세스의 바닥 작업.
- 인식: 0.13 m 받침 위 EPAL 6·T11 합성 깊이에서 `fork_fit` 통과·`pocket_detector` 검출, 받침 앞면 0.10 m 후퇴에서의 `placement_raw_ref_m`·`support_state`(명목·오차 후보, 차체 피치 ±0.5°, 받침 보정 뒤 채택 면이 바뀌는 경우), 근접 승계(같은 팔레트 보정·이웃 동시·대상 바뀜), prior 는 두고 실제 높이만 바꾼 팔레트의 `support_mismatch`, 면 0 결과 불변.
- 장면: 두 장면의 계획 자세 겹침(차체, 승강 0 구간 포크 끝), 받침 내밀림, 옛 장면 바이트 불변.
- 라이브: 1 단계는 `--live` 높은 면 거부 시험 하나(나머지는 2 단계).

### 6.3 바닥 재생 동등성 규칙

재생은 호출 순서·인자 인코딩·tick 출력·최종 상태를 비교한다. 그래서: 바닥 경로의 포트 호출에 새 인자(`support_z_m=0.0` 등)를 넘기지 않는다, `require` 문구·이유 단어·출력 키를 바꾸지 않는다, 기록 dataclass 의 새 필드는 `record_omit_default`, 면 > 0 분기는 따로 둔다. A1·A2·B·C 각각 runs29 를 재생하고, runs29 가 지나지 않는 바닥 라이브 분기는 단위 회귀로 본다.

## 7. 조합 거부와 Isaac 실행

| 높은 면 작업과 같이 쓰면 | 처리 | 이유 |
|---|---|---|
| `--near-tracking` | 시작 전 거부 `surface_unsupported:near_tracking` | 지붕 추적 높이가 바닥 기준, 승강 0 카메라가 팔레트 윗면보다 낮음 |
| `--pocket-check`(D5) | 시작 전 거부 `surface_unsupported:pocket_check` | 솔리드·인증 체적·투영이 바닥 기준 |
| `--bottom-deck-check on/structure` | 시작 전 거부 `surface_unsupported:bottom_deck` | `not_on_floor` |
| 원거리 인식 배치 높이가 받침과 안 맞음·`uncertain` | 삽입 전 `support_mismatch`·`support_unverified` | 3.3 |
| 인식 자세인데 `--recognition` ≠ far | 시작 전 거부 `surface_unsupported:no_far_recognition` | 3.3 |
| SLAM 인데 `--near-capture-expected` ≠ on | 시작 전 거부 `surface_unsupported:near_unexpected` | 3.3 (Codex 7차 1) |
| 예약 `cancel`·`preempt`, `--estop-probe` | 시작 전 거부 `surface_unsupported:scheduled_commands` | 2.5 |
| `--live`·콘솔 세션 | 시작 전 거부 `surface_unsupported:live` | 2.5, 3.7 |
| 실차 | 시작 전 거부 `surface_unsupported_real` | 5 절 |
| 받침은 있는데 두 면이 모두 바닥(바닥 작업) | 시작 전 거부 `surface_unsupported:floor_job_supports` | 1 단계는 높은 작업에서만 받침을 만들고 검사한다 — 바닥 작업이면 받침 없이 지나간다 (A2a Codex 1차 P2-7) |
| 계획 하중 ≠ Isaac 팔레트 질량(설정값) | 시작 전 거부 `surface_unsupported:load_mass` | Isaac 은 팔레트만 설정 질량으로 만든다 — 다른 하중으로 동결하면 운반 목표가 실제 처짐과 어긋난다 (A2a P2-5) |
| Isaac 이 다시 읽은 장면의 받침·면이 동결 기록과 다름 | 시작 시 거부 `surface:scene_changed` | 검사 사각형과 충돌 상자가 같은 받침이어야 한다 (A2a P2-6) |
| URDF `fork_lift` 아래 링크·질량이 보정 구성과 다름 / 엔진의 그 링크 질량 합 ≠ 3.6 kg·승강 구동 ≠ 4000/400/180 | 시작 전 거부 `surface_unsupported:sag_calibration` / 적재 뒤 거부 `surface:sag_calibration` | 처짐 유효값(2.1)은 잰 구성에서만 맞는다 (A2a 처짐 P2-2) |

리보틱스 런처는 conveyor·aisle 계열에서 이미 밑판 검사 off, 근접 추적·D5 를 기본으로 쓰지 않는다. NEAR=on(근접 재캡처, `--near-capture-expected on` 포함)은 `pocket_detector` 의 띠를 받침만큼 올려 쓰고, 증거 승계는 3.3 의 유일성 규칙을 따른다. 리보틱스 높은 slam 은 NEAR=on 이 필수다.

Isaac(GPU 시간은 총괄에 물어서):

1. 스모크: `conveyor_raised`·`aisle_rack_level` MODE=truth seed 0, 영상 — 한 잡, 약 1–1.5 시간.
2. 본 실행: 두 장면 MODE=slam seed 0–2, 6 회, 모두 영상 — riib 묶음 2 잡(GPU 2, 슬롯 3) 약 1.1 시간, 또는 1 잡 약 2.2 시간.
3. 높은 면 → 바닥 1 회(truth) — 1 의 잡에 묶음.
4. 라이브 스모크는 2 단계.

판정: 완주(하역 오차 < 0.08 m, 면 위 안착, 기울기 < 2°), 들림·내림이 면 기준으로 통과, `support_contacts` 0(시작 안착 120 스텝부터 센다; 러너가 최종 판정에서 확인: 차–받침 접촉이 있으면 `recovery_required:support_contact`, 접촉 보고를 못 읽은 물리 스텝이 하나라도 있으면 `recovery_required:contacts_unreadable` — A2a P2-2, 2차 P2-3·5), 운반 중 roll·pitch 최대값 기록. 실패는 원인별로 기록한다.

## 8. 위험

- 학습 제안기의 마스크가 받침 옆면까지 번지면 배치 높이가 틀린다 → 크게 틀리면 `support_mismatch`·`support_unverified` 로 삽입 전에 멈추지만, **20 mm 대조 안의 작은 번짐은 통과할 수 있다**(Codex 5차) — 그때의 날 높이는 받침 기록에서 오므로 3.3 의 남는 위험과 같은 성격이다. slam 높은 작업이 이 때문에 멈추면 결과 문서에 원인으로 적는다. 드러나면 받침 색을 팔레트와 다르게 한 장면으로 가른다.
- 총괄 지시 5(콘솔 작업 등록의 높이 입력)는 2 단계(3.7)로 간다(총괄 승인 2026-12-03, 1 단계 머지 즉시 시작).
- 승강 0 카메라(0.27)에서 0.13 m 받침 위 EPAL 6 윗면(0.274)은 카메라 높이 위다 — 근접 재캡처의 윗판 띠가 앞면만 본다. 합성 시험으로 먼저 본다. 근접 재캡처가 높은 면에서 안 되면 `NEAR=off` 로는 대신할 수 없다(SLAM 은 그래도 예상 위치 검사 없는 근접 관측을 설치한다 — 3.3). 그때는 **높은 작업 전용으로 근접 재캡처를 실제로 생략하는 분기**(원거리 자세와 증거를 그대로 유지)를 따로 만들고 시험한 뒤 쓴다 — 그 판단은 A2 의 합성 시험 결과로 한다.
- 높은 운반(0.27)의 전복 여유는 시뮬에서만 본다(실차 S9a 이전, 실차는 거부).
- `dls08_measured` 의 포크 중심 0.040·캐리지 1.6 kg 은 추정값이다 → 시뮬 장면 가정, 실차 값은 C11 에서.

## 9. 자체 검토

### ① 원자료 재계산 (Claude, 2026-12-03)

- 날 바닥·윗면 0.0275·0.0525 는 `fork_fit.py` 24 와 `parameters.yaml`, 포켓 띠 EPAL 6 (0.022, 0.100)·T11 (0.015, 0.060) 은 형상 yaml(T11 `deck_bottom_m` 0.015 + `block_height_m` 0.045)에서 다시 읽었다(2판의 T11 0.022 는 틀림 — Codex 2차 11).
- 처짐(Isaac 유효값, 2.1): (3.70 + 4.93) × 9.81 / 3838 = 0.02206, (3.70 + 2.49) × 9.81 / 3838 = 0.01582, 3.70 × 9.81 / 3838 = 0.00946. 맞춘 실측 9.45·22.05 mm(잡 24087·24088). 옛 URDF 값(1.6 kg·4000)은 16.01·10.03·3.92 mm 였다.
- 상한: 0.27 − 0.02206 − 0.0475 − 0.065 = 0.1354(EPAL 6), 0.27 − 0.01582 − 0.0075 − 0.065 = 0.1817(T11 2.49 kg). `need(0.13)` = 0.13 + 0.0475 + 0.02206 + 0.065 = 0.2646.
- 빼기 허가 경계: EPAL 6 `lift ≥ drop − 0.0035`·`lift ≤ drop + 0.0455`, T11 `lift ≥ drop − 0.0105`·`lift ≤ drop + 0.0055`.
- 면 0: max(0.20, min(0.27, 0.20)) = 0.20. 시간 식에 0.20 을 넣으면 0.20 / 0.06 + 1.17 = 4.503 s 라 바닥은 4.5 s 상수 분기를 그대로 둔다.

### ② Codex 적대적 검토 1차 (스레드 01a23a80, 1판 대상) — 12 건

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | 시작 안착 `abs(z) < 0.005`·운반 낙하 `> 0.04` 가 바닥 기준, 하역 참값 공급 없음 | 2.4 표(받침별 안착, `pick + 0.04`), 3.7·A2 |
| 2 P1 | `fork_fit` `lift_alignment_needed`, `pocket_detector` 바닥 띠 | 3.5·6.1 A2: `fork_fit(lift_m=)`, `support_mismatch`, `pocket_detector(support_z_m=)` |
| 3 P1 | D5·근접 추적의 솔리드·인증 체적·투영·지붕 높이가 바닥 기준 | 7 절: 높은 면에서 시작 전 거부(이번 범위 밖으로 명시) |
| 4 P1 | `arrive` 의 맨 대기는 감시가 돌고 실차 램프가 되감김 | 2.3 `raise_pick`(loaded_start_wait 꼴), STOP·재개, 재관측 전 0, D7 은 `carry` 유지 |
| 5 P1 | 취소·복구가 높은 포켓에서 0 으로 내림 | 2.5 복구 면, 모르면 `recovery_required` |
| 6 P1 | 실차 환산은 펌웨어 다회전·호밍에 의존, 0.06 vs 0.02 | 5 절: 비활성 모듈, 실차 높은 면 거부, 속도 어긋남은 알림 |
| 7 P2 | 운반 높이 한 값, 형상·처짐, 0.06 여유, 빈 포크 1.6 mm | 2.2(형상·하중 입력, 0.065), 2.4(처짐 보정으로 5.5 mm), 한 값 유지 근거와 기울기 기록 |
| 8 P2 | 차체 사각형만으로 접촉 판정 불가, 받침이 실행 검사에 없음, 랙 이름 keepout | 4.1 실행 검사·PhysX 접촉, 4.2 명시값 |
| 9 P2 | 라이브 동결·생략 vs 0·revision·실차 경로 | 3.2–3.4 |
| 10 P2 | C11 최고 높이 하나로 승인 불가, HIL 범위 | 5 절 승인 범위, S10-A 까지 |
| 11 P2 | 재생 동등성 조건 | 6.3 |
| 12 P2 | 시험 범위(truth 두 장면, slam 인식, 밑판 거부, far 참값 z, 라이브 사례) | 6.2·7 절 |

### ③ 독립 검토 — agy(Gemini 4 Neon High, "적히지 않은 전제", 1판 대상) — 13 건

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | far `fork_fit` 거부 | ② 2 와 같음 |
| 2 P1 | 근접 캡처·지붕 추적 | ② 2·3 과 같음, 8 절 카메라 높이 |
| 3 P1 | D5 | 7 절 거부, 실차 D5 필수 → 5 절 실차 거부 |
| 4 P1 | 복구·일시정지·낙하·1판 8 절 D7 오류 | 2.3·2.5·2.4 |
| 5 P1 | 헤더 생성이 `abs_axis_config_valid` 를 깸, 보드 0.25 < 0.27 | 5 절: 헤더 연동은 펌웨어 PR 로 |
| 6 P1 | 4.5 s 고정 시간 | 2.2 시간 식 |
| 7 P2 | 고정 마스트 1.4 cm, 승강 0 포크 끝이 받침을 지남 | 4.1 내밀림 0.10, 승강 0 구간 포크 끝 겹침 시험, 2.4 정리 내림 |
| 8 P2 | 받침 접촉 자동 검출 없음 | 4.1 PhysX 접촉 기록 |
| 9 P2 | 0.0475·0.016 상수, 추정값 | 2.1·2.2 형상·하중 입력, 8 절 |
| 10 P2 | 운용자 높이 입력 오류 | 3.5 `support_mismatch`, 3.3 집는 면은 팔레트에서만 |
| 11 P2 | 복귀 없는 연속 미션, 적재 출발, 수동 한계 0.20 | 2.4 정리 내림, 3.6, 3.8 |
| 12 P2 | 랙 런처 허용 목록, 빔 지지, 높은 → 바닥, 실차 다점 | 4.2(명시값, 통판), 4.2 거꾸로 미션, 5 절 다점 칸 |
| 13 P3 | 하역지 링·정적 팔레트 z 0 | 4.1·3.1 |

### ④ Codex 재검토 2차 (같은 스레드, 2판 대상) — 11 건

1판 12 건 가운데 D5·근접 추적·밑판·실차 제외, 실차 환산 비활성, C11 승인 범위·S10-A 종료점은 반영됐다고 봄. 새 지적:

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | 작업별 `drop_surface_m` 이 물리 받침과 달라도 승인, 명시 0 이 받침 위 하역을 바닥 분기로 보냄 | 3.3–3.4: 칸은 하역지 기록 수정, `_submit` 에서 받침 높이와 대조·동결, 불일치 주입은 시험 전용 |
| 2 P1 | ±12 mm 내림·복구 판정이 포켓 접촉 높이를 허용 | 2.4 빼기 허가(포켓 안 수직 여유 2 mm, 0.2 s), 2.5 복구도 같은 함수 |
| 3 P1 | follower 건너뛰기만으로 바퀴 0·승강 정지가 보장되지 않음 | 2.3: 최종 바퀴 출력 0·실측 정지 뒤 승강, STOP 은 최종 승강 출력에도, 재개 재확인, 픽업 감시 유지 |
| 4 P1 | 정리 내림 "계속 뒤로" 에 경로·제한·종료가 없음 | 2.4 `lower_clear`: 기존 빼기 끝에서 두 날 끝 조건, 안 서면 `recovery_required`, 정상·복구 공용 |
| 5 P1 | `support_mismatch` 가 삽입을 막는다는 근거 없음 | 3.5: 삽입 허가는 근접 포켓 위·아래 경계 증거, 증거 없는 조합은 사전 거부, `support_mismatch` 는 대상 대조(`support_state` 별 규칙) |
| 6 P2 | 명령·실측 계약, 재개 10 mm 검사와 적재 처짐 | 2.1 명령·실측, 2.2 도달 판정 둘, 2.3 STOP 실측 스냅숏 |
| 7 P2 | `extract → transport` 높이 도달 조건 없음, `pick + 0.04` 불충분 | 2.2 들기 목표 = 운반 목표(한 값), 2.4 포크–팔레트 상대 z |
| 8 P2 | scene 에서 적재 재등록 불가 | 2.5 이번 범위에서 거부, 시험 둘 |
| 9 P2 | 미션 경계 상태·이유 등록 | 3.9 |
| 10 P2 | 수동 승강 한계가 0.27 로 바뀜 | 3.8 바꾸지 않음 |
| 11 P3 | T11 띠·상한, 시간 식 4.503 s, PR C HIL 의 속도 설정 의존 | 2.1·2.2·9 ①, 5 절 |

### ⑤ Codex 재검토 3차 (같은 스레드, 3판 대상) — 9 건

2차 지적 중 단일 `carry`·상대 z 감시, scene 적재 재등록 거부, 미션 상태 초기화, 수동 한계 보존, T11·HIL 정정은 반영됐다고 봄. 새 지적:

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | 포켓 검출의 z 는 prior 복사라 경계 필드를 더해도 독립 높이 증거가 아님 | 3.5: 새 측정을 주장하지 않는다 — 바닥과 같이 알려진 받침(확인된 받침 높이)에 기대고, 팔레트가 그 받침 위라는 증거를 자세와 같은 출처(원거리 `support_state`·`support_z` / 등록 기록)에서 요구. prior 고정·실제 높이 변경 시험 |
| 2 P1 | 원점 높이 띠 빼기 판정은 기울어진 팔레트에서 접촉 허용 | 2.4: 기존 3D 포크–팔레트 상자 검사(SAT, 2 mm)로 빼기 전·중 확인, 하중 이전 확인 |
| 3 P1 | `lower_clear` 를 끼우면 `withdraw → settle` 의 `free` 전환·`refresh_targets` 가 빠짐, 빼기 끝 0.22 m | 2.4: 새 단계 없이 `settle` 안에서 내림, 전이 순서 명시, 2.1 빼기 끝 거리 |
| 4 P1 | 취소 경로 일부가 정리를 우회, 적재 중 받침 없음 | 2.5 포크 상태 넷의 표, 공용 정리 함수 |
| 5 P2 | 승인되는 5 mm 등록 오차가 빼기 허가를 막음, 내림 실패 결과 없음 | 2.2·3.4: 제어 높이는 확인된 받침 높이, 2.2 내림 한계와 `recovery_required` |
| 6 P2 | `targets_edit` 는 새 요청, 편집과 자동 제출 동기화 | 3.3: 요청 계약(권한·중복·기대 revision·ACK), 제출 보류, `_submit` 경계, 실차 패널 편집 끔 |
| 7 P2 | 매 tick 속도 문턱은 노이즈에 약함, STOP 실측 명령은 3.9 mm 내려앉음, 스윕 여유 | 2.3 정지 창(보낸 출력 + 창 평균), 수직 스윕 여유, STOP 유지 = 실측 + 처짐 |
| 8 P2 | 옛 계측 경로로 돌아가는 조건이 v4 무효와 겹침 | 5 절: 옛 경로는 옛 보드 구성 세션에만, v4 세션은 무효 시 복귀 없음 |
| 9 P3 | 라이브 스모크의 실제 구성 | 7 절 4 |

### ⑥ Codex 재검토 4차 (같은 스레드, 4판 대상) — 8 건

3차 지적 중 제어 높이 = 확인된 받침, 빼기 전 3D 검사, 실차 v4 무효 시 복귀 없음은 반영됐다고 봄. 새 지적과 처리:

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | 0.10 m 후퇴 받침은 `support_state` 가 visible·coplanar 로 읽히기 어려움 | 3.3: 증거를 `support_state` 가 아니라 앞면 모양 맞춤의 `placement.support_z`(5 mm 칸)로, `physical_edge` 도 받음, `uncertain` 만 거부. 합성 시험을 A2 첫 시험으로 |
| 2 P1 | 20 mm 대조는 받침에 바로 놓였다는 증거가 아님(10 mm 물체 반례) | 3.3 남는 위험: 바닥 작업의 지금 가정과 같은 위험임을 적고 없애지 않는다(포켓 수직 경계 측정은 별도 인식 작업) — **Codex 판단을 다시 묻는다** |
| 3 P1 | 기본 라이브 스모크의 자세 출처가 계획과 다름 | 2 단계로(3.7) |
| 4 P1 | `settle` 정리 실패가 세션을 막지 않음 | 1 단계는 배치만(실패 = 실행 종료), 라이브 세션 잠금은 2 단계 |
| 5 P1 | 취소 진입점마다 정리 명령 권한 | 2 단계 |
| 6 P1 | 운반 중 바닥 내려놓기 취소는 새 동작 | 삭제: 1 단계 높은 면 실패는 모두 높이 유지·`recovery_required`(2.5), 2 단계로 요구 이관 |
| 7 P2 | 높은 `settle` 의 1 s·SLAM 해제·복귀 순서 | 2.4 순서 고정 |
| 8 P2 | `targets_edit` ACK revision 동기화 | 2 단계 요구로 이관(`revision ≥ r` 규칙 포함) |

### ⑦ Codex 재검토 5차 (같은 스레드, 5판 대상) — P1 1, P2 4

4차 3·4·5·8 의 2 단계 이관, 6 의 삭제, 1 의 `physical_edge` 수용은 받아들여짐. 4차 2(10 mm 받침물)는 1 단계 P1 로 유지하지 않음 — 바닥 삽입과 같은 기하 위험으로 3.3 의 남는 위험에 둔다(Codex 판단).

| # | 지적 | 처리 |
|---|---|---|
| 1 P1 | 배치 실패(`scene_require` 예외·조기 break)가 마지막 정지·유지 출력을 건너뜀, 시간 초과로 분류될 수 있음 | 2.5 높은 면 전용 종료 경계, 유지 불가 시 시뮬레이션 정지, 주입 시험 |
| 2 P2 | 배치에도 예약 `cancel`·`preempt` 가 있고 `--estop-probe` 는 주행 중에만 | 2.5 높은 면에서 사전 거부, STOP 은 코어 단위 시험·Isaac 은 2 단계 |
| 3 P2 | 비교할 높이 값과 좌표계(받침 보정 전, 피치 22 mm) | 3.3 `placement_raw_z_m`, 캡처 시점 `base_link`, 허용은 피치·번짐 시험으로(≤ 0.03) |
| 4 P2 | 받침 대조가 `raise_pick` 에만 걸려 바닥 → 랙이 빠짐, `--recognition` 기본 off | 3.3 공통 삽입 진입점, `--recognition far` 사전 조건, 대상 바뀌면 증거 폐기 |
| 5 P2 | `settle` 종료가 SLAM 해제 완료를 기다려야 함 | 2.4 해제 완료·복귀 재계획 채택까지 유지 |

### ⑧ Codex 재검토 6차 (같은 스레드, 6판 대상) — P1 0, P2 3, P3 1

5차의 배치 종료 경계·예약 명령 거부·혼합 높이 공통 삽입 전 검사는 해소로 판정.

| 지적 | 내용 | 처리(7판) |
|---|---|---|
| 1 P2 | truth 실행엔 SLAM 해제가 없고, SLAM 도 작은 점프면 복귀 재계획을 안 냄 → 오지 않는 이벤트를 기다릴 수 있음 | 2.4 실행 형태별 종료: SLAM 은 해제 완료 + 재계획을 낸 경우만 채택 대기, truth 는 물리 정지 창, 네 경로 시험 |
| 2 P2 | 근접 재캡처의 증거 승계 조건이 없음(보정 시 증거 상실 또는 이웃 증거 사용) | 3.3 예상 구역 안 유일 후보일 때만 승계, 둘 이상이면 `support_unverified`, 세 경우 시험 |
| 3 P2 | 첫 패스 1 위와 최종 채택 면의 보정 전 높이가 다를 수 있음, 브리지 자세가 평면 | 3.3 가설별 보정 전 결과 보존·최종 가설의 원시 기준점 + 캡처 3D 자세(롤·피치는 중력), 기준점 `(x, y)` 에서 비교 |
| 4 P3 | 6.1·6.2 에 옛 필드명 | 새 필드명으로 맞춤, `asdict(observation)` 저장 경로는 아래 메모 |

메모(4 P3): 증거를 `PocketObservation` 에 싣지 않고 별도 미션 기록(`state["surface_evidence"]`, 높은 면 미션에서만 생김)에 둔다 — 바닥 경로의 `asdict(observation)` 저장(`core.py` 5878)이 바이트 그대로 남는다.

### ⑨ Codex 재검토 7차 (같은 스레드, 7판 대상) — P1 0, P2 4, P3 1

6차의 `settle` 해제·재계획 대기, 최종 가설의 보정 전 기준점, 증거를 별도 기록에 두는 설계는 해소로 판정.

| 지적 | 내용 | 처리(8판) |
|---|---|---|
| 1 P2 | `NEAR=off` 에서도 SLAM 은 예상 위치 검사 없는 근접 관측을 설치 | 3.3 높은 SLAM 은 `--near-capture-expected on` 사전 조건, 8 절 대체 경로는 높은 작업 전용 생략 분기로 |
| 2 P2 | 채택 범위 0.15 m 와 유일성 0.20 m 가 다름, 후보 행은 패턴 행 | 3.3 채택은 지금 그대로, 유일성은 원거리 기준 고정 0.20 m 안 대상 가설(패턴 묶음) 수로 따로, 두 번째 재캡처도 원거리 기준 |
| 3 P2 | 롤·피치만으로는 `base_link` 원점 높이를 모름 | 3.3 롤·피치는 모의 IMU 입력, z 는 평탄 시험장의 차체 원점 높이 기준(없으면 `support_unverified`), 원점 z ±5 mm 시험 |
| 4 P2 | truth 속도 훅이 한 tick 늦음 | 2.3 현재 물리 스텝 선속도·yaw rate 한 쌍, 직전 스텝 적용 출력, 경계 시험 |
| 5 P3 | 3.3 시험에 옛 필드명 | 기준점과 변환 받침 평면의 수직 잔차를 기록 |

### ⑩ Codex 재검토 8차 (같은 스레드, 8판 대상) — P1 1, P2 2

7차의 `NEAR=off` 우회, 채택·유일성 분리, 차체 원점 z, truth 표본 시점은 해소로 판정.

| 지적 | 내용 | 처리(9판) |
|---|---|---|
| 1 P1 | 실차 유지·정지 출력이 원시 유한 `lift_m` 으로 위치 목표를 만듦, L3 규칙에 `zero_seen` 없음 | 5 절 단일 판정 함수(PR C)를 L3 가 호출, STATE 별 무효 기록, 모든 소비처·정지 경로, 대기 목표 폐기·`keep`/DISARM, HIL 두 경우; 콘솔-실차자율에 알림 |
| 2 P2 | L1 v4 이미지로는 새 경로 S10-A 불가 | 5 절 완료 조건 셋(PR C 단위 / v5 통합 HIL / 옛 보드 회귀), 기록에 계약 버전·C11 ID |
| 3 P2 | 원거리 기준을 지도 좌표로 고정하면 SLAM 보정에 흔들림 | 3.3 `odom` 좌표 + 세대로 고정, 연속성 끊기면 폐기, 보정만 바꾼 회귀 |

### ⑪ Codex 재검토 9차 (같은 스레드, 9판 대상) — P1 0, P2 2, P3 1

8차의 실차 유효성 우회(L3 계획도 맞춤)·완료 조건 분리는 해소로 판정.

| 지적 | 내용 | 처리(10판) |
|---|---|---|
| 1 P2 | `odom` 유일성 전에 기존 0.15 m 필터(지도 좌표 중심)가 같은 팔레트를 버림 | 3.3 높은 미션은 첫 `ExpectedSite` 중심부터 고정 `odom` 기준, 0.16 m 보정 회귀에서 채택·승계 모두 |
| 2 P2 | `zero_seen` 프레임이 빠지면 무효 구간이 사라짐 | 5 절 보고 연속성(헤더 `seq` 끊김 → 창 취소), 빈 읽기는 창을 진행시키지 않음, HIL 두 경우 추가 |
| 3 P3 | 6.1 PR C 검증 칸 | 완료 조건 구분 |

### ⑫ Codex 재검토 10차 (같은 스레드, 10판 대상) — P1 0, P2 1, P3 1

9차 세 건은 해소로 판정(`lift_zero_frames` 누적 계수 포함).

| 지적 | 내용 | 처리(11판) |
|---|---|---|
| 1 P2 | 보드 송신 큐 실패 때 `seq` 가 안 올라 누락을 못 봄 | 5 절 누락 = 같은 부팅 인접 STATE `mcu_time_us` 차 > 15 ms(콘솔-실차자율 계약 3판과 같음), 같은 읽기 뒤 정상 프레임이 가리지 못함, 송신 큐 실패 HIL |
| 2 P3 | 5 절에 옛 계약·"PR C 의 HIL" 문구 | 괄호 갱신, 0.02 m/s 적용 대상을 v5 통합 HIL 로 |

같이 반영(콘솔-실차자율 3판): L1 은 다회전 관측만 → PR C 유한값은 L2 뒤, `lift_reading(state, prev)`, STATE v4 99 B·v5 103 B, 보정 일치는 C12 보드 판독.

### ⑬ Codex 재검토 11차 (같은 스레드, 11판 대상) — P1 0, P2 1, P3 1

10차 두 건은 해소로 판정.

| 지적 | 내용 | 처리(12판) |
|---|---|---|
| 1 P2 | C12 보정 증거가 공용 판정에 들어갈 경로가 없음(STATE 에 ID 없음, HIL 은 C12 안 거침) | 5 절 `lift_reading` 이 조립의 검증된 보정 증거를 받음(실차 = C12 판독 ↔ 연결 보드 식별자, HIL = 시험 이미지에 묶인 증거), 없음·불일치 → 무효, 시험; 콘솔-실차자율(L3 조립)에 알림 |
| 2 P3 | PR C 단위 검증에 호밍 표본이 없음 | 6.1 호밍된 합성 쌍으로 환산·15 ms 경계·20 ms 단절 |

### ⑭ Codex 재검토 12차 (같은 스레드, 12판 대상) — P1 0, P2 1, P3 1

11차 두 건은 해소로 판정.

| 지적 | 내용 | 처리(13판) |
|---|---|---|
| 1 P2 | HIL 은 이미지 보정과 호스트가 로드한 설정이 달라도 통과 | 5 절 기준 ID 는 로드한 `prep.vehicle.calibration_id` 와 묶일 때만 생성(실차 C12, HIL 이미지 헤더 전체 ID 대조), 이미지 A + 설정 B 거부 시험 |
| 2 P3 | 5 절에 옛 서명·"STATE 에 ID 없음" 문구 | 세 인자 서명 하나, STATE = 보드 보고 ID / 조립 = 기준 ID 로 정리 |

### ⑮ Codex 재검토 13차 (같은 스레드, 13판 대상) — **새 P1/P2 없음(수렴)**

12차 두 건은 해소로 판정. 남은 P3 1 건은 L3 계획(콘솔-실차자율) 쪽 문구 — HIL 기준값을 모델 SHA-256 과 전체 보정 ID 를 담은 빌드 메타데이터에서 얻고 로드한 `prep.vehicle.calibration_id` 와 전체 비교 — 로 그 세션에 넘김.

### ⑯ 셋째 독립 검토 — Codex **새 스레드**(01a23b51-819d, 9 절·이전 검토 기록을 보지 않음, 체크아웃 781dceb4) — "적히지 않은 전제" + 원자료 재계산 — P1 1, P2 9, P3 1

재계산 일치: 날 0.0275/0.0525, 처짐 3.924·16.015·10.031 mm, EPAL 6 need(0.14) 0.268515·상한 0.141485, T11 x 0.187469. 카메라 기본 관측점(마운트 (0.619, 0, 0.270), −0.10 rad, 640×480)에서 두 앞면이 영상 안. 처리(14판):

| 지적 | 내용 | 처리 |
|---|---|---|
| 1 P1 | 실차 `keep` 은 받은 목표까지 램프를 계속함, `_movable()` 이 원시 `lift_m` 을 읽음 | 5 절 `lift_freeze`(콘솔-실차자율 4판), `_movable()` 도 `lift_reading`, HIL |
| 2 P2 | 지정 높이·수평 오차가 맞으면 지정 받침에 놓였다는 전제 | 4 절 받침 검증·지지 면적, 하중 이전은 지정 받침 접촉으로, `support_contacts` 계측 활성 증거, 세 시험 |
| 3 P2 | T11 은 지금 포크 간격으로 `fork_fit` 미달 | 2.2 두 Isaac 장면 EPAL 6 한정, T11 은 진입 면별 상한·거부까지 |
| 4 P2 | 휠 정지 창은 순간 이동·미끄럼 상한을 주지 않음 | 2.3 서로 다른 시각 표본, 누락·세대 변경 시 비움, 누적 이동 허용(5 mm·0.3°)을 스윕 검사에 |
| 5 P2 | `pause`·`resume`·`controlled` STOP 이 남음 | 2.5·7 절 비어 있지 않은 예약 명령 전부 거부, 회귀 둘 |
| 6 P2 | 호밍 영점 = 바닥 삽입 영점 전제, 단위·역환산 책임 | 5 절 C11 기록 항목·시험, L2/L3 쪽은 콘솔-실차자율에 넘김 |
| 7 P2 | runs29 가 보증하지 않는 경계 | 6.3 strict runs29·장면 해시·생략 대 명시 0·같은 프로세스 바닥 회귀·옛 보드 경계 기록 |
| 8 P3 | 새 장면 이름이 `PICKUP_ERRORS` 조회에 실패 | 4 절 부모 상속·명목/실제 위치 지지 검사 |
| 9 P2 | 관절·월드·밑판 대비 높이 구분, ±2 mm·피치 1° 의 여유 | 2.1 세 높이 구분, 삽입 전·빼기 전 여유 ≥ 2 mm 검사 + Isaac 참값 상자 여유 기록 |
| 10 P2 | `carry` 명령과 관절 목표 혼동, 상한이 진입 축·질량에 묶여야 | 2.2 `carry_command_m`·`carry_joint_m`, 진입 면 띠, 엔진 질량·강성, 0.14 는 공칭 시험점 |
| 11 P2 | 두 번째 근접 캡처는 근단 클리핑 안 | 7 절 높은 작업에서 거부, 합성 시험에 가림·픽셀 수 |

### ⑰ A1 구현 리뷰 1차 — Codex 새 스레드(01a23b6b-54a0, `fa0c9795..a86ff845` 코드 대상) — P1 0, P2 6, P3 4

| 지적 | 내용 | 처리(16판·코드) |
|---|---|---|
| 1 P2 | 바닥 재개에 승강 위치 읽기가 하나 늘어 재생 동등성이 깨짐 | `_lift_resume_mismatch` 는 확인하는 단계에서만 읽음, 회귀 시험 |
| 2 P2 | 날 끝·스윕 확인 전에 올라감, 창이 닫혀도 관절이 직전 명령을 따라감 | 2.3 창이 열릴 때마다 날 끝 0.05 + 5 mm, 닫힐 때 실측 + 빈 포크 처짐 유지 |
| 3 P2 | 같은 시각 표본이 바퀴 출력·세대 변경을 가림, 50 Hz 에서 창이 안 열림 | `StandWindow`: 같은 시각이어도 바퀴 출력·세대 변경은 창을 닫음, 창은 `stamp − window_s` 이전 마지막 표본까지 포함, 50/100/120 Hz 시험 |
| 4 P2 | 실패 유지 목표를 단계 이름으로 골라 안착 뒤 날을 12 mm 올림 | 2.5 포크가 든 것(빈·적재·모름)으로 처짐 선택, 모름이면 유지 목표 없음 → 러너가 시뮬레이션 정지 |
| 5 P2 | 높은 정지 승강 재개가 정지 위치를 안 봄, 창을 안 비움 | 2.3 0.01 m·1° 거부(`state_verified:raised_moved`), 통과 시 창 새로 |
| 6 P2 | 빼기 마지막 틱이 감시를 건너뜀, NaN 여유가 통과 | 2.4 `arrive()` 의 `withdraw` 분기에서도 감시, `not x >= 한계` 비교 |
| P3 | 예외 전 상태 변경 | 배치 범위에서는 커밋 전 예외로 확인됨, 취소 복구 호출자는 라이브(2 단계) |
| P3 | 폐기 뒤 재요청 대기(`release_replan_needed`)를 높은 `settle` 완료 조건에 안 넣음 | 넣음 |
| P3 | `raise_timeout` 이 단계 전체 한계 | 의도대로 — 2.3 에 범위 명시 |
| P3 | 재관측 기대값이 계획(0 으로 내린 뒤 캡처)과 다름, 동결 입력·여러 시험 공백 | 2.3 1 단계 결정 명시, 동결 입력·훅 기반 시험(3D 상자 −11/+11 mm·피치 1°, 실제 해제 관문, 실제 D7)은 A2 로 옮김(6.1), 같은 프로세스 바닥 작업은 2 단계 |

### ⑰-2 A1 구현 리뷰 2차 (같은 스레드, 35bbbff2 대상) — P1 0, P2 6

| 지적 | 내용 | 처리 |
|---|---|---|
| 1 P2 | 적재 판정이 받침 높이 기준이라 걸린 팔레트를 적재로 봄, extract·transport 는 무조건 적재 | 2.5 팔레트의 포켓 천장이 날 윗면에 얹혔는가(±4 mm)로, extract·transport 도 같은 판정 |
| 2 P2 | 비유한 실측이 STOP·창 닫힘에서 명령이 됨 | 2.5 `lift_reading_invalid`, 명령 그대로 |
| 3 P2 | 마지막 표본이 반복되면 창이 열린 채 | 2.3 제어 시각 대비 0.05 s 신선도 |
| 4 P2 | 스윕 여유에 yaw 허용이 빠짐 | 2.3 바깥 날 모서리 횡 0.25 m × sin 0.3° 를 더함 |
| 5 P2 | 빼기 허가 0.2 s 가 도달이 깨진 구간을 건너뜀 | 2.4 도달이 깨지면 다시 셈 |
| 6 P2 | 내린 뒤 실측이 다시 올라도 복귀 | 2.4 `settle_lift_rose` |

### ⑰-3 A1 구현 리뷰 3차 (같은 스레드, 11732920 대상) — P1 0, P2 4

| 지적 | 내용 | 처리 |
|---|---|---|
| 1 P2 | 높이 ±4 mm 일치는 하중을 받친다는 증거가 아님 | 2.5 포켓 안 단계의 적재·빈 포크는 러너 접촉 증거 훅 `fork_load_state()` 로, 높이 추론 제거 |
| 2 P2 | 창이 열려 있는 동안 실측이 NaN 이어도 승강 | 2.5 높은 단계 매 틱 `lift_reading_invalid` |
| 3 P2 | 빼기 허가 0.2 s 에 STOP 구간이 들어감 | 2.5 STOP 첫 틱에 도달·허가 시간 증거를 비움 |
| 4 P2 | `settle_lift_rose` 가 SLAM 해제를 못 막음 | 2.4 `release_gate()` 가 높은 settle 해제 직전에 승강 확인, 실제 호출 순서 시험 |

### ⑰-4 A1 구현 리뷰 4차 (같은 스레드, 4dac9d26 대상) — P1 0, P2 2, P3 1

| 지적 | 내용 | 처리 |
|---|---|---|
| 1 P2 | `insert`·`withdraw` 를 단계로 빈 포크로 봐서 빼기 중 다시 걸려 실린 팔레트에 빈 포크 처짐 | 2.5 날이 포켓 안인 여섯 단계 모두 접촉 훅 |
| 2 P2 | 자세만 NaN 인 표본으로 창이 열려 NaN 기준 자세 → 이후 이동을 못 봄 | 2.3 비유한 표본은 창을 비우고 기준이 되지 않음 |
| 3 P3 | 들기·내림에서 램프가 명령을 바꾼 뒤 무효 실측 검사 | 2.5 램프 전에 검사 |

독립 검토는 셋이다: ② ④–⑮ Codex 같은 스레드(1 개로 셈), ③ agy, ⑯ Codex 새 스레드. ① 은 Claude 재계산. ⑰ 은 계획이 아니라 A1 코드의 리뷰다.
