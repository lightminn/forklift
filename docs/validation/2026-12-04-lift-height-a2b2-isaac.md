# 승강 높이 A2b-2 — Isaac 실행 결과 (2026-12-04)

계획 `docs/plans/2026-12-04-lift-height-a2b-perception.md` 5 절과 "A2b-2 실패 주입" 절의 Isaac 실행이다. 총괄 승인 2026-12-04: 13 회(정상 6 + 주입 7), 바닥 대조 2 회, 진실 위치추정 3 회. 모든 실행은 ws1 의 `tools/isaac_bundle.py` 묶음(1 슬롯, `--retries 2`)이고, 형식 2 경계 기록·영상 끔이다. 원자료는 ws1 `/home/projects/forklift/test_runs/` 아래에 있다.

| 묶음 | 스냅숏 | 잡 | 실행 | 원자료 |
|---|---|---|---|---|
| A2b-2 13 회 | `snapshots/a2b2_1da815c0` | 24342 (02:01:30, MaxRSS 8.0 GiB / 8G) | conveyor_raised·aisle_rack_level 정상 seed 0–2, 주입 7(conveyor_raised seed 0) — MODE=slam NEAR=on | `a2b2_isaac_1da815c0/`(목록 생성 `a2b2_isaac_list.py`) |
| 바닥 대조 | `snapshots/a2bctl_feac5fee`(main feac5fee, A2b 없음) | 24362 (13:08, MaxRSS 7.0 GiB / 10G) | 바닥 `conveyor` seed 0·1 — MODE=slam NEAR=on | `a2bctl_feac5fee/`(`a2bctl_list.py`, 비교 `slam_jumps.py`) |
| 진실 갈래 | `snapshots/a2b2_1da815c0` | 24466 | conveyor_raised 정상 seed 0, 주입 `contacts_unreadable`·`drop_obstacle` — MODE=truth NEAR=on | `a2b2_rerun_1da815c0/`(`a2b2_rerun_list.py truth`) |

장면은 `test_runs/riibotics/scenes_la2a_0c7f1e77/` 이다. 바닥 `conveyor.json` 은 `conveyor_raised.json` 에서 `supports`·`surfaces` 둘만 뺀 것이다(나머지 키 동일). riib 런처는 SLAM 을 온라인 매핑으로 돌린다(`riib_defaults.txt`: "no Riibotics demo scene has an accepted survey bundle").

## 검증 범위

- 받침 위 집기(conveyor_raised): SLAM 집기 3/3(받침 증거·근접 채택·삽입·들기), SLAM 완주 0/3(아래 '범위 밖'의 SLAM 오정합), 진실 위치추정 완주 1/1.
- 받침 위 놓기(aisle_rack_level): SLAM 완주 3/3 — 런처 운영 기본값(KEEPOUT 0.15 명시, SHORT_CUSP_ARC off: riib 허용 목록 밖, `riib_defaults.txt` `SHORT_CUSP_ARC_FROM=launcher`)의 결과(계획 §5, 총괄 2026-12-05).
- 실패 분기: 주입 7 종 모두 기대표와 일치(5 종 SLAM, 2 종 진실).
- **0 단계 탐침 미실행 — 겹침 질의 분류 범위와 픽셀 나이 미검증, W=480 은 계획값**(총괄 결정 2026-12-05, 탐침은 A2b-3 로 보류). 겹침 질의의 근거는 실제 실행에서 나온 적중(팔레트 하판, 지면 `CollisionPlane`, `rack_deck`, 주입 장애물)뿐이다. 주입 장애물은 PhysX 응답 뒤에 더한 가짜 적중이므로 실제 장애물의 검출 범위는 보이지 않는다.

## 정상 실행 (SLAM)

| 실행 | 결과 | 집기 받침 증거 | 비고 |
|---|---|---|---|
| aisle_rack_level s0 / s1 / s2 | 성공 3/3, 배달 오차 6.8 / 8.5 / 6.4 mm, 끝 259 / 250 / 247 s | 바닥 집기 `visible`(잔차 5.2 mm), 놓기 받침 `rack_deck` 0.13 m | SLAM 최대 오차 0.040 / 0.028 / 0.041 m, 접촉 기록 없음·판독 실패 0 |
| conveyor_raised s0 | `recovery_required:lower_timeout` | `coplanar` 잔차 2.06 mm, 근접 채택(행 0) | 운반 끝 SLAM 튐(아래) → 팔레트가 conveyor_b 끝을 넘어 0.14 rad 기울어 내림 미도착 |
| conveyor_raised s1 | `recovery_required:Tracking failed in transport` | `coplanar` 2.12 mm, 근접 채택 | 운반 끝 SLAM 튐 |
| conveyor_raised s2 | `recovery_required:Pallet missed the green destination center` | `coplanar` 2.29 mm, 근접 채택 | 운반 끝 SLAM 튐 |

계획 §5 가 남기라고 한 값은 아래와 같다. 원거리 `used_error`(`recognition.attempts[0].used_error.errors`)는 받침 증거의 잔차(`support_evidence.entry.residual_m`)와 다른 값이다. 근접 승계 행은 `support_evidence.near` 이고, 모든 실행이 세대 0 이다.

| 실행 | 원거리 거리 | `used_error.height_m` | `used_error.lateral_m` | 근접(시도, 채택 행, within, applied) |
|---|---|---|---|---|
| conveyor_raised s0 / s1 / s2 | 2.206 / 2.207 / 2.204 m | 1.38 / 1.39 / 1.44 mm | 1.55 / 1.65 / 0.14 mm | (2, 0, [0], true) 세 회 모두 |
| aisle_rack_level s0 / s1 / s2 | 2.193 / 2.200 / 2.182 m | 0.06 / 0.01 / 1.09 mm | 0.26 / 1.10 / 1.20 mm | (2, 6, [6]) / (2, 8, [8]) / (2, 8, [8]), true |

받침 위 집기(conveyor_a 0.13 m)는 세 seed 모두 원거리 맞춤 → 받침 증거 `coplanar` → 근접 검출 채택 → 삽입 → 들기까지 지났다. 세 실패는 모두 집은 뒤 운반 끝에서 생겼다.

## 범위 밖: conveyor 장면 배달 접근 구간의 SLAM 오정합

총괄 결정(2026-12-04): A2b-2 범위 밖으로 분리하고, 원인 조사와 해결은 A2b-2 머지 뒤 따로 배정한다.

- **재현**: 받침과 A2b 가 없는 바닥 대조(main feac5fee 의 바닥 `conveyor` seed 0·1, 잡 24362)에서도 같은 구간의 큰 SLAM 보정이 재현됐다. 두 장면의 `scenario.json` 은 집기(2.072, −3.473, 0.0349)·하역(−7.943, −5.010, −π/2)이 같다. 다만 두 스냅숏은 받침 높이·집기 자세·그 지점까지 쌓인 지도가 다를 수 있으므로, 바닥과 높은 작업의 튐이 같은 촉발 조건인지는 이 대조로 정해지지 않았다(원인 조사는 별도 항목; Codex 결과 검토 1 차 P2-1).
- **자리·시각**: 진실 기준 (−7.5, −2.8) 근처(배달지 conveyor_b 로 도는 구간), t ≈ 86–93 s, 운반 중 `tracking` 모드.
- **크기**: 처리한 스캔 하나에서 `applied_map_from_odom` 이 0.30–0.41 m 옮겨진다.

| 실행 | 스냅숏 | 튄 시각 | 진실 위치 | 크기 |
|---|---|---|---|---|
| floor_conveyor s0 | a2bctl_feac5fee | 85.7 s | (−7.46, −2.94) | 0.407 m |
| floor_conveyor s1 | a2bctl_feac5fee | 88.0 s | (−7.50, −2.87) | 0.357 m |
| conveyor_raised s0 | a2b2_1da815c0 | 91.1 s | (−7.50, −2.87) | 0.325 m |
| conveyor_raised s1 | a2b2_1da815c0 | 89.2 s | (−7.54, −2.75) | 0.361 m |
| conveyor_raised s2 | a2b2_1da815c0 | 92.6 s | (−7.65, −2.72) | 0.298 m |
| 주입 contacts_unreadable | a2b2_1da815c0 | 88.9 s | (−7.46, −2.89) | 0.334 m |
| 주입 drop_obstacle | a2b2_1da815c0 | 88.5 s | (−7.46, −2.86) | 0.332 m |

- **조건**: 온라인 매핑(Riibotics 장면에 승인된 조사 지도 묶음 없음), 엔코더 `team_spec_quantized`, LiDAR 높이 1.05 m(운반 중 팔레트 z 0.2 m 라 스캔에 들어가지 않음).
- **관련 잡**: 24342, 24362. 비교 스크립트 `test_runs/a2bctl_feac5fee/slam_jumps.py`(처리 스캔 사이 `applied_map_from_odom` 변화 > 0.05 m 를 나열).

## 실패 주입

계획의 기대표와 대조했다(`test_runs/a2b2_isaac_list_check.py`). 모든 행의 `log_changes` 는 0 이다.

| 종류 | 경계 기록 종료 | `failure_reason` | `fired` | 함께 본 것 | 판정 |
|---|---|---|---|---|---|
| `pick_obstacle` | `surface_unsupported:footprint_obstructed` | 같음 | `[pick_obstacle]` | `support_overlap.pick.blockers == ["/World/RaisedInject/Obstacle"]`, 단계 `planning`·표본 0(주행 명령 없음), `final_state` 없음(첫 틱 −1 에서 코어 생성 전 종료 — Codex 5 차 P3), `raised_end` 없음 | 일치 |
| `far_tilt` | `surface:support_unverified` | 같음 | `[far_tilt]` | `support_evidence.stops == [(far_attempt 1, why "tilt", injected "far_tilt")]`, 근접 기록 없음, 캡처 창(틱 2451) 측정 0.228 mrad 에 `exceeded` 표시만 주입, `load` empty | 일치 |
| `near_tilt` | `surface:support_unverified` | 같음 | `[near_tilt]` | 원거리 캡처(틱 2451, 0.228 mrad)는 통과, 근접 캡처(틱 3558, 0.205 mrad)에 주입 → `stops[0].why == "tilt"`, 근접 검출 행 없음, `load` empty | 일치 |
| `loaded_core` | `recovery_required:pallet_not_lifted` | 같음 | `[loaded_core]` | `raised_end`: 단계 lift, `boundary` runner, `load` loaded, `applied.wheels_zero` true, `applied.lift_hold_m` 0.270 | 일치 |
| `loaded_runner` | `raised_inject:loaded_runner` | `recovery_required:raised_inject:loaded_runner` | `[loaded_runner]` | `raised_end`: 단계 transport, `boundary` runner, `load` loaded, `applied.wheels_zero` true, `applied.lift_hold_m` 0.270 | 일치 |
| `contacts_unreadable` (24342, SLAM) | `recovery_required:lower_timeout` | 같음 | `[contacts_unreadable]` | `unreadable_steps` 1 — 운반 끝 SLAM 튐으로 내림이 먼저 실패 | **SLAM 튐에 가려 미판정** |
| `drop_obstacle` (24342, SLAM) | `recovery_required:lower_timeout` | 같음 | `[]` | 놓기 판정 전에 내림 실패 | **SLAM 튐에 가려 미판정** |

24342 의 두 회는 주입 판정으로는 미판정이고 실행 결과로는 실패다. 주입 판정의 실패로 세지 않는다(총괄 2026-12-04). 러너는 미션 완료 → 배달 판정 → 접촉 판정(`contact_verdict`) → 놓기 겹침 검사 순으로 끝을 정하므로, 그 앞의 `lower_timeout` 이 두 주입의 판정 지점을 가렸다. 두 종류는 인식이 필요 없어(`inject_refusal` 은 기울기 둘만 `--use-perception` 을 요구) 진실 위치추정으로 다시 돌렸다(아래). 진실 실행은 인식과 SLAM 도킹을 건너뛰지만, 첫 운반 스텝의 접촉 주입과 하역 뒤의 접촉·겹침 판정은 SLAM 실행과 같은 코드를 탄다.

## 진실 위치추정 갈래 (잡 24466)

15:54, MaxRSS 5.7 GiB / 10G, 기반 실패 0(묶음 exit 1 은 주입 두 회의 비영 종료).

| 실행 | 경계 기록 종료 | `failure_reason` | `fired` | 함께 본 것 | 판정 |
|---|---|---|---|---|---|
| 정상 conveyor_raised s0 | `returned`(15,787 틱, `final_state` 있음) | 없음(성공) | — | 배달 오차 1.3 mm, 접촉 기록 없음·판독 실패 0, 집기 겹침 질의 통과 | 성공 |
| `contacts_unreadable` | `contacts_unreadable` | `recovery_required:contacts_unreadable` | `[contacts_unreadable]` | `unreadable_steps` 1, `raised_end.load` empty(하역 뒤 판정) | 일치 |
| `drop_obstacle` | `surface:drop_obstructed` | 같음 | `[drop_obstacle]` | `support_overlap.drop.blockers == ["/World/RaisedInject/Obstacle"]`, `raised_end.load` empty(하역 뒤 판정) | 일치 |

이로써 주입 7 종이 모두 계획의 기대표와 맞는다(5 종은 SLAM 24342, 2 종은 진실 24466). 진실 실행은 인식을 쓰지 않으므로 `support_evidence` 가 없다. 받침 위 집기의 인식 증거는 위 SLAM 정상 세 회의 `coplanar` 기록이다.

## 원거리 주행 프레임의 기울기 제외 (총괄 조건 ②)

`result.json` `raised_tilt`(문턱 0.05° = 0.873 mrad, 창 480 틱). **0.05° 는 Isaac 장면에서 정한 시뮬 값이며 실차 문턱이 아니다.**

| 실행 | 주행 프레임 | 제외 | 비율 | 실행 최대 기울기 |
|---|---|---|---|---|
| conveyor_raised s0 / s1 / s2 | 102 / 108 / 104 | 16 / 16 / 16 | 15.7 / 14.8 / 15.4 % | 4.3607 mrad |
| aisle_rack_level s0 / s1 / s2 | 213 / 205 / 198 | 16 / 16 / 16 | 7.5 / 7.8 / 8.1 % | 4.3419 mrad |
| 주입(원거리까지 간 6 종, conveyor_raised s0) | 102 | 16 | 15.7 % | 4.3607 mrad |

분모는 원거리 주행 프레임 시도 수다. 기울기 검사가 픽셀·자세 준비 여부보다 앞이라(`far_recognition_runtime.py` 의 `drive_frame`), 제외된 16 개가 모두 쓸 수 있는 영상이었는지는 이 기록으로 알 수 없다.

제외된 16 개는 모든 실행에서 **처음 16 프레임(틱 0–360, 24 틱 간격)** 이다. 실행 최대는 시작 전 정착 스텝(`raised_tilt_settle`, 틱 −120…−1)의 틱 −108 값(conveyor 4.3607, aisle 4.3419 mrad = `run_max_rad`)이다. 문턱을 넘은 정착 표본은 틱 −115…−98 에 있다. 틱 360 의 창 [−120, 360] 은 그 표본을 품고, 틱 384 의 창 [−96, 384] 에서는 문턱 초과 표본이 빠진다. 그래서 틱 384 부터는 한 프레임도 제외되지 않았다. 비율 차이는 실행 길이 차이다.

캡처별 기울기 창(`raised_tilt_captures`)은 정상 실행에서 문턱을 넘은 적이 없다. 자연 발생으로 기울기 때문에 끝난 캡처는 0 회이고, 기울기로 끝난 둘은 모두 주입이다.

| 실행 | 원거리 캡처(틱, 창 최대) | 근접 캡처(틱, 창 최대) | 첫 비제외 주행 프레임 |
|---|---|---|---|
| conveyor_raised s0 / s1 / s2 | 2451 / 2599 / 2490, 0.228 / 0.226 / 0.221 mrad | 3667 / 3598 / 3532, 0.217 / 0.203 / 0.200 mrad | 틱 384 |
| aisle_rack_level s0 / s1 / s2 | 5101 / 4913 / 4739, 0.261 / 0.241 / 0.246 mrad | 6270 / 5925 / 5860, 0.220 / 0.200 / 0.207 mrad | 틱 384 |

첫 원거리 캡처(틱 ≥ 2451)는 제외 구간(틱 ≤ 360)보다 한참 뒤다. 그래서 제외 때문에 집기 인식이 늦어졌다는 근거는 없다. 다만 제외가 없었을 때 표적 선택이 더 빨랐을지는 이 기록으로 판단할 수 없다.

## 재생

병합 트리 ca816d27(origin/main d3004f51 병합) 의 스냅숏 `a2b2_ca816d27` 에서 `deploy/slurm/replay_gate.sbatch`, `SETUP_INPUTS=recorded` 로 돌렸다. 출력은 ws1 `test_runs/replay_gate/a2b2_ca816d27_{runs29,floor,records}/`.

| 묶음 | 잡 | 대상 | 결과 |
|---|---|---|---|
| runs29 | 24519 | 기존 재생 게이트 목록 29 개 | `REPLAY_EXIT 0` 29/29 |
| 바닥 기록 | 24520 | `a2b_floor_record_f2_d835f9d5` | `REPLAY_EXIT 0` 1/1 |
| A2b-2 기록 | 24521 | 이 문서의 형식 2 Isaac 기록 16 개(`test_runs/a2b2_records_list.txt`: 잡 24342 의 정상 6·주입 7, 잡 24466 의 진실 위치추정 3) | `REPLAY_EXIT 0` 16/16 |

주입 기록은 원 실행과 같은 경계 종료(예: `inject_pick_obstacle` 은 1 틱에서 `surface_unsupported:footprint_obstructed`, `inject_far_tilt` 는 2444 틱에서 `surface:support_unverified`)까지 재생된다.
