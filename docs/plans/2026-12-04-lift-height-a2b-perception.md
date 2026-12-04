# 승강 높이 A2b — SLAM 높은 작업의 받침 증거 (계획 25 판)

상위 계획: `docs/plans/2026-12-03-lift-height-surfaces.md`(이하 "상위") 3.3·7·8 절. A1(#723)·A2a(#726, truth 연결)는 머지됐다. A2b 는 상위 계획이 이미 수렴시킨 설계(3.3 의 받침 증거·근접 승계, 7 절의 조합 거부)를 **지금 코드에 어떻게 넣는지**와 시험·PR 순서를 정한다. 설계를 새로 바꾸지 않는다. 코드에서 새로 드러난 것(1.3 의 `lift_alignment_needed`, 2.4 의 받침 사각형과 입구면)과 상위가 "합성 시험으로 먼저 본다"고 남긴 것(8 절 카메라 높이)은 따로 적는다.

지시: 총괄(2026-12-04) — A2b 를 계획 → Codex → 구현 순서로, 러너를 건드리면 재생 게이트.

판 이력: 1 판(21529892) → 2 판(15851e52) = Codex 1 차(P1 3·P2 7) 반영 → 3 판(366fd244) = Codex 2 차(P1 2·P2 4) 반영 → 4 판(00208b8b) = Codex 3 차(P1 1·P2 4) 반영 → 5 판(f452952c) = Codex 4 차(P2 2) 반영 → 6 판(65e206c7) = Codex 5 차(P1 1) 반영 → 7 판(6eb4b0ed) = Codex 6 차(P2 1) 반영 → 8 판(536717bf) = Codex 7 차(P2 1) 반영 → 9 판(7f70247b) = Codex 8 차(P2 3) 반영 → 10 판(25c8e643) = Codex 9 차(P2 3) 반영, Codex 10 차 "새 P1/P2 없음" → 11 판(b0018c74) = 독립 검토 ③(Codex 새 스레드, P1 11·P2 3) 반영 → 12 판(58255f0f) = ③ 후속 검토 반영 → 13 판(54e65c63) = ③ 후속 2 반영·총괄 조건(기울기 문턱) → 14 판(189e60f4) = ③ 후속 3 반영 → 15 판(7ae16970) = ③ 후속 4 반영 → 16 판(f52afc56) = ③ 후속 5 반영 → 17 판(e5a17bab) = ③ 후속 6 반영 → 18 판(6f5c2d8c) = ③ 후속 7 반영 → 19 판(647b0320) = ③ 후속 8 반영 → 20 판(68cd3d90) = ③ 후속 9 반영 → 21 판(cca5abf4) = ③ 후속 10 반영 → 22 판(4ed27d5d) = ③ 후속 11 반영 → 23 판(7832d896) = ③ 후속 12 반영 → 24 판(6aebd42d) = ③ 후속 13 반영 → 25 판 = ③ 후속 14 수렴(새 P1/P2 없음), 6 절.

## 0. 목표와 끝

- slam 모드(`--use-perception --recognition far --near-capture-expected on`)의 높은 작업이 Isaac 전에 거부되지 않고(`surface_unsupported:perception` 해제), 삽입 진입점에서 **인식 출처의 받침 증거**로 판정된다: 통과, `support_mismatch`, `support_unverified`.
- 끝: 두 장면(`conveyor_raised`·`aisle_rack_level`) MODE=slam seed 0–2 의 Isaac 실행(상위 7 절 2), 재생 게이트 runs29 + 바닥 far/near 기록 재생(4 절), ws1 전체 pytest, Codex 수렴.
- 바닥 작업은 바뀌지 않는다(상위 6.3): 바닥 경로의 포트 호출 인자·응답·출력 키·`require` 문구 그대로.

## 1. 지금 코드 (main 1ef42c65)

1. **러너의 거부**: `sim/isaac/raised_job.py` `combination_refusal` 은 인식 자세의 높은 작업을 `no_far_recognition`·`near_unexpected` 를 지나도 `surface_unsupported:perception` 으로 막는다(A2a 의 자리 표시).
2. **truth 증거만 있다**: 코어 `core.py` 654 의 접근 도착(삽입 진입) 분기가 `hooks.surface_evidence()` 를 부르고(높은 집기의 `raise_pick` 분기보다 앞이라 `aisle_rack_level` 의 바닥 집기도 지난다), 러너 훅 `raised_surface_evidence` 는 Isaac 팔레트 참값 자세로 `raised_job.support_evidence`(596: 바닥 높이 0.02 + **팔레트 몸체 중심**이 받침 사각형 안)를 계산한다.
3. **원거리 맞춤이 높은 받침의 팔레트를 '집을 수 없음'으로 낸다(새로 드러난 것)**: `instance_fit._pockets` → `fork_fit(..., support_z_m=max(zs, 0))` 는 승강 0 의 날 높이로 차선을 본다(`fork_fit.py` 121·148: 차선 바닥 > 날 아래 − 여유면 `lift_alignment_needed`). 0.13 받침 위 EPAL 6 x·T11 x·T11 y 모두 이 이유가 붙고 0 에서는 없다(재계산 6 절 ①). 후보는 `pickable=False` → `select_target` 이 `not_pickable` → 원거리 관측 `no_pallet`. `lane_reachable()` 은 가능한 승강이 있는지만 보는 별도 함수로 이 선택을 구제하지 않는다. 그래서 상위 6.1 의 `fork_fit(lift_m=)` 가 A2b 의 첫 조건이다.
4. **배치 높이는 받침과 무관하게 맞춰진다**: `instance_fit.fit_instance`(854–970)는 면 점 높이 2 백분위 − 0.03 부터 ±0.03(5 mm 칸)을 찾아 `placement.support_z` 를 정한다. 받침이 `visible` 이면 잰 높이로 그 면을 고정하고 다시 결정한다(다른 면으로 바뀔 수 있음, 최대 면 수 + 1 패스). 결과 `PocketCandidate` 에는 최종 `support_z_m`·`support_state`·`on_floor` 만 남고 **보정 전 높이는 버려진다**. 가설 키는 `(face, label)`(`label` = `<shape>:<axis>[:m]`).
5. **추적 융합**: `candidate_tracking.tracks()` 는 최신 관측의 후보를 여러 관측의 **보정된** 포켓 중점으로 맞춘 융합 자세로 옮긴다(`move()` 468, 735). 유효한 fused stop 도 stop 프레임의 채택 후보를 `latest` 로 쓴다(`recognition_bridge.py` 216).
6. **원거리 기록**: `recognition_bridge._candidate_record` 가 후보 하나를 dict 로 남기고, 코어 `_far_adopt`(6291)는 원거리 응답에서 **정해진 키만** `attempt["recognition"]` 에 옮긴다(`used` 포함, 새 최상위 키는 버려짐). 원거리 평면 변환은 z 이동 0(`far_recognition_runtime.planar`) — 후보 z 는 `base_link` 원점 평면 기준이다. 원거리 판정은 정지 프레임(`far_runtime.stop`/`far_live.stop`)에서 하고, 러너 훅은 그 자리에서 `robot.get_world_pose()` 를 읽는다(7431).
7. **근접 재캡처**: `--near-capture-expected on` 이면 `_near_expected_site(base, yaw)` 가 지도 좌표의 `planning_pickup` 을 그 캡처의 제어 자세로 옮겨 `ExpectedSite`(기본 `gate` 0.20 m, 런처의 `waive` 는 0.15 m·15°)로 쓴다. `detect_pockets_expected` 는 후보 행(`ExpectedCandidate`: `plane_index`, 함의 중심 **xy**, yaw, 거리, 축 오차, score, `inside` = 채택 가능 여부)을 돌려주지만 실제 선택 행은 돌려주지 않는다(974: 점수·평면 거리로 내부 선택). 첫 근접 성공은 `state["perception"]` 을 덮고(4508), 두 번째는 검출이 유효해도 직선·dry run·도킹 검사에서 거부되면 첫 경로로 돌아간다(4771). `waive_far_confirmed` 의 하단 면제 재호출(5362)은 `if not waive_kw` 일 때만 돈다(6231).
8. **근접 검출기의 높이**: `pocket_detector` 는 깊이 + `base_from_optical` 로 base 점·광선을 만들고(`_base_points` 316), `floor_z_m` 아래를 버리며, 띠를 prior 의 절대 높이로 잡고, `_classify_opening_rays`(694)는 **원래 카메라 원점**으로 교점을 다시 구한다. 포켓 중심 z 는 `prior.opening_centre_height_m` — 모두 바닥 0 기준. 코어의 파생 `floor_z_m` 은 EPAL 6 약 7.33 mm, T11 5 mm.
9. **차체 원점 높이**: `dls08_measured` 의 `base_link` 는 바퀴 축 0.125 아래, 곧 바닥면에 있다(A2a 스모크 `base_position_m` z ≈ −0.0002). 상위 3.3 의 "명시적 기준"은 이 값 0.0 과 출처(차체 모델)다.
10. **세대**: 배치 시뮬은 시작 때 만든 `IncrementalWheelOdometry`(`run_transport.py` 7017)를 계속 갱신하고 원거리 브리지는 `odom_epoch=0`(`recognition_bridge.py` 167). `SlamPoseTracker.version` 은 일반 보정마다 오르고 `reset_for_relocalization()` 은 별도 세대 번호를 주지 않는다.
11. **리보틱스 slam 인자**: 런처의 slam 은 `--use-perception --planning-target perception --recognition far --recognition-proposals learned`, NEAR=on 에서 `--near-capture-expected on --near-capture-lower waive`(`riib_scene.sbatch` 588–596). 상위 7 절의 두 사전 조건을 이미 만족한다. 장면 팔레트는 EPAL 6, 차체는 `dls08_measured`(포크 간격 0.3725).
12. **진단 오차**: `FarRuntime.stop_apply()` 가 `truth_face()` 에 받침 z 를 넘기지 않아(352·409) 높은 작업의 `used_error.height_m` 에 받침 높이만큼의 가짜 오차가 생긴다.

## 2. 바꿀 것

### 2.1 원거리 맞춤의 승강 높이 (`fork_fit(lift_m=)`)

- `fork_fit(spec, axis, setup, load, *, support_z_m=0.0, lift_m=0.0, m_req_m=...)`: 차선 판정을 `blade_bottom + lift_m`·`blade_top + lift_m` 로. 기본 0 은 지금과 같다.
- 넘길 승강은 **`LiftPlan.pick_m`**(삽입 때 관절 높이의 목표 = 집는 면, 0.13 장면에서 0.130 m). 구동 명령 `pick_command_m`(빈 포크 처짐 9.46 mm 를 더한 0.13946 m)이 아니다 — `fork_fit` 은 날의 실제 높이를 본다. 높은 집기면 `pick_m`, 아니면 0. `instance_fit` 은 미션을 모르므로 `fit_scene`/`fit_instance`/`_pockets` 에 선택 키워드 `lift_m` 을 두고, `FarRecognition`·`FarRuntime` 이 생성자 키워드로 받는다(높은 작업만 넘김 — 바닥 실행의 생성 인자는 그대로).
- 판정 의미: 관측한 배치 높이에서 계획한 삽입 승강이 차선 안에 드는지. 5 mm 차선 여유로 `관측 배치 높이 − pick_m` 의 통과 구간은 EPAL 6 x −42.5…+22.5 mm, T11 x −2.5…+22.5 mm, T11 y −17.5…+7.5 mm(6 절 ① 재계산). 밖이면 원거리에서 `lift_alignment_needed` 로 멈추고(2.4 보다 앞), 결과의 이유는 원거리 `no_pallet:lift_alignment_needed` 로 결과 문서에 적는다. T11 x 는 3 mm 낮게 읽어도 여기서 거부된다 — 이번 Isaac 장면은 EPAL 6 이라 이 범위는 단위 시험으로만 고정한다.
- `support_state == "uncertain"` 이면 `HEIGHT_REASONS`(`lift_alignment_needed` 만)를 지우는 지금 규칙은 그대로 — 다른 이유가 남으면 지금처럼 원거리에서 거부된다. 높이를 못 본 후보는 2.4 가 `support_unverified` 로 막는다.
- 형상·간격 범위: 실측 차체 간격 0.3725 에서 T11 x 는 `fork_spacing_adjust`, T11 y 는 `near_tracking_unavailable` 가 남는다(바닥과 같음). 그래서 **원거리 채택까지** 검증하는 것은 EPAL 6 x(실측 간격)이고, T11 은 "수직 이유가 사라짐"만 본다.

### 2.2 보정 전 기준점 `placement_raw`

- `fit_instance` 의 첫 패스(어느 면도 고정되지 않은 결정)에서 가설 키 `(face, label)` 별 `(u_centre, support_z)` 를 표로 둔다.
- 최종 채택 가설(마지막 패스의 `best`)의 키로 첫 패스 값을 찾아 **두 점**을 만든다(캡처 base 좌표):
  - **입구면 점** `face.centre_xy + face.left_xy · u_raw`, z = `support_z_raw` — 수직 잔차용. `support_z_raw` 는 앞면 점의 `base_link` z 에 맞춘 값이므로 수직 증거는 이 점에서 계산한다(상위 3.3). 같은 z 를 몸체 중심으로 옮기면 피치 보정 뒤 높이가 달라진다: 피치 +0.5°·절반 깊이 0.30 m 에서 −2.62 mm, 입구면 +21 mm 거부가 몸체 중심 +18.38 mm 통과로 바뀐다(Codex 2 차 P1-1).
  - **몸체 중심 점** 입구면 점 + `face.insertion_xy · depth/2`(지금 `pallet_centre` 와 같은 식) — 받침 사각형 검사용. 받침은 입구면에서 0.10 m 안쪽에서 시작하므로(`SUPPORT_SETBACK_M`, `riibotics_isaac_scenes.py` 417) 입구면 점은 명목 장면에서도 받침 밖이다(Codex 1 차 P1-1).
  - 첫 패스 표에 키가 없으면 `None` 이고 2.4 에서 `support_unverified`.
- `PocketCandidate` 에 `placement_raw_m: tuple | None = None`(`(entry_xyz, body_centre_xyz)`)을 더한다(기본값이 있어 다른 생성 지점은 그대로). 매개 후보(`parametric`)는 `None`(원거리 관측이 이미 알려진 형상만 받는다 — `candidate_to_observation`).
- **추적이 옮기지 않는다**(Codex 1 차 P1-2): `move()` 는 여러 관측의 보정된 중점으로 회전·이동하므로, 원시점을 옮기면 융합의 z 이동(예 −2 mm)이 원시 잔차(21 → 19 mm)를 바꿔 문턱을 넘나든다. 원시점은 **그 관측 프레임의 캡처 자세와 한 묶음**으로 두고 `move()` 에서 그대로 복사한다. 도킹·odom 승계에는 융합 자세를 쓴다.
- 기록: `_candidate_record` 에 `placement_raw_m`(기존 `left_m`·`right_m` 처럼 **리스트**로 — 튜플이면 `result.json` 을 읽은 재계산의 `used` 비교가 실패한다, 독립 검토 ③ 14)·`support_state` 를 **높은 작업 모드일 때만** 넣는다(`FarRecognition(raised=True)`) — 바닥 실행의 원거리 기록 키는 그대로(6.3).

### 2.3 캡처 자세의 롤·피치와 원점 높이

- 원거리 판정은 정지 프레임에서 하므로(1.6), **배치 훅**(`far_recognition_hook`)이 **높은 작업일 때만** 그 자리의 `robot.get_world_pose()` 쿼터니언에서 롤·피치(오른손 `R_z R_y R_x`, Isaac 참값 = 모의 IMU 입력, 상위 3.3)를 읽어 `FarRuntime.stop(..., raised_capture=...)` 로 넘긴다. 정지의 근거는 훅 시점 선속도가 아니라 **캡처의 자세 검사**다: 배치의 `SensorCapture`(`perception_adapter.py` 432)는 시작 자세 대비 매 렌더 스텝의 이동·회전을 검사해 넘은 캡처를 버리고, 받아들인 캡처의 끝 자세가 `accepted_pose` 다(Codex 2 차 P2). 그래서 롤·피치는 그 검사를 통과한 캡처 직후의 한 표본이고, 선속도는 보조 기록으로만 둔다. 라이브 경로(`far_recognition_submit_hook`)는 수락 프레임을 다음 틱에 넘겨 훅 자세가 프레임과 같은 표본이라는 보장이 없지만, 높은 라이브 작업은 이미 `surface_unsupported:live` 로 사전 거부되므로(`raised_job.py` 130) 연결하지 않는다.
- **수평 차체 가정과 상한**(독립 검토 ③ 1–4, 후속 검토 1·2, 총괄 2026-12-04 승인): 원거리 맞춤의 배치 높이(2.1), 근접 검출의 받침 좌표 띠(2.6), 원거리 추적의 z 매칭, 캡처 시각 근사(위)는 모두 차체가 거의 수평이라는 가정에 기댄다 — 차체 좌표의 z 를 평면 높이처럼 다루기 때문이다. A2a Isaac 실행의 차체 기울기 표본(`samples[].base_tilt_rad`, 12 틱마다)은 최대 0.035°(p95 0.029°; `la2a_smoke_83387ee6{,_exit}`·`la2a_floor_aisle_83387ee6`)이고 검토 반례(0.4–0.5°)는 이보다 한 자릿수 크다. 표본이 성기므로 이 값은 크기의 근거일 뿐이고, 상한은 **검사로** 세운다. 문턱 **0.05°(0.87 mrad)는 Isaac 장면에서 잰 시뮬 값이며 실차 문턱이 아니다** — 계획과 코드 주석에 그렇게 적는다(총괄 조건 ①).
  - **지연을 덮는 미끄럼 창**(후속 3·4·6 P2): 픽셀 지연을 특정하지 않는다(정지 캡처의 66.667 ms 는 미검증, 주행의 24 틱은 다른 렌더 조건, `lag_fit` 은 탐색 끝점 48 틱에서도 `accepted=True` 라 상한을 검증하지 못한다 — 후속 4 가 합성 50 틱 입력으로 확인). 대신 높은 작업에서만 러너가 정착 스텝을 포함한 **첫 물리 스텝부터** 매 스텝 차체 롤·피치를 버퍼에 넣고(정착은 음의 틱 — 영상 실행은 정착 중에도 렌더하므로 틱 0 하한을 두지 않는다, 후속 6 P2), 프레임을 처리하는 틱 t 에서 **미끄럼 창 [t − W, t] 의 최대 절대 기울기**로 판정한다(W = 480 틱 = 4 s). 국면·구간·초기화가 없다 — 모든 프레임(원거리 주행·원거리 정지·근접)에 같은 규칙이라 코어의 `observe` 설치와 런타임 `next_leg` 의 사건 차이(후속 6 P2)에 묶이지 않는다. 오른쪽 끝은 처리 시각이 덮고(픽셀 시각 ≤ 처리 시각), 왼쪽 끝은 픽셀 지연 ≤ W 이면 덮는다. W 의 근거: 측정된 주행 렌더 지연 24 틱(`docs/validation/2026-10-19-isaac-recognition-far-capture.md` 60)의 20 배이고, 지연 근거는 **5 절 0 단계 Isaac 탐침**에서 직접 잰다(후속 7 P2 — `lag_fit` 은 이력이 잘리면 탐색 끝을 넓혀도 짧은 미식별 값을 내고, 정지·근접 캡처는 매 스텝 렌더를 강제해 주행 지연으로 수락 픽셀의 나이를 말할 수 없다): 정지 상태 강제 렌더 캡처 루프와 주행 프레임 경로 각각에서 매 틱 거리로 시각을 새긴 표지 상자를 두고, 수락한 깊이 영상의 표지 깊이로 그 픽셀의 출처 틱과 나이를 직접 읽는다. 측정 최대가 W/2(240 틱)를 넘으면 W 를 다시 정한다. 스모크의 주행 `lag_fit` 은 정착부터의 전체 이력을 넘기고 식별(`accepted`)되고 탐색 끝보다 짧은 값만 진단으로 적는다(미식별·`None`·이력에 잘린 값은 근거로 세지 않음). 실측 최대 0.035° 는 실행 전체의 최대라 W 를 키워도 통과 여부가 바뀌지 않는다(창이 넓으면 보수적일 뿐). 판정: (가) 원거리 주행 프레임은 처리 시점 창 최대가 0.05° 를 넘으면 기존 `skipped` 분기로 적합·추적 갱신 전에 빼고 `.npz` 를 저장하지 않는다(`recompute_far_recognition` 은 이미 같은 프레임을 건너뜀). (나) 원거리 정지와 근접 캡처는 수락 시점 창 최대가 넘으면 재시도하지 않고(재시도는 지연 픽셀을 다시 받을 수 있다 — 후속 검토 1, 가짜 카메라 재현) **그 자리에서** 끝낸다: 원거리 정지는 표적 채택 전에, 근접은 검출 전에, 2.5 의 멈춤과 같은 기록 후 `hooks.require(False, "surface:support_unverified")`(`CaptureFailure` 로 내면 `perception_capture_failed:*` 로 끝나고 진단에만 남기면 검출이 계속된다 — 후속 3 P1). 실측 0.035° 에서는 거의 걸리지 않을 문턱이고, 걸리면 총괄 조건 ② 대로 다시 정한다.
  - **재생으로의 전달**(후속 4 P1): 형식 2 재생은 캡처 안의 물리 스텝을 돌리지 않으므로, 높은 작업에서만 `Capture.capture` 응답의 진단 딕셔너리에 수락 시점 창 [t − W, t] 의 `tilt_window = {max_abs_roll, max_abs_pitch, samples}` 를 싣고(원거리 주행 프레임은 프레임 기록에 처리 시점 창 최대를 남김), 코어의 조기 거부·`FarRecognition.stop` 요청은 그 응답 값만 읽는다 — 재생은 기록된 응답에서 같은 판정을 얻는다. 원거리·근접 초과 실패가 각각 같은 사유로 재생되는지 시험한다. 바닥은 응답이 그대로다.
  - **수직 잔차는 창의 최악값**(후속 검토 2): 2.4 의 수직 잔차를 끝 자세 하나가 아니라 창 안 모든 자세 표본으로 계산해 **최대 잔차**가 허용 안이어야 통과한다. 그래서 원거리 응답의 `raised_capture` 에는 롤·피치 한 쌍 대신 정지 캡처 국면의 `(roll, pitch)` 표본 목록(`tilt_window.samples`)을 담고, 2.4 의 함수는 그 목록을 받아 최대 잔차를 계산한다 — 원거리 시도에 보존되므로 근접 뒤 삽입 진입에서도 읽힌다(후속 3 P1) — 취득 −0.05°·끝 +0.05° 에서 실제 23 mm 가 18.64 mm 로 읽혀 통과하는 경우를 막는다. 사각형 검사(큰 어긋남)는 끝 자세로 한다.
  - **버린 프레임의 기록**(총괄 조건 ②): 원거리 주행 프레임 제외 수와 전체 대비 비율, 정지·근접 캡처의 기울기 끝냄 수, 캡처별 창 최대와 실행 전체 최대를 결과(`raised_tilt`)에 남기고 5 절 스모크 결과에 적는다. 버린 프레임 때문에 인식이 늦어지거나 실패하면 문턱을 다시 정한다(총괄).
  - 0.05° 에서 남는 영향: 원거리 입구면 3.16 m 2.8 mm(EPAL 6 x 통과 구간 +22.5 mm 에 공칭 0 mm 후보 여유 19.7 mm), 추적 주행·정지 양쪽 2.7 m 합 4.7 mm(관측 문턱 합 11.7 mm 안), 첫 근접 입구면 3.15 m 2.75 mm·팔레트 뒤 3.3 mm(하단 띠 ±6 mm 안). 수직 허용 20 mm 근처 후보의 원거리 `lift_alignment_needed` 는 거짓 거부(안전 쪽)로 결과에서 센다. 실차는 이 가정을 그대로 쓰지 않는다(범위 밖).
- 원점 높이 기준 `{"base_z_m": 0.0, "source": "chassis_model:<모델 디렉터리> base_link on the floor plane"}`. 차체 모델 디렉터리가 `dls08_measured` 가 아니거나 `base_link` 원점이 바퀴 축 반지름만큼 아래가 아니면(URDF 앞바퀴 관절 z = 바퀴 반지름) 기준 없음 → `support_unverified`. 평탄 장면의 정지 모델 기준임을 기록에 남긴다(A2a 스모크의 실제 z −0.0002 m, 오차 0.2 mm).
- 저장 위치(Codex 1 차 P2-2): `FarRuntime.stop_apply` 가 원거리 응답에 `raised_capture = {stamp_ns, roll_rad, pitch_rad, speed_mps, base_z_m, source, control_base, odom_base}` 를 붙이고(`control_base` = 그 정지의 제어 자세 x·y·yaw, 지도 xy 변환용; `odom_base` = 같은 정지 요청의 odom 자세, 2.5 의 원거리 기준 고정용), 코어 `_far_adopt` 는 **키가 있을 때만** `attempt["recognition"]["raised_capture"]` 로 옮긴다(키 목록 튜플에 넣지 않음 — 바닥 기록에 `None` 키가 생기지 않게).
- 진단(Codex 1 차 P2-6, 4 차 P2): 높은 작업에서만 `truth_face(..., support_z_m=)` 에 **캡처 당시 Isaac 팔레트의 `base_link` 기준 바닥 높이**(참값)를 넘겨 `used_error.height_m`·`detector_error.height_m` 의 가짜 오차를 없앤다. 공칭 받침 상면(0.13)을 넘기면 팔레트가 10 mm 높아 포켓 z 가 0.201 인 경우에도 오차 0 으로 기록되므로 쓰지 않는다. 기존 오차 키는 실제 참값 기준 그대로다. **참값 높이는 음수일 수 있다**(Codex 5 차 P1): `aisle_rack_level` 은 바닥에서 집으므로 전방 2.5 m 팔레트를 피치 −0.5° 에서 보면 바닥이 `base_link` 에서 약 −21.8 mm 이고, `truth_face` → `face_poses` → `fork_fit` 은 음수 `support_z_m` 에 `ValueError` 를 내 유효한 원거리 인식이 미션 실패로 끝난다(`far_recognition_runtime.py` 352·409, `recognition_truth.py` 146, `fork_fit.py` 148). 그래서 높이를 `fork_fit` 에 넣지 않는다: 포켓 쌍 선택은 지금처럼 팔레트 로컬 좌표·높이 0 에서 하고, 고른 두 포켓 중심을 캡처 당시 Isaac 팔레트·차체 자세(6 자유도)로 `base_link` 에 옮겨 포켓별 z 를 얻는다 — 음수 높이와 기울어진 자세가 그대로 남는다. **면 위의 점과 삽입 방향도 같은 변환으로 옮긴다**. 카메라를 향한 면을 거르는 첫 검사는 변환한 **3 차원** 삽입 방향과 원본 캡처의 카메라 원점으로 하고(xy 투영이면 높이 성분이 빠져 부호가 뒤집힐 수 있다: T11 0.66 m 폭·카메라 0.27 m·롤 +0.5°·`+y` 면 월드 y −2 mm 에서 3 차원 +0.36 mm, xy −0.87 mm — Codex 7 차 P2), 통과한 면 사이의 `used_yaw` 비교와 `used_error`·`single_error`·`detector_error` 의 `yaw_rad`·`lateral_m`·`along_m`·`distance_m` 에는 그 방향의 xy 투영 yaw 를 쓴다 — 포켓 중심만 6 자유도로 옮기고 면 yaw 는 평면 값으로 두면 기울어진 장면에서 다른 좌표계끼리 오차를 잰다(Codex 6 차 P2, `recognition_bridge.py` 53). 이 6 자유도 표본은 러너가 정지 훅에서 이미 읽는 두 객체의 위치·쿼터니언으로 **높은 작업에만** 별도 진단 인자로 넘긴다 — 기존 평면 인자·주행 기록(`record_step`, `lag_fit` 의 실제 입력)은 그대로라 `lag_fit` 과 바닥의 `FarRecognition.stop` 요청 해시는 바뀌지 않는다. 바닥 작업은 지금 경로 그대로.

### 2.4 받침 증거 (순수 함수 + 코어 호출 자리 그대로)

- 순수 함수 `raised_job.perception_support_evidence(entry_xyz, centre_xyz, roll, pitch, base_z_m, control_base, support_rect, surface_m, state)` → `(verdict, detail)`, verdict ∈ `None | "support_mismatch" | "support_unverified"`:
  - `state == "uncertain"`, 원시점 없음, 원점 기준 없음, 비유한 → `support_unverified`.
  - 회전 `R = R_y(pitch) R_x(roll)` 로 두 점을 수평 base 좌표로 옮긴다: `z = base_z − x sin(pitch) + (y sin(roll) + z_b cos(roll)) cos(pitch)`, 수평 성분은 같은 회전의 x·y 를 `control_base` 의 yaw·x·y 로 지도에 놓는다.
  - **몸체 중심**의 지도 xy 가 받침 사각형 밖 → `support_mismatch`. 그리고 삽입 진입에서 **실제로 채택한 최종 표적**(`planning_pickup`, 융합·근접 보정 뒤)의 몸체 중심도 같은 사각형 안이어야 한다(독립 검토 ③ 6 — 원시 중심만 보면 보정이 표적을 사각형 밖으로 옮겨도 놓친다). 사각형 검사는 큰 어긋남을 잡는 검사다: 받침은 입구면 0.10 m 안쪽부터 시작하므로 몸체 중심에서 받침 가까운 끝까지 d/2 − 0.10(EPAL 6 0.20/0.30 m), 컨베이어 옆 여유 0.25 m 로, 위치추정 오차 수십 mm 로 판정이 바뀌지 않는다(③ 5). 경계 근처 판정의 정밀도는 주장하지 않는다(바닥 집기면 사각형 검사 없음; truth 의 `support_evidence` 와 같은 사각형 식).
  - **입구면 점**의 수직 잔차 `|z − surface_m|` ≤ `PERCEPTION_SUPPORT_TOL_M`(0.02, 새 상수) → 통과, 아니면 `support_mismatch`. 받침 상면은 Isaac 에서 수평이므로 평면 변환은 높이 비교로 줄어든다. `detail` 에 잔차·지도 xy·사용한 롤·피치를 남긴다.
  - `visible`·`coplanar`·`physical_edge` 는 모두 받는다(상위 3.3).
- 코어의 호출 자리(접근 도착의 `hooks.surface_evidence()`)는 그대로 둔다. 러너 훅이 모드로 갈린다: truth 는 A2a 그대로, 인식은 코어 상태의 채택 원거리 시도(2.5 가 보존한 원거리 시도 번호의 `recognition.used.placement_raw_m`·`support_state` + `recognition.raised_capture`)와 2.5 의 승계 판정을 읽어 위 함수를 부른다. 코어에 새 포트 호출을 만들지 않는다.
- 허용 0.02 는 시험 ② 의 합성 퍼짐으로 다시 정하되 0.03 을 넘기지 않는다(상위 3.3). 인식 허용은 **truth 의 `SUPPORT_EVIDENCE_TOL_M`(0.02, A2a)과 분리한 상수**다 — 인식 쪽을 재조정해도 A2a truth 판정은 움직이지 않는다(Codex 3 차 P2). 시험은 상수 이름에 묶는다(고정 21 mm 가 아니라 `TOL + 1 mm`).

### 2.5 근접 재캡처의 증거 승계

상위 3.3 의 규칙 그대로. 높은 작업(pick 또는 drop > 0)의 slam 실행에서만 켠다.

- **원거리 기준 고정**: 원거리 채택 때 그 **원거리 시도 번호**와 채택 팔레트 중심(`used.pallet_centre_m` → 캡처 시점 `odom_base` 로 odom)·yaw 를 `odom` 좌표로 고정하고, 위치추정 세대를 함께 둔다. **세대 = odom 인스턴스의 연속성 토큰**: 배치는 `IncrementalWheelOdometry` 인스턴스 수명 동안 0, odom 이 새로 만들어지거나 재위치추정으로 원점이 바뀌면 오른다. `SlamPoseTracker.version`(일반 보정 번호)은 세대가 아니다(Codex 1 차 P2-4).
- **근접 검출의 첫 필터**: 높은 작업이면 `_near_expected_site` 대신 고정한 odom 기준을 근접 캡처 시점의 `base_link` 로 옮겨 `ExpectedSite` 중심으로 쓴다. 반경·축은 지금 규칙(기본 `gate` 0.20 m, `waive` 0.15 m·15°) 그대로.
- **채택 행 식별**(Codex 1 차 P2-3): 검출기는 바꾸지 않는다. 채택된 관측의 두 포켓에서 `expected_candidate` 와 같은 식으로 함의 중심·yaw 를 계산해 후보 행 중 중심 1 mm·yaw 0.01 rad 안의 행을 채택 행으로 본다. 0 개 또는 2 개 이상이면 `support_unverified`.
- **가설 묶기와 유일성**: 같은 `plane_index` 안에서 함의 중심 ≤ 0.05 m·축 차 ≤ 15° 인 행을 **연결 성분**(단일 연결)으로 묶어 가설 하나로 본다. 0.11·0.15·0.19 m 처럼 인접 쌍만 0.05 안인 사슬은 한 성분이지만, 성분의 중심 폭이 0.10 m 를 넘으면 두 팔레트를 섞었을 수 있으므로 `support_unverified`. 성분이 odom 기준 0.20 m·15° **안에 있다**는 것은 **구성 행 하나라도** 위치·축 조건을 만족한다는 뜻이다(평균 중심이 아님 — 0.18·0.22·0.26 의 성분은 0.18 행 때문에 안에 든다, Codex 2 차 P2). 안에 든 성분이 **정확히 하나**이고 그것이 채택 행을 품을 때만 승계한다. 둘 이상 → `support_unverified`.
- **하단 면제 재호출이 채택된 경우**: 채택 행은 그 재호출의 `inside` 행에서 찾고, 유일성에는 그 재호출이 돌려준 전체 행을 쓴다(`core.py` 5372).
- **판정 시점 = 새 표적·경로 반영 전**(Codex 2 차 P1-2): 첫 근접 성공은 `observe_succeeded()` 진입 직후 `state["perception"]` 을 덮고(4508) 그 뒤 `planning_pickup`·새 계획·직선/dry run 검사를 거쳐 접근 경로를 설치한다(4597, 5622). 증거만 폐기하고 이 흐름을 계속 타면 새 근접 자세로 접근을 다 주행한 뒤에야 삽입 진입 훅이 멈춘다. 그래서 높은 작업의 근접 채택은 **`state["perception"]` 을 덮기 전에** 승계 판정을 하고, 다중 가설·채택 행 식별 실패·세대 변경이면 그 자리에서 미션을 삽입 진입 훅과 같은 끝 경로(`support_unverified`)로 멈춘다 — 새 `planning_pickup`·접근 경로를 설치하지 않는다. 통과면 지금 흐름 그대로.
- **두 번째 근접 재캡처는 이번 범위 밖**(독립 검토 ③ 12·13): 리보틱스 런처는 `NEAR_RECAPTURE_GAP` 이 비어 있으면 두 번째 근접을 켜지 않아(`riib_scene.sbatch` 18·598) 5 절의 Isaac 실행이 이 경로를 한 번도 지나지 않고, 실측 모델에서 포크 끝–입구면 0.30 m 간격이면 카메라–입구면이 0.631 m 로 검출기 최소 수평거리 0.80 m 안쪽이다. 그래서 높은 작업에서는 `--near-recapture-gap-m`(`args.near_recapture_gap_m is not None`)을 `combination_refusal` 이 `surface_unsupported:near_recapture` 로 거부한다. 켤 때의 규칙(기하 검사 통과 뒤·교체 직전 승계 검사, 다중 + 기하 통과 → 멈춤, 다중 + 기하 거부 → 첫 경로, 같은 세대에서만 첫 판정 유지, 원거리 기준 대조, `CaptureFailure` 와 `no_pallet` 의 종료 경로 구분)은 Codex 3 차 표에 남기고 별건으로 한다.
- **멈추는 방법**(Codex 3 차 P2): 거부한 근접 시도 번호·`applied=False`·승계 판정을 `state["support_evidence"]` 에 먼저 기록하고 `hooks.require(False, "surface:support_unverified")` 로 끝낸다 — 삽입 진입 훅의 거부(`core.py` 662)와 같은 경로라, 러너가 예외를 받아 다음 물리 스텝 전에 바퀴 0·승강 유지를 적용하고(`run_transport.py` 11814·11844), 기록기가 마지막 틱 사유와 예외 형식·문구를 닫으며, 재생이 이를 비교한다(`boundary_replay.py` 357). `stop=True` 반환은 시간 예산 초과로, `_raised_fail()` 은 `recovery_required:` 를 붙이므로 쓰지 않는다.
- **세대 변경**: 원거리와 근접 사이 세대가 바뀌면 증거 폐기.
- 기록: `state["support_evidence"] = {far_attempt, far_ref_odom, generation, near: [{rows, components, adopted_row, within, kept, applied}], verdict}`(높은 작업만).

### 2.6 근접 검출기의 받침 기준 (입력 변환, 검출기 서명 그대로)

- 검출기 키워드 대신 **입력을 받침 좌표로 옮긴다**(Codex 1 차 P2-5): 순수 함수 `support_frame.lowered(detector_input, s)` 가 `base_from_optical` 의 평행이동 z 에서 `s` 를 뺀 사본을 만든다. 점·광선·카메라 원점이 모두 이 변환에서 나오므로(1.8) `floor_z_m` 필터·띠·`_column_grid`·`_classify_opening_rays`·`lower_band_is_clipped`(받침 상대 `floor_z_m` 과 상대 밑판 높이 비교 — 그대로)가 한꺼번에 받침 기준이 된다. 출력은 `support_frame.raised(detection, s)` 가 포켓 중심 z 에 `s` 를 더한다. `ExpectedCandidate.centre_m` 은 xy 라 되돌릴 z 가 없다. 수직 증거로 쓰지 않는다(상위 3.3).
- 코어는 높은 집기에서만 `detector_input` 을 바꾼 뒤 지금 경로(`detect_pockets_expected`, 그리고 같은 입력을 쓰는 `_near_lower_waiver` 재호출)를 그대로 부른다 — 키워드가 `waive_kw` 에 섞이지 않으므로 하단 면제 재호출도 같은 높이로 돈다. 바닥은 `detector_input` 을 건드리지 않는다.
- **원거리 기준 검출도 같은 변환**(Codex 3 차 P2): 하단 면제 재호출은 원거리 `detector_reference` 가 `valid` 여야 열린다(`core.py` 5330). 그 원거리 기준 검출(6237)을 바닥 기준으로 두면 0.13 받침 위 EPAL 6 의 점은 최대 0.100 m 인 개구 띠(`pallet_prior_epal6.yaml` 5)에 하나도 들지 않는다. 그래서 높은 집기의 원거리 정지에서도 기준 검출에 받침 좌표 사본을 주고, 관측 z 복원과 `support_frame_m` 기록을 같이 한다. 학습 원거리 적합(`far_recognition_hook`)에는 원본 `scene_input` 을 그대로 넘긴다.
- 기록: 높은 작업의 근접 시도에 `support_frame_m = s`. 입력의 `base_from_optical` 기록(`attempt["base_from_optical"]`)은 원래 값 그대로 둔다(변환은 기록 뒤). 변환한 사본은 검출 호출에만 주므로 `pocket["capture"]`·원거리 적합·인셋·도킹 xy 는 원본 `scene_input` 을 계속 쓴다.
- **오프라인 재계산 경로**(Codex 2·3·8·9 차 P2): `tools/diagnose_detection.py` 는 높은 기록을 **명시적으로 거부**한다 — 실행 단위 `lift_surfaces` 가 높은 작업이면(집기 0 인 `aisle_rack_level`·캡처 실패 기록 포함) 깊이 파일을 열기 전에 `raised record not supported (A2b)` 로 그 입력 디렉터리만 건너뛰고 그렇게 출력한다(같은 호출의 다른 입력은 끝까지). 이 도구를 높은 기록까지 넓히려면 받침 좌표 변환·참값 z 이동만이 아니라 지금 도구의 빈틈(시도별 `near_plane_options` 를 읽지 않음 1019, 팔레트 기울기를 보지 않는 참값 상자 866, 캡처 실패 시도의 없는 `.npy` 에서 CLI 중단 977·1115, 차체 절대 기울기 0.06° 한도 122)을 함께 고쳐야 하는데, 넷 모두 바닥 기록에도 있는 기존 한계이고 A2b 의 판정·검증 경로(러너 기록, `recompute_far_recognition`)는 이 도구를 쓰지 않는다. 그래서 확장은 별건으로 두고 이번에는 거부만 한다(바닥 기록은 지금과 같음). `tools/recompute_far_recognition.py` 는 기본 `FarRuntime` 을 만들어 `used` 를 통째로 비교하므로(91, 172) 높은 기록이면 `lift_m`(= 기록된 `pick_m`)과 `raised=True` 를 복원한다. 바닥 기록에서는 지금과 같다(시험).
- **`--repeat-captures`**(진단, 첫 근접 캡처에서 반복 묶음): 높은 작업에서는 `combination_refusal` 이 `surface_unsupported:repeat_captures` 로 거부한다(변환을 반복 호출마다 맞추는 대신 — 진단 경로라 범위를 넓히지 않음).
- **카메라 높이 위험(상위 8 절)**: 승강 0 카메라(0.27)에서 0.13 받침 위 EPAL 6 윗면(0.274)은 카메라 높이 위라 윗판 띠를 앞면으로만 본다. 시험 ③ 이 먼저다. 근접 검출이 높은 면에서 안 되면 상위 8 절대로 **높은 작업 전용 근접 생략 분기**(원거리 자세·증거를 그대로 유지)를 이 PR 에서 만들고 시험한다 — 그 판단은 ③ 결과로 하고 결과를 이 계획에 적는다. **A2b-1 합성 결과**(`tests/unit/perception/test_support_frame.py`, 잡음 없는 상자 렌더, 카메라 0.27 m, EPAL 6 x 면, 받침 앞 끝 0.10 m 후퇴, 팔레트 중심 x 1.7–2.6 m 를 0.1 m 간격): 0.13 받침 위에서 원래 입력은 10 곳 모두 `no_opening_pattern`, 받침 좌표 입력은 4 곳(1.9·2.0·2.2·2.3 m) 유효 — 같은 리그의 바닥 팔레트는 7 곳 유효다. 유효한 곳의 포켓은 바닥 팔레트 판독과 2 mm 안에서 같다. 이 리그는 바닥에서도 격자 위상에 따라 빠지므로(T11 은 바닥에서도 1 곳) 비율은 Isaac 판정의 근거가 아니다. T11 x 0.6 은 같은 리그(x 1.4–3.2 m, 0.05 m 간격)에서 바닥 4 곳, 받침 좌표 4 곳(2.15·2.9·2.95·3.2 m) 유효이고 원래 입력은 0 곳이다(구현 리뷰 1 차 P2-3, 2.15·2.95 를 시험에 고정). 근접 생략 분기는 만들지 않고, 5 절 스모크에서 높은 면 근접 검출이 실패하면 그때 정한다.

### 2.7 조합 거부

- `combination_refusal`: `surface_unsupported:perception` 자리 표시를 뺀다. 남는 것: `--recognition` ≠ far → `no_far_recognition`, slam 인데 `--near-capture-expected` ≠ on → `near_unexpected`. 더함: `--repeat-captures` → `repeat_captures`(2.6), `--near-recapture-gap-m` → `near_recapture`(2.5). 인식 자세인데 slam 이 아닌 경우는 새 사유를 만들지 않는다: `--recognition far` 는 인자 파서가 `--use-perception and --slam-feedback` 없이는 이미 거부하고(`run_transport.py` 2059, `combination_refusal` 전), `--recognition off` 는 `no_far_recognition` 에 걸린다(Codex 8 차 P2).
- 근접 생략 분기를 만들게 되면(2.6) 그 분기는 NEAR=on 의 높은 작업에서만 켜지고 기록에 남는다.

### 2.8 받아들인 한계와 추가 검사 (독립 검토 ③ 7–11)

- **받침의 물리적 식별**(③ 7·10, 후속 검토): 인식 증거(`visible`·`coplanar`·`physical_edge`, 상위 3.3)는 관측한 평면이 **어느** 받침인지 확인하지 않고, A2a 의 끝 판정(80 mm·8 mm·2°)도 받치는 물체의 이름을 보지 않는다. 12 판의 새 참값 안착 검사(90 %·5 mm·0.5°)는 그 문턱이 정착 데이터 근거가 없고 미등록 충돌 상자(장면 `visuals` 의 `wall`)가 같은 자리에서 받치면 여전히 통과해 (후속 검토) **뺀다**. 대신 **실제 물리 장면에 겹침 질의**를 해 받칠 수 있는 다른 물체가 없음을 두 번 확인한다(후속 4·5·6 — 장면 JSON 이나 원본 해시로 충돌체를 미리 열거하면 원본 USD 에 더해진 판, 기본 무대의 기둥·배럴, 셋업 뒤 `--new-obstacles` 상자를 놓친다). 질의 = PhysX `get_physx_scene_query_interface().overlap_box`(`planar_lidar.py` 가 이미 쓰는 인터페이스) — 실제 팔레트 자세의 발자국(yaw 포함, 각 변 +0.02 m)을 바닥으로, z 는 [지정 면 − 0.05 m, 실제 팔레트 밑면 + 0.02 m] 인 회전 상자로 그 순간 무대의 모든 충돌 형상과 겹치는 것을 받는다(실제 형상과의 겹침이라 회전 상자의 AABB 과대가 없다). 제외 = 지게차 하위(`/World/Forklift`), 그 팔레트 자신, 지정 받침(`/World/Supports/<이름>`), 그리고 그 질의의 지정 면이 바닥이면(**집기·놓기 모두** — `aisle_rack_level` 은 바닥에서 집는다, 후속 8 P1) **기하로 판별한 바닥** — 다음을 모두 만족하는 적중만: (i) 강체가 없거나 정적인 충돌 형상(`rigid_body` 가 비었거나 `RigidBodyAPI` 가 없음 — 움직이는 바디는 바닥이 아니므로 언제나 장애물; 아래 무대 전제 (b) 가 시간 표본을 막으므로 정적 형상의 USD 기본 시각 범위가 질의 시각 범위와 같다, 후속 8·9 P2), (ii) 월드 상면 z ≤ 0.001 m — `UsdGeom.Plane` 은 위 방향 법선이고 원점의 월드 z, 그 밖은 월드 AABB 의 최대 z, 빈 범위는 바닥 아님(빈 범위의 `GetMax()[2]` 는 큰 음수라 숫자 비교만 하면 통과한다 — 후속 8 P2), (iii) 실효 `physxCollision:restOffset` ≤ 0.001 m(미설정은 PhysX 기본 0) — 상면 0.8 mm 판도 restOffset 3 mm 면 팔레트를 3.8 mm 에 받친다(후속 8 P1). 셋을 만족하는 형상이 받치는 높이는 ≤ 2 mm 라 바닥과 구별되지 않는다(팔레트 자신의 restOffset 은 러너가 0 으로 둔다, `run_transport.py` 4510). **무대 전제**(후속 9): 질의는 상자와 기하가 겹치는 형상만 보므로, 높은 작업은 셋업에서 무대를 한 번 순회해 `/World/Forklift`·`/World/Pallet` 밖의 모든 `CollisionAPI` 프림에 대해 (a) 실효 restOffset ≤ 0.001 m — 그러면 어떤 형상도 자기 기하보다 1 mm 넘게 위에서 받치지 못하므로 질의 z 하한(지정 면 − 0.05 m)이 지지 가능한 기하를 모두 덮는다(상면 −51 mm·restOffset 55 mm 판 같은 반례를 막음), (b) 그 프림과 모든 조상의 변환 속성에 시간 표본이 없음을 확인하고, 하나라도 어기면 시작 전에 `surface_unsupported:stage_offsets` / `surface_unsupported:stage_time_sampled` 로 거부한다(시작 전 거부라 형식 2 재생 대상이 아니다, A2a 의 시작 전 거부와 같음; 위반 프림 경로·값을 결과에 남김). 바닥 작업은 이 순회를 하지 않는다. 바닥 판별에 이름 토큰은 쓰지 않는다(`FLOOR_TOKENS` 는 운영 무대의 바닥 타일 `SM_floor28`·`SM_floor30` 을 놓치고 `SM_FloorDecal_*` 이름의 별도 판을 바닥으로 넘긴다 — 후속 7 P1). 남은 충돌 프림 경로가 하나라도 있으면 거부한다 — 바닥 위 4 mm 판은 상면 0.004 m 라 바닥 집기·놓기에서 걸리고, 높은 면의 질의는 상자가 지정 면 − 0.05 m 에서 시작해 그 아래 바닥을 보지 않는다. 포트 응답은 경로마다 `(경로, rigid_body, 정적 여부, 상면 z 또는 빈 범위, restOffset)` 로 남겨 재생이 같은 바닥 판별을 한다. 질의는 `fork_load_state` 와 같이 **기록되는 포트**(`support_overlap`, 응답 = 정렬된 프림 경로 목록)로 감싸 형식 2 재생은 기록된 응답을 돌려준다(후속 5 P1). (가) **집기 사전 검사**: `drive()` 의 **첫 기록 틱**(주행 명령 전, `run_transport.py` 6709 의 초기 기록 틱)에서 지정 집기 받침에 대해 질의하고 걸리면 `surface_unsupported:footprint_obstructed` — 셋업 구간에서 부르면 기록 포트가 응답을 남기지 못하고 셋업 스냅숏 전에 끝나 형식 2 가 재현하지 못한다(후속 7 P1). (나) **놓기 끝 검사**: 끝 판정 때 실제 팔레트 자세로 지정 놓기 면에 대해 질의하고 걸리면 `surface:drop_obstructed` 로 끝 판정 실패 — 끝 판정 시각의 무대이므로 그때 남아 있는 `--new-obstacles` 상자도 걸린다(후속 6 P1). 이 두 검사를 통과하면 팔레트를 받칠 수 있는 물체가 지정 받침(놓기가 바닥이면 바닥)뿐이므로 A2a 의 높이·기울기 판정이 지정 받침 안착을 뜻한다. 기본 무대에 대한 조건(허용 목록·매니페스트)은 두지 않는다 — 기본 무대의 충돌체는 발자국과 겹칠 때만 문제이고 질의가 그것을 직접 본다(후속 6 P1 둘). 두 장면(`conveyor_raised`·`aisle_rack_level`)이 통과하는지 단위 시험으로 고정한다(후속 5 의 계산: 발자국 +20 mm 에서 장면 JSON 의 다른 충돌체까지 최소 간격 `conveyor_raised` 집기 169 mm·명목 놓기 230 mm, `aisle_rack_level` 136 mm·180 mm; 기본 무대 충돌체까지 포함한 확인은 Isaac 스모크의 `support_overlap` 기록).
- **증거의 유효기간**(③ 8, 후속 검토): 같은 세대 안에서 관측 뒤 팔레트가 내려앉거나 기울면 인식 증거는 과거 상태다(근접 포켓 z 는 prior). 인식 판정의 시점은 상위 3.3 의 설계(관측 시점의 증거)이고, 시뮬 팔레트는 정지한 받침 위에 놓여 외력이 없다. 관측과 삽입 사이 지지 상태의 변화는 A2a 의 간섭·승강 판정과 끝 판정이 잡는 범위까지만 본다 — **받아들인 한계로 결과 문서에 적는다**. 후속 3 은 외력 없는 두 고정 장면에서 통과로 이어지는 구체적 경로를 찾지 못해 이 한계를 받아들였다(`conveyor_raised` 실제 집기에서 무게중심 투영이 밑판–받침 접촉 껍질 경계에서 240 mm 안, 관측 전 120 스텝 정착, 접근 중 팔레트 외곽을 장애물로 봄). 범위는 이 두 장면이다.
- **근접 후보 행의 과대 계수**(③ 9): 검출기는 위치 필터에 넣을 행을 먼저 만들고 윗판·가림·광선 조건은 선택 뒤에 본다. 그래서 채택될 수 없는 이웃 행도 성분으로 세어 `support_unverified` 를 낼 수 있다 — 안전 쪽(거짓 거부) 오류다. Isaac 결과에서 이 사유로 멈춘 수를 센다.

- **실패 종료의 승강 유지 재생**(③ 11, 후속 검토): 실행에서는 `fork_load_state` 가 물리 스텝이 채운 접촉으로 `loaded` 를, 물리 없는 재생에서는 초기값 `None` 으로 `unknown` 을 내 적재 중 실패의 유지 명령이 갈린다(검토에서 확인). `end_boundary` 는 이미 `core.raised_end_hold()` 를 거쳐 같은 훅을 읽지만 그 훅은 접촉 변수를 읽는 일반 람다라 **코어가 부른다고 응답이 기록되지는 않는다**(`boundary_record.py` 748). 그래서 `fork_load_state` 를 경계 기록기가 기록하는 포트로 명시적으로 감싸고(높은 작업만 부르므로 바닥 기록은 그대로), 코어 선실패·러너 선실패 각각 적재 중 실패를 형식 2 로 기록·재생해 유지 명령까지 같은지 시험한다(A2a 에도 있던 빈틈).

## 3. 시험 (먼저 쓰는 것)

① `fork_fit`: `lift_m=0` 이 지금 값과 같다(기존 시험). 0.13 받침에서 `lift_m=0.130` 이면 EPAL 6 x·T11 x·T11 y 의 `lift_alignment_needed` 가 사라지고 0 이면 있다. 통과 구간 경계(2.1 의 세 구간 각 끝 ±1 mm). 원거리 **채택**은 EPAL 6 x·실측 간격 0.3725 에서 `fit_instance` 까지 확인하고, T11 x·y 는 수직 이유 해소만 본다(간격 이유는 바닥과 같음).
② `instance_fit` 합성 깊이(0.13 받침, 받침 앞면 0.10 m 후퇴): 명목 후보와 오차 후보(차체 피치 ±0.5°, 원점 z ±5 mm, 받침 보정 뒤 채택 면 전환)의 `placement_raw_m` 수직 잔차와 `support_state` 분포. prior 는 두고 팔레트만 10 mm 올린 경우는 잔차를 기록하는 사례(상위 3.3 의 원시 0.1488 → 18.8 mm, 통과), 30 mm 올린 경우 `support_mismatch`. **마스크 번짐 주입**(상위 8 절: 받침 픽셀이 팔레트 마스크로 번짐)에서 판정이 통과로 바뀌지 않음. 바닥(0) 후보의 결과 불변(기존 golden).
③ `support_frame.lowered` + 검출기(**A2b-1**: 합성 검출·`s=0` 회귀; **A2b-2**: 코어 연결·높은 기록 재현): 0.13 받침 위 EPAL 6·T11 합성 깊이(카메라 0.27, 근접 거리)에서 검출되는지, 띠·광선 판정·`_column_grid`·`lower_band_is_clipped` 가 받침 기준인지, 원거리 기준 검출부터 `waive_far_confirmed` 재호출이 열리는 데까지가 같은 받침 좌표로 이어지는지. `s=0` 은 결과가 바이트 그대로. `diagnose_detection` 이 높은 기록을 계산 전에 거부하고 같은 실행의 다른(바닥) 기록 결과는 끝까지 출력, 바닥 기록은 지금과 같음, `recompute_far_recognition` 이 높은 기록의 `used` 를 재현.
④ 추적: 융합 결과가 바뀌어도(다른 관측의 z 이동 −2 mm) 원시점과 그 캡처 자세가 그대로 복사되어 잔차가 유지된다.
⑤ 진단 참값(`truth_face` 높은 작업 경로): 바닥 집기 + 음수 z(−21.8 mm, 피치 −0.5°)에서 예외 없이 포켓별 z, **롤 + 비스듬한 진입**에서 두 포켓의 서로 다른 z·선택된 면·yaw·오차 성분이 손 계산과 같음, 3 차원과 xy 의 향함 부호가 갈리는 사례(위 T11 수치)에서 3 차원 쪽 면이 선택됨, 0.13 받침 + 10 mm 높은 팔레트에서 오차 10 mm, 바닥 작업은 지금 값. 증거 함수: 명목 장면(몸체 중심이 받침 위, 입구면은 받침 밖)에서 두 조건 통과, 사각형 밖, `TOL + 1 mm`, `uncertain`, 원시점 없음, 원점 기준 없음, 비유한, 롤·피치 회전의 부호(오른손 `R_z R_y R_x` 의 손 계산 값과 대조), **피치 ±0.5° 에서 문턱 양쪽**(입구면 잔차 `TOL ± 1 mm` 가 몸체 중심으로 계산했다면 뒤집히는 사례 — 입구면 점을 쓰는지 고정).
⑥ 코어 승계(상위 3.3 목록): 같은 팔레트 자세 보정(유지), 같은 앞면 중복 패턴(한 성분), 사슬 0.11·0.15·0.19(한 성분), 폭 0.10 초과 성분(불확인), 0.15 m 안 하나·0.20 m 안 둘(거부 — **새 `planning_pickup`·접근 경로가 설치되지 않음**까지 확인), 행 0.18·0.22·0.26 의 성분이 안에 듦, 채택 행 식별 실패(불확인), 하단 면제 재호출 채택 때 그 호출의 행으로 판정, 최종 표적이 사각형 밖으로 보정된 경우(원시 중심은 안) `support_mismatch`, 누적 최대 기울기 0.05° 초과가 원거리는 표적 채택 전·근접은 검출 전에 `surface:support_unverified` 로 끝남(재시도 없음 — 지연 픽셀 재채택 회귀), 창 최악값 잔차(취득 −0.05°·끝 +0.05°·실제 23 mm 가 거부), `raised_tilt` 계수, 겹침 질의 포트(질의 상자 계산 — yaw·+0.02 m·z 범위, 제외 규칙 — 지게차·팔레트·지정 받침·지정 면이 바닥인 집기와 놓기 모두의 기하 판별(`SM_floor28` 정적·상면 0 은 제외, `SM_FloorDecal_4mmPlate` 상면 0.004 는 거부, 상면 0.0008·restOffset 0.003 판은 거부, 운동학 바디의 상면 0 판은 거부, 빈 범위는 거부, `UsdGeom.Plane` 은 원점 z), `aisle_rack_level` 정상 바닥 집기 통과, 무대 전제 순회(restOffset 0.055 m 정적 판 → `stage_offsets`, 조상 변환 시간 표본 → `stage_time_sampled`, 지게차·팔레트 하위는 무시, 바닥 작업은 순회 안 함), 집기 질의가 `drive()` 첫 기록 틱에 있어 형식 2 가 같은 거부를 재현, 집기 `footprint_obstructed` — 기본 무대 기둥 경로·4 mm 판 경로 응답 주입, 놓기 `drop_obstructed` — `/World/NewObstacle_*` 응답 주입, 높은 놓기에서 바닥 응답은 무시, 정상 하역과 `drop_obstructed` 종료의 형식 2 재생), 미끄럼 기울기 창(정착 음의 틱 포함, [t − 480, t] 최대, 창 밖으로 나간 초과는 다음 프레임을 막지 않음, 처리 시점 창 최대로 주행 프레임 제외, `tilt_window` 의 재생 전달과 원거리·근접 초과 실패 재생), `fork_load_state` 포트 기록과 적재 중 실패 재생 두 순서, 멈춤의 최종 사유 `surface:support_unverified`·마지막 출력(바퀴 0·승강 유지)·종료 기록·재생 비교(받침 접촉 판독 실패를 주입한 **형식 2** 경계 기록 포함 — 아래 감시 키), 원거리–근접 사이 SLAM 보정만 0.16 m 바꾼 회귀(세대 유지, `waive` 0.15 의 첫 필터와 0.20 승계 양쪽이 통과 — 기준이 odom 이라), odom 연속성 토큰을 바꿔 주입한 세대 변경(폐기).
⑦ 조합 거부: slam 높은 작업 통과, `near_capture_expected off` → `near_unexpected`, `recognition off` → `no_far_recognition`, `--repeat-captures` → `repeat_captures`, `--near-recapture-gap-m` → `near_recapture` — 각각 **사유 문자열**까지. slam 없는 `--recognition far` 는 인자 파서의 기존 오류 문구로 거부됨을 확인.
⑧ 바닥 불변: 바닥 slam 실행의 원거리 생성 인자, `FarRecognition.stop` 의 해시 요청·응답·감시 목록, `detect_pockets_expected` 의 후보 응답, 실제 기록 객체(`_candidate_record()` 의 dict, 코어가 `asdict()` 하는 `ExpectedCandidate`·`PocketObservation`)와 최종 기록이 그대로(4 절).

## 4. PR

| PR | 내용 | 검증 |
|---|---|---|
| A2b-1 인식 | 2.1·2.2(맞춤·첫 패스 표·추적 복사·기록 플래그)·2.6 의 `support_frame`, 시험 ①·②·④ 와 ③ 의 합성 검출·`s=0` 회귀 | 단위, ws1 해당 파일, 바닥 far/near 기록 재생(아래), Codex 리뷰 |
| A2b-2 연결 | 2.3(절대 기울기 검사·계수 포함)·2.4·2.5·2.6 의 코어 사용·오프라인 도구·2.7·2.8 의 장면 사전 검사·`fork_load_state` 포트 기록, 높은 작업의 `step_watch` 에 `support_contacts`, 시험 ③ 의 코어 연결(원거리 기준 검출 → 하단 면제 재호출)·높은 기록 재현, ⑤–⑧, (필요하면 근접 생략 분기) | 재생 게이트 runs29, 바닥 far/near 기록 재생, ws1 전체 pytest, Isaac(5 절), Codex 리뷰 |

- **재생 경계**(Codex 1 차 P2-7, 2 차 P2): `PocketCandidate` 를 직접 `asdict()` 하면 새 필드가 `None` 으로 들어가지만(`record_omit_default` 는 경계 codec 에만 적용, `replay_codec.py` 57), 지금 원거리 기록은 `_candidate_record()` 가 키를 고르고(`recognition_bridge.py` 102) 코어의 직접 `asdict()` 대상은 `ExpectedCandidate`·`PocketObservation` 이다(`core.py` 5321). 시험은 이 실제 기록 객체와 최종 기록을 비교한다.
- **물리 스텝 감시 키**(Codex 4 차 P2): 물리 스텝은 `state["support_contacts"]` 에 받침 접촉과 판독 실패를 누적하지만(`run_transport.py` 8522), `Vehicle.step`·`Capture.capture` 가 공유하는 `step_watch`(9433·9470)에는 이 키가 없다. 그래서 캡처 중 접촉이나 판독 실패가 한 건이라도 기록되면 높은 작업 종료 재생의 최종 상태가 달라진다(A2a truth 에도 있던 빈틈). 높은 작업에서만 이 키를 `step_watch` 에 넣고(바닥은 그대로), `--record-boundary` 형식 2(기본은 1, 1659)로 판독 실패를 주입한 기록의 재생을 시험한다. runs29 에는 far 인식 기록이 없으므로(`docs/validation/2026-10-29-replay-riib-scene.md` 32), A2b-1 부터 **기존 바닥 far/near 기록 하나의 재생과 새 코드의 바닥 응답 비교**를 따로 돌린다(대상 기록은 구현 때 ws1 에서 고르고 결과 문서에 적는다).

## 5. Isaac

**0 단계 Isaac 탐침**(짧은 단독 잡, 스모크 전): (1) `overlap_box` 를 `anyHit=False` 로 불러 필터 전 모든 적중의 `collision`·`rigid_body`·AABB 상면을 기록 — 대상: 정적 판(4 mm), 운동학 판, 기본 무대의 바닥 데칼·바닥 타일, `/World/Supports/*`, `/World/ScenePallets` 정적 팔레트, `/World/Pallet`. 기대: 표준 무대가 무대 전제(restOffset·시간 표본)를 통과하고(최대 restOffset·위반 수 기록), 정적·운동학 판·데칼·받침·정적 팔레트가 적중으로 나오고, 표준 무대의 바닥 평면·타일이 (i)–(iii) 으로 바닥 판별되며(빈 범위가 아님), 운동학 판을 옮긴 뒤 그 판이 정적이 아니라 바닥에서 빠지고, `/World/Forklift`·`/World/Pallet` 이 제외 규칙에 걸림. 하나라도 어긋나면 2.8 을 다시 정한다. (2) 2.3 의 픽셀 지연 측정(정지 강제 렌더 캡처 루프와 주행 프레임 경로) — **시각을 새긴 표지**로 수락 픽셀의 출처 틱을 직접 읽는다(후속 9 P2: 표지가 처음 보인 틱은 이미 수락한 픽셀의 나이 상한이 아니다 — 틱 −600 깊이를 틱 9 에 수락하고 표지는 틱 12 에 보이는 반례). 표지는 깊이 카메라 프림의 **자식**으로 붙인 얇은 상자(카메라 광축에 수직인 앞면)라 렌더되는 순간의 카메라 자세를 그대로 따른다(주행 중에도 렌더 시각의 카메라 기준 거리가 성립 — 후속 10 P2). 코드는 **보이는 앞면의 광축 z** 로 정의한다(상자 중심이 아니라 앞면; USD 카메라의 광축은 로컬 −Z 이므로 앞면 로컬 z = −코드, 중심은 그보다 두께/2 뒤). 측정은 범주(정지 캡처 10 회, 근접 캡처 10 회, 주행 프레임 100 개 이상)마다 **별도 Isaac 실행**으로 하고, 한 실행 안에서는 **하나의 단조 코드**만 쓴다(후속 11 P2 — 묶음을 나누면 예열이 앞 묶음과 겹치고, 기준 거리 교대는 직전 묶음만 구별해 두 묶음 전 픽셀을 나이 0 으로 읽는다): 실행의 첫 측정 960 틱 전을 t0 로 두고 매 물리 스텝 전에 코드 = 1.5 m + 0.001 m × (틱 − t0) — 하한 1.5 m 는 인식 카메라의 기본 근평면 1.0 m(높은 작업은 0.28 m 로 낮추는 `bottom_deck_check` 를 거부하므로 그대로, `run_transport.py` 4778) 밖이다(후속 13 P2). 실행 길이는 3,600 틱 이하로 잡아 코드가 5.1 m 를 넘지 않게 한다(주행 100 프레임은 24 틱 간격으로 2,376 틱 + 예열 960 틱 = 3,336 틱; 정지·근접 10 회는 회당 시도 한도 200 틱 안). 수락한 깊이 영상에서 표지 영역의 중앙 깊이로 출처 틱 = t0 + 반올림((깊이 − 1.5)/0.001) 을 얻고 픽셀 나이 = 수락 틱 − 출처 틱으로 적는다(시뮬 깊이는 1 mm 를 구별한다; 코드가 실행 전체에서 단조라 어떤 과거 픽셀도 다른 틱으로 읽히지 않는다). 표지 영역을 못 찾거나, 출처 틱이 [t0, 수락 틱] 밖이거나, 등간격 값에서 0.3 mm 넘게 벗어나면 '측정 못 함'. 앞면 깊이 = 코드 확인은 **측정 대역 밖의 고정 깊이 6.0 m** 로 t0 전에 정지 상태에서 몇 프레임 읽어 한다(차이 ≤ 0.3 mm; 0.5 m 는 근평면 1.0 m 에 잘린다 — 후속 13 P2) — 확인용 깊이가 측정 대역 [1.5, 5.1] m 안이면 늦게 수락된 확인 픽셀이 측정 코드로 읽힌다(후속 12 P2: 고정 1.960 m 를 틱 969 에 수락하면 나이 9 틱으로 오독). 측정 중 표지 깊이가 대역 밖(6.0 m 근처 포함)으로 읽히면 '측정 못 함'. 탐침은 카메라의 실제 클리핑 범위(근평면 < 1.5 m, 원평면 > 6.0 m)를 기록·확인하고, 표지가 1.5–6.0 m 내내 장면 물체에 가리지 않는 방향으로 차를 두고, 표지는 앞면의 광축 깊이를 유지한 채 **영상 위쪽**에 둔다 — 표준 마운트는 0.10 rad 아래를 향해 광축 중앙의 6.0 m 지점이 카메라보다 약 0.60 m 낮아 바닥에 가릴 수 있다(후속 14 참고; 표지 영역 픽셀 수를 매 프레임 기록). 정지 캡처·근접 캡처 각 10 회, 주행 프레임 100 개 이상. 최대 나이가 W/2(240 틱)를 넘거나 '측정 못 함'이 있으면 W 를 다시 정한다. 결과는 검증 문서에 원자료 경로와 함께 적는다.

**0 단계 탐침의 변경(총괄 결정 2026-12-05)**: 위 탐침은 A2b-2 에서 돌리지 않고 **A2b-3 로 떼어 보류**한다. 근거: A2b-2 Isaac 의 받침 위 집기 세 seed 가 모두 `coplanar`(잔차 2.1–2.3 mm)였고, 원거리 주행 프레임의 기울기 제외가 시작 정착 구간(틱 0–360)뿐이었다. A2b-2 검증 범위에는 "0 단계 탐침 미실행 — 겹침 질의 분류 범위와 픽셀 나이 미검증, W=480 은 계획값"으로 적는다. 재개 조건: 실차나 다른 장면에서 겹침 분류나 픽셀 나이가 문제 될 때, 또는 A2b 다음 단계가 W 에 기대게 될 때 총괄이 배정한다.

상위 7 절 2: 두 장면 MODE=slam seed 0–2, 영상. 묶음은 런처 운영 기본값을 쓴다 — `aisle_rack_level`: KEEPOUT 0.15 명시, SHORT_CUSP_ARC off(riib 허용 목록은 최종 NAME `aisle_rack` 만이고, 한 장면은 자기 짝 비교로만 들어간다 — `riib_scene.sbatch` 127–135; slam 의 EXIT_EXEMPT 기본 on). 이 절의 첫 판은 SHORT_CUSP_ARC 0.6,1.0 명시를 요구했으나 그 규칙과 충돌해 고쳤다(총괄 2026-12-05). A2b-2 의 aisle_rack_level 3/3 은 off 설정의 결과다. 허용 목록에 넣는 일은 짝 비교가 먼저인 별건이다. GPU 시간은 총괄에 묻는다. 판정은 상위 7 절과 같고, 받침 증거의 잔차·상태·승계 기록과 원거리 `used_error.height_m`(받침 z 를 넘긴 값)을 결과에 남긴다. slam 높은 작업이 받침 증거로 멈추면 원인(마스크 번짐 등, 상위 8 절)을 적는다.

## 6. 자체 검토

### ① 원자료 재계산 (Claude)

- `fork_fit` 을 실측 날(아래 0.0275·위 0.0525)·차선 여유 5 mm 로 재계산: 받침 0.13·승강 0 에서 EPAL 6 x(차선 0.0–0.10 → 0.13–0.23)·T11 x(0.0–0.06)·T11 y(0.015–0.075) 모두 `lift_alignment_needed`, 받침 0 에서는 없음. 이것이 1.3 의 근거다.
- 통과 구간(Codex 계산을 대조): 날 아래 + 승강 ≥ 차선 바닥 + 0.005, 날 위 + 승강 ≤ 차선 천장 − 0.005 → `배치 − pick_m` ∈ [0.0525 + 0.005 − 차선 높이, 0.0275 − 0.005]. EPAL 6 x(차선 0.10): [−0.0425, +0.0225], T11 x(0.06): [−0.0025, +0.0225], T11 y(0.015–0.075, 높이 0.06·바닥 0.015): [−0.0175, +0.0075]. 일치.
- 상위 3.3 의 10 mm 사례: 원시 0.1488 − 0.13 = 18.8 mm < 20 mm → 통과. 그래서 거부 시험은 30 mm 로 옮겼다.

### ② Codex 적대적 검토 1 차 (계획 1 판)

| 지적 | 내용 | 처리 |
|---|---|---|
| P1-1 | 입구면 기준점은 0.10 m 후퇴한 받침 밖 → 명목 장면 거부 | 2.2 원시점 = 몸체 중심, 2.4 사각형은 그 점, ⑤ 명목 시험 |
| P1-2 | 원시점을 `move()` 로 옮기면 융합 z 가 잔차를 바꿈 | 2.2 원시점 + 캡처 자세 묶음 복사, ④ 잔차 유지 시험 |
| P1-3 | `LiftPlan.insert_m` 없음, 넣을 값은 `pick_m` | 2.1 `pick_m`(0.130), 명령 0.13946 아님 |
| P2-1 | 높이 통과 구간·T11 범위·간격 이유 | 2.1 구간·채택 검증 범위, ① |
| P2-2 | 캡처 자세의 시각·저장, `_far_adopt` 가 새 키를 버림 | 2.3 정지 프레임·속도 기록, `raised_capture` 조건부 복사 |
| P2-3 | 채택 행 식별·갱신 시점·두 번째 재캡처 결과별·사슬 | 2.5 행 식별·연결 성분·폭 0.10·경로 반영 지점, ⑥ |
| P2-4 | 세대 ≠ `SlamPoseTracker.version`, 0.16 회귀의 필터 | 2.5 odom 연속성 토큰, ⑥ |
| P2-5 | 점 이동만으로 광선 띠가 안 움직임, `waive_kw` 재호출 | 2.6 `base_from_optical` z 이동(입력 변환), ③ |
| P2-6 | 10 mm 사례 통과, 마스크 번짐 시험, `truth_face` z | ②·⑤ 30 mm·`TOL+1`, 마스크 번짐, 2.3 진단 |
| P2-7 | 재생 경계가 응답·`asdict` 키까지 | 4 절 재생 경계, ⑧ |

### ② Codex 재검토 2 차 (계획 2 판)

| 지적 | 내용 | 처리 |
|---|---|---|
| P1-1 | 몸체 중심 z 로 수직을 재면 피치 보정 뒤 −2.62 mm(0.5°·0.30 m), 21 → 18.38 mm 통과 | 2.2 두 점(입구면 = 수직, 몸체 중심 = 사각형), 2.4, ⑤ 피치 문턱 시험 |
| P1-2 | 첫 근접 판정 지점(4508)이 경로 반영보다 앞, 다중이면 접근을 다 주행한 뒤에야 멈춤 | 2.5 `state["perception"]` 덮기 전 판정·그 자리에서 멈춤, ⑥ 경로 미설치 확인 |
| P2 | 성분이 0.20 안에 드는 기준(평균 중심이면 0.18·0.22·0.26 이 빠짐), 하단 면제 재호출의 행 | 2.5 구성 행 하나라도, 재호출의 행, ⑥ |
| P2 | 정지 근거는 훅 선속도가 아니라 `SensorCapture` 의 자세 검사, 라이브 훅은 표본 불일치 | 2.3 배치 훅만, 라이브는 기존 사전 거부, `odom_base` 함께 고정 |
| P2 | 오프라인 재계산(`diagnose_detection`, `recompute_far_recognition`)·`--repeat-captures` | 2.6 두 도구 복원, 높은 작업 `repeat_captures` 거부, ③·⑦ |
| P2 | `asdict` 시험 대상은 실제 기록 객체 | 4 절, ⑧ |

Codex 2 차가 확인한 것: 1 차 P1-2 의 원시점 복사는 fused stop 의 `track.last` 와 짝이 맞고, 1 차 P1-3 의 `pick_m` 은 코어가 삽입 전 실측 도달을 검사하는 목표다(`core.py` 894).

### ② Codex 재검토 3 차 (계획 3 판)

| 지적 | 내용 | 처리 |
|---|---|---|
| P1 | 두 번째 근접은 `observe_succeeded()` 를 안 거침, 기하 판정 전 검사면 기하 거부로 첫 경로에 돌아갈 관측이 미션을 끝냄 | 2.5 `adopted_` 뒤·교체 직전 검사, 같은 세대 조건, ⑥ 두 조합 |
| P2 | 정지 경로가 불명확(`stop=True` 는 시간 초과, `_raised_fail` 은 `recovery_required:`) | 2.5 기록 후 `hooks.require(False, "surface:support_unverified")`, ⑥ 종료 기록·재생 |
| P2 | 하단 면제 재호출을 여는 원거리 기준 검출이 바닥 기준이면 0.13 받침 팔레트를 못 봄 | 2.6 원거리 기준 검출도 받침 사본, 학습 적합은 원본, ③ |
| P2 | `diagnose_detection` 의 참값 상자가 다른 좌표 | 2.6 참값 z 도 같은 `s` 만큼, ③ |
| P2 | 인식 허용 재조정이 A2a truth 문턱을 같이 움직임 | 2.4 `PERCEPTION_SUPPORT_TOL_M` 분리 |

Codex 3 차가 확인한 것: 입구면/몸체 중심 분리, 첫 근접의 표적 갱신 전 검사, 구성 행 기준 유일성, 하단 면제 재호출의 행 사용.

### ② Codex 재검토 4 차 (계획 4 판)

새 P1 없음, P2 2.

| 지적 | 내용 | 처리 |
|---|---|---|
| P2 | `step_watch` 에 `support_contacts` 가 없어 높은 작업 종료 재생의 최종 상태가 달라질 수 있음 | 4 절 감시 키(높은 작업만), ⑥ 형식 2 판독 실패 주입 |
| P2 | `truth_face` 에 공칭 0.13 을 넘기면 10 mm 높은 팔레트도 오차 0 | 2.3 캡처 당시 팔레트 참값 높이 |

Codex 4 차가 확인한 것: 원거리 기준 검출의 전달 순서(높인 관측 → `detector_reference`·`FarRecognition.stop`, 학습 적합은 원본), `far_link` 는 xy·yaw 라 z 복원과 무관, 재생에서 `detect_pockets` 응답 → 코어 z 복원 → 해시 요청 일치, 첫 근접 정지의 `hooks.require` 경로, 두 번째 근접 검사 위치, 진단 참값 z 이동, 허용값 분리.

### ② Codex 재검토 5 차 (계획 5 판)

새 P2 없음, P1 1.

| 지적 | 내용 | 처리 |
|---|---|---|
| P1 | 참값 높이가 음수(바닥 집기·피치 −0.5° → −21.8 mm)면 `fork_fit` 의 `ValueError` 로 원거리 인식이 끝남 | 2.3 포켓 쌍은 로컬 높이 0 에서 고르고 6 자유도 자세로 `base_link` 에 옮김, ⑤ 음수 z 회귀 |

Codex 5 차가 확인한 것: `support_contacts` 를 `raised_plan_ is not None` 일 때만 형식 2 감시 목록에 넣으면 바닥의 호출·응답·감시는 그대로이고, 기존 A2a truth 형식 2 기록은 새 키를 요구하지 않는다(재생기는 기록된 변경분만 적용). 판독 실패 주입은 초기 스냅숏 **뒤**, 기록되는 스텝·캡처 안에서 하고 `unreadable_steps` 와 종료 사유를 함께 비교한다. `MODE=truth` 는 원거리 인식 훅을 쓰지 않아 위 P1 과 무관하다.

### ② Codex 재검토 6 차 (계획 6 판)

5 차 P1 해소, 새 P1 없음, P2 1.

| 지적 | 내용 | 처리 |
|---|---|---|
| P2 | 포켓 중심만 6 자유도로 옮기고 면 선택·yaw 는 평면이면 오차 성분이 다른 좌표계 | 2.3 면 점·삽입 방향도 같은 변환, 높은 작업 전용 진단 인자, ⑤ 롤 + 비스듬한 진입 |

Codex 6 차가 확인한 것: `fork_fit` 은 포켓 쌍을 먼저 고르고 수직 적합은 뒤에 보므로 높이 0 에서 골라도 쌍은 같다. `lag_fit` 은 `truth_base_at_stop` 을 읽지 않고 `record_step` 의 평면 기록을 쓴다.

### ② Codex 재검토 7 차 (계획 7 판)

6 차 P2 해소, 새 P1 없음, P2 1.

| 지적 | 내용 | 처리 |
|---|---|---|
| P2 | 카메라를 향한 면 검사를 xy 투영으로 하면 기울어진 차체에서 부호가 뒤집혀 다른 면 선택 | 2.3 향함 검사는 3 차원 방향·카메라 원점, yaw 비교·오차는 xy, ⑤ 부호가 갈리는 사례 |

### ② Codex 재검토 8 차 (계획 8 판)

7 차 P2 해소, 새 P1 없음, P2 3.

| 지적 | 내용 | 처리 |
|---|---|---|
| P2 | `diagnose_detection` 의 절대 기울기 한도 0.06° 에 높은 기록이 걸려 CLI 가 중단 | 2.6 관측 재현은 늘, 참값 라벨은 한도 안에서만·넘으면 `truth_tilted`, ③ 기울어진 기록 |
| P2 | 시험 ③ 일부가 코어 연결 전 PR(A2b-1)에 배정 | ③·4 절 표에서 A2b-1/A2b-2 로 나눔 |
| P2 | slam 없는 인식은 인자 파서가 먼저 거부, 새 사유는 도달 불가 | 2.7 새 사유 삭제·기존 파서 거부 기록, ⑦ 사유 문자열까지 |

카메라를 향한 진입면이 하나도 없을 때는 기존 `truth_face` 의 전체 면 재선택 경로를 그대로 둔다(Codex 8 차 확인).

### ② Codex 재검토 9 차 (계획 9 판)

새 P1 없음, P2 3 — 모두 `diagnose_detection` 의 높은 기록 재현.

| 지적 | 내용 | 처리 |
|---|---|---|
| P2 | 시도별 `near_plane_options` 를 도구가 읽지 않음 | 2.6 도구 확장을 별건으로, 높은 기록은 명시 거부 |
| P2 | 팔레트만 기울어도 참값 라벨이 붙음(EPAL 6 롤 1° → 가장자리 7 mm) | 같음 |
| P2 | 캡처 실패 시도의 없는 `.npy` 에서 CLI 가 중단해 앞선 결과도 잃음 | 같음 |

판단: 세 지적과 8 차의 기울기 한도는 바닥 기록에도 있는 도구의 기존 한계다. A2b 의 판정·검증은 이 도구를 쓰지 않으므로(러너 기록·`recompute_far_recognition`), 높은 기록 재현을 약속하는 대신 명시 거부로 범위를 줄였다. 8 차 표의 `truth_tilted` 처리는 이 거부로 대체된다.

### ② Codex 재검토 10 차 (계획 10 판)

새 P1/P2 없음. 확인: `diagnose_detection` 의 높은 기록 거부는 실행 단위 `lift_surfaces` 로 판별해(집기 0 인 `aisle_rack_level`·캡처 실패 기록도 걸림) 깊이 파일을 열기 전에 하고, 해당 입력 디렉터리만 건너뛴다(`run_transport.py` 12600, `diagnose_detection.py` 977·1115). 결과 문서의 근거는 러너 기록·`recompute_far_recognition`·저장된 마스크로 남는다.

### ③ 독립 검토 ("적히지 않은 전제")

agy(Gemini 4 Neon High)가 한도 소진(429)으로 실패해 `agents/agy.md` 규칙대로 Codex 새 스레드로 채웠다(계획 10 판 0–5 절만, 6 절은 읽지 않음). "적히지 않은 전제" 14 건(P1 11·P2 3).

| # | 전제 | 확인 | 처리 |
|---|---|---|---|
| 1–4 | 차체 좌표 z 를 평면 높이로 다룸(원거리 맞춤·근접 띠·추적·캡처 시각), 반례 피치 0.4–0.5° | A2a Isaac 차체 기울기 최대 0.035°(p95 0.029°) — 반례의 1/10 | 2.3 수평 가정 명시, 0.1° 초과면 `support_unverified`, 오차 예산 |
| 5 | SLAM xy 와 장면 xy 가 사각형 경계에서 일치 | 사각형 여유 0.20–0.30 m·옆 0.25 m | 2.4 큰 어긋남 검사로 한정 |
| 6 | 원시 중심이 안이면 최종 표적도 안 | 성립 안 함(보정이 옮김) | 2.4 최종 표적도 사각형 검사 |
| 7 | 높이·중심이 맞으면 등록 받침이 받침 | 상위 3.3 의 설계 | 2.8 한계, 참값 접촉 진단 |
| 8 | 같은 세대면 증거 유효 | 근접 z 는 prior | 2.8 한계, A2a 삽입 판정이 뒤를 지킴 |
| 9 | 후보 행은 모두 채택 가능 가설 | 선택 뒤 검사가 있음 | 2.8 안전 쪽 오류, Isaac 에서 계수 |
| 10 | 놓는 면이 지정 받침 | 끝 판정이 접촉 이름을 안 봄 | 2.8 `drop_support` 접촉을 끝 판정에 |
| 11 | `support_contacts` 감시만으로 실패 종료 재생 | 실패 경계의 `fork_load_state` 가 물리 값 | 2.8 시험 먼저, 어긋나면 포트 호출로 |
| 12–13 | 두 번째 근접의 작업거리·실패 종류 | 런처 기본 꺼짐, 0.631 < 0.80 m | 2.5 높은 작업에서 거부, 별건 |
| 14 | 튜플 기록이 JSON 비교와 맞음 | 리스트로 읽힘 | 2.2 리스트로 기록 |

**③ 후속 검토(11 판)**: 5·6·9(EPAL 6 범위)·12·13·14 닫힘. 남은 것과 12 판 처리:

| # | 남은 지적 | 처리 |
|---|---|---|
| 1–4 | 0.1° 가드가 원거리 맞춤·첫 근접·캡처 시각·주행 프레임을 다 덮지 않음, A2a 표본은 12 틱 간격이라 상한 증명이 아님 | 2.3 절대 기울기 0.05° 검사를 정지 캡처(매 렌더 스텝)와 주행 프레임(픽셀 스텝)에, 오차 예산 재계산, 문턱 근처 거짓 거부는 계수 |
| 7·8 | 접촉 진단은 성공 판정을 바꾸지 않음, A2a 간섭 검사는 3 mm·1° 를 통과 | 2.8 `support_seat_truth` 를 Isaac `verification_success` 조건으로 |
| 10 | 끝 시점 프림 접촉은 옆 접촉 통과·잠든 쌍·`--return-home` 으로 실패 | 2.8 빼기 허가 직전 안착 구간의 기하 검사로 대체, 바닥 하역은 A2a 그대로 |
| 11 | 코어 선실패·러너 선실패 두 경로 | 2.8 `end_boundary` 도 기록되는 훅으로, 두 순서 재생 시험 |

**③ 후속 2(12 판)**: 4(skipped 분기 조건으로), 바닥 동등성(높은 작업만 캡처 옵션·안착 훅 호출 위치) 닫힘. 남은 것과 13 판 처리:

| 지적 | 처리 |
|---|---|
| P1 정지 캡처 재시도가 기울기로 거부한 지연 픽셀을 다시 받음(가짜 카메라 재현) | 2.3 재시도 없이 창 최대 기울기 → `support_unverified` |
| P1 문턱 부근 오통과(취득 −0.05°·끝 +0.05°, 23 → 18.64 mm) | 2.3 수직 잔차를 창 안 모든 자세의 최대값으로 |
| P1 미등록 충돌 상자가 지정 자리에서 받치면 안착 검사 통과 | 2.8 새 안착 검사 삭제, 장면 사전 검사 `footprint_obstructed` 로 주장 범위 한정 |
| P1 안착 검사 시점이 실제 삽입보다 이름·포크 이탈 뒤 미검사 | 안착 검사 삭제로 해당 없음, 관측–삽입 사이 변화는 받아들인 한계(아래 이견) |
| P2 90 %·5 mm·0.5° 근거 없음, 명목 겹침 0 장면, `aisle_rack_level` 집기 받침 없음, `verification_success` 집계 | 안착 검사 삭제로 해당 없음 — A2a 끝 판정 그대로 |
| P1 `fork_load_state` 는 코어가 불러도 기록되지 않음 | 2.8 경계 기록기가 기록하는 포트로 명시적으로 감쌈 |

**③ 8 의 이견은 후속 3 에서 풀림**: 두 고정 장면에서 통과로 이어지는 경로가 없어 한계로 받아들임(2.8).

**③ 후속 3(13 판)**: 7·10(두 장면), 8(두 장면 한계), 11, 재시도 반례·창 최악값·바닥 동등성 닫힘. 남은 것과 14 판 처리:

| 지적 | 처리 |
|---|---|
| P1 명목 발자국만 보는 사전 검사는 실제 스폰 (40, −50) mm·2° 와 하역 80 mm 허용을 못 덮고, 외부 `--base-scene` 은 검사한 장면과 다를 수 있음 | 2.8 집기 = 실제 스폰 자세, 놓기 = 80 mm + 0.02 m 부풀림, 정적 팔레트 포함, `base_scene_unchecked` |
| P1 창 데이터·거부 사유가 판정까지 전달되지 않음 | 2.3 `raised_capture` 에 창 표본 목록, 초과면 원거리 채택 전·근접 검출 전 `surface:support_unverified` |
| P2 픽셀을 덮는 창의 근거(66.667 ms 미검증, 24 틱은 다른 렌더 조건) | 2.3 정지·주행 모두 48 틱 앞 여유의 보수 창, 스모크에서 `lag_fit` 으로 확인 |

**③ 후속 4(14 판)**: 집기 스폰 자세 검사·정적 팔레트 포함·증거 유효기간·재시도 제거의 바닥 무영향 닫힘. 남은 것과 15 판 처리:

| 지적 | 처리 |
|---|---|
| P1 놓기 부풀림 100 mm 가 끝 판정의 허용 자세(yaw 미검사, 79 mm·4° → 406 mm)를 못 덮음 | 2.8 사전 부풀림 대신 끝 판정 때 실제 팔레트 자세로 충돌체 검사(`drop_obstructed`) |
| P1 `visuals`·`supports` 목록 일치는 로드된 USD 의 충돌체를 보증 못 함, 표준 실행이 `base_scene_unchecked` 로 막힘 | 2.8 로드된 무대의 `CollisionAPI` 프림 AABB 로 검사, 기록 일치 조건 삭제 |
| P1 창 표본이 조기 거부·재생에 전달되지 않음 | 2.3 높은 작업의 `Capture.capture` 응답 진단에 `tilt_window`, 코어는 응답 값만 읽음, 초과 실패 재생 시험 |
| P2 `lag_fit` 은 48 틱 상한을 검증 못 함 | 2.3 지연과 무관한 누적 창(국면 시작 240 틱 전부터, 처리 시점 누적 최대) |

**③ 후속 5(15 판)**: 79 mm·4° 반례, `tilt_window` 의 재생 전달 닫힘. 남은 것과 16 판 처리:

| 지적 | 처리 |
|---|---|
| P1 끝에서 실제 무대를 순회하면 형식 2 재생(무대 프록시)이 같은 결과를 못 얻음 | 2.8 충돌체 목록을 장면 JSON 의 OBB 로 셋업 때 만들어 스냅숏에, 끝 검사는 순수 계산 |
| P1 바닥 예외(상면 ≤ 5 mm)가 외부 USD 의 얇은 판을 놓침 | 2.8 원본 무대 허용 목록(바닥 평면을 프림 경로로 식별), 목록 상자는 높이로 거르지 않음 |
| P2 원거리 국면의 시작·끝·초기화와 240 틱 하한의 근거 | 2.3 관측 구간마다 초기화, no-drive-frames 국면, 틱 0 하한, 24 틱의 10 배 + 스모크 `lag_fit` 240 틱 진단 |
| P2 AABB 는 회전 상자에서 거짓 거부 | 2.8 OBB(장면 yaw), 외부 USD 는 허용 목록으로 |

**③ 후속 6(16 판)**: 값 목록의 형식 2 재생, 높이 필터 제거 닫힘. 남은 것과 17 판 처리:

| 지적 | 처리 |
|---|---|
| P1 원본 해시는 실제로 여는 USD 를 인증하지 않음(같은 원본 해시 옆 판 추가 USD) | 2.8 목록·해시 대신 그 순간 물리 장면의 `overlap_box` 질의(기록 포트) |
| P1 표준 기본 무대에 바닥 밖 충돌체(기둥·배럴)가 있어 "바닥과 지게차뿐" 조건이 운영 무대를 막음 | 2.8 기본 무대 조건 삭제 — 발자국과 겹치는 충돌체만 질의가 거부 |
| P1 셋업 뒤 `--new-obstacles` 상자가 목록에 없음 | 2.8 놓기 질의는 끝 판정 시각 무대라 남은 상자를 봄 |
| P2 코어 `observe` 설치와 `next_leg` 는 다른 사건 | 2.3 국면·초기화 없는 미끄럼 창 [t − W, t] |
| P2 틱 0 전 정착에도 렌더, 240 틱 탐색은 240 틱 상한을 검증 못 함 | 2.3 정착 음의 틱 포함, W = 480, 스모크 탐색 960 틱(2W), 정지·근접은 렌더 수 기록 |

**③ 후속 7(17 판)**: 원본 해시·표준 무대·남은 `--new-obstacles`, `observe`/`next_leg` 차이, 정착 렌더 닫힘. 남은 것과 18 판 처리:

| 지적 | 처리 |
|---|---|
| P1 `FLOOR_TOKENS` 가 바닥 타일 `SM_floor28`·`SM_floor30` 을 놓치고 `SM_FloorDecal_*` 이름의 판을 바닥으로 넘김 | 2.8 이름 대신 기하 — 적중 AABB 상면 ≤ 0.001 m 만 바닥, 응답에 상면 기록 |
| P1 셋업 구간의 집기 질의는 기록 포트에 남지 않고 스냅숏 전에 끝남 | 2.8 집기 질의를 `drive()` 첫 기록 틱(주행 명령 전)으로 |
| P2 응답 주입 시험만으로 실제 `overlap_box` 검출 범위를 모름 | 5 절 0 단계 탐침 (1) — `anyHit=False` 필터 전 적중 기록, 어긋나면 2.8 재결정 |
| P2 잘린 이력의 `lag_fit` 은 짧은 미식별 값, 정지·근접은 주행 지연으로 픽셀 나이를 말할 수 없음 | 2.3·5 절 0 단계 탐침 (2) — 표지 상자 이동으로 두 경로의 픽셀 지연 직접 측정, 스모크 `lag_fit` 은 전체 이력·식별 값만 |

**③ 후속 8(18 판)**: 집기 질의의 형식 2 재현, 실제 적중 탐침, 전체 이력 `lag_fit` 닫힘. 남은 것과 19 판 처리:

| 지적 | 처리 |
|---|---|
| P1 상면 1 mm 는 받침 높이 상한이 아님(0.8 mm + restOffset 3 mm → 3.8 mm 지지) | 2.8 바닥 = 정적 형상 ∧ 상면 ≤ 1 mm ∧ 실효 restOffset ≤ 1 mm, 응답에 restOffset |
| P1 바닥 제외가 놓기에만 있으면 `aisle_rack_level` 의 바닥 집기가 거부됨 | 2.8 지정 면이 바닥이면 집기·놓기 모두, 정상 바닥 집기 통과 시험 |
| P2 AABB 를 읽는 시각, 빈 범위 | 2.8 움직이는 바디는 바닥 아님(정적만이라 기본 시각 = 질의 시각), 빈 범위는 바닥 아님, `Plane` 은 원점 z |
| P2 정지 캡처가 표지 변화 전에 끝남 | 5 절 (2) 수락 프레임의 표지 상태 기록 + 캡처 뒤 W 까지 계속 관측, 미검출은 '측정 못 함' |

**③ 후속 9(19 판)**: 바닥 집기, 0.8 mm·restOffset 3 mm 판, 빈 범위, 미검출 처리 닫힘. 남은 것과 20 판 처리:

| 지적 | 처리 |
|---|---|
| P1 질의 상자 밖 형상도 큰 restOffset 으로 받칠 수 있음(상면 −51 mm·restOffset 55 mm → +4 mm) | 2.8 무대 전제 (a) — 셋업 순회로 모든 충돌체 restOffset ≤ 1 mm, 아니면 시작 전 `stage_offsets` |
| P2 강체가 없어도 조상 변환의 시간 표본으로 기본 시각 범위 ≠ 질의 시각 범위 | 2.8 무대 전제 (b) — 충돌 프림·조상 변환에 시간 표본이 있으면 `stage_time_sampled` |
| P2 표지 첫 출현 틱은 수락 픽셀의 나이 상한이 아님 | 5 절 (2) 매 틱 거리로 시각을 새긴 표지, 수락 깊이에서 출처 틱·나이 직접 읽기 |

**③ 후속 10(20 판)**: 무대 전제(restOffset 55 mm 판, 조상 시간 표본), 첫 주기 안의 픽셀 나이(틱 −600 → 609 틱) 닫힘. 새 P1 없음. 남은 것과 21 판 처리:

| 지적 | 처리 |
|---|---|
| P2 1920 틱 주기의 코드 반복을 역산이 첫 주기로만 읽음(지연 없는 프레임을 1920 틱으로) | 5 절 (2) 묶음 단위 단조 코드(묶음당 ≤ 1920 틱), 기준 거리 1.0·3.0 m 를 번갈아 앞 묶음 픽셀은 '측정 못 함' |
| P2 배치 거리(상자 중심)와 읽히는 깊이(보이는 앞면의 광축 z)가 다름, 주행 중 렌더 시각 카메라 자세 | 5 절 (2) 코드 = 앞면 광축 z, 표지를 카메라 프림의 자식으로, 탐침 시작에 정지 고정 코드로 앞면 깊이 = 코드 확인 |
| P3 외부 USD 의 잘못 기록된 `extent` 는 무대 전제를 통과할 수 있음 | 받아들인 한계 — 주장 범위(생성된 두 장면 + 표준 기본 무대) 밖, 생성 코드에는 `extent` 덮어쓰기가 없다 |

**③ 후속 11(21 판)**: 카메라 자식 표지·앞면 광축 z 코드 닫힘. 남은 것과 22 판 처리:

| 지적 | 처리 |
|---|---|
| P2 연속 주행 묶음의 예열이 앞 묶음 측정과 960 틱 겹침 | 5 절 (2) 묶음 폐지 — 범주마다 별도 실행, 실행 안 단일 단조 코드 |
| P2 1.0·3.0 m 교대는 직전 묶음만 구별(두 묶음 전 픽셀을 나이 0 으로) | 5 절 (2) 실행 전체 단조 코드 1.0 + 0.001 × (틱 − t0), 실행 ≤ 3,600 틱(≤ 4.6 m), 출처 틱 ∈ [t0, 수락 틱] |

**③ 후속 12(22 판)**: 예열 겹침·두 묶음 전 코드 재사용 닫힘(0–3,600 틱 `float32` 역산 정확, 주행 3,336 틱·정지/근접 2,960 틱). 남은 것과 23 판 처리:

| 지적 | 처리 |
|---|---|
| P2 같은 실행의 고정 확인 코드가 측정 대역과 겹치면 늦게 수락된 확인 픽셀을 측정 코드로 오독 | 5 절 (2) 확인용 고정 깊이 0.5 m(측정 대역 [1.0, 4.6] m 밖), 대역 밖 깊이는 '측정 못 함' |

**③ 후속 13(23 판)**: 확인 픽셀 오독 닫힘. 남은 것과 24 판 처리:

| 지적 | 처리 |
|---|---|
| P2 인식 카메라 기본 근평면 1.0 m 가 0.5 m 확인 표지를 자름(높은 작업은 0.28 m 로 낮추는 설정을 거부) | 5 절 (2) 측정 대역 [1.5, 5.1] m, 확인 깊이 6.0 m, 탐침이 실제 클리핑 범위와 표지 가림을 기록 |

**③ 후속 14(24 판)**: **새 P1/P2 없음** — 근평면 문제 닫힘(원평면 기본 1,000,000 m, 늦게 수락된 6.0 m 확인 프레임은 출처 틱 t0 + 4,500 으로 실행 한도 밖). 참고 한 가지(표준 마운트 0.10 rad 아래 → 6.0 m 광축 중앙이 0.60 m 낮아 바닥 가림 가능)는 5 절 (2) 에 표지를 영상 위쪽에 두는 것으로 반영. 독립 검토 ③ 수렴, 받아들인 한계: 외부 USD `extent`(P3), 증거의 유효기간(③ 8, 두 고정 장면 한정 — 2.8).


### A2b-1 구현 리뷰 (Codex, b1762a6a)

**1 차**: P1 없음. 바닥 생성 인자·기록 키 유지, 실제 기록 경로는 `PocketCandidate` 를 직접 `asdict()`·해시하지 않음, 입구면 점과 몸체 중심이 같은 원시 z, 융합이 두 점을 그대로 복사, `support_frame` 이 점·광선 재교점·띠·`_column_grid`·`lower_band_is_clipped` 를 함께 옮김을 확인.

| 지적 | 처리 |
|---|---|
| P2-1 기존 바닥 far/near 기록 재생 근거 없음 | ws1 에 남은 경계 기록이 없어 main(d835f9d5) 스냅숏으로 riib `aisle_rack` slam·NEAR=on seed 0·`--record-boundary` 를 새로 찍고(잡 24261) A2b 코드로 재생해 결과를 PR 에 적는다 |
| P2-2 시험 ② 가 피치 보정 뒤 수직 잔차를 고정하지 않음 | 피치 ±0.5°·원점 ±5 mm 네 조합: 원시 입구면 z 는 16–25 mm 어긋나고, 2.4 의 식으로 보정한 입구면 잔차는 5 mm 탐색 칸 안(수평 캡처 +2.25 mm), 같은 z 를 몸체 중심에서 보정하면 깊이/2·sin(피치) = 2.6 mm 달라짐을 시험에 고정 |
| P2-3 T11 높은 면 합성 검출 사례 없음 | 탐색을 넓혀 T11 양성 자리를 찾음(2.6), 2.15·2.95 m 를 시험에 고정 |
| P3 같은 이름의 두 사양이면 첫 패스 표가 덮어씀 | 높은 맞춤에서 표의 키 수가 가설 수와 다르면 `ValueError`(바닥 맞춤은 그대로), 시험 |

**2 차**(c8dedb1a): P1 없음, P2-2·P2-3·P3 닫힘(Codex 가 보정 부호 반전·원점 항 삭제·받침 이동 생략으로 새 시험이 실패함을 재현). P2-1 은 남음 — 잡 24261 이 `--record-boundary` 만 붙여 형식 1 로 기록 중이었고 재생기는 형식 2 만 읽는다(러너 기본값 1, `replay.check_format`). 24261 을 취소하고 `--record-boundary-format 2` 로 24267 을 다시 냈다. 덧붙인 P3 성격의 제안(중복 이름 시험의 바닥 분기도 결과를 단언)은 반영: 쌍둥이 사양의 바닥 맞춤이 단일 사양의 결과와 같고 원시 기준이 없음을 단언.

### A2b-2 구현에서 계획과 달라진 점

- **근접 캡처의 기울기 창**: 계획은 캡처 응답에 창을 싣는다고 적었으나, 바닥 캡처 응답의 바이트를 바꾸지 않으려고 코어가 별도 훅 `raised_tilt_window` 로 읽는다. 러너는 이 훅을 기록 포트(`SimTruth.tilt_window`, 응답 = 창 + 그 틱 + 초과 여부)로 감싸고, 캡처별 기록(`state["raised_tilt_captures"]`)은 포트 밖에서 남겨 재생이 같은 기록을 만든다. 물리 스텝이 쓰는 계수(`state["raised_tilt"]`: 주행 프레임 수·제외 수·실행 최대)는 스텝 감시 키다.
- **원거리 주행 프레임 제외**: `FarRuntime.drive_frame(…, tilt=)` 를 높은 작업만 넘긴다(기록 `tilt_max_rad`, 초과면 `skipped: "tilt"`). 바닥 프레임 기록은 키가 그대로다.
- **원거리 요약**: 높은 작업만 `lift_m`·`raised` 를 남기고 `recompute_far_recognition` 이 그것으로 맞춤을 다시 만든다. `diagnose_detection` 은 계획대로 실행 단위 `lift_surfaces` 로 높은 기록을 깊이 파일을 열기 전에 거부하고 그 입력만 건너뛴다(첫 구현은 시도별 `support_frame_m` 으로 깊이 로드 뒤에 거부해 계획과 어긋났다 — Codex A2b-2 1 차 P2-2).
- **A2a 높은 truth 기록**: 2.8 의 겹침 질의·`fork_load_state` 포트·접촉 감시 키가 높은 truth 작업에도 붙으므로 A2a 의 높은 truth 기록(`la2a_smoke_83387ee6*`)은 A2b 러너로 재생되지 않는다(새 포트 호출이 기록에 없음). runs29 와 바닥 기록은 해당 없음. A2b 의 높은 작업 재생 근거는 A2b 스냅숏으로 찍은 형식 2 Isaac 기록이다.

### A2b-2 구현 리뷰 (Codex)

**1 차**(8794a9e4): P1 — 러너의 `FarRuntime` 생성에 `lift_m`·`raised` 가 빠짐 → 6a26435f 에서 고침(바닥 작업은 인자 없음, Codex 가 바닥 응답·요약 바이트 일치 확인). 이어진 검토의 지적과 처리:

| 지적 | 처리 |
|---|---|
| P2-1 무대 순회가 인스턴스 프록시를 안 봄, 원점 z 0 의 경사 `Plane` 이 바닥으로 분류됨 | `Usd.TraverseInstanceProxies()`, 평면은 축과 월드 변환으로 법선이 +z 일 때만 상면 z(아니면 None → 바닥 아님), restOffset 은 속성 이름으로 읽음; `tests/unit/sim/test_support_overlap.py`(메모리 무대, pxr 없으면 건너뜀) |
| P2-2 `diagnose_detection` 이 깊이 로드 뒤 시도별로 거부 | 실행 단위 `lift_surfaces` 로 깊이 로드 전에 거부, CLI 는 다음 입력 계속; 집기 0·캡처 실패 기록까지 시험 |
| P2-3 형식 2 실패 재생 통합시험 없음 | 러너와 같은 순서(물리 스텝이 창을 채움 → `tilt_window` 포트 → 포트 밖 계수 → `fork_load_state` → `support_overlap` → 거부)를 기록·재생해 정상·기울기 초과·놓기 막힘에서 상태와 종료 사유가 같음(`tests/unit/test_replay_raised_ports.py`), 러너 배선 문자열 확인. 실제 러너 전체의 형식 2 재생은 A2b 스냅숏의 Isaac 기록으로 |
| P3 `run_max_rad` 가 정착 표본을 뺌 | 정착 행의 최대로 시작 |

**2 차**(5a8a4b20·271e138d): 새 P2 — 전단이 든 평면은 축 방향이 법선이 아님 → e7b39c05(선형부의 역으로 법선을 옮김, 전단 0.2 는 None). P2-3(실제 러너 실패 경로의 형식 2 재생)은 미해결로 남아 아래 주입 인자로 닫는다.

### A2b-2 실패 주입 (`--raised-inject`, 총괄 승인 2026-12-04)

러너의 실패 분기를 Isaac 형식 2 기록으로 보이고 재생하려고 시험 전용 인자 `--raised-inject` 를 둔다(CPU 로 `drive()` 를 돌리는 틀보다 작다). 총괄 조건 넷과 구현:

1. **기본 off·시험 전용**: 운영 런처(`riib_scene.sbatch`·`isaac_live.sbatch`·`slam_survey.sbatch`)는 EXTRA_ARGS 의 `--raised-inject`(고유 접두어 포함)를 거부한다. 들어가는 길은 `deploy/riibotics/raised_inject.sbatch` 하나 — 종류를 확인하고 형식 2 경계 기록과 VIDEO=off 를 붙여 riib 런처를 **source** 한다. riib 는 `RIIB_RAISED_INJECT` 를 자기를 source 한 파일(`BASH_SOURCE[1]`)이 스냅숏의 래퍼와 바이트까지 같을 때만 받는다(호출자가 정하는 변수만으로는 안 됨 — Codex 3 차 P2-1). 근접 계약은 `near_inject` 처럼 `RUN_SPECIFIC_ARGUMENTS` 에 등록했다.
2. **이름이 남음**: `riib_defaults.txt` 의 `RAISED_INJECT=…`, `result.json` 의 `raised_inject`(이름·실제로 걸린 것 `fired`)·`arguments.raised_inject`(주었을 때만)·`raised_end.inject`, 기울기 주입이 걸린 캡처 기록의 `injected`.
3. **off 바이트 동일**: 주입이 꺼지면 바뀐 값이 없다(훅은 그대로 `lambda: ppos[2]`, 캡처 기록·인자 기록에 키 없음). 재생 게이트 runs29 와 바닥 기록 재생으로 확인한다.
4. **Isaac**: 측정 잡이 없을 때 순차, 결정 모드라 큐가 빌 때까지 기다리지 않음, 기동 실패는 `--retries 2`, 예약은 실측만큼.

러너는 주입이 켜져야 하는 조건을 Isaac 전에 거부한다: 형식 2 경계 기록이 없으면(파서), 높은 작업이 아니면, 기울기 종류인데 `--use-perception` 이 아니면(계획 동결 뒤). 각 주입은 기록 포트 **밖**에서 값을 바꾸거나 러너가 스스로 끝내므로 재생이 기록의 인자로 같은 분기를 탄다.

| 종류 | 바꾸는 곳 | 경계 기록 종료(`ending.message`, 재생이 비교) | `result.json` `failure_reason` | 함께 볼 것 |
|---|---|---|---|---|
| `pick_obstacle` | 집기 겹침 질의의 적중에 정적 장애물(`/World/RaisedInject/Obstacle`, 면 + 0.2 m) 추가 | `surface_unsupported:footprint_obstructed` | 같음 | 첫 기록 틱 −1 에서 코어 생성 전 종료: `raised_end`·주행 명령 없음 |
| `drop_obstacle` | 놓기 겹침 질의에 같은 장애물 | `surface:drop_obstructed` | 같음 | 하역 뒤 판정, 겹침 기록 `support_overlap.drop` |
| `far_tilt` | 첫 원거리 캡처의 기울기 창을 초과로(측정값은 그대로) | `surface:support_unverified` | 같음 | `support_evidence.stops[0].why == "tilt"`, 표적 채택 전 |
| `near_tilt` | 첫 근접 캡처의 창을 초과로 | `surface:support_unverified` | 같음 | 근접 검출 전 종료 |
| `loaded_core` | 들기 단계에서만 팔레트 높이를 집기 면으로 읽음 | `recovery_required:pallet_not_lifted` | 같음 | `raised_end`: `load == "loaded"`, `applied.wheels_zero`, `applied.lift_hold_m` = 유지 명령 |
| `loaded_runner` | 첫 운반 틱에 러너가 끝냄 | `raised_inject:loaded_runner` | `recovery_required:raised_inject:loaded_runner` | `raised_end`: `boundary == "runner"`, `load == "loaded"`, 바퀴 0·유지 명령 |
| `contacts_unreadable` | 첫 운반 물리 스텝의 접촉 보고를 판독 불가로(스텝 안 — 스텝 감시 키 `support_contacts`·`raised_inject` 로 재생에 전달) | `contacts_unreadable` | `recovery_required:contacts_unreadable` | 하역 뒤 판정: `support_contacts.unreadable_steps == 1`, `raised_end.load == "empty"` |

모든 주입 실행에서 `raised_inject.fired == [<종류>]` 를 확인하고(걸리지 않은 주입은 무효), 재생은 종료와 `final_state` 가 기록과 같아야 한다. `main()` 은 `surface…`·`recovery_required:` 로 시작하지 않는 높은 작업의 사유에 `recovery_required:` 를 붙이므로 두 기록의 기대값이 다를 수 있다(Codex 4 차 P2).

3 차 Codex 지적과 처리: P2-1 위 source 확인. P2-2 래퍼에 번들 사전 검사가 찾는 `DRY_RUN`·`RUNNER_ARGS` 주석. P2-3 실패 사유 등록(`raised_inject:` 접두어, 겹침·무대 거부와 주입 거부의 동적 사유, `test_failures` KNOWN). P2-4 계획 ⑥ 의 접촉 판독 실패 형식 2 재생이 빠짐 → `contacts_unreadable` 추가(Isaac 13 회), `raised_end.inject` 를 `drive()` 의 종료 경계에서 붙여 경계 종료 상태에 들어가게. 재생 판정은 종료 사유와 함께 `raised_end`(적재 `loaded`·바퀴 0·유지 명령), `support_contacts` 를 본다. 집기 막힘은 첫 틱 −1 에서 코어 생성 전에 끝나므로 `raised_end`·주행 명령이 없는 것을 본다.

### A2b-2 범위 밖: conveyor 장면 배달 접근 구간의 SLAM 오정합 (총괄 2026-12-04)

A2b-2 Isaac(잡 24342)의 conveyor_raised SLAM 실행 다섯 회(정상 seed 0–2, 주입 `contacts_unreadable`·`drop_obstacle`)가 모두 운반 끝 같은 자리에서 처리한 스캔 하나에 0.30–0.36 m 튀어 실패하거나 내림이 막혔다. 받침과 A2b 가 없는 바닥 대조(main feac5fee 의 바닥 `conveyor`, 받침만 뺀 같은 장면, seed 0·1, 잡 24362)에서도 같은 구간의 큰 SLAM 보정(0.41·0.36 m)이 재현됐다. 바닥과 높은 작업의 튐이 같은 촉발 조건인지는 미확정이다(Codex 결과 검토 1·2 차). 재현 조건: 자리 진실 기준 (−7.5, −2.8)(conveyor_b 로 도는 구간), t ≈ 86–93 s, 0.30–0.41 m, 온라인 매핑(Riibotics 장면에 승인된 조사 지도 묶음 없음). A2b-2 범위 밖으로 분리하고, 원인 조사·해결(예: conveyor 장면 조사 지도 묶음을 만들어 위치추정으로 돌리기)은 A2b-2 머지 뒤 총괄이 따로 배정한다. A2b-2 의 받침 위 정상 증거는 aisle_rack_level 정상 3 회와 A2b 스냅숏의 진실 위치추정 conveyor_raised 1 회(잡 24466)로, SLAM 튐에 가려진 두 주입은 진실 위치추정으로 다시 돌린 결과로 판정한다(24342 의 두 회는 주입 판정상 미판정이며 실행 결과상 실패다). 결과: `docs/validation/2026-12-04-lift-height-a2b2-isaac.md`.
