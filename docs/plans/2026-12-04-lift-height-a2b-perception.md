# 승강 높이 A2b — SLAM 높은 작업의 받침 증거 (계획 1 판)

상위 계획: `docs/plans/2026-12-03-lift-height-surfaces.md`(이하 "상위") 3.3·7·8 절. A1(#723)·A2a(#726, truth 연결)는 머지됐다. A2b 는 상위 계획이 이미 수렴시킨 설계(3.3 의 받침 증거·근접 승계, 7 절의 조합 거부)를 **지금 코드에 어떻게 넣는지**와 시험·PR 순서를 정한다. 설계를 새로 바꾸지 않는다. 코드에서 새로 드러난 것(1.3 의 `lift_alignment_needed`)과 상위가 "합성 시험으로 먼저 본다"고 남긴 것(8 절 카메라 높이)은 따로 적는다.

지시: 총괄(2026-12-04) — A2b 를 계획 → Codex → 구현 순서로, 러너를 건드리면 재생 게이트.

## 0. 목표와 끝

- slam 모드(`--use-perception --recognition far --near-capture-expected on`)의 높은 작업이 Isaac 전에 거부되지 않고(`surface_unsupported:perception` 해제), 삽입 진입점에서 **인식 출처의 받침 증거**로 판정된다: 통과, `support_mismatch`, `support_unverified`.
- 끝: 두 장면(`conveyor_raised`·`aisle_rack_level`) MODE=slam seed 0–2 의 Isaac 실행(상위 7 절 2), 재생 게이트 runs29, ws1 전체 pytest, Codex 수렴.
- 바닥 작업은 바뀌지 않는다(상위 6.3): 바닥 경로의 포트 호출 인자·출력 키·`require` 문구 그대로.

## 1. 지금 코드 (main 1ef42c65)

1. **러너의 거부**: `sim/isaac/raised_job.py` `combination_refusal` 은 인식 자세의 높은 작업을 `no_far_recognition`·`near_unexpected` 를 지나도 `surface_unsupported:perception` 으로 막는다(A2a 의 자리 표시).
2. **truth 증거만 있다**: 코어 `core.py` 의 접근 도착(삽입 진입) 분기가 `hooks.surface_evidence()` 를 부르고, 러너 훅 `raised_surface_evidence` 는 Isaac 팔레트 참값 자세로 `raised_job.support_evidence` 를 계산한다.
3. **원거리 맞춤이 높은 받침의 팔레트를 '집을 수 없음'으로 낸다(새로 드러난 것)**: `instance_fit._pockets` → `fork_fit(..., support_z_m=max(zs, 0))` 는 승강 0 에서의 날 높이로 차선을 본다(`fork_fit.py` 의 `lift_alignment_needed`: 차선 바닥 > 날 아래 − 여유). 받침 0.13 위 EPAL 6(x 면 차선 0.0–0.10)은 차선 바닥이 0.13 으로 날 아래(0.0275)보다 높아 항상 이 이유가 붙는다(재계산: EPAL 6 x·T11 x·T11 y 모두 `support_z_m=0.13` 에서 `lift_alignment_needed`, 0 에서는 없음). 받침을 본 후보는 `pickable=False` → `select_target` 이 `not_pickable` 로 끝내 원거리 관측이 `no_pallet` 가 된다. 그래서 상위 6.1 의 `fork_fit(lift_m=)` 가 A2b 의 첫 조건이다.
4. **배치 높이는 받침과 무관하게 맞춰진다**: `instance_fit.fit_instance` 는 면 점 높이 2 백분위 − 0.03 부터 ±0.03(5 mm 칸)을 찾아 `placement.support_z` 를 정한다. 받침이 `visible` 이면 잰 높이로 그 면을 고정하고 다시 결정한다(다른 면으로 바뀔 수 있음). 결과 `PocketCandidate` 에는 최종 `support_z_m`·`support_state`·`on_floor` 만 남고 **보정 전 높이는 버려진다**.
5. **추적 융합**: `candidate_tracking.tracks()` 는 최신 관측의 후보를 융합 자세로 옮긴다(`move()`, `support_z_m` 은 `dz` 만큼). 그래서 '최종 채택 가설'은 최신 관측 후보의 가설이고, 그 보정 전 기준점도 같은 `move()` 로 옮기면 된다.
6. **원거리 기록**: `recognition_bridge._candidate_record` 가 후보 하나를 dict 로 남기고(`support_z_m` 포함), 코어 `_far_adopt` 가 `attempt["recognition"]["used"]` 에 넣는다. 원거리 평면 변환은 z 이동 0(`far_recognition_runtime.planar`) — 후보 z 는 `base_link` 원점 평면 기준이다.
7. **근접 재캡처**: `--near-capture-expected on` 이면 `_near_expected_site(base, yaw)` 가 지도 좌표의 `planning_pickup` 을 그 캡처의 제어 자세로 옮겨 `ExpectedSite`(0.15 m·15°, `waive` 면 처음부터 0.15·15°) 로 쓴다. `detect_pockets_expected` 는 후보 기록(`ExpectedCandidate`: `plane_index`, 함의 중심, yaw, 거리, 축 오차, score, inside)을 돌려준다.
8. **근접 검출기의 높이**: `pocket_detector` 는 base 점에서 `floor_z_m`(0.02) 아래를 버리고, 띠(밑판·차선·윗판)를 prior 의 절대 높이로 잡으며, 포켓 중심 z 를 `prior.opening_centre_height_m` 로 쓴다 — 모두 바닥 0 기준.
9. **차체 원점 높이**: `dls08_measured` 의 `base_link` 는 바퀴 축 0.125 아래, 곧 바닥면에 있다(A2a 스모크 `base_position_m` z ≈ −0.0002). 상위 3.3 의 "명시적 기준"은 이 값 0.0 과 출처(차체 모델)다.
10. **리보틱스 slam 인자**: 런처의 slam 은 `--use-perception --planning-target perception --recognition far --recognition-proposals learned`, NEAR=on 에서 `--near-capture-expected on --near-capture-lower waive`(`riib_scene.sbatch` 588–596). 상위 7 절의 두 사전 조건을 이미 만족한다.

## 2. 바꿀 것

### 2.1 원거리 맞춤의 승강 높이 (`fork_fit(lift_m=)`)

- `fork_fit(spec, axis, setup, load, *, support_z_m=0.0, lift_m=0.0, m_req_m=...)`: 차선 판정을 `blade_bottom + lift_m`·`blade_top + lift_m` 로. 기본 0 은 지금과 같다.
- 원거리 인식이 쓸 승강: 높은 집기면 `LiftPlan.insert_m`(A1 의 삽입 실측 목표), 아니면 0. `instance_fit` 은 미션을 모르므로 `fit_scene`/`fit_instance`/`_pockets` 에 선택 키워드 `lift_m` 을 두고, `FarRecognition`·`FarRuntime` 이 생성자에서 받는다(높은 작업만 넘김 — 바닥 실행의 생성 인자는 그대로).
- 판정 의미: 관측한 배치 높이에서 계획한 삽입 승강이 차선 안에 드는지. 배치 높이가 받침과 크게 어긋나면 여기서 이미 `lift_alignment_needed` 로 집기가 멈춘다(받침 증거 2.4 보다 앞). 그 경우 결과의 이유는 원거리 `no_pallet:lift_alignment_needed` 이고, 결과 문서에 원인으로 적는다.
- `support_state == "uncertain"` 이면 `HEIGHT_REASONS` 를 지우는 지금 규칙(`fit_instance`)은 그대로 — 높이를 못 본 후보는 이 단계에서 막지 않고 2.4 가 `support_unverified` 로 막는다.

### 2.2 보정 전 기준점 `placement_raw_ref_m`

- `fit_instance` 의 첫 패스(어느 면도 고정되지 않은 결정)에서 면·가설별 `(u_centre, support_z)` 를 표로 둔다. 키는 `(face, label, axis, mirror)`.
- 최종 채택 가설(마지막 패스의 `best`)의 키로 첫 패스 값을 찾아 기준점 `face.centre_xy + face.left_xy · u_raw`, z = `support_z_raw` 를 만든다(캡처 base 좌표). 첫 패스 표에 그 키가 없으면(이론상 없음 — 각 패스가 모든 형상·축·거울을 낸다) `None` 이고 2.4 에서 `support_unverified`.
- `PocketCandidate` 에 `placement_raw_ref_m: tuple | None = None` 을 더한다(기본값이 있어 다른 생성 지점은 그대로). 매개 후보(`parametric`)는 `None`(원거리 관측이 이미 알려진 형상만 받는다 — `candidate_to_observation`).
- 추적: `tracks()` 의 `move()` 로 옮긴다(`None` 은 그대로).
- 기록: `_candidate_record` 에 `placement_raw_ref_m`·`support_state` 를 **값이 있을 때만이 아니라 높은 작업 모드일 때만** 넣는다(`FarRecognition(raised=True)`) — 바닥 실행의 원거리 기록 키는 그대로(6.3).

### 2.3 캡처 자세의 롤·피치와 원점 높이

- 원거리 훅(`far_recognition_hook`/`_submit_hook`)이 높은 작업일 때만 캡처 시점 차체 자세의 롤·피치(Isaac 참값 자세 = 모의 IMU 입력, 상위 3.3)와 원점 높이 기준 `{"base_z_m": 0.0, "source": "chassis_model:<모델 디렉터리> base_link on the floor plane"}` 을 기록에 붙인다. SLAM 의 x·y·yaw 는 지금 그대로다.
- 차체 모델 디렉터리가 `dls08_measured` 가 아니거나 `base_link` 원점이 바퀴 축 반지름만큼 아래가 아니면(URDF 에서 앞바퀴 관절 z = 바퀴 반지름) 기준 없음 → `support_unverified`.

### 2.4 받침 증거 (순수 함수 + 코어 호출 자리 그대로)

- 순수 함수 `raised_job.perception_support_evidence(ref_base_xyz, roll, pitch, base_z_m, capture_map_pose, support_rect, surface_m, state)` → `None | "support_mismatch" | "support_unverified"`:
  - `state == "uncertain"`, 기준점 없음, 원점 기준 없음, 비유한 → `support_unverified`.
  - 기준점의 지도 xy(캡처 제어 자세 = 그 원거리 시도의 `base`, `yaw`)가 받침 사각형 밖 → `support_mismatch`(바닥 집기면 사각형 검사 없음).
  - 수직: `z = base_z_m + (R_y(pitch) R_x(roll) · p_base)_z`, 잔차 `|z − surface_m|` ≤ 0.02 → 통과, 아니면 `support_mismatch`. 받침 상면은 Isaac 에서 수평(장면 `top_m`)이므로 평면 변환은 높이 비교로 줄어든다.
  - `visible`·`coplanar`·`physical_edge` 는 모두 받는다(상위 3.3).
- 코어의 호출 자리(접근 도착의 `hooks.surface_evidence()`)는 그대로 둔다. 러너 훅이 모드로 갈린다: truth 는 A2a 그대로, 인식은 코어 상태의 채택 원거리 시도(`attempt["recognition"]["used"]` 의 기준점·상태 + 붙인 롤·피치·원점)와 2.5 의 승계 판정을 읽어 위 함수를 부른다. 코어에 새 포트 호출을 만들지 않는다.
- 허용 0.02 는 2.7 ② 의 합성 퍼짐으로 다시 정하되 0.03 을 넘기지 않는다(상위 3.3).

### 2.5 근접 재캡처의 증거 승계

상위 3.3 의 규칙 그대로. 높은 작업(pick 또는 drop > 0)의 slam 실행에서만 켠다.

- **원거리 기준 고정**: 원거리 채택 때 채택 팔레트 중심(`used.pallet_centre_m` → 캡처 시점 `odom_base` 로 odom)과 yaw 를 `odom` 좌표로 고정하고, 위치추정 세대(시뮬은 시작 세대 하나; `SlamPoseTracker` 의 재위치추정 세대가 바뀌면 다른 세대)를 함께 둔다.
- **근접 검출의 첫 필터**: 높은 작업이면 `_near_expected_site` 대신 고정한 odom 기준을 근접 캡처 시점의 `base_link` 로 옮겨 `ExpectedSite` 중심으로 쓴다. 반경·축은 지금 규칙(`waive` 의 0.15 m·15° 포함) 그대로.
- **유일성**: `detect_pockets_expected` 의 후보 기록을 같은 `plane_index`·함의 중심 간격 ≤ 0.05 m·축 차 ≤ 15° 로 묶어 가설로 만들고, odom 기준에서 0.20 m·15° 안 가설이 **정확히 하나**이고 그것이 채택 후보를 품을 때만 근접 자세로 갱신하며 증거를 유지한다. 둘 이상 → 증거 폐기(`support_unverified` 를 삽입 진입에서 냄). 채택 0 은 지금의 근접 실패 경로.
- **두 번째 근접 재캡처**도 첫 근접이 아니라 원거리 기준에 대조한다.
- **세대 변경**: 원거리와 근접 사이 위치추정 세대가 바뀌면 증거 폐기.
- 기록: `state["support_evidence"] = {far_ref_odom, generation, near: [{hypotheses, within, kept}], verdict}`(높은 작업만).

### 2.6 근접 검출기의 띠 이동 (`support_z_m`)

- `detect_pockets`·`detect_pockets_expected` 에 선택 키워드 `support_z_m`(기본 0): 입력 점 z 에서 빼고(띠·바닥 필터가 받침 기준이 됨) 출력 포켓 중심 z 와 후보 함의 중심에 다시 더한다. 수직 증거로 쓰지 않는다(상위 3.3).
- 코어는 높은 집기에서만 `support_z_m=pick_m` 을 넘긴다(바닥은 키워드 자체를 안 넘김).
- **카메라 높이 위험(상위 8 절)**: 승강 0 카메라(0.27)에서 0.13 받침 위 EPAL 6 윗면(0.274)은 카메라 높이 위라 윗판 띠를 앞면으로만 본다. 2.7 ③ 의 합성 시험이 먼저다. 근접 검출이 높은 면에서 안 되면 상위 8 절대로 **높은 작업 전용 근접 생략 분기**(원거리 자세·증거를 그대로 유지)를 이 PR 에서 만들고 시험한다 — 그 판단은 ③ 결과로 하고 결과를 이 계획에 적는다.

### 2.7 조합 거부

- `combination_refusal`: `surface_unsupported:perception` 자리 표시를 뺀다. 남는 것: `--recognition` ≠ far → `no_far_recognition`, slam 인데 `--near-capture-expected` ≠ on → `near_unexpected`. 인식 자세인데 slam 이 아닌 경우(`--use-perception` 만, `slam_feedback` 없음)는 이번 범위가 아니므로 `surface_unsupported:perception_without_slam` 으로 거부한다.
- 근접 생략 분기를 만들게 되면(2.6) 그 분기는 NEAR=on 의 높은 작업에서만 켜지고 기록에 남는다.

## 3. 시험 (먼저 쓰는 것)

① `fork_fit`: `lift_m=0` 이 지금 값과 같다(기존 시험), 0.13 받침 EPAL 6·T11 에서 `lift_m=insert_m` 이면 `lift_alignment_needed` 없음, 0 이면 있음, 받침이 0.02 어긋난 배치에서도 차선 여유 안이면 통과.
② `instance_fit` 합성 깊이(0.13 받침, 받침 앞면 0.10 m 후퇴): 명목 후보와 오차 후보(차체 피치 ±0.5°, 원점 z ±5 mm, 받침 보정 뒤 채택 면 전환)의 `placement_raw_ref_m` 수직 잔차와 `support_state` 분포; prior 는 두고 팔레트만 10·30 mm 올린 경우 `support_mismatch`; 바닥(0) 후보의 결과 불변(기존 golden).
③ `pocket_detector(support_z_m=0.13)`: 0.13 받침 위 EPAL 6·T11 합성 깊이(카메라 0.27, 근접 거리)에서 검출되는지, 띠가 받침 기준인지; `support_z_m` 없는 호출은 바이트 그대로.
④ 추적: `placement_raw_ref_m` 이 다른 점과 같은 변환으로 옮겨짐.
⑤ 증거 함수: 통과·사각형 밖·0.021 m·`uncertain`·기준 없음·비유한·롤 피치 회전의 부호.
⑥ 코어 승계(상위 3.3 목록): 같은 팔레트 자세 보정(유지), 같은 앞면 중복 패턴(한 가설), 0.15 m 안 하나·0.20 m 안 둘(거부), 두 번째 재캡처가 원거리 기준에 대조, 원거리–근접 사이 SLAM 보정만 0.16 m 바꾼 회귀(검출 채택과 승계 모두 통과), 세대 변경(폐기).
⑦ 조합 거부: slam 높은 작업 통과, `near_capture_expected off`·`recognition off`·slam 없는 인식 거부.
⑧ 바닥 불변: 바닥 slam 실행의 원거리 생성 인자·근접 검출 호출 인자·원거리 기록 키가 그대로(재생 게이트 + 단위).

## 4. PR

| PR | 내용 | 검증 |
|---|---|---|
| A2b-1 인식 | 2.1·2.2(맞춤·추적·기록 플래그)·2.6 의 검출기 키워드, 시험 ①–④ | 단위, ws1 해당 파일, Codex 리뷰 |
| A2b-2 연결 | 2.3·2.4·2.5·2.6 의 코어 호출·2.7, 시험 ⑤–⑧, (필요하면 근접 생략 분기) | 재생 게이트 runs29, ws1 전체 pytest, Isaac(5 절), Codex 리뷰 |

## 5. Isaac

상위 7 절 2: 두 장면 MODE=slam seed 0–2, 영상, `aisle_rack_level` 은 KEEPOUT 0.15·SHORT_CUSP_ARC 0.6,1.0 을 명시(상위 4.2; slam 의 EXIT_EXEMPT 기본 on). GPU 시간은 총괄에 묻는다. 판정은 상위 7 절과 같고, 받침 증거의 잔차·상태·승계 기록을 결과에 남긴다. slam 높은 작업이 받침 증거로 멈추면 원인(마스크 번짐 등, 상위 8 절)을 적는다.

## 6. 자체 검토

(검토 뒤 채움)
