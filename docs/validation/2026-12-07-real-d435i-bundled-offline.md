# 동봉 팔레트 인식(⑨)을 실 D435i 기록에 오프라인으로 돌림 (2026-12-07)

총괄 지시(2026-12-07): 하드웨어 날에 B·C 인식 경로를 시도할지 판단할 근거. [2026-11-18 오프라인 확인](2026-11-18-real-d435i-offline-recognition.md)과 같은 자료를 이번에는 실차 B·C 가 쓰는 동봉 팔레트 경로로 읽었다. 인식 코드와 설정은 바꾸지 않았다.

**자료.** 팀이 2026-10-16 에 찍은 D435i 18 묶음이다. ws1 `/home/projects/forklift/data/d435i_noise/2026-10-16` 에 있고, 파일 571 개, 85,005,076 B 로 11-18 매니페스트와 같다. 보관본과 파일별 md5 는 11-18 문서에 있다. 구성은 다음과 같다.

- 동봉 팔레트 42 cm 면 0.5·1.0·1.5·2.0 m, 30 cm 면 0.5·1.0 m, 흰 벽 1·2·3 m.
- 각 640·848 폭, Z16 깊이 30 프레임.
- 카메라는 차체 밖 받침대에 수평으로 두었고, 렌즈 높이는 0.27 m 다.
- RGB 와 참 자세는 없다.

**경로와 설정.**

- 제안: `geometric_proposals.propose(scene, bundled=spec, bundled_params=params)`. 깊이 전용 제안기에 두 층 앞면 대체가 붙은 것이다.
- 판독: `bundled_recognition.bundled_candidates` 를 단계 B 와 단계 C 로 각각 돌렸다.
- spec: 실차 실행이 만드는 그대로다. `tools.bundled_spec.build` 에 `config/real/bundled_pallet_measurements.yaml` 을 넣는다.
  - 다리 폭·간격은 2026-10-16 줄자 실측이다.
  - 상판 폭(0.42 m)·깊이·두께, 진입 높이, 다리 들어감(12.5 mm)은 추정값이다. 실측 1–11 은 아직 없다.
- 설정: `config/real/recognition_bundled.yaml` 의 `BundledParams`.

**비교군.**

- 제안기는 둘이다.
  - `geometric`: 실차와 같다.
  - `roi`: 촬영 기록의 ROI 를 바닥 위·앞면 + 0.5 m 안 점으로 자른 오라클 제안 하나다. 제안기와 맞춤기를 가르는 용도이고, 실행 중에는 쓸 수 없다.
- 장착도 둘이다.
  - `nominal`: E4 `toy_input`.
  - `level`: 묶음마다 맞춘 바닥을 z = 0 으로 옮긴 것이다. 외참 보정이 아니다.

**판정.**

- 형상 확인은 `shape_reasons` 가 비어 있는 것이다. 이 목록에는 `spec_provisional` 과 C 의 상속 사유 `b_openings_unverified` 가 들어가지 않는다. spec 이 추정을 담고 있어서 실행 중 정체는 지금 늘 `unconfirmed` 다.
- '맞음'은 세 조건을 모두 갖춘 형상 확인이다.
  - 42 cm 면 묶음일 것.
  - 팔레트 제안 위일 것. 팔레트 제안은 ROI 점의 30 % 이상을 덮는 제안이다.
  - 기준 대비 앞·횡 6 cm, 요 15° 안일 것. 기준은 30 프레임 깊이 중앙값의 E4 `front_of` 다.
- 그 밖의 형상 확인은 모두 오인으로 센다. 팔레트 밖, 자세 어긋남, 30 cm 면, 벽이 다 포함된다(Codex 검토 P2).
- 팔레트는 손으로 맞춰 놓았고 요를 재지 않았다. 따라서 위치 차는 반복성이고, 절대 정확도가 아니다.

**실행.**

- ws1 잡 25692, 6 프로세스, 20 분 1 초, 최대 RSS 0.69 GB.
- 코드: 이 브랜치의 `6e8fb1a0`. 실행 뒤에는 집계와 기록 칸만 고쳤다(Codex 검토 P2·P3). 저장 결과에서 표를 다시 낸다.
- 결과: [`bundled_offline.json.xz`](assets/2026-12-07-real-d435i-bundled-offline/bundled_offline.json.xz), 183,036 B, md5 `7d816ebf3529c93d52e654f9c31cd35c`.
- 스크립트: [`bundled_offline.py`](2026-12-07-real-d435i-bundled-offline/bundled_offline.py).

## 결과

기하 제안기, 바닥 맞춤 기준이다. 명목 장착도 프레임 몇 개 차이로 같다.

| 묶음 | 단계 | 팔레트 제안 | 맞음 | 연속 15 프레임 최대 | 팔레트 후보의 주된 탈락 사유 |
|---|---|---|---|---|---|
| 42 면 0.5 m (640 / 848) | C | 27 / 13 | 27 / 13 | 14 / 9 | 면 없음(앞판 폭 초과) |
| 42 면 0.5 m | B | 27 / 13 | 0 | 0 | `opening_not_through`(맞춤에 성공한 프레임 전부) |
| 42 면 1.0 m | B·C | 0 / 2 | 0 | 0 | 면 없음(앞판 척도·폭 초과). ROI 오라클에서도 `deck_scale`·`deck_span_long`, 몇 개는 `leg_scale`·`setback_mismatch` |
| 42 면 1.5 m | B·C | 23 / 24 | 0 | 0 | `deck_span_long`, `deck_scale` |
| 42 면 2.0 m | B·C | 29 / 30 | 0 | 0 | `deck_scale`, `deck_span_long` |
| 30 면 0.5·1.0 m | B·C | 1–6 | 0 | 0 | `leg_missing` |
| 벽 1·2·3 m | B·C | — | — | — | 형상 확인 0 |

- **오인 0.** 모든 비교군·묶음에서 형상 확인 판독 174 건(같은 프레임을 여러 비교군으로 읽은 건수)이 전부 '맞음'이다. 벽, 배경, 30 cm 면을 42 cm 면으로 읽은 경우는 없다.
- **0.5 m 의 C.**
  - 맞음 프레임의 위치는 기준보다 앞 +5–6 mm, 횡 0 mm, 요 −2.0° 이고, 요 퍼짐은 1.1° 이하다.
  - 848 은 연속 15 프레임 중 최대 9 개다. C 의 높은 신뢰에 필요한 10 개(`c_vote_share` 0.6667 × 15)에 못 미친다.
- **1.0 m 의 앞판 척도.** ROI 오라클에서 중앙값 11–12 mm 로, 상한 10 mm 를 넘는다. 상한은 `max(max_face_scale_m 10 mm, 0.5 × ray_margin_k × 거리²)` 다.
- **1.5·2.0 m.**
  - 제안기는 팔레트를 거의 매 프레임 잡는다. 11-18 옛 경로의 2.0 m 17/60 보다 많다.
  - 원본 120 프레임(두 장착 모두)에서 배경을 포함한 어떤 제안도 B 맞춤에 성공하지 못했다(`fit_ok` 0). 실패한 맞춤은 표가 되지 않으므로, 이 프레임에서는 낮은 신뢰의 B 후보도 나오지 않는다.
  - 앞판 척도 중앙값: 1.5 m 15–18 mm(상한 16.9), 2.0 m 28–37 mm(상한 30).
- **ROI 오라클.** 1.0 m 이상에서 기하 제안기와 같이 0 이다. 막힘은 제안기가 아니라 두 층 맞춤에 있다.

## 결론

1. **동봉 팔레트 경로는 이 기록의 0.5 m 에서 C 형상을 반복해서 읽는다. 1.0 m 부터는 읽지 못한다.** 운용 C 정지 거리 0.8 m 는 이 자료에 없어 미검증이다.
2. **B 대(1.5–2.0 m)에서는 이 기록으로 B 후보가 하나도 나오지 않는다.** 차체 장착·1.75 m 에 대한 예측은 아니다. 하드웨어 날은 A 를 기본으로 잡는다. 행 0 촬영은 그대로 하고, 그 자료는 사전 분할대로 쓴다.
3. **앞판 폭 초과와 척도 초과의 원인은 가르지 않았다.**
   - 후보는 셋이다. 추정 상판 폭 0.42 m 는 사진 척도에서 읽은 값이다. 포락 허용폭이 거리에 따라 커진다. 옆면이나 배경 점이 섞였을 수 있다.
   - 실측 1–11 을 받으면 같은 스크립트로 다시 읽는다. 다음 실행부터는 `deck_span_m` 과 기준 거리의 상한 `cap_ref_m` 이 기록된다.
   - 문턱 변경은 그 뒤에 개발 자료에서 비교한다. 고정 판정 묶음의 선반·다리 받침·30 cm 면에서 거짓 후보 0 을 다시 확인한 뒤에만 바꾼다.
   - `max_face_scale_m` 만 올려도, 그 값이 거리 항(1.5 m 약 16.9 mm, 2.0 m 30 mm)을 넘기 전까지 1.5·2.0 m 의 상한은 그대로다.
4. **실차 인식 금지를 풀 근거는 이 결과에 없다.** 행 0 재판정과 총괄 D2 가 그 자리다.

## 결정 경로 재판정 (2026-12-07 B 개구 미확인, `decision_offline.py`)

계획 `docs/plans/2026-12-07-b-openings-unverified.md` 3 절 (a)(b). 같은 10-16 기록을 실제 결정 경로로 다시 돌렸다(ws1 잡 25813): 기하 제안기 → `read_frame` → B `range_stage`(연속 10 프레임 창 21 개), C `c_decide`(연속 15 프레임 창 16 개, `b_openings_through=False`). 범위는 테이프 거리 + 상판 깊이/2 · ±0.15 m · ±15° 다. spec 은 12-07 실측(상판 0.455 × 0.295 m, 임시 항목 없음)으로 지었고, 장착은 level 이다. C 는 B 없이 기준 앞면에 창을 둔 독립 C 관측이다. 양성은 42 cm 면만이다.

| 기록 | B 통과 창 640 / 848 | B 오인 640 / 848 | 독립 C 삽입 640 / 848 |
|---|---|---|---|
| 42 cm 0.5 m | 21/21 / 21/21 (거리 경고) | 0 / 0 | 16/16 / 16/16 (저신뢰) |
| 42 cm 1.0 m | 21/21 / 21/21 (거리 경고) | 0 / 0 | 0/16 / 0/16 |
| 42 cm 1.5 m | **17/21 / 21/21** | 0 / 0 | 0/16 / 0/16 (C 거리 밖) |
| 42 cm 2.0 m | 0/21 / 0/21 | 1 / 8 | 0/16 / 0/16 |
| 30 cm 면 0.5·1.0 m | 0 | 0 | 0 |
| 벽 1·2·3 m | 0 | 0 | 0 |

- 1.5 m 의 등록 가능 B 행은 모두 저신뢰다(flag `unconfirmed`·`vote_short`·`b_opening_blocked`·`b_openings_unverified`). 앞면은 기준보다 3–4 cm 멀고(x 1.57–1.58 대 1.541), 요는 −11…0° 로 흩어진다. 앞면이 기준 6 cm·15° 안이고 C 창(±0.10 m·10°)이 기준을 덮은 창이 640 에서 17/21, 848 에서 21/21 이다(표의 통과 창).
- 2.0 m 의 'B 오인'은 다른 물체가 아니다. 같은 팔레트를 7–9 cm 멀게 읽은 접근 등록이다(x 2.09–2.10 대 2.00–2.02). 6 cm 기준을 넘어 오인으로 셌다. 2.0 m 는 보고만 한다.
- 30 cm 면·벽에서는 등록 가능 B 와 삽입 C 가 모두 0 이다.

노트북 장면(2026-12-07, 렌즈 0.14 m, 0.74 m, 848, 총괄 촬영; ROI 는 이 판정에서 그림, 원본 기록에는 없음): 독립 C 16 창 모두 `c_result` 지만 막힌 구성원(10–14)이 있어 `c_gate` 가 삽입을 거부한다. 같은 장면의 개구 진단(`diag_open.py`)은 개구마다 관통 화소 180–470·막힘 몫 0.03–0.09 로, 0.27 m 기록의 관통 0 과 달리 시선이 포켓 안까지 들어간다. B 관통 판정은 날 자리 칸의 깊이 결손(`lane_unobserved`) 때문에 여전히 실패한다. 이 장면의 B 표 'B 오인 21' 은 손으로 그린 ROI 의 기준 y(0.155)가 틀린 탓이다. 영상의 팔레트 가운데 열에서 구한 y(0.080)는 맞춤 y(0.082–0.086)와 같다.

실행 조건과 결과(Codex 5 회차 P2): 실행 트리는 origin/main ad91a8c8 에 측정 브랜치 `data/bundled-measurements-1207`(b1331951, 측정 파서 `tools/bundled_spec.py` 변경 포함 — 측정 YAML 만으로는 main 의 로더가 읽지 못함), `feat/capture-cells-bc`(399d30de), `feat/camera-mount-lower-stop`(a635385f)을 합친 63fbd4d3 위에 이 브랜치의 변경을 얹은 것이다. 결과 JSON 은 `docs/validation/assets/2026-12-07-real-d435i-bundled-offline/decision_offline_1016.json.xz`·`decision_offline_laptop.json.xz` 로 보관했다(각 JSON 의 `meta` 에 측정 파일 경로·sha256·spec 값·임시 항목·매개변수). 측정 파서가 들어간 main 과 이 브랜치를 합친 794a7ac5 에서 재현되고, 이 브랜치가 머지된 뒤에는 main 에서 재현된다(Codex 6 회차 P3).

```bash
# ws1, 6 CPU, 8G, 약 20 분 (잡 25813)
PYTHONPATH=src python docs/validation/2026-12-07-real-d435i-bundled-offline/decision_offline.py \
  /home/projects/forklift/data/d435i_noise/2026-10-16 --json OUT.json --jobs 5
```

## 재현

```bash
# ws1, 6 CPU, 5G, 약 20 분 (잡 25692)
OUT=artifacts/$(date -u +%Y%m%dT%H%M%SZ)_bundled_offline && mkdir -p "$OUT"
PYTHONPATH=src python docs/validation/2026-12-07-real-d435i-bundled-offline/bundled_offline.py \
  /home/projects/forklift/data/d435i_noise/2026-10-16 --json "$OUT/bundled_offline.json" --jobs 6
# 저장 결과에서 표만 다시
python docs/validation/2026-12-07-real-d435i-bundled-offline/bundled_offline.py \
  --report docs/validation/assets/2026-12-07-real-d435i-bundled-offline/bundled_offline.json.xz
```

## 검토

- **Codex 1 회차.** P1 없음.
  - P2: 오인 집계가 ROI 와 겹치지만 자세가 틀린 후보, 30 cm 면 오등록을 놓칠 수 있다. → `_correct` 로 바꿔, 맞음이 아닌 형상 확인은 모두 오인으로 센다.
  - P3: 폭 초과량과 상한 계산 거리가 기록되지 않았다. 요약은 첫 사유만 셌다. → `deck_span_m`·`cap_ref_m` 을 기록하고 모든 사유를 센다. 연속 15 프레임 열을 더했다.
  - 해석 정정 둘:
    - 1.5/2.0 m 는 원본 120 프레임 기준이다(240 은 두 장착의 판독 수).
    - '실차 B 가 반드시 못 낸다'는 '이 기록에서 B 맞춤 성공 0' 으로 좁혔다.
- **Codex 2 회차.** 새 P1/P2 없음. 상한 문장과 174 가 판독 건수라는 점을 좁혀 적었다.
