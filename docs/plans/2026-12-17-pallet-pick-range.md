# 지도에서 대충 찍은 팔레트를 카메라로 찾기 — 찾는 범위와 접근 여유

2026-12-17 · 요청: 사용자(총괄 전달) · 담당: 실차-인식 · 화면과 `place` 요청은 [지도에서 찍기 계획](2026-12-17-map-placement.md)(콘솔-실차자율, 별도 PR)

## 1. 바꾸기 전

- B 관측 범위 `PlacementRanges` 는 조립 때 `check_pallet_pose` 중심 ±0.15 m·±15° 로 한 번 정해진다.
- 이 범위가 세 곳에 같이 쓰인다: 후보 등록 관문, 접근 때 비켜 갈 팔레트 사각형(hull), C 의 경쟁 팔레트 검사.
- 그래서 범위만 넓히면 정지 지점이 뒤로 밀린다. 실차 형상(`dls08_measured`)과 실차 정지 모형(0.35 s·0.3 m/s²·여유 0.05 m)으로 낸 계산값이다(`stand_back.py`, 곡률 1.0 /m 가정이라 큰 쪽):

| 사각형을 만든 폭 | 렌즈–앞면 정지 거리, 팔레트가 가운데일 때 | 구석일 때 최악 |
|---|---|---|
| ±0.10 m·15° (새 값, 관측 자세 둘레라 늘 가운데) | 0.86 m | – |
| ±0.15 m·15° (지금) | 0.91 m | 1.18 m |
| ±0.30 m·30° | 1.10 m | 1.79 m |
| ±0.50 m·45° | 1.32 m | 2.55 m |

2026-10-16 실촬영에서는 1.0 m 에서도 삽입 가능한 C 가 없었다(0/16). 범위를 그대로 넓히는 안은 못 쓴다.

## 2. 결정

1. **손으로 찍은 팔레트는 찾는 범위와 접근 여유를 나눈다.** hull 은 찾은 범위가 아니라 **등록한 관측 자세** 둘레에 관측 오차(`observed_pose_error_m` 0.10, `observed_pose_error_deg` 15)로 만든다. 0.10 m 는 C 탐색 창의 반폭이다. 15° 는 실촬영 1.5 m 의 요 흩어짐(−11…0°)을 덮는다. 줄자로 잰 배치(`site`)는 지금 hull 그대로다: B 가 크게 틀려도 실물은 줄자 범위 안에 있다는 근거가 있기 때문이다(검토 1차).
2. **찍은 자리는 ±0.50 m·±45° 로 찾는다**(`pick_half_m`·`pick_half_deg`). 근거는 5 절.
3. **범위는 실행 중에 바뀐다.** `ranges.place(pallet_id, centre, source="map"|"site")` → 새 revision(같은 자세를 다시 찍어도 새로), `ranges.clear`. 이어서 `recognition.placement_changed(pallet_id)` 가 후보·진행 중 관측·B 인계·C 재시도를 지운다. B 가 끝났지만 아직 인계를 내기 전이어도 그 인계는 버려진다. 등록본은 revision 이 달라 `range_revision_changed` 로 막힌다. 배치 없이도 인식이 시작된다.
4. **손으로 찍은 팔레트의 B 출발 기준은 관측할 때 차가 서 있던 자리다.** `b_observe_rear` 는 찍은 값에서 나온 안내라 몇십 cm 틀릴 수 있고, 그 자리를 출발로 두면 확인 영역이 차를 덮지 못한다.
5. **C 는 B 가 등록한 팔레트 둘레 ±0.15 m·±15° 만 본다.** 이 범위는 얼굴들과 같은 보정으로 옮긴다(`rw.c_range`). 넓은 범위를 그대로 쓰면 옆 팔레트가 `c_ambiguous` 로 삽입을 막는다.
6. **후보가 둘 이상이면 고르지 않는다.** 확정 후보가 있어도 저신뢰 후보까지 모두 내보내고 `suggested` 를 전부 끈다. 중심이 0.20 m 안이고 **같은 프레임에 함께 읽힌 적이 없는** 판독만 같은 물체로 보고 하나만 낸다. 범위 밖 물체도 이유와 함께 보인다. 등록은 지금처럼 운용자의 후보 ID 로만 된다.
7. **어디로 옮길지 값으로 낸다.** `real_status.recognition.guide` = `{state, lens_face_m, stand, move}`. `state` 는 `ok`·`too_near`·`too_far`·`out_of_view`·`oblique`. 관측을 막지 않는다. 관측 거리 밖에서 본 후보는 줄마다 그 후보 기준의 `guide` 를 함께 낸다. 찍은 자리에서 떨어진 거리는 `placed_off_m` 이다.

## 3. 바뀌는 곳

`live/real_recognition_feed.py`(범위), `live/pick_guide.py`(새 파일, 안내), `live/real_recognition.py`(출발 기준·hull·C 범위·상태), `perception/bundled_decision.py`·`live/recognition_worker.py`(후보 목록), `config/real/recognition_bundled.yaml`. `real_loop.py`·`real_assembly.py` 는 고치지 않는다. 줄자 배치의 관측·후보·revision·hull 은 그대로이고, 상태에 `guide`·`placed_off_m` 만 더해진다.

## 4. 시험

`tests/unit/live/test_pick_range.py` 와 B·C 임무, HIL.

## 5. 범위 폭 비교

(측정 중)

## 6. 이 PR 에 없는 것

- **보이는 옆 팔레트는 아직 접근 경로의 장애물이 아니다.** B 는 고른 팔레트의 사각형과 라이다 격자만 피한다. 라이다보다 낮은 옆 팔레트는 화면에는 나오지만 경로는 모른다. main 의 줄자 배치도 같다. 찍기로 여러 팔레트가 보이는 일이 흔해지므로 바로 다음 PR 로 고르지 않은 물체를 `plan_approach` 에 넘긴다(`mission/core.py` 를 건드려 재생 게이트가 필요하다).
- 다시 찍을 때 운전자 출발 확인(`operator_start`)을 푸는 것은 `place` 요청을 받는 쪽(콘솔-실차자율 PR)이 한다.
- `check_pallet_pose` 없이 부팅하는 것도 그 PR 이다.

## 7. 검토

Codex 1차(P1 3 · P2 4):

| 지적 | 처리 |
|---|---|
| P1 고르지 않은 옆 팔레트가 경로에 없음 | main 에도 있는 빈틈. 6 절대로 다음 PR |
| P1 줄자 배치의 hull 근거가 사라짐 | 줄자 배치는 원래 hull 로 되돌림 |
| P1 발행 대기 중인 B 인계가 새 배치에서 살아남 | `placement_changed` 가 인계가 없어도 세대를 올림 |
| P2 C 범위만 관측 때 보정에 고정 | `rw.c_range` 가 같은 보정으로 옮김 |
| P2 옛 출발 확인이 남아 LATCHED | `place` 쪽에서 `operator_start.void()`(6 절) |
| P2 0.20 m 병합이 다른 팔레트를 숨김 | 같은 프레임에 함께 읽히면 두 줄 |
| P2 비교 시험이 찍은 범위 판정을 안 씀 | `picked=True` 로 고치고 `report` 만 다시 |
