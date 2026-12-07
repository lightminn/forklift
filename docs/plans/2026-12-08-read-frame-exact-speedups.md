# read_frame 의 출력 보존 속도 개선: 증거 광선 범위와 oversize 윤곽 (2026-12-08)

총괄 지시(2026-12-08, 사용자 승인)는 "① 2×2 축소: 평가 자료와 분리한 개발 자료로 축소 해상도에 맞는 문턱을 다시 정하는 계획을 세우고 Codex 를 거쳐 구현"이다. 그 계획을 쓰다가 시간 전제가 틀린 것을 확인했고, 순서를 이 문서의 1단계 → 축소 계획(2단계)으로 바꾼다. 총괄에는 2026-12-08 에 알렸다.

## 1. 왜 순서를 바꾸는가

`read_frame` 단계별 시간을 실 D435i 기록에서 쟀다(ws1 잡 26077, 트리 7454dd396 의 base 설정, BLAS 1, 프레임당 평균 s). 원자료는 ws1 `/home/projects/forklift/artifacts/20261208_time_split/`(`offline.json`·`reh.json`·`toy.json`, 스크립트 `time_split_real.py`)에 있다.

| 자료 | 읽기 | 전체 | 제안 `propose` | 후보 판독 `bundled_candidates` | 그중 증거 `bundled_evidence` | 나머지 | 2×2 제안(참고) |
|---|---|---|---|---|---|---|---|
| offline 2026-10-16 B640 | 270 | 1.575 | 0.696 | 0.414 | 0.301 | 0.465 | 0.253 |
| offline B848 | 270 | 2.152 | 0.967 | 0.589 | 0.454 | 0.596 | 0.322 |
| offline C848 | 270 | 2.069 | 0.934 | 0.577 | 0.442 | 0.558 | 0.314 |
| 리허설 B640 | 10 | 1.147 | 1.108 | 0.039 | 0 | 0.000 | 0.317 |
| 리허설 C848 | 15 | 1.799 | 1.534 | 0.256 | 0.182 | 0.009 | 0.439 |
| 노트북 toy C848 | 30 | 2.207 | 1.211 | 0.997 | 0.919 | 0.000 | 0.324 |

- offline 은 4 프로세스, 리허설·toy 는 1 프로세스로 돌았다. 2×2 제안은 같은 프레임을 원래대로 읽은 직후에 버리는 탐침으로 쟀다.
- 앞 계획의 전제("시간의 92 % 가 제안")는 성립하지 않는다. 그 92 % 는 다른 프로파일(operate 50 읽기, cProfile)의 값이었다. 제안만 2×2 로 줄이면 프레임 시간은 0.6–0.85 배다.
- 증거 계산은 후보마다 프레임 전체 광선(640: 약 25 만, 848: 약 41 만)에 대해 기대 반환을 세 번 구한다. 실제로 세는 광선은 팔레트 앞면 근처와 모형 상자에 닿는 광선뿐이다.
- 나머지(offline 0.47–0.60 s)는 oversize 윤곽 `bundled_decision._outline` 으로 추정한다. 직접 재지는 않았다. 근거는 두 가지다. offline 기록에는 벽 때문에 oversize 가 있고 리허설·toy 는 0 이다. 그리고 `_outline` 은 oversize 마다 전체 점과 성분 라벨을 다시 만들고, 라벨마다 전체 영상 마스크를 돈다. 1단계 측정에서 이 단계를 따로 잰다. (결과: 라벨별 마스크 반복을 없애도 시간은 줄지 않았다. 남는 비용은 라벨링 자체로 보인다. `docs/validation/2026-12-08-read-frame-exact.md`.)

## 2. 1단계: 출력을 바꾸지 않는 두 가지

문턱은 그대로다. 그래서 개발·평가 자료 분리 문제가 생기지 않는다.

### 2.1 증거 광선 범위 (`BundledParams.evidence_ray_subset`, 기본 false → Jetson 동일성 뒤 true)

`bundled_evidence` 가 읽는 광선은 두 부류뿐이다.

1. **앞면 교차 부류**: `crosses` 이고 앞면 평면 교차 높이 `hc`·횡위치 `uc` 가 한정된 띠 안이다. 이 부류에 드는 집계는 corridor, corridor_blk, used, blocked, hit, in_way, through, reach, expect, 바깥 연장 strip·on_face 다. 이들은 모두 다음 둘의 부분집합이다.
   - `(band | band_blk) & |uc − 개구 중심| ≤ half_open`(lane·expect 는 corridor_blk 안에서만 센다)
   - `deck_band & 양쪽 부호별 strip`(기존 `sign × uc` 조건 그대로. `|uc|` 로 줄이면 로더가 허용하는 음수 `exterior_in/out` 에서 틀린다: 새 스레드 P2-3)
2. **모형 앞면 부류**: `lab ∈ {DECK_FRONT, LEG_FRONT}`(`material_n`·`material_fill`·`seen_through`). interior=True 모형 상자에 t > 0 에서 처음 닿는 광선이다.

부분집합 m 은 이렇게 정한다.
- 1번은 **전체 배열에서 지금과 같은 식으로 계산한** `dn`·`tc`·`uc`·`hc` 로 직접 고른다. 실제 띠 문턱에서 유도하므로 바닥 기울기나 고정 여유에 기대지 않는다. Codex 3회차 P2-1: 고정 높이 상자는 로더가 허용하는 `deck_band_hi_m < 0` 에서 바깥 띠 광선을 놓쳤다.
- 2번은 interior=True 모형 상자들을 감싸는 yaw 정렬 상자(여유 1 mm)로 고른다. 조건은 `entry ≤ leave & leave > 0` 이다. 카메라가 상자 안에 있어도 맞다. 면 b 는 `model_boxes` 가 뒤집은 상자를 그대로 쓴다.
- 1번 ∪ 2번이 아닌 광선은 어떤 집계에도 들어가지 않는다. 근거는 두 가지다. 기대 반환의 FLOOR·NONE 값은 1번 부류 안에서만 읽힌다. `interior_dep`·`s_front`·`t_at`·`u_at` 은 corridor 의 부분집합인 집계(used·blocked·through·reach·expect)에서만 읽힌다.

**부분집합으로 줄이는 것은 `expected_returns` 세 번뿐이다**(증거 시간의 약 90 %). 꺼짐은 main 코드 그대로다.
- 켜짐도 나머지 계산(투영, 관측점, 띠, 개구별 집계)은 모든 광선에서 main 과 같은 식으로 돈다.
- 기대 반환은 남긴 광선에서만 계산한다. 나머지 광선에는 inf / NONE 을 채워 돌려준다. 그 값은 어느 집계에도 들어가지 않는다.
- 남긴 광선의 값은 main 과 비트 단위로 같다.
  - 상자 yaw 로의 회전 `d @ rot` 은 main 이 상자마다 하는 것과 같은 식이다. 같은 전체 배열에서 한 번 계산해 행을 고른다. 그래서 행렬곱이 다른 행 수로 도는 일이 없다.
  - 그 뒤 `_slab`·`expected_returns` 의 계산은 원소별(IEEE 사칙연산·fmin/fmax·비교)이다.
- 이 설계는 새 스레드 P2-1 을 반영한 것이다. 처음 안은 모든 `@` 를 원소 연산으로 바꿨는데, 그러면 꺼짐까지 main 과 ULP 단위로 달라졌다. Codex 가 경계 반례에서 `material_fill` 1.0 → 0.0, C `c_result` → `c_unresolved` 를 재현했다.
- 같다고 주장하는 것은 **출력**(증거 dict, 후보, `FrameRead`)이다. 경고는 다를 수 있다. 집계 밖 광선은 켜짐에서 기대 반환이 inf 라 `margin` 을 0 으로 계산하는데, main 은 그 광선의 실제 값으로 계산한다. 방향 z 가 10⁻¹⁶⁰ 같은 퇴화 광선이면 main 만 overflow 경고를 낸다(Codex 구현 2회차 P2-1). 실차 경로(`live/`·`perception/`)는 경고를 오류로 바꾸지 않으므로(2026-12-08 grep) 동작은 같다. 모든 광선에서 도는 부분(bin 정수 변환 등)의 경고는 그대로다.

### 2.2 oversize 윤곽 (`_outline`) 공유

- 한 프레임의 oversize 실패들이 라벨링 한 번을 함께 쓴다.
- 라벨별 `labels == lab` 전체 마스크 대신 안정 정렬(`argsort(kind="stable")`)로 묶는다.
- 다음을 보존하면 같다(Codex 3회차): 비음수 라벨 오름차순, 묶음 안 행 우선 순서, 기존 `min_pixels`·`allclose` 를 만족하는 첫 묶음. 제안기가 넘긴 성분 ID 를 바로 쓰는 변경은 하지 않는다. 근사 일치가 여럿일 수 있어서다.
- 이 바꿈은 옵션 없이 바로 넣는다. 출력이 같은 순수 재구성이다.

### 2.3 하지 않는 것

- `local_floor` 의 점 미리 거르기는 넣지 않는다. 0.03–0.12 s 이고, 같은 부동소수점 문제가 있다.
- 증거 계산의 다른 부분도 줄이지 않는다. 남는 0.03 s 정도는 main 과 같은 경로로 둔다.
- 제안 단계는 건드리지 않는다.

## 3. 2단계와 (c) GPU

- 1단계 뒤 남는 시간은 offline B640 기준 약 0.85 s 로 추정한다. 제안이 그중 80 % 이상이다. 리허설 B640 은 증거가 0 이라 1단계 이득이 없다.
- 제안 단계 2×2 축소 계획(개발 자료로 문턱 재설정, Codex 2회차 P1·P2 4 건 반영)과 (c) GPU 중 무엇을 먼저 할지는 정하지 않는다. 1단계를 반영한 트리로 Jetson 3 자식 풀에서 B 10·C 15 창을 잰 뒤 남은 병목으로 정한다(Codex 3회차 P2-4).
- (c) 의 전후 비교에서 "전"은 1단계 트리다.

## 4. 시험과 채택 조건

단위 시험(먼저 쓴다):
- `bundled_evidence` 켬·끔 dict 동일, 그리고 `bundled_candidates`(main 경로)가 낸 dict 와 동일. 대상 장면:
  - 정면·yaw·면 b
  - **C 거리 0.8 m** 막힘 판 30/60/120/170 mm(검증된 B 인계 뒤 `opening_blocked` 가 실제로 나는지 확인)와 B 1.5 m 판
  - C 1.0 m 에서 개구·차선 비율은 문턱 아래이고 2 × 2 cm 밀집 묶음만으로 막히는 막대 두 가지(`registration_blocked` 참, Codex 구현 2회차 P2-4)
  - 카메라가 모형 상자 안
  - 로더가 허용하는 띠 값: `deck_band_hi_m` −0.20, `deck_band_lo_m`·`leg_band_lo_m`·`opening_margin_m` 음수, 넓은 `exterior_out_m`·`lane_half_m`
  - 홀수 행·열 크기 영상
  - NaN·0 깊이
  - 켜짐이 실제로 `bundled_evidence` 안에서 적은 광선으로 `expected_returns` 를 부르는지(Codex 구현 2회차 P2-2)
  - (`tests/unit/perception/test_evidence_ray_subset.py`)
- `_outlines` 가 옛 `_outline`(시험 안에 둔 사본)과 같은 튜플을 내는지: 2 m 넘는 받침의 oversize, 없는 중심, 반복 중심.
- `read_frame` 의 `FrameRead` 켬·끔 피클 동일: 팔레트 + 뒤의 넓은 받침(oversize) 장면.

저장 기록 동일성(ws1):
- 대상: 2026-10-16 18 묶음 offline, 리허설 두 쌍, 노트북 toy, 합성 **dev** 대역 전부.
- 셋을 비교한다: main(242d1f229), 새 트리 꺼짐, 새 트리 켬.
- 도구: `docs/validation/2026-12-08-read-frame-exact/equal_table.py`.
  - 읽기마다 `FrameRead` 피클과 후보 목록 피클(맞춤·증거 dict 포함)의 sha256 을 남긴다.
  - `off`·`on` 은 스위치를 매 읽기에 명시해 넣고 읽기마다 기록한다. 결과에는 트리(`TREE_REV`)·변형·BLAS 변수가 남는다.
  - `compare` 는 다음 경우에 실패한다(Codex 구현 2·3회차 P2-2·P2-3).
    - 같은 트리·변형 두 번(`TREE_REV` 필수)
    - BLAS 설정이 다름
    - 키·읽기 수 불일치, 읽기 0 인 키, `run_capture` 가 건너뛴 캡처
    - `--keys N` 과 다른 키 수, `--groups` 에 적은 단계·폭 묶음(예: 리허설 B640·B848·C640·C848)이 비어 있음. 양쪽에서 똑같이 빠진 캡처·쌍도 잡기 위해서다.
    - 요청과 다른 스위치
    - 해시가 하나라도 다름
  - ws1 에서 쓰는 조건: 합성 `--keys 110`, offline `--keys 18`, 리허설 `--groups B640,B848,C640,C848`, toy `--groups C848`.
- 기준: 모든 읽기에서 두 해시가 같을 것.
- 합성 eval 대역은 반복 시험에 쓰지 않는다(Codex 3회차 P2-3). 장부 계약을 지킨다.

Jetson(총괄 실행, 하드웨어 날):
- 같은 `equal_table.py` 를 Jetson 에서 리허설 기록(operate)에 off·on 으로 돌린다. 프로세스는 두 가지다.
  - 풀 자식처럼 BLAS 1
  - 부모 폴백처럼 기본 스레드
- 실행 리비전과 읽기 수를 결과에 남긴다. `compare` 는 읽기 0 을 실패로 본다(새 스레드 P2-2).
- `jetson_bench.py` 로 같은 트리의 창 벽시계를 off·on 으로 잰다. 그 `compare` 는 `FrameRead` 만 보므로 동일성 판정에는 쓰지 않는다.

기본값:
- 이 PR 은 기본 false 로 낸다.
- Jetson 동일성이 통과하면 기본값을 true 로 바꾸는 한 줄 PR 을 따로 낸다.
- 실차 설정(`config/real/recognition_bundled.yaml`)은 그 기본값을 따른다. 출력이 같으므로 사용자 결정 사항이 아니다(판정 계약·물리값 변경 아님).
- `_outlines` 는 옵션 없이 바로 쓴다. ws1 동일성으로 확인한다.

## 5. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| 원자료 재계산 | 합성 BP dev 6 장: 제안 0.07–0.57 s vs 후보 판독 약 2 s. 실기록 분할은 1 절 표(ws1 26077) | 순서 변경 |
| Codex 2회차(2×2 제안 축소 계획) | 시간 전제 불성립; C 거부 채점이 실차 하드 게이트와 다름(P1); 유효 교집합 순서·대체 적합 문턱·양성 C·독립 음성(P2) | 2단계 계획으로 넘김. 이 문서 범위 밖 |
| Codex 3회차(이 방향) | P1 없음. 띠 높이는 실제 문턱에서(P2-1). 행렬곱 동일성(P2-2). eval 대역 보존(P2-3). 2단계·GPU 순서는 Jetson 실측 뒤(P2-4) | 2.1·4·3 절에 반영 |
| Codex 구현 2회차(0f4fdecbd) | P1 없음, P2 4 건: ① 집계 밖 광선의 inf 치환이 퇴화 광선의 overflow 경고를 바꿈 ② `compare` 가 off/on 실행·트리를 확인 안 함, 시험이 실제 부분집합 경로를 확인 안 함 ③ 건너뛴·0 읽기 캡처가 통과 ④ C 밀집 묶음 게이트 장면 없음 | ① 출력 동일만 주장, 실차 경로는 경고를 오류로 안 바꿈(2.1) ② 스위치 명시·기록, 트리·BLAS 기록, 같은 실행 거부, `expected_returns` 크기 시험 ③ 0 읽기·skipped 거부 ④ C 1.0 m 묶음 전용 막대 두 장면 |
| 새 스레드 "적히지 않은 전제"(Codex) | P1 없음, P2 5 건: ① `@` → 원소 연산이 main 과 ULP 차이로 C 판정을 바꿈(반례 재현) ② Jetson `compare` 가 증거 dict·읽기 0 을 못 봄 ③ 바깥 띠를 `|uc|` 로 쓰면 음수 설정에서 틀림 ④ 집계 밖 광선이 main 에서 일으키던 예외 ⑤ BN·BH 는 B 장면뿐이라 C 막힘 경로 미검증, 부모 폴백 BLAS 스레드 | ① 줄이는 것을 `expected_returns` 로 한정, 회전은 전체 배열에서(2.1) ② `equal_table.py`(후보 해시, 0 읽기 실패) + Jetson 동일성 뒤 기본값(4) ③ 부호별 strip 그대로 ④ 나머지는 모든 광선에서 그대로 ⑤ C 0.8 m 판·막대 시험, Jetson 은 BLAS 1·기본 두 가지 |
