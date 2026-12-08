# RANSAC 인라이어 세기의 GPU 옵션 (2026-12-09)

총괄 지시(2026-12-09): ws1 측정에서 세기 부분이 122.6 s → 3.0 s 였으니 GPU 쪽으로 간다. 비트 보장은 "GPU 가 잔차를 계산하고, 문턱 근처 점만 CPU numpy 식으로 다시 판정"으로 막는다. 옵션은 기본 꺼짐, GPU 가 없으면 CPU. 채택은 Jetson 실측(해시 표 + 시간)으로 정한다.

## 1. 근거 (ws1 잡 26324, 원자료 ws1 `artifacts/20261208_gpu_ransac/`)

- 범위: `instance_fit.fit_faces` 의 후보 300 개 인라이어 세기만 GPU 로 옮겼다. 뽑기는 CPU 에서 같은 rng 순서로 하고, 승자는 CPU 루프와 같은 "첫 번째 엄격 최대"로 고른다. stride 재세기, snap, IRLS 는 CPU 그대로다.
- 결과: fit_faces 호출 10,752/10,752, read_frame 450/450, gate_replay 끝단 창 모두 해시가 같았다.
- 시간: 세기 122.6 s → 3.0 s, fit_faces 전체 351.8 s → 88.8 s. 다른 잡과 겹친 측정이다.
- 단서: 잔차 식 세 가지 모두 numpy 와 비트가 같지 않았다(mode 2 는 2,440 만 개 중 343 개가 다름). 개수 차이는 0 이었지만 원리상 보장은 아니었다. 이 계획은 그 보장을 만든다.

## 2. 비트 보장: 판정이 갈릴 수 있는 점만 CPU 로

numpy 의 잔차 `r = (counted − c) @ n` 은 두 항 내적이다. 뺄셈 `dx = x − cx`, `dy = y − cy` 는 IEEE 정확 반올림이라 GPU(`__dsub_rn`)와 비트가 같다. 내적은 BLAS 에 따라 곱셈 두 번 + 덧셈이거나 FMA 다. 순서도 다를 수 있다.

- 어느 평가든 오차는 `|r_평가 − r_정확| ≤ 2u·S·(1+u)` 다. 여기서 u = 2⁻⁵³, `S = |dx·nx| + |dy·ny|` 다(두 항 합의 표준 오차 한계 γ₂).
- 그래서 `|r_GPU − r_numpy| ≤ 4u·S·(1+u)` 다.
- **띠**: `| |r_GPU| − tol | ≤ 8u·S + 4η`(η = 2⁻¹⁰⁷⁴, 가장 작은 subnormal). 이 띠 밖의 점은 numpy 가 어떻게 평가하든 `|r| < tol` 판정이 GPU 와 같다. 상대 여유는 두 배다. S 는 GPU 가 같이 계산하고, 그 반올림 오차는 이 여유 안에 들어간다. 커널은 띠 폭을 올림(`__dmul_ru`·`__dadd_ru`)으로 계산한다.
- 절대항 4η 는 subnormal 반올림 몫이다. 반올림 한 번의 절대 오차는 최대 η/2 이고, 평가 하나에 세 번 반올림한다. Codex 1회차 P2-1 반례: `dx = dy = η`, `n = (0.5, √3/2)`, `tol = 2η` 이면 상대 띠는 0 인데 곱·합과 FMA 가 갈린다. 실차 호출은 `tol ≥ 0.03 m` 라 해당하지 않지만 범위를 코드로 막는 대신 띠에 넣었다.
- 전제는 최근접 짝수 반올림이다(numpy·CUDA 기본). numpy 가 부동소수점 오류에 raise·call 로 설정돼 있으면(`np.errstate(under="raise")` 등) 원래 matmul 은 예외를 낼 수 있고 GPU 는 내지 않는다. 그래서 그때는 counter 를 쓰지 않고 원래 루프로 간다(1회차 P3).
- 총괄 제안의 "|r| 이 tol 에서 4 ULP 안"(tol 기준 상대 띠)으로는 부족하다. 두 항은 미터 단위이고 서로 상쇄될 수 있어서 오차가 |r| 이 아니라 S 에 비례하기 때문이다. 그래서 띠를 S 기준 절대값으로 잡는다.
- **띠 안에 점이 하나라도 있는 후보는 CPU 가 그 후보 전체를 원래 식** `int((np.abs((counted − c) @ n) < tol).sum())` 으로 다시 센다. 띠 안의 점만 골라 다시 계산하지 않는다. numpy 행렬곱은 부분 배열에서 다른 커널 경로(꼬리 처리, 정렬)를 탈 수 있어서, 같은 행이라도 전체 배열에서의 값과 비트가 같다는 보장이 없다.
- 그러면 후보마다 개수는 다음 중 하나다. 띠에 점이 없으면 numpy 의 어떤 평가와도 같다. 띠에 점이 있으면 원래 코드와 같은 식·같은 배열로 센 값이다. 원리상 CPU 경로와 같다.
- 유한하지 않은 잔차나 S(NaN·inf)는 띠 안으로 친다. 그런 후보는 CPU 로 센다.
- 띠에 걸리는 후보 수와 점 수는 통계로 남긴다(Jetson 표에 같이 낸다). 26324 의 343/2,440 만으로 보면 아주 적을 것이다.

## 3. 코드

- **새 모듈 `src/forklift_core/perception/ransac_gpu.py`**
  - cupy 는 처음 쓸 때 import 한다(지연). 모듈 import 만으로는 CUDA 컨텍스트를 만들지 않는다. `multiprocessing` fork 를 쓰는 도구의 부모가 컨텍스트를 갖지 않게 하기 위해서다.
  - 커널 하나. 후보 하나에 블록 하나를 쓴다. mode 0(`__dmul_rn`·`__dadd_rn`, `--fmad=false`)으로 r 과 S 를 구한다. 후보마다 두 값을 낸다: `|r| < tol` 개수, 띠 점 수.
  - `counter()` 는 세기 함수를 돌려준다. 쓸 수 없으면(cupy 없음, 장치 없음, 컴파일 실패) None 을 돌려주고, 이유는 `status()` 로 읽는다. 경고는 프로세스당 한 번 `logging` 으로 남긴다.
  - 세기 함수 `(counted, cen, nor, valid, tol) → counts`:
    1. GPU 로 개수와 띠 점 수를 센다.
    2. 띠 점이 있는 후보는 CPU 원래 식으로 다시 센다(2절).
    3. 무효 후보(길이 < 0.05)는 −1 이다.
  - 호출 중 GPU 예외(메모리 부족, 런치 실패)가 나면 그 호출의 후보 전부를 CPU 원래 식으로 센다. 이미 뽑은 후보를 쓰고 다시 뽑지 않는다. 그 프로세스는 이후 GPU 를 쓰지 않는다(`status()` 에 이유).
- **`instance_fit.fit_faces(points, camera, params, rng, *, counter=None)`**
  - None 이면 지금 루프를 한 글자도 바꾸지 않는다.
  - counter 가 있으면 다음 순서로 간다.
    1. 후보 300 개를 지금 루프와 같은 rng 순서로 먼저 모두 뽑는다. rng 는 루프 안에서 `rng.choice` 만 쓰므로 순서가 같다.
    2. counter 로 센다.
    3. 승자는 `argmax`(무효 = −1)로 고른다. 이것은 CPU 루프의 "유효 후보 중 첫 엄격 최대"와 같다.
  - `best` 의 인라이어 마스크는 루프 뒤에서 쓰이지 않는다(`_, inliers, c0, n0 = best` 뒤 미사용). 그래서 None 으로 둔다. stride 재세기부터는 지금 코드 그대로다.
- **옵션 `BundledParams.ransac_count_gpu: bool = False`**
  - `evidence_ray_subset` 과 같은 "속도용, 판정값 아님" 필드다. `config/real/recognition_bundled.yaml` 은 고치지 않는다. 로더는 빠진 필드를 기본값으로 둔다.
  - `geometric_proposals.propose` 는 `bundled_params` 가 있고 이 값이 참일 때만 `ransac_gpu.counter()` 를 `fit_faces` 에 넘긴다. EPAL·T11 경로(`bundled_params` 없음)와 `instance_fit` 안의 다른 `fit_faces` 호출(882행)은 그대로다.
  - 켜졌는데 GPU 가 없으면 CPU 경로로 돈다. 출력은 꺼짐과 비트가 같다. `FrameRead` 에는 아무것도 남기지 않는다. 남기면 출력이 달라지기 때문이다.
- **읽기 풀**
  - `read_pool` 자식은 `subprocess` 로 뜬다(fork 아님). 그래서 자식마다 처음 쓸 때 자기 컨텍스트를 만든다.
  - **부모 읽기는 늘 CPU 다**(1회차 P2-2). `real_recognition_feed.make_read` 는 풀 없이 읽을 때와 풀이 창을 돌려준 뒤 다시 읽을 때 `ransac_count_gpu=False` 로 읽는다. 출력은 같다. 루프 프로세스에는 CUDA 컨텍스트가 생기지 않고, 풀이 멈춘 창을 부모가 다시 읽을 때 첫 CUDA 시작을 만나지 않는다. 풀 자식에게는 현장 params 를 그대로 넘긴다.
  - 자식 3 개가 각자 쓸지는 `gpu_smoke` 1·3 프로세스의 `per_process_mib` 와 아래 Jetson 시간으로 정한다. 기본값을 켜는 것은 그 뒤 별도 PR 이다.

## 4. 시험 (ws1 pytest, GPU 없이)

- 꺼짐·counter None 은 기존 시험이 그대로 통과해야 한다(바이트 동일).
- 띠 판정을 순수 numpy 함수로 분리해 CPU 에서 시험한다.
  - "GPU 잔차" 자리에 numpy 잔차를 S 기준 ±2u·S 안에서 흔든 값을 넣는다.
  - 점을 `|r| = tol` 바로 근처(±1–3 ULP)에 일부러 놓는다.
  - 그래도 개수가 원래 식과 같아야 한다.
  - 띠를 좁힌 변형(4u → 0)에서는 어긋나는 예가 나와야 한다. 시험이 무엇을 막는지 보이기 위해서다.
- subnormal 반례(1회차 P2-1)가 띠 안에 드는지, `np.errstate(under="raise")` 에서 counter 가 None 인지 본다.
- 피드: 풀 없음·풀 준비 전에는 부모가 `ransac_count_gpu=False` 로 읽고, 풀이 준비되면 자식에게 켠 params 가 그대로 간다.
- 가짜 counter(numpy 백엔드)를 쓴 `fit_faces` 결과가 counter None 과 같아야 한다. 합성 장면과 stride 1·k 로 확인한다.
- cupy 가 없을 때 `ransac_count_gpu=True` 의 read_frame 이 꺼짐과 같아야 한다. `status()` 에 이유가 있어야 한다.
- GPU 실제 확인은 pytest 가 아니라 ws1 GPU 잡에서 한다. 정식 코드로 26324 를 다시 돌린다. 내용은 호출별·프레임별 해시, 띠 후보 수, 시간이다.

## 5. Jetson 측정 (채택 판단)

- 도구: `docs/validation/2026-12-09-gpu-ransac-count/gpu_table.py`
  - `operate`: `equal_table.py`(12-08)와 같은 경로(`recognition_rejudge.operate`)를 스위치 `ransac_count_gpu` 로 돈다. 읽기마다 입력(깊이 영상 sha256, stage, 폭, `b_openings_through`), `FrameRead`·후보 해시, 시간, GPU 통계(GPU 호출, 띠 후보·점, CPU 대체 호출)를 남긴다.
  - `compare`: off·on 두 실행을 키와 순서로 짝짓되, 짝마다 입력이 같아야 한다(1회차 P2-3).
  - `operate --verify-counts`: GPU 호출마다 후보 300 개의 개수 벡터를 CPU 원래 식과 비교한다. 승자만 같으면 읽기 해시는 같으므로, 탈락 후보의 개수 오류는 이것으로만 보인다(1회차 P2-3).
  - `pool`: 캡처의 창(B 10 프레임, C 15 프레임)을 실제 `ReadPool`(자식 3, BLAS 1, nice 10, 실제 stall 한도 90 s)로 GPU 켜고 읽고, 같은 실행에서 부모가 CPU 로 다시 읽어 프레임 해시를 비교한다. 창별 벽시계 시간(첫 창 포함), 풀 상태, 자식 PID 별 GPU 통계, 읽는 동안 최저 `MemAvailable` 을 남긴다(1회차 P2-2).
  - on 실행에서 GPU 가 모든 호출에 쓰이지 않았거나(상태가 ready 아님, 호출 0, CPU 대체 있음), 개수 벡터가 다르거나, 풀이 창을 다 읽지 못했으면 종료값 3 이다. 조용한 CPU 대체가 통과로 읽히지 않게 하기 위해서다.
- 실행: 노트북에서 `tools/hwday/jetson_gpu_count.sh` 한 번.
  - 총괄의 `jetson_gpu.sh check·install·smoke` 뒤에, 이 PR 이 머지된 main 에서 돈다(깨끗한 origin/main 이 아니면 멈춤).
  - 읽기 전에 Jetson 의 소스 여덟 개(sha256)를 `git show HEAD:` 와 대조하고, 실제 import 경로를 확인한다. 다르면 멈춘다(1회차 P2-4).
  - 리허설 기록(`*/rehearsal_20261207_1940/cap`)으로 operate off·on × BLAS 1·기본, compare 두 번, 시간표 두 개, `--verify-counts`, `pool` 을 돈다. 결과 JSON 은 노트북으로 가져온다.
  - 텔레옵 콘솔은 읽는 동안 멈춘다. 원래 켜져 있었으면 성공·실패·중단 어느 경우에도 끝에 `LEAD_STEPS=7 jetson_lead_morning.sh` 로 다시 띄운다(NTP 안정 대기·포트 확인). 손으로 띄운 콘솔이 돌고 있으면 읽기 전에 멈춘다(1회차 P2-4).
- 채택 기준:
  - 두 compare 모두 `different: 0`, on 의 대체 0, 개수 벡터 불일치 0, 풀이 모든 창을 읽고 프레임이 같음.
  - on/off 시간 비(읽기 전체와 세기 부분)를 표로 낸다.
  - 기본값을 켤지는 이 표와 스모크 메모리를 보고 총괄이 정한다.

## 6. 범위 밖

후보 뽑기(21 s)의 GPU 화, snap·IRLS, 제안 단계 2×2 축소, 읽기 풀 자식 수 변경.

## 7. 자체 검토

- **Codex 1회차**(새 스레드, 계획과 869377f8c 코드 기준): P1 없음, P2 네 건, 모두 반영했다.
  - P2-1 subnormal 반례 → 띠에 절대항 4η 를 넣었다(2절). 시험에 반례를 넣었다.
  - P2-2 실제 읽기 풀 → 부모 읽기를 CPU 로 고정했다(3절). Jetson 측정에 `pool` 모드를 넣었다(5절).
  - P2-3 개수 벡터·입력 짝 → `--verify-counts` 를 넣었다. compare 는 입력이 같은 짝만 비교한다(5절).
  - P2-4 측정 소스·콘솔 복구 → main 에서만 돌린다. 소스 해시와 import 경로를 대조한다. 콘솔은 종료 때 늘 다시 띄운다(5절).
- **P3 중 반영**: 부동소수점 오류 설정이 raise·call 이면 원래 루프를 쓴다. 무효 후보를 판정하는 조건은 원래의 `length < 0.05` 건너뛰기 그대로다.
- **P3 중 반영하지 않음**: `tools/bundled_scenes.conditions` 의 해시는 `asdict(params)` 라 필드가 늘면 바뀐다. 12-08 `evidence_ray_subset` 도 같은 방식으로 바꿨다. 그 해시는 eval 장부에 기록만 되고, 거부나 비교 조건에는 쓰이지 않는다. 그래서 선례대로 둔다.
