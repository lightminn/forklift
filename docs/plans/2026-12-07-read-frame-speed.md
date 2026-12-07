# 프레임 읽기(read_frame) 속도 개선 계획 (2026-12-07)

총괄 결정 2026-12-07: 실차 B/C 에서 Jetson 프레임 한 번 읽기가 수 초면 자율 운반이 안 된다. 하드웨어 날 전에 줄인다. 같은 입력에서 같은 출력이어야 하고, 동작을 바꾸는 근사는 하지 않는다. 순서: (a) CPU 정확 수정 + (b) 프레임별 프로세스 풀을 PR 하나로 → Jetson 전후 비교 → (c) GPU 개수 세기(별도 PR, 설치는 사용자 승인 뒤 총괄이).

## 1. 기준선 (측정)

| 어디 | 640 | 848 | 비고 |
|---|---|---|---|
| Jetson(6 코어, numpy 2.5.5, 콘솔 켜짐) | 5.96 s | 8.09 s | 88bc4eec, 리허설 B 프레임 하나, 워밍업 1 + 5 회 중앙값 |
| 노트북 | 2.30 s | 3.09 s | 같은 스크립트, 1 회 |

목표(총괄 제안): Jetson 640 에서 B 10 프레임 창이 5 s 안(프레임당 실효 0.5 s).

ws1 프로파일(2 CPU, cProfile 포함, operate 50 읽기 138 s): 92 % 가 `geometric_proposals.propose`. 노트북 848 한 프레임(3.05 s): `fit_faces` 1.23 s(20 만 점 성분 하나가 0.9 s, 면 0 개), 층 앞면 대체 적합 0.75 s(bin 별 `_envelope`), `_attach_interior` 0.74 s, `propose` 자체 0.20 s, `local_floor` 0.16 s, `_components` 0.16 s.

## 2. (a) CPU 정확 수정 — 구조상 같은 수

1. `bundled_recognition._layers` 의 bin 별 루프: `np.nonzero(bins == b)` 를 bin 마다 전체 배열에 하던 것을 안정 정렬 한 번으로 묶는다. bin 안 값의 순서는 원래 순서(오름차순 인덱스) 그대로다. 백분위는 길이가 같은 bin 끼리 쌓아 `np.percentile(..., axis=1)` 한 번으로 낸다. 행마다 partition 과 선형 보간이 원소별로 같으므로 같은 수다(시험으로 확인).
2. `geometric_proposals._attach_interior`: 큰 성분마다 작은 성분 전부에 `labels == lab`(전체 영상)을 하던 것을, `propose` 안에서 한 번 만든 라벨별 픽셀 목록(행 우선 순서, 경계 상자)으로 바꾼다. `points[part]` 와 같은 순서의 같은 점이다. 면별 `span` 은 작은 성분과 무관하므로 면마다 한 번 계산한다.

시제품(노트북 848): 2.91 → 2.00 s, 16 읽기 출력 바이트 동일(빈 장면).

하지 않는 것: CPU 에서 RANSAC 후보를 한꺼번에 세는 것(gemm). 20 만 점 × 300 후보에서 1.39 s 로 원래 루프 0.37 s 보다 느렸다(메모리 대역). 폭 상한을 넘는 성분을 적합 전에 거르는 것: Oversize 가 `oversize_in_range` 로 B 판정(엄격 통과·플래그)에 들어가므로 판정이 바뀔 수 있어, 총괄 조건(판정·등록이 같고 진단 기록만 바뀜)을 만족하지 못한다. 점 솎기·ROI 제한은 총괄이 막았다.

## 3. (b) 프레임별 프로세스 풀

같은 출력: 실차 피드의 `make_read(mount)` read 가 창의 프레임마다 부르던 `bd.read_frame` 을 풀의 자식이 부른다. 장면 만들기(`scene_from_frame`)와 경고 모으기는 부모에서 프레임 순서대로 한다. 결과는 프레임 순서로 받는다. 같은 함수를 같은 입력으로 부르므로 출력이 같다. 단 자식은 BLAS 스레드 1 개라 부모(기본 스레드)와 행렬 계산 경로가 다를 수 있다 — 이 경로의 행렬 곱은 (n×2)@(2,)·2×2 고유값뿐이지만, 같다는 것은 가정하지 않고 Jetson 과 ws1 에서 바이트 대조로 확인한다(5 절).

구조 (`src/forklift_core/live/read_pool.py`, 실차 피드에서만 씀). 표준 `multiprocessing.Pool`·`concurrent.futures` 는 쓰지 않는다: 멈춘(SIGSTOP) 자식은 `terminate()` 의 SIGTERM 으로 끝나지 않아 내부 `join()` 이 멈추고, 큐 잠금을 쥔 채 죽은 자식이 `terminate()` 자체를 멈출 수 있고, 생성이 forkserver 응답을 동기로 기다리고, 초기화가 계속 실패해도 생성은 성공한 채 자식만 다시 띄운다(Codex 2 회차, CPython 3.12 소스). 대신 자식 3 개를 직접 관리한다.

1. 자식: `subprocess.Popen([sys.executable, "-c", …])` 로 띄운 새 인터프리터 3 개, 자식마다 전용 소켓 쌍(`multiprocessing.connection.Connection` 으로 감쌈). forkserver 를 쓰지 않는다: forkserver 가 멈추면 SIGKILL 한 자식의 종료 상태가 전달되지 않아 인터프리터 종료 때의 자식 `join()` 이 끝나지 않는다(Codex 3 회차). `multiprocessing` spawn 도 쓰지 않는다(구현 때 확인): spawn 은 자식마다 띄운 도구의 `__main__` 을 다시 import 해 그 도구가 import 하는 것 전부가 자식 셋에 올라간다. 직접 띄운 자식은 부모의 직접 자식이라 SIGKILL 뒤 `wait` 로 회수되고, fork 직후 exec 하므로 스레드가 여럿인 부모에서도 안전하다. 자식은 SIGINT 를 무시한다(부모가 끝낸다; 부모가 죽으면 소켓 EOF 로 끝남). 자식 시작 비용(새 인터프리터, numpy import)은 세션 시작에 한 번이다. 자식 본체는 `os.nice(10)` → 스레드 환경 확인 → `bundled_decision` 등 import → 준비 보고(PID, nice, 스레드 환경값, `threadpoolctl` 이 있으면 실제 BLAS 스레드 수, 또는 초기화 예외 이름) → 받은 프레임을 차례로 `read_frame` 해 프레임마다 결과 또는 예외 표시를 돌려준다. 부모와 자식이 잠금을 나누지 않는다.
2. 시작: `build_setup` 이 closer 를 먼저 등록하고, 풀 시작은 시작 전용 데몬 스레드가 한다(조립은 기다리지 않음). 그 스레드가 자식 3 개를 시작한 뒤, 자식마다 자기 파이프로 준비 보고를 `READ_POOL_READY_S`(60 s) 안에 받는다. 셋이 모두 정상 보고(스레드 1)를 해야 풀이 "준비됨"이 된다. 하나라도 실패·시한 초과·스레드 1 아님이면 풀을 포기한다(자식 모두 SIGKILL·회수). 시작 스레드가 멈춰도 조립·읽기는 막히지 않는다(아래 4).
3. BLAS 스레드 1: 자식에 넘기는 환경에서만 `OMP_NUM_THREADS`·`OPENBLAS_NUM_THREADS`·`MKL_NUM_THREADS`·`BLIS_NUM_THREADS` 를 1 로 둔다(부모 환경은 바꾸지 않음). numpy 는 자식에서 새로 로드된다. 자식의 준비 보고로 PID 별로 확인한다.
4. 읽기: 풀이 준비되지 않았거나(시작 중·포기) 닫히는 중이 아니면 부모에서 차례로 읽는다(원래 경로 그대로 — 장면 만들기·읽기를 번갈아, 같은 예외 순서). 준비됐으면 장면을 프레임 순서대로 만든다. 장면 만들기 예외가 나면 그 창은 통째로 부모에서 차례로 읽는다(원래와 같은 예외 순서가 저절로 나옴). 장면을 자식에 고르게 나눠(라운드로빈, 첫 창이 PID 3 개를 모두 씀) 자식마다 부모 쪽 전송 스레드가 보낸다(멈춘 자식에 보내다 막혀도 읽기 스레드는 막히지 않음). 받기도 자식마다 부모 쪽 수신 스레드가 완전한 메시지를 `recv` 해 큐에 넣고(메시지 일부만 보낸 뒤 멈춘 자식에 읽기 스레드가 묶이지 않음; 끊기면 EOFError·OSError 모두 끊김으로 봄), 읽기 스레드는 그 큐를 0.5 s 시한으로 기다리며 닫힘 표시를 본다. 작업마다 (창 번호, 프레임 번호)를 붙이고, 응답의 창 번호가 지금 창이 아니면 버린다(앞 창을 차례 읽기로 넘긴 뒤 남은 응답이 다음 창 결과로 쓰이지 않음). 어느 자식이든 예외 표시를 돌려주면 그 창을 통째로 부모에서 차례로 다시 읽는다(진짜 예외·순서가 원래대로 나옴; 오류 창은 드물다).
5. 무응답·죽음: 한 창의 대기가 `READ_POOL_STALL_S`(90 s) 를 넘거나 자식 파이프가 끊기면(EOF) 풀을 포기한다: 자식 모두 SIGKILL(멈춘 자식도 끝남), `join(timeout)` 으로 회수, 그 창을 부모에서 차례로 다시 읽는다. 그 뒤 세션 동안 부모에서 차례로 읽는다.
6. 경고: 풀을 포기한 뒤 첫 관측에 `read_pool_broken`(사유: start_failed / init_failed / threads / stalled / died) 을 남긴다. 풀이 준비 전이라 차례로 읽은 관측에는 `read_pool_not_ready`. 인식은 꺼지지 않는다(`setup_failed` 로 가지 않음).
7. 닫기: worker 닫기와 같은 closer 안에서 닫힘 표시 → 자식에 끝 신호(전송 스레드 큐에 넣기만 함, 막히지 않음) → 짧은 유예(1 s) 뒤 SIGKILL → `join(timeout)` → `Worker.close()`. 진행 중인 읽기는 다음 0.5 s 확인에서 `ReadPoolClosed` 로 끝나고 차례 읽기로 넘어가지 않는다. 시작 스레드가 아직 자식을 띄우는 중이면 닫힘 표시를 보고 띄운 자식을 바로 죽인다. closers 의 순서와 무관하다.
8. 피클 비용(Codex 실측): 640×480 장면 프레임당 약 3.4 MB, B 10 장 약 34 MB, C 15 장 약 51 MB. 부모의 장면 생성·직렬화는 GIL 을 잡으므로 창 시간과 함께 제어 틱(`loop_slow`)도 잰다.
9. 풀은 실차 피드에서만 쓴다. 재판정 도구·HIL 기본·Isaac·시험의 기본 read 는 그대로(부모에서 차례로)다.
10. 자식에서 도는 수치 경로: `(n×2)@(2,)`, 2×2 `eigh`, `local_floor` 의 `np.linalg.lstsq`. 부모와 자식(스레드 1)의 출력이 같다는 것은 가정하지 않고 바이트 대조로 확인한다.

예상과 한계: B 10 프레임 창 = ⌈10/3⌉ = 4 읽기 시간 + 전송. (a) 와 합쳐 Jetson 640 약 5.96 × 0.69 × 4 ≈ 16 s(추정, 코어 경합·메모리 대역 제외). 목표 5 s 에 못 미친다. RANSAC 개수 세기(남은 시간의 약 62 %)를 (c) 로 없애도 약 6 s 다(agy 지적) — (c) 에서 픽셀 단위 연산도 옮겨야 할 수 있다. 숫자 목표는 (a)+(b) 뒤 Jetson 측정으로 다시 잡는다. worker 시한이 계산 시간을 포함할지도 그 측정으로 총괄이 정한다. 풀 3 개가 메모리 대역·열로 제어 루프·SLAM 을 흔드는지는 Jetson 실측으로 본다(agy 지적; nice 는 CPU 시간만 뒤로 보낸다).

## 4. (c) GPU 개수 세기 — 별도 PR, 계획만

- 대상: `instance_fit.fit_faces` 의 RANSAC 개수 세기(남은 시간의 약 62 %). 후보 직선 300 개 × 점 n 개의 |투영| < tol 개수. GPU 에서 한 번의 행렬 곱과 비교·합으로 끝난다.
- 정밀도: TF32 등 축소 정밀도는 쓰지 않는다(cuBLAS 행렬 곱 대신 원소별 커널로 투영을 계산하거나, 연산 모드를 명시해 막음; Codex 2 회차: TF32 에서 0.0299999998 m 가 0.0302734375 m 가 됨). Jetson GPU 의 FP64 처리량은 FP32 보다 크게 낮으므로 FP32 를 쓸 수 있다. 그때 ε 는 FP32 의 입력 반올림(좌표 |x| ≤ 범위 상한 R 에서 R·2⁻²⁴)·곱·누산 오차 상한으로 정한다(R = 10 m 이면 수 μm, 넉넉히 1e-4 m). ε = 1e-9 m 는 FP64 일 때만이다(Codex P2-6: FP32 에서 tol 경계 0.0300000002 가 0.0299999714 로 들어와 하한이 부풀면 실제 승자가 재계산에서 빠질 수 있음). ε 가 커질수록 다시 세는 후보가 늘므로, 실촬영에서 통과 후보 수 분포를 CPU 로 먼저 모의해 잰다(agy 지적).
- CUDA 컨텍스트는 풀 자식마다 생기면 Jetson 공유 메모리를 수백 MB 씩 먹는다 — (c) 에서 GPU 를 부를 프로세스 수를 정한다.
- 같은 출력의 구조: 후보 직선은 원래 루프 그대로(같은 rng 호출, 같은 스칼라 법선) CPU 에서 뽑는다. GPU 는 후보마다 개수의 하한(|r| < tol − ε)과 상한(|r| < tol + ε)만 낸다. ε 는 아래 정밀도 항의 오차 상한 하나를 점과 후보 기준점 모두에 쓴다. 제안의 점은 유효 깊이·거리 상한 안에서 나오므로 유한하고 범위 안이다. 그렇지 않은 점이 하나라도 있으면 그 적합은 통째로 CPU 원래 루프로 한다(점 일부만 따로 `@` 하면 연산 경로가 달라 경계 판정이 뒤집힐 수 있음 — Codex 3 회차 반례). 하한의 최대값 이상인 상한을 가진 후보만 CPU 가 원래 식 `np.abs((sub - sub[i]) @ n) < tol` 으로 다시 세고, 원래 루프와 같은 "가장 많은 첫 후보" 를 고른다. 그 뒤(층 맞추기·IRLS)는 원래 CPU 코드다. 그러므로 GPU 의 부동소수 순서가 결과에 들어가지 않는다. 허용 오차를 두지 않는다.
- 성분이 작으면(점 수 문턱 아래) CPU 원래 루프. GPU 가 없거나 실패하면 CPU 원래 루프(같은 출력).
- 픽셀 단위 연산(성분 나누기, 점 계산, `local_floor`)도 GPU 후보지만 각 0.1–0.2 s 라 (c) 뒤 측정으로 정한다.
- 필요한 것: Jetson 에 CuPy 와 CUDA 런타임·nvrtc(pip 휠). 패키지 이름·버전·출처·크기는 이 계획 확정 뒤 총괄에 보내고, 사용자 승인 뒤 총괄이 설치한다.

## 5. 검증 (a)(b)

- 같은 출력: 수정 전 트리와 수정 뒤 트리로 `read_frame`(B, C, C+through True/False)을 같은 장면에 돌려 pickle `repr` 비교. 장면: 리허설 4 촬영의 모든 프레임(ws1 artifacts, 정리 전), ws1 `20261207_laptop_toy074/data/toy_0p74m_h014_848`(팔레트 있음), `tools/bundled_scenes.py` 의 CPU 합성 장면 전부. `operate` 출력 바이트 비교도 두 실촬영 묶음에서. ws1 Slurm 잡.
- 기하 제안을 쓰는 다른 경로: `tests/unit/perception/test_geometric_proposals.py`, `test_bundled_proposals.py`, far worker·learned worker 시험.
- 같은 출력의 비교는 프레임별 `pickle.dumps` 바이트로 한다. 백분위 경계 바로 양옆 값의 bin 과, 작은 성분이 실제로 붙는 장면(합성)을 넣는다.
- 풀: 단위 시험(모두 시한 안 복귀와 PID 회수까지 확인) — 계산 중 SIGSTOP 한 자식, 결과 일부만 보낸 뒤 멈춘 자식, 전송 중 죽인 자식, 예외 창 바로 뒤의 다음 창(앞 창 응답이 섞이지 않음), 자식 초기화 실패, 준비 시한 초과, 시작 스레드가 멈춘 경우, 풀 read 와 차례 read 의 바이트가 같음, 첫 창이 서로 다른 자식 PID 3 개에서 읽힘, 풀을 만들 때 자식이 뜸(첫 읽기 전), 자식 nice·스레드 환경값, 닫은 뒤 자식 없음, 읽는 중 닫기가 차례 읽기로 넘어가지 않고 끝남, 장면 예외와 읽기 예외의 순서가 원래와 같음, 자식을 죽이거나 멈춘 풀·시작 실패에서 차례 read 로 같은 출력 + `read_pool_broken`, 시작 실패에도 인식이 켜짐.
- 실차 피드 경로: B·C 창이 풀을 거치는 시험(HIL 기본 경로와 단독 벤치는 이 경로를 안 거침).
- 실차 루프·피드를 건드리므로 HIL 과 `test_real_loop*` 도 돌린다(사용자 PR 검증 규칙).
- Jetson(총괄): `docs/validation/2026-12-07-read-frame-speed/jetson_bench.py`(`serial`·`pool`·`compare`) 로 (a) 전후 프레임 읽기 시간; 같은 프레임의 수정 전·후 출력, 부모 차례·자식 1 스레드 출력의 바이트 대조; 풀 창 시간(B 10·C 15 프레임)과 그 동안의 콘솔·제어 틱(`loop_slow`)·`tegrastats`.

## 6. 자체 검토

- Codex 1 회(새 스레드, 2026-12-07): P1 0, P2 6 — 종료 절차(P2-1), 시작 실패(P2-2), 풀 무응답(P2-3), BLAS 스레드 제한(P2-4), 예외 순서(P2-5), GPU ε(P2-6). 3 절 1–7·4 절 정밀도로 반영. (a) 의 같은 출력과 폭 상한 사전 거르기 제외는 Codex 도 확인(numpy 1.23·1.26·2.5 소스, 로컬 대조 150 건).
- agy(Gemini 4 Neon High) 적히지 않은 전제 10: 반영 — 목표 산술(3 절 한계), 부모·자식 스레드 차이의 바이트 대조(3 절·5 절), FP32 ε·통과 후보 분포(4 절), CUDA 컨텍스트 수(4 절), 메모리 대역·열(3 절 한계, Jetson 실측). 확인만 — forkserver 서버는 fork 직후 exec 하므로 멀티스레드 부모에서도 안전(Python `spawnv_passfds`), `read_frame` 경로에 전역 캐시·전역 RNG 없음(`fit_faces` 가 호출마다 `default_rng(0)`), CuPy aarch64 휠 존재는 (c) 설치 목록을 만들 때 확인.
- Codex 2 회차(같은 스레드): P1 0, P2 5 — 표준 Pool 의 SIGSTOP·잠금·동기 생성·초기화 재생성 문제(P2-1–4), GPU ε 불일치·TF32(P2-5). 3 절을 직접 관리하는 자식 3 개로 다시 쓰고(1–10), 4 절의 ε 를 하나로·TF32 금지·범위 밖 점은 양쪽 경계에 더함. P3: forkserver 가 실차 스크립트를 미리 import 하지 않음(3 절 3 고침), `lstsq` 포함(3 절 10).
- Codex 3 회차(같은 스레드): P1 0, P2 4 — 메시지 일부 뒤 멈춘 자식에 recv 가 묶임(P2-1), 차례 읽기로 넘긴 창의 남은 응답(P2-2), forkserver 정지 뒤 종료 때 join(P2-3), GPU 범위 밖 점 따로 계산의 경로 차이(P2-4). 3 절 1·3·4·7 과 4 절로 반영(spawn, 자식별 수신 스레드, 창 번호, 범위 밖이면 통째 CPU). 계획 검토는 세 회차로 닫고, 구현 검토에서 이어 본다.
- 원자료 재계산: 시제품 (a) 를 노트북에서 직접 재고(2.91 → 2.00 s), CPU gemm RANSAC 을 재서(1.39 vs 0.37 s) 계획에서 뺐다.

## 7. 구현 결과 (2026-12-07, (a)+(b))

- 계획과 다른 점: 자식은 `multiprocessing` spawn 이 아니라 `subprocess` 로 띄운 새 인터프리터다(3 절 1). spawn 은 자식마다 띄운 도구의 `__main__` 을 다시 import 한다.
- ws1(잡 25922, 1 BLAS 스레드, 리허설 네 칸 × 앞 5 프레임 × B·C 셋 = 80 읽기, 노트북 0.74 m 848 20 읽기):
  - 옛 트리(99bb548c) 대 (a): 100 읽기 모두 읽기별 pickle 바이트 같음.
  - (a) 부모 차례 읽기 대 풀 자식 3 개: 100 읽기 모두 같음.
  - 시간(리허설): 옛 1.97 s → (a) 1.29 s/읽기, 풀 5 프레임 창 0.68 s/프레임(자식 3 개에 2·2·1 로 나뉨). 노트북 848: 2.41 → 2.19 s, 풀 1.03 s/프레임.
- Codex 구현 검토 3 회(같은 스레드): 1 회차 P2 8, 2 회차 P2 5, 3 회차 P2 2. 모두 반영했다(차례 읽기의 원래 예외 순서, 닫힘이 정체·죽음·폴백보다 우선, 락 밖 Popen·시작마다 준비 시한, 시작 실패가 인식을 끄지 않음, 수신 스레드 실패 정리, `worker.close()` 가 풀도 닫음, 자식의 `sys.path` 먼저·다른 트리 거부, 분위수 목록은 bin 별 루프, 프레임 한 번 순회). 3 회차 반영분은 시험으로만 확인했다.

## 8. Jetson 측정과 제어 루프 부하 (2026-12-07)

- 창 시간(총괄, Jetson, `jetson_bench.py`): B 640 10 프레임 창 58.6 s(옛) → 40.6 s((a)) → 16.3 s(풀), C 848 15 프레임 창 122.3 → 91.4 → 34.0 s. 옛·새 출력 대조는 차이 0.
- 같은 시간대 teleop 콘솔 기록(`teleop_20261207_220117_19786`)의 50 Hz 루프 간격을 단계별로 나눴다(`teleop_gaps.py`, Jetson 에서 실행). 간격은 사이클 행의 연속한 `now_ns` 차이(보드 바이트를 읽은 뒤 시각, 루프의 느린 주기 검사가 보는 값)이고, 두 끝이 같은 단계에 있을 때만 그 단계에 넣었다. 1 s 창·연속 사건은 전체 시계열에서 세고 마지막 간격의 단계에 붙였다. 콘솔이 아직 닫히지 않아 기록에 footer(`dropped`·`write_errors`)가 없으므로 기록 완전성은 확인하지 못했다. 풀의 0 은 관측값이고 통과 판정이 아니다. 단계 시각은 bench 출력 폴더의 수정 시각과 tegrastats 로 정했다(이 측정의 bench.json 에는 아직 시각이 없다).

  | 단계 | 길이 | 40 ms 초과 | 최대 | 1 s 안 최다 | 60 ms 초과 | 30 ms 3 연속 | tegrastats 4 코어 이상 ≥ 95 % |
  |---|---|---|---|---|---|---|---|
  | 측정 전 | 300 s | 0 | 26.0 ms | 0 | 0 | 0 | — |
  | 옛 직렬 | 375 s | 14 | 125.2 ms | 2 | 4 | 0 | 740 표본 중 7 |
  | 새 직렬 | 272 s | 22 | 155.1 ms | 3 | 7 | 0 | 537 표본 중 10 |
  | 풀(nice 10, BLAS 1) | 98 s | 0 | 33.5 ms | 0 | 0 | 0 | 193 표본 중 0 |
  | 측정 뒤 | 300 s | 0 | 26.4 ms | 0 | 0 | 0 | — |

  `cycle_start_ns` 차이로 세도 같은 모양이다(옛 6·새 9·풀 0, 최대 143.6 ms). 단계 경계를 걸친 간격은 6 개, 모두 21 ms 이하.
- 단계 길이 차이만으로 풀의 0 을 설명하기는 어렵다. 직렬 두 단계의 초과율(36 회 / 647 s)이 풀 98 s 에도 같았다면 0 회일 확률은 약 0.4 %(포아송 가정, 단계 순서와 부하가 같이 바뀐 한 번의 실행이라 참고치).
- 원인 가설: 직렬 측정 프로세스는 nice 0 이고 BLAS 환경값이 없어 Jetson 의 OpenBLAS(scipy-openblas 0.3.34, 기본 6 스레드)가 `lstsq`·행렬 곱 순간 코어 여럿을 채웠다. 풀은 평균 부하가 더 높았지만 자식이 1 스레드·nice 10 이라 포화 순간이 없었다. 바뀐 것이 BLAS 스레드만은 아니어서(프로세스 수·nice·순서) 확정은 아니고, 같은 새 트리 직렬을 BLAS 기본·1 로 비교하는 재측정으로 가린다. numba 는 6 스레드지만 저장소 코드에 병렬 커널(`parallel=True`·`prange`)이 없다. bench 와 콘솔은 다른 프로세스라 bench 의 GIL 은 콘솔에 걸리지 않는다.
- 실차에서 같은 일이 날 수 있는 곳: 풀의 부모 차례 읽기(준비 전·포기·정체 폴백)와 제어 프로세스 안의 다른 numpy 계산. 둘 다 제어 루프와 같은 프로세스이고 BLAS 기본 스레드를 쓴다.
- 대책:
  1. 제어 루프를 띄우는 프로세스의 BLAS 스레드를 1 로 둔다(`OPENBLAS_NUM_THREADS`·`OMP_NUM_THREADS`). 진입 때 한 번 정하면 폴백 읽기에도 적용된다. teleop 콘솔은 런처가 export 하는 환경 파일에 넣으면 코드 변경 없이 된다. 실차 자율(`tools/real_autonomy.py`)·SLAM 브리지(`tools/real_slam_bridge.py`)는 모듈 상단에서 numpy 를 불러오므로 실행 환경에서 주거나 그 import 앞에서 정해야 하고, 담당 세션과 맞춘다. 재측정에서 BLAS 가설이 서야 확정한다.
  2. 풀 자식 nice 는 10 그대로 둔다. 10 에서 초과 0 이 측정됐고, 19 는 부하가 큰 실차에서 자식이 밀려 준비 60 s·창 90 s 를 넘기면 부모 폴백 읽기로 넘어갈 수 있어 근거 없이 바꾸지 않는다. 재측정에서 10 과 19 를 비교한다.
  3. 코어 고정은 하지 않는다. 풀 단계에 초과가 없었고, 고정은 메모리 대역이나 부모 안의 GIL 경합을 풀지 못한다. 실차 부하에서 제어 스레드가 실행 대기로 밀리는 것이 보이면 그때 비교한다.
  4. 자식 수는 3 그대로 둔다. 2 개면 프레임 비용이 같을 때 B 10 장 창이 5/4 = 1.25 배, C 15 장 창이 8/5 = 1.6 배가 된다.
- 재검증(총괄, Jetson): `jetson_bench.py` 에 `--probe-hz`(같은 프로세스 안에서 HZ 로 깨는 스레드의 간격; 40 ms 초과·미끄럼 1 s 최다·30 ms 3 연속·60 ms 초과)와 `--blas-threads`, 풀의 `--nice` 를 더했고, bench.json 에 읽기 구간의 `wall_start`·`wall_end` 를 남긴다. 직렬을 BLAS 기본·1 로 한 번씩, 풀을 nice 10·19 로 한 번씩 재고, 각 출력 폴더를 `teleop_gaps.py --phase` 에 넘겨 같은 시간대 teleop 기록과 대조한다. 프로브는 원인을 가르는 데 쓰고, 통과 판정은 실제 루프 기록으로 한다. ws1 시험(B·C 각 2 프레임): 직렬 BLAS 1 프로브 550 주기 초과 0·최대 23.4 ms, 풀 nice 19 288 주기 초과 0·최대 20.0 ms.

## 9. Jetson 재측정과 같은 프로세스 안의 멈춤 (2026-12-07)

- 총괄 재측정(main 2e1a6411, teleop 콘솔은 `OPENBLAS_NUM_THREADS`·`OMP_NUM_THREADS` = 1 로 재시작, 기록 `teleop_20261207_230512_22403`). 단계마다 teleop 기록(`teleop_gaps.py`, `now_ns` 간격)과 bench 프로세스 안의 50 Hz 프로브를 같이 봤다.

  | 단계 | teleop 40 ms 초과 | teleop 최대 | 프로브 40 ms 초과 | 프로브 최대 | tegrastats 4 코어 이상 ≥ 95 % | B 640 창 |
  |---|---|---|---|---|---|---|
  | 측정 전 | 0 | 26.5 ms | — | — | — | — |
  | 직렬 BLAS 1 (s1) | 3 (0.45 s 안에 몰림) | 45.6 ms | 1 | 268.8 ms | 0 | 39.5 s |
  | 직렬 BLAS 기본 (sdef) | 14 | 131.5 ms | 3 | 273.1 ms | 9 | 41.3 s |
  | 풀 nice 10 (p10) | 0 | 36.7 ms | 0 | 28.7 ms | 0 | 16.8 s |
  | 풀 nice 19 (p19) | 0 | 35.3 ms | 0 | 38.2 ms | 0 | 16.7 s |
  | 측정 뒤 | 0 | — | — | — | — | — |

- BLAS 가설은 맞다(sdef 14 대 s1 3). 8 절의 대책 1(제어 프로세스 BLAS 1)을 확정한다. 풀은 nice 10·19 모두 초과가 없고 창 시간도 같아 10 을 유지한다.
- s1 의 teleop 몰림 3 건(23:09:12.137–.589)은 시작 직후가 아니다. B 640 창이 시작되고 11 s 뒤다. 콘솔은 별도 프로세스이고 그 시각 bench 안 프로브에는 초과가 없었다. 원인은 확인하지 못했다.
- 프로브의 약 270 ms 멈춤은 BLAS 와 상관없이 두 직렬 실행 모두 C 848 창에서 한 번씩 났다. 같은 프로세스 안의 멈춤이라, 실차에서 부모 폴백 읽기가 무장 중에 돌면 제어 루프가 `loop_slow`(60 ms 1 회)로 멈출 크기다. ws1 에서 원인을 찾았다.
  - GC 가 아니다(gc.callbacks: gen2 0 회, 20 ms 넘는 수집 없음).
  - `sys.setprofile` 로 긴 C 호출을 추적했다. 프로브 멈춤(ws1 94 ms)과 겹친 것은 `bundled_decision._outline` 의 `np.unique(..., axis=0)` 정렬(76 ms) 하나였다. 행 단위 unique 는 구조체 dtype 정렬이라 GIL 을 쥔다. oversize 실패가 난 성분의 윤곽을 2 cm 칸으로 만들 때만 돈다.
  - 수정: 행마다 정수 키 하나로 1 차원 unique 를 한다(`_cells`). 행과 순서가 같다. 수정 뒤 ws1 직렬 C 848·B 848 창의 프로브 최대는 26.6·24.4 ms(20 ms 주기), 초과 0. 남은 가장 긴 C 호출인 `geometric_proposals` 의 1 차원 unique(약 29 ms)는 프로브의 큰 간격과 겹치지 않는다.
  - 같은 출력: 리허설 4 촬영 × 15 프레임 × B·C·C+through = 240 읽기가 수정 전과 읽기별 pickle 바이트로 같다(oversize 윤곽이 있는 읽기 4). `tests/unit/perception/test_outline_cells.py` 가 원래 식과 같은 결과를 무작위·경계·음수 입력으로 확인한다.
- 무장 중 폴백: 정상 B·C 관측은 비무장·임무 없음에서 시작하고, 그때의 폴백 읽기는 그대로 둔다. 창을 버리면 그 창의 인식이 없어 임무가 진행하지 못하기 때문이다. 다만 비무장 때 받은 창이 나중에 무장과 겹칠 수 있다(예: 관측을 넘긴 뒤 수동 A 임무 시작). 그래서 부모 폴백 읽기와 ARM 이 잠금 하나(`real_recognition_feed.ParentReadGate`)를 같이 쓴다.
  - 루프는 매 틱 허용 여부를 게시한다. 조건은 임무가 없고, permit 이 OFF 이거나, LATCHED 에서 그 뒤 DISARMED 를 한 번 본 것이다. 정차 중 주기 DISARM 은 응답 전까지 `armed` 를 다시 켜는데, 이것으로는 게이트를 다시 닫지 않는다.
  - 워커는 부모 폴백 프레임마다 게이트에 들어갔다 나온다(장면 변환 포함). 게이트가 닫혀 있으면 그 창은 `ParentReadRefused` 로 끝나고 결과는 `error:ParentReadRefused` 로 남는다. 재관측은 막히지 않는다(Codex 가 실제 워커에서 확인).
  - ARM 분기는 같은 잠금 안에서, 부모가 프레임을 읽는 중이면 ARM 을 다음 틱으로 미루고, 아니면 게이트를 닫는다. 보류가 `PARENT_READ_HOLD_S`(30 s; Jetson 한 프레임 최대 약 8 s)를 넘으면 임무를 `cancelled`·`parent_read_hold` 로 끝낸다. 읽기 자체는 끝까지 둔다.
  - 풀 자식의 읽기는 출력과 상관없이 그대로 한다. `read_workers=0`(예전 경로)은 바꾸지 않는다. 품질 경고 뒤 진행 원칙은 제어 마감 초과를 허용하는 근거가 아니다(Codex).
- 통과 판정: Jetson 프로브는 원인 확인용이다. 수정 뒤 직렬 BLAS 1 실행에서 30 ms 3 연속 0 건과 60 ms 초과 0 건을 다시 확인하고(총괄), 실루프 기록으로 최종 판정한다. 270 / 94 ≈ 2.9 는 두 관측의 비율이지 Jetson 의 일반 배속이 아니다.

## 10. 입력 줄이기 ④ 제안 자르기 (2026-12-08)

총괄 지시: 바닥 점은 바닥 맞춤에 그대로 두고, 팔레트 제안·앞면 적합에서만 높이·거리 밖을 뺀다. 인식률 변화도 함께 잰다. 결과는 [2026-12-08 검증](../validation/2026-12-08-proposal-crop.md)에 있다.

- 구현: `geometric_proposals.ProposalCrop`(거리, 높이 상한 + 거리 비례 항). `propose`·`read_frame` 의 선택 인자이고, None 이면 예전과 바이트가 같다. 성분은 모든 점에서 예전처럼 나눈다. 상자 안에 픽셀이 없는 성분만 적합 전에 건너뛴다. 상자에 걸친 성분은 통째로 예전과 같이 읽는다.
- 처음 안(성분을 상한에서 자르고 잘린 성분은 oversize)은 버렸다. Codex 1 회차 P1: 포켓에 선 기둥이 상한을 넘으면 막힘 증거가 사라져 C 가 삽입했다. P2: B 가 엄격에서 저신뢰로 바뀌었다. 바닥 하한(z_min)도 뺐다. 앞면 다리 표본이 바뀌어 요가 약 1.1° 움직였다(Codex 합성 장면).
- 측정(ws1 잡 26031, 상한 0.235 m + 0.0524·r, 거리 3.5 m):
  - 2026-10-16 18 묶음, 리허설 두 쌍, 노트북 단독 모두 판정이 같다.
  - 리허설에서 달라진 것은 실패 적합 기록 수뿐이다.
  - 평균 읽기 시간은 offline 15–17 %, 리허설 6–9 %, 노트북 0 % 줄었다.
- 남은 판정 변경 경로(Codex 2 회차, 합성 장면): 상한 위 oversize 의 `oversize_in_range` 소멸, 8 개 제한 안 순위 변화, 상한 위 경쟁·막힘 판독 소멸. 실기록에서는 나타나지 않았다.
- 결론: 판정을 좋게 하지 않으므로 (c) 보다 먼저 넣지 않는다. 실차에 켜는 것(설정 키·읽기 풀 경로)은 총괄이 정한다.

## 11. 입력 줄이기 ①②③ 과 (c) 설치 목록 (2026-12-08)

총괄 지시(2026-12-08): Jetson 풀 B640 약 1.6 s/프레임에서 목표 0.5 s 까지 3 배 넘게 남았다. GPU 만으로 닿을지 모르므로 ①②③ 표를 (c) 패키지 목록과 함께 낸다. 결과는 [2026-12-08 검증](../validation/2026-12-08-input-reduction.md)에 있다.

- ② `FitParams.ransac_count_stride`(선택, 기본 1 = 바이트 동일): 실기록에서 통과·오인·삽입·창 상태가 같다. 등록 앞면은 최대 8 mm 움직였고 한 팔레트가 두 군집으로 나뉜 창이 3 개 있다. 15–25 % 단축, Jetson 추정 1.24–1.36 s. (c) 와 같은 대상이다.
- ① 2×2 축소: Jetson 추정 약 0.5 s(가정에 따라 0.49–0.52 s)로 목표 근처에 닿는 유일한 안이다. 문턱을 그대로 두면 B 통과 7 창(1.0 m 848)과 리허설 C 판독 3 프레임을 잃고, 문턱을 1/4 로 줄이면 2 m 자세 밖 등록이 9 → 73 으로 는다. 쓰려면 축소 해상도의 문턱을 별도 개발 자료로 정해야 한다.
- ③ 창 6·8 프레임: 통과율·삽입률이 거의 같다. 풀 자식 3 개 기준 B 창 시간은 0.5·0.75 배다. 정지 촬영이라 투표 흔들림은 보지 못했다.

(c) 설치 목록. Jetson 에 연결되지 않아 웹 자료로 정리했고, 장치에서 확인할 항목은 따로 적었다. 휠 이름·크기는 PyPI JSON 으로 대조했다(2026-12-08).

| 패키지 | 버전 | 출처 | aarch64 cp312 | 크기 | 용도 |
|---|---|---|---|---|---|
| cupy-cuda13x | 14.2.0 | PyPI | 있음 (`cp312-manylinux2014_aarch64`) | 73.4 MB | ElementwiseKernel·RawKernel. numpy >=2.0,<2.6 (Jetson venv 2.5.5) |
| cuda-pathfinder | 1.x (cupy 의존성) | PyPI | 순수 파이썬 | 0.06 MB | CUDA 위치 찾기 |
| nvidia-cuda-nvrtc | 13.2.86 (시스템 13.2 에 맞춤; 최신 13.5.37) | PyPI | 있음 | 44.8 MB (최신 56.4 MB) | 커널 JIT |
| nvidia-cuda-runtime | 13.2.x (최신 13.5.37) | PyPI | 있음 | 약 2.5 MB | cudart·헤더(NVRTC 컴파일에 필요) |

- JetPack 7.2.1(L4T R39.2.1)의 CUDA 는 13.2.2 다(NVIDIA JetPack 7.2.1 아카이브 페이지). JetPack 7.2 부터 Orin 도 SBSA 드라이버를 쓴다는 NVIDIA 포럼 답변이 있다. CuPy 문서에는 Jetson 언급이 없어 장치에서 확인해야 한다.
- 합계 약 120 MB. `cupy-cuda13x[ctk]` 는 cuBLAS 등까지 받아 수백 MB 이므로 쓰지 않는다. 시스템 CUDA 툴킷(`/usr/local/cuda`)이 있으면 nvrtc·runtime 휠 없이도 될 수 있다.
- 장치 확인 항목: `/usr/local/cuda` 의 툴킷·NVRTC 유무, `import cupy` 와 원소별 커널 한 번 실행, FP32 커널 시간, CUDA 컨텍스트 메모리(포럼 사례 약 300 MB, 프로세스마다 따로), 풀 자식 3 개가 각각 컨텍스트를 만들지 정하기.
- 비교: numba-cuda 0.30.4(1.9 MB, Jetson 동작 미확인), PyTorch(약 484 MB)는 원소별 커널 하나에는 과하다.

## 12. (c) Jetson 장치 확인·설치 명령 (2026-12-08, 사용자 승인)

총괄이 Jetson 에서 그대로 실행할 한 블록이다. 0 단계는 읽기만 하고, 그 결과로 1 단계에서 설치할 휠 묶음을 고른다. 버전과 sha256 은 PyPI JSON 으로 고정했고, 같은 파일로 `pip download --platform manylinux2014_aarch64 --python-version 3.12 --only-binary=:all: --no-deps --require-hashes` 를 돌려 휠 네 개(115 MB)의 해시가 맞는 것을 확인했다(2026-12-08). 설치는 `--only-binary=:all: --no-deps --require-hashes` 로만 한다. 그래서 numpy 는 venv 의 2.5.5 그대로 남고, 끝에 그 값을 확인한다.

- `requirements/jetson-gpu.txt`: cupy-cuda13x 14.2.0, cuda-pathfinder 1.9.1 (늘 설치).
- `requirements/jetson-gpu-ctk.txt`: nvidia-cuda-nvrtc 13.2.86, nvidia-cuda-runtime 13.2.86. 0 단계에서 `/usr/local/cuda` 에 NVRTC·cudart 13.2 가 없을 때만 설치한다.

```bash
# --- 0. 장치 확인 (설치 전, 읽기만) ---
cd ~/forklift
cat /etc/nv_tegra_release
ls -d /usr/local/cuda* 2>/dev/null; grep -A2 '"cuda"' /usr/local/cuda/version.json 2>/dev/null
find /usr/local/cuda/ -maxdepth 3 \( -name 'libnvrtc.so*' -o -name 'libcudart.so*' -o -name 'cuda_runtime.h' \) 2>/dev/null
ldconfig -p | grep -E 'libcuda\.so|libnvrtc|libcudart'
.venv/bin/python -c 'import sys, numpy; print(sys.version.split()[0], numpy.__version__)'   # 3.12.x 2.5.5
.venv/bin/python -m pip list 2>/dev/null | grep -iE 'cupy|nvidia-cuda|cuda-pathfinder' || echo 'no gpu wheels yet'
free -m; df -h ~

# --- 1. 설치 (총괄) ---
pipi() { .venv/bin/python -m pip install --only-binary=:all: --no-deps --require-hashes "$@"; }  # 함수로(zsh 는 변수 속 명령을 나누지 않는다)
pipi -r requirements/jetson-gpu.txt
# 0 단계에서 NVRTC 또는 cudart 13.2 가 없었을 때만:
# pipi -r requirements/jetson-gpu-ctk.txt
.venv/bin/python -m pip check | grep -iE 'cupy|cuda' || echo 'gpu wheels: dependencies ok'
.venv/bin/python -c 'import numpy; assert numpy.__version__ == "2.5.5", numpy.__version__; print("numpy", numpy.__version__)'

# --- 2. 스모크: import, 원소별 커널 1 회, 컨텍스트 메모리 ---
# 시스템 툴킷을 쓰면 CUDA_PATH=/usr/local/cuda 를 붙인다(휠을 쓰면 붙이지 않는다).
.venv/bin/python - <<'EOF'
import os, time
def rss():
    return int(open(f"/proc/{os.getpid()}/status").read().split("VmRSS:")[1].split()[0]) / 1024
r0 = rss()
import numpy as np, cupy as cp
r1 = rss()
rt = cp.cuda.runtime
print("cupy", cp.__version__, "runtime", rt.runtimeGetVersion(), "driver", rt.driverGetVersion(),
      "device", rt.getDeviceProperties(0)["name"].decode())
a = cp.arange(1 << 20, dtype=cp.float32)
r2 = rss()
k = cp.ElementwiseKernel("float32 x", "float32 z", "z = x * x + 1.0f", "fk_smoke")
for i in range(2):
    t = time.perf_counter(); z = k(a); cp.cuda.Device().synchronize()
    print(("first (JIT)" if i == 0 else "second"), round((time.perf_counter() - t) * 1e3, 2), "ms")
assert np.allclose(z[:5].get(), np.arange(5, dtype=np.float32) ** 2 + 1)
print("RSS MiB: before import", round(r0), "after import", round(r1), "after context", round(r2), "after kernel", round(rss()))
free, total = rt.memGetInfo(); print("memGetInfo MiB free/total", free >> 20, total >> 20)
EOF
free -m

# --- 되돌리기 (필요할 때) ---
# .venv/bin/python -m pip uninstall -y cupy-cuda13x cuda-pathfinder nvidia-cuda-nvrtc nvidia-cuda-runtime
# rm -rf ~/.cupy/kernel_cache
```

- 결과로 기록할 것: L4T 판, `/usr/local/cuda` 판과 NVRTC·cudart 유무, ctk 휠 설치 여부, runtime·driver 판, 첫 커널(JIT)·두 번째 커널 시간, 컨텍스트 전후 RSS 와 `free -m` 차이. 이 값으로 풀 자식 3 개가 각각 컨텍스트를 만들지(프로세스마다 약 300 MB 로 알려짐), 부모 하나만 GPU 를 쓸지 정한다.
- CuPy 는 커널을 `~/.cupy/kernel_cache` 에 캐시한다. 첫 JIT 시간은 실행마다 들지 않는다.
- 스모크가 실패하면(import 실패, `CUDA_ERROR_*`, NVRTC 를 못 찾음) 그 출력을 그대로 받아 판단한다. 다른 판을 즉석에서 깔지 않는다.
