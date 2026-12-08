# 운영 실행에 SLAM 브리지 자동 기동과 현재 현장 검사 연결 (2026-12-08)

하드웨어 날 모의 점검 9 번의 후속이다. 총괄 승인(2026-12-08): 문서 PR 뒤 작은 PR 로 넣는다. [브리지 런처 계획](2026-12-05-real-slam-bridge-launcher.md)
1 절 1·2·6 이 "훅은 파이프라인이 `real_autonomy` 에 넣는다"고 정했고, 이 PR 이 그 훅이다.

## 0. 지금 (main 5c87446d)

- `real_autonomy --run --client real` 은 `--slam-bridge <소켓>` 이 필수다(`real_run_refused`, `tools/real_autonomy.py` 254).
  브리지를 띄우는 코드는 `forklift_core.live.real_slam_launch`(`start`·`close`)에 있지만, 부르는 곳은 단독 점검 CLI
  `tools/real_slam_bridge.py` 뿐이다.
- `site_pointer.current_site_refusal` 은 정의만 있고 부르는 곳이 없다. 그래서 등록이 바뀐 뒤에도 운영 실행이 옛 S10-A·지도로
  보드를 연다.
- 제어 루프 프로세스의 BLAS 스레드를 아무 데서도 정하지 않는다(점검 10 번, `2026-12-07-read-frame-speed.md` 8 절 대책 1).

## 1. 바꾸는 것

### 1.1 `--slam-bridge` (REAL 운영 실행만)

- 생략하거나 `launch` 면 이 실행이 브리지를 띄운다(자동 기동). 경로를 주면 지금처럼 그 소켓에 붙는다. 총괄 2026-12-08: 이미
  띄운 브리지의 소켓을 주는 길은 남긴다. 그 경우 `slam_bridge_given` 경고 행과 화면 한 줄을 남긴다.
- `real_needs_slam_bridge` 거부는 없앤다. HIL 의 `--hil-slam-bridge`, 사전 점검(`--precheck`)은 그대로다.

### 1.2 순서 (런처 계획 1 절 2)

`prepare_run` → 머리 행 → 스캔 소켓 claim → **자동 기동이면 `rsl.start(prep, out_dir=<out-dir>, timeout_s=시작 기한의 남은 시간,
stop=stop)`** → **`current_site_refusal`** → 종료 신호·기한 재확인 → 보드 열기 → … 그 뒤는 지금과 같다(소스 조립의
`slam_socket` 은 `launch.socket` 또는 준 경로).

- `rsl.start` 가 `LaunchRefused` 를 내면 운영을 열지 않는다. 보드는 열지 않고, 종료 코드는 2 다. 끝 행에 `refused:
  ["slam_launch:<what>"]` 과 `slam_launch: {reason, detail}` 을 남기고, 화면에 한 줄을 띄운다(총괄: 이유를 보인다).
- `current_site_refusal` 이 비지 않으면 거부다. 보드를 열지 않고 종료 코드는 2 다. 경로를 준 경우에도 검사한다. 이 검사는
  브리지가 아니라 입력·결속에 대한 것이기 때문이다. 끝 행 `current_site` 에 **맞춰야 할 값**을 둔다.
  - `run`: 이 실행의 `s10a`·`site_record`·`registry`·`bundle_root`(realpath), `registration_id`·`map_id`(준비한 등록 행),
    `s10a_sha256`·`site_record_sha256`
  - `pointer`: 포인터의 같은 칸들. 읽을 수 없으면 `{"error": …}` 로 둔다.
  - 이유마다 화면 한 줄: `current_site_stale:paths:s10a — 실행 <경로> / 현재 현장 <경로>` 꼴. 콘솔은 이 단계에서 아직 뜨지 않았으므로
    화면(표준 출력의 시작 거부 문서)과 기록에 남긴다.
- 런처 계획 1 절 2 의 이유대로 `current_site_refusal` 을 브리지 준비 **뒤**, 보드 열기 바로 앞에 둔다. 그래야 검사부터 보드
  열기 사이에 새 등록이 끼어드는 창이 가장 짧다.

### 1.3 닫기

`_real_cleanup` 에서 장치 해제 → 스캔 이름 → 소스·워커 닫기(SLAM 클라이언트 소켓이 닫혀 브리지가 스스로 끝난다) **다음에**
`rsl.close(launch)` 를 부른다. 그 뒤가 카메라 → 기록 닫기다. 결과는 끝 행 `slam_launch_close` 에 둔다. `close` 는 예외를 내지
않고, 기본 예산 40 s 안에서 끝난다. 장치 해제(DISARM 확인 포함)는 그 앞이라 늦어지지 않는다. `start` 가 돌아온 뒤의 모든 실패
경로가 이 한 곳을 지난다: 현재 현장 거부, 보드 열기 실패, 조립 거부, 예외. 거기서 `held.slam_launch` 가 있으면 닫는다.

### 1.4 BLAS 1

- `tools/real_autonomy.py` 맨 위, `forklift_core`(numpy) import 앞에서 `OMP_NUM_THREADS`·`OPENBLAS_NUM_THREADS`·`MKL_NUM_THREADS`·
  `BLIS_NUM_THREADS` 를 **설정되어 있지 않을 때만** 1 로 둔다(`read_pool.BLAS_VARS` 와 같은 넷). 이미 준 값은 존중한다. 머리 행에
  `blas` 칸으로 실제 값을 남긴다. HIL·사전 점검도 같은 프로세스 진입점이라 같이 적용된다.
- 브리지 컨테이너에는 넣지 않는다. 컨테이너는 이미 `--cpus 2`(또는 `--cpuset-cpus`)로 묶여 있어 제어 프로세스의 코어를 다 차지할
  수 없다. 그리고 slam_toolbox 의 OpenMP 동작을 L4 에서 확인된 것과 다르게 바꾸게 된다. 단독 CLI `tools/real_slam_bridge.py`
  는 제어 루프가 없다(`prepare_run` 한 번).

## 2. 시험 (먼저 쓴다)

단위(`tests/unit/tools/test_real_autonomy_tool.py`, 기존 `_real_body` 가짜 `rr` 꼴):
1. `--slam-bridge` 생략 → `rsl.start` 가 스캔 claim 뒤·보드 열기 전에 한 번 불리고(`timeout_s` ≤ 시작 기한), 그 소켓이
   `make_real_sources(slam_socket=)` 에 간다.
2. `rsl.start` 가 `LaunchRefused` → 종료 2, 보드 안 열림, 끝 행 `refused`·`slam_launch`.
3. `current_site_refusal` 비지 않음 → 종료 2, 보드 안 열림, 끝 행 `current_site.run`·`pointer`, `rsl.close` 가 불림(cleanup).
4. 경로를 준 경우 → `rsl.start` 를 부르지 않고 `slam_bridge_given` 경고 행을 남기며, 현재 현장 검사는 한다.
5. 닫기 순서: `_real_cleanup` 에서 `_release_device` → 소스 closers → `rsl.close` → 카메라 → `record.close`.
6. `real_run_refused` 에 `real_needs_slam_bridge` 가 더는 없다. `launch` 값도 받는다.
7. BLAS: 새 프로세스에서 `import real_autonomy` 뒤 네 변수가 1 이다(미리 준 값은 그대로).

통합(`tests/integration/test_real_run_operating.py`): 현장 픽스처가 `current_site.json`·등록부 잠금 파일·행 `registration_id` 를 쓰게
고친다(지금은 포인터가 없어 검사를 넣으면 모두 거부된다). 그리고 포인터의 S10-A 해시가 다른 경우 시작에서 거부되고 장치는
열리지 않는 시험을 하나 더한다. 실제 docker 기동은 런처 단위 시험(`test_real_slam_launch.py`, 가짜 docker)이 이미 본다.

검증: 영향 시험 묶음(ws1 `forklift-ws1-pytest`, 위 두 파일 + `test_real_slam_launch.py`·`test_site_pointer*`·`test_real_run_*`),
실차 운영 경로라 runs29 와 HIL 운영 1 회.

## 3. 자체 검토

(검토 뒤 채운다)
