# 운영 SLAM 브리지 런처 (2026-12-05)

총괄 배정(2026-12-05): 자율 실행마다 운영 SLAM 브리지를 띄우는 런처. main 에 없어서 하드웨어 날 자율 운반이 막힌다. 조사 지도 쪽 '새 기능 멈춤'의 예외다. 인터페이스는 '실차-전체-파이프라인' 세션과 맞췄다(2026-12-05, 아래 1절 확정 사항). `real_autonomy` 에 거는 훅은 파이프라인이 넣는다(④a·T1 과 같은 파일이라 세 쪽이 겹치지 않게).

## 0. 지금 있는 것

| 무엇 | 어디 |
|---|---|
| 운영 브리지 노드: 소켓 하나에서 연결 하나(세션 하나)를 받고, 그 연결이 닫히면 끝난다. hello 의 `map_id` 가 묶음 것인지, `base_from_laser` 가 자기 `laser_xyz_yaw` 와 같은지 본다 | `ros2/src/forklift_ros/forklift_ros/real_slam_bridge.py`(`serve` 296–353), `localization/real_bridge_core.py` 17–19 |
| 조사 L4 가 그 브리지를 띄운 명령(바이트 그대로 보고서가 대조) | `tools/real_survey_build.py` `L4_BRIDGE_SCRIPT`, `deploy/survey/real_survey_build.sh` 207–212(`--network none`, `--memory 3g`, 마운트 `/workspace` ro·`/bundle` ro·`/params/slam.yaml` ro·`/run/slam`·`/out`, env `LASER`) |
| 운영 클라이언트: `real_autonomy --client real --slam-bridge <소켓>` → `make_real_sources(..., slam_socket=)` → `RealSlamSource(mode="operating")` 가 connect | `tools/real_autonomy.py` 492, `live/real_run.py` 828 |
| 브리지에 넘길 레이저 값 | `real_run.bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m)` 1009 |
| 운영 실행의 지도 묶음 | `prepare_run` → `RunPrep.site`(`real_site.SiteBundle`: 등록부 행·묶음 폴더·보고서) |
| 조사 빌드가 L4 에 쓴 매핑 파라미터 | 보고서 `inputs.kinds.slam_params`(저장소 상대 경로)와 `inputs.files[그 경로]`(sha256). 사본은 `<조사 폴더>/b<k>/inputs/<경로>`. L4 컨테이너 이미지 ID 는 `inputs.bridge_image` |

## 1. 확정 사항 (파이프라인과 합의)

1. **형태**: 순수 파이썬 모듈 `forklift_core.live.real_slam_launch`(입력 고르기·docker 명령·준비 대기·정리) + 단독 CLI `tools/real_slam_bridge.py`. 훅은 파이프라인이 `real_autonomy` 에 넣는다(안 A).
2. **훅 위치**(파이프라인): `prepare_run` → 스캔 수신 소켓 claim(④a step 3b) → **`rsl.start`** → **`current_site_refusal`** → 기한·종료 신호 재확인 → 보드 열기 … 닫기는 DISARM 확인·장치 해제·원천 closers 뒤 **`rsl.close`**. `start` 가 돌아온 뒤의 모든 실패 경로(검사 거부, 보드 열기 실패, 조립 실패, 예외)는 `close` 를 부른다(`start` 직후 `try/finally`). 정리가 최대 `budget_s`(40 s) 걸려도 DISARM 이 늦어지지 않게 하려는 순서다. `current_site_refusal` 을 브리지 준비 **뒤**에 두는 이유: 그 검사는 검사하는 동안만 등록부 잠금을 쥐므로, 브리지 기동을 기다리는 몇 초 동안 새 등록이 끝나면 이전 지도로 보드를 열 수 있다(Codex 1 회차 P1-2, 독립 검토 7). 검사를 보드 열기 바로 앞에 두면 그 창이 검사~보드 열기 사이로 줄어든다(지금의 `site_pointer` 계약 그대로).
3. **입력은 런처가 따로 고르지 않는다**: 묶음·`map_id`·등록 행은 `prep.site`, 레이저는 `bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m)`. 매핑 파라미터는 저장소 파일이 아니라 조사 빌드 사본이고 해시를 보고서와 대조한다 — L4 가 확인한 그 파라미터로 운영한다.
4. **`current_site_refusal`** 은 지금처럼 작업 프로세스(`real_autonomy`)가 본다(위치는 2). 런처는 그것을 대신하지 않는다. 단독 CLI 는 작업이 아니라 시험·점검용이다(4절).
5. **소켓 경로는 사람에게 받지 않는다**. 실행마다 런처가 정한다(2.3).
6. **`--slam-bridge`**: REAL 실행에서 지금은 필수 인자다. 자동 기동과의 관계(예: 생략 또는 `launch` 이면 기동, 경로를 주면 그 소켓 — HIL·점검용)는 훅을 넣는 파이프라인이 정한다.
7. **기한**: `rsl.start` 는 `real_startup_max_s` 의 남은 시간을 받는다. 준비는 '소켓 listen' 까지이고, slam_toolbox 기동·지도 로드·시작 위치 확인은 실행의 hello 뒤 기존 시작 판정(첫 poll 부터 20 s)이 맡는다. 운영 클라이언트의 connect 는 한 번(최대 5 s)이라, `start` 가 돌아왔으면 소켓은 이미 listen 중이다.

## 2. 설계

### 2.1 함수

```python
launch = rsl.start(prep, out_dir=Path, timeout_s=float, stop=threading.Event | None,
                   image=None, docker="docker", runtime_dir=None, lock_dir=None, cpus="2", cpuset=None)
launch.socket    # str — real_autonomy 의 slam_socket
launch.warnings  # list[str] — 시작 기록에 남길 경고
launch.record    # Path — <out_dir>/slam/launch.json
result = rsl.close(launch, wait_s=10.0, stop_s=5.0, budget_s=40.0)   # 예외 없음, 두 번째부터는 첫 결과를 돌려줌
# {"ok", "reason", "exit_code", "how": "exited"|"stopped"|"killed"|"watcher_lost", "container_left": bool|None, "accepted",
#  "bridge": {"failures", "counts"}|None, "warnings", "record"[, "cleanup_errors"]}
```

- `start` 는 `bridge_ready`(브리지가 listen 한 뒤 출력 폴더에 쓰는 파일, `serve` 303)와 소켓(실제 소켓 inode)이 둘 다 보일 때 돌아온다. **SLAM 이 뜬 것이 아니라 listen 한 것**이다(독립 검토 10). 그 전에 컨테이너가 끝나거나, `timeout_s` 가 지나거나, `stop` 이 켜지면 `LaunchRefused("slam_launch:<what>")` 다. 대기 고리는 매번 종료 → `stop` → 시한을 먼저 보고 준비 표식은 마지막에 본다(2 회차 P2-4). 거부 때의 정리는 docker 호출 전체가 `CLEANUP_S`(30 s) 안이다. 거부 전에 스스로 치운다(컨테이너 제거, 소켓 폴더 삭제, 잠금 해제). 그래서 호출자는 거부 때 `close` 를 부르지 않아도 된다(불러도 해롭지 않음).
- `close` 는 연결이 닫힌 뒤를 전제로 한다. 브리지는 클라이언트가 닫으면 스스로 끝나므로(`serve` 의 `recv` 가 빈 값) `wait_s` 동안 `docker wait` 가 끝나기를 기다린다 → 안 끝나면 `docker stop -t <stop_s>` → 그래도 안 끝나면 `how: killed`. 어느 경우든 그 뒤 `docker logs` 를 남기고 확인한 ID 로 `docker rm -f` 한 다음 라벨 목록에 그 전체 ID 가 없는지 본다. 소켓 이름이 아직 있으면(브리지는 accept 직후 이름을 지운다) 클라이언트가 오지 않은 것이라 EOF 를 기다리지 않고 바로 stop 한다(`accepted: false`). 연결 전 브리지는 PID 1 의 `accept()` 에 막혀 SIGTERM 으로 끝나지 않으므로 stop 은 강제 종료까지 간다(Codex 1 회차 P2-2). 모든 docker 호출을 합친 상한은 `budget_s`(기본 40 s, 데몬이 멈춘 경우). 각 호출은 남은 시간만 받고, 남은 시간이 없으면 부르지 않으며, 삭제 몫 `min(10 s, budget_s/4)` 과 마지막 '그 ID 가 남았나' 조회 몫 `min(5 s, budget_s/4)` 은 대기·정지에서 떼어 둔다(2 회차 P2-3, 4 회차 P2-3). 이어서 데몬의 라벨 목록에 그 ID 가 남았는지 보고(못 물으면 `container_left: null` → `container_unknown`), 소켓 폴더를 지우고 잠금을 푼다. 정리 단계 하나가 실패해도 잠금 해제와 기록은 한다(실패는 `cleanup_errors`, 사유 `cleanup_error` — 2 회차 P2-2). 결과에는 브리지의 `events.json` 의 `failures`·`counts` 도 넣는다 — 브리지 종료 코드 0 은 hello 없이 닫히거나 프로토콜 `fault` 뒤에도 나오므로 세션 성공의 증거가 아니다(Codex P2-9, 독립 검토 15). 결과는 `launch.json` 의 `close` 에도 쓴다.
- 결과 `ok` = 컨테이너가 남지 않았고(`container_left` 거짓) 브리지 종료 코드가 0(`how == "exited"`). 그 밖은 `ok: false` 와 사유(`stop_needed`, `kill_needed`, `container_left`, `exit:<n>`). **정리 결과는 실행의 성공·실패를 바꾸지 않는다**(실행 종료 코드는 지금 규칙 그대로, 결과는 기록만) — 파이프라인 훅이 기록한다.

### 2.2 컨테이너 명령

조사 L4 와 **같은 명령 바이트**로 띄운다. `L4_BRIDGE_SCRIPT` 를 `real_slam_launch.BRIDGE_SCRIPT` 로 옮기고, `real_survey_build` 는 `L4_BRIDGE_SCRIPT = rsl.BRIDGE_SCRIPT` 로 같은 값을 쓴다(바이트 불변: 431 바이트, sha256 `641bf726…3602` 를 시험이 고정 — L4 의 `Config.Cmd` 대조 시험도 그대로 통과). L4 코드 해시(`code_sha256`, `CODE_TREES`·`CODE_FILES`)도 같은 모듈로 옮겨 조사 도구가 같은 정의를 쓴다. 같은 명령 바이트가 보장하는 범위는 `Config.Cmd` 다. 실행되는 코드는 마운트한 체크아웃이므로 그 해시가 보고서 `l4.code_sha256` 과 다르면 경고(`code_differs_from_l4`)로 남긴다(Codex P2-4). 이 PR 자체가 코드 해시를 바꾸므로, 이 PR 전 L4 의 지도는 운영에서 늘 이 경고가 붙는다.

```
docker -H <로컬 엔드포인트> create --name real_slam_<12hex>
  --label forklift.real_slam=<잠금 식별> --label forklift.real_slam.owner=<uid>@<호스트> --entrypoint "" --network none
  --cpus 2 (ws1: --cpuset-cpus <할당>) --memory 3g -u <uid>:<gid> --group-add <보조 그룹마다>
  -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e LASER=<[x, y, z, yaw]>
  -v <저장소>:/workspace:ro -v <묶음>:/bundle:ro -v <runtime_dir>/slam_<12hex>_in/slam.yaml:/params/slam.yaml:ro
  -v <소켓 폴더>:/run/slam -v <out_dir>/slam/bridge:/out
  <이미지 ID> bash -c BRIDGE_SCRIPT
docker -H <로컬 엔드포인트> start <ID>          # 분리 실행
docker -H <로컬 엔드포인트> wait <ID>           # 손잡이: 종료 코드만, 신호를 전달하지 않음
# 닫을 때: docker logs <ID> > <out_dir>/slam/bridge_container.log; docker rm -f <ID>
```

- **create 와 start 를 나눈다**(2 회차 P2-1: `docker run` 의 CLI 를 죽인 직후 `ps` 가 비어도, 진행 중이던 생성 요청이 그 뒤에 컨테이너를 등록할 수 있다). `docker create` 는 끝까지 기다리고(남은 시간, 최대 30 s) 컨테이너 ID 를 받는다. 답이 오지 않으면(시한) 생성 결과를 모르는 것이라 거부 `docker_unavailable` 에 `container_left: null` 을 남긴다 — 그 컨테이너는 같은 잠금 라벨이라 다음 기동이 지운다. CLI 가 비정상 종료해도 데몬이 컨테이너를 만들었을 수 있다(3 회차 P2-2). 그래서 **어느 컨테이너가 이번 실행의 것인지는 파일이 아니라 데몬에 묻는다**(4 회차 P1-1: CID 파일은 출력 트리에 있어 다른 값으로 바뀔 수 있다 — `--cidfile` 은 쓰지 않는다). `docker ps -a --no-trunc --filter label=forklift.real_slam=<이 잠금> --format "{{.ID}} {{.Names}}"` 에서 이번 실행의 무작위 이름을 가진 ID 만 '내 것'이다. create 가 성공하면 그것이 찍은 ID(64 자 16 진수)가 그 목록의 내 것과 같아야 start 한다(다르면 `docker_unavailable`). **목록에서 라벨·이름·ID 가 모두 맞는 것만 로그를 읽고 지운다.** create 직후 목록을 못 얻으면 거부하고, 정리 때 목록을 다시 얻어 그 조건이 맞을 때만 손대며 아니면 아무것도 건드리지 않고 `null`(8 회차 P1). 그렇게 확인한 ID 가 그 뒤 종료·로그·삭제·확인의 기준이다(`rm -f <ID>` 뒤 목록에 그 ID 가 없으면 `container_left: false`, 목록을 못 얻으면 `null` — 5 회차 P2-1). 이름으로 찾는 것은 ID 를 얻지 못한 create 실패 때뿐이다. create 가 찍은 ID 가 목록과 다르면 거부하고 어느 쪽도 지우지 않는다 — 어느 것이 이번 실행의 것인지 보일 수 없으므로 `container_left: null` 과 두 ID(`id_mismatch`)를 기록하고, 이번 잠금 라벨의 것은 다음 기동이 지운다(6 회차 P2-1, 7 회차 P1). `runtime_dir` 은 실제 경로로 바꿔 검사하고 그 경로로 소켓·파라미터를 만들고 마운트한다. 소켓 길이는 그 실제 경로로만 잰다(6 회차 P2-2, 7 회차 P2). create 가 실패했고 목록에 내 것이 없으면 `container_left: null`(나중에 등록될 수 있음 — 다음 기동이 라벨로 지운다), 있었고 지운 뒤 없으면 `false`. 그 뒤 `docker start <ID>` 로 **분리 실행**하고, 손잡이는 `docker wait <ID>`(새 세션) 다 — 종료 코드만 받고 신호를 컨테이너에 전달하지 않는다. 그래서 터미널 Ctrl-C 나 서비스 정지(systemd `KillMode=control-group` 의 SIGTERM)가 대기 CLI 에 가도 브리지에는 가지 않고, 실행의 DISARM·장치 해제 뒤 `close` 가 브리지를 끝낸다(3 회차 P2-5: `start -a` 는 받은 신호를 컨테이너에 전달한다). `--rm` 은 쓰지 않는다: 닫을 때 `docker logs <ID>` 를 바이트 그대로 `bridge_container.log` 로 남긴 뒤(예외·비정상 종료는 docker 의 메시지를 남기고 `cleanup_errors` 에 적되 삭제는 계속, 4 회차 P2-2·5 회차 P2-3) 런처가 지운다. 대기 CLI 가 먼저 죽으면(종료 코드 없음) 브리지가 아직 돌 수 있으므로 `docker stop` 뒤 로그를 남기고 지운다(`how: watcher_lost`, 3 회차 P2-1). 기동 전 대기 CLI 가 코드 없이 끝나면 거부 `watcher_lost`. create 뒤와 start 전에 `stop`·시한을 다시 본다(3 회차 P2-4).
- **데몬 고정**(2 회차 P1): 모든 docker 호출에 `-H <엔드포인트>` 를 붙인다. 엔드포인트는 `DOCKER_HOST` 가 `unix://` 면 그것, 없으면 `unix:///var/run/docker.sock` 이고, 그 경로가 이 기계의 소켓 파일이 아니면 거부 `docker_unavailable`. `-H` 는 `DOCKER_CONTEXT`·저장된 현재 context 보다 우선한다(ws1 확인: `DOCKER_CONTEXT=nonexistent` 에서 `-H` 있으면 동작, 없으면 실패). 잠금을 잡은 뒤 `docker info -f {{.Name}}` 가 이 기계의 호스트 이름과 다르면 거부 `docker_remote` — 컨테이너 안에서 호스트 소켓을 받아 돌리는 경우처럼 잠금 파일이 데몬 쪽과 공유되지 않는 경우다. 남은 컨테이너 제거는 이 확인 뒤에만 한다. 시계 조건 `local_daemon_same_kernel` 도 이 확인을 통과한 뒤에 기록한다.
- L4 와 다른 점: `--cpuset-cpus`(Slurm 할당) 대신 `--cpus 2`(Jetson; ws1 시험은 `cpuset=`), 라벨 둘, `-H`, create·start·wait 분리, `--group-add` 는 고정 2000 대신 이 프로세스의 보조 그룹 전부(ws1 의 그룹 소유 파일, Jetson 의 그룹을 그대로 — Codex P2-7), 파라미터는 해시한 바이트를 쓴 실행 전용 파일(아래 2.4).
- `--network none` + 컨테이너마다 따로인 `/dev/shm` 이라 DDS 가 컨테이너 밖과 섞이지 않는다. 조사 빌드의 L4 브리지(도메인 79)가 같은 호스트에서 돌아도 서로 듣지 않는다. docker 는 호스트 커널의 `CLOCK_MONOTONIC` 을 같이 쓰므로 운영 조립 계획의 '한 호스트·한 시계' 조건(C14)이 유지된다. 이 사실을 `launch.json` 에 적는다(`clock: local_daemon_same_kernel`, 데몬 확인 뒤).
- **이미지**: 태그(기본은 이 기계 아키텍처의 ROS 이미지 — `deploy/ros2/scan_image_base.txt` 의 `amd64 forklift/ros2-dev:jazzy`, `arm64 forklift/ros2-dev:jazzy-arm64-738215dc`; `FORKLIFT_SLAM_IMAGE` 또는 `image=` 로 바꿈 — Codex P2-7: amd64 태그를 Jetson 기본값으로 두면 arm64 이미지만 있는 Jetson 에서 늘 `image_missing`)를 `docker image inspect -f {{.Id}}` 한 ID 로 실행하고 ID 를 기록한다. Jetson 에 그 태그를 적재하는 것은 남은 일 4 번(Jetson 실행 환경)이다. 보고서 `inputs.bridge_image`(L4 가 쓴 ID)와 다르면 **경고만**(`slam_launch:image_differs_from_l4`) — 사용자 결정 2026-12-05 '기준 미달이라고 거부하지 말고 시도'. 이미지가 없으면 거부(`image_missing`, 띄울 것이 없음).

### 2.3 소켓·잠금·남은 컨테이너

- **소켓 폴더**: `<runtime_dir>/slam_<12hex>/`(배타 생성 `mkdir`, 0700), 소켓은 그 안 `slam.sock`. `runtime_dir` 기본값은 `/run/user/<uid>/forklift`(잠금과 같이 환경 변수를 읽지 않음; 만들 수 없으면 거부 `runtime_dir`). `<out_dir>/slam/slam.sock` 으로 하지 않는 이유: 출력 폴더가 길면 AF_UNIX 경로 한도 108 바이트를 넘는다. 경로 길이가 107 바이트를 넘으면 거부(`socket_path_too_long`).
- 폴더가 이 실행만의 것이라 남은 이름·다른 수신자의 이름 문제가 없다. 브리지 `serve` 의 '있으면 지우고 bind'(298–299)도 빈 폴더에서는 해가 없다. `close` 는 폴더 안의 `slam.sock`(브리지가 accept 뒤 지웠으면 없음)을 지우고 폴더를 지운다. 길이는 최종 절대 경로를 `os.fsencode` 한 바이트 수로 잰다(Codex P3).
- **호스트 잠금**: 운영 브리지는 사용자당 하나. 경로는 `sensors/device_lock.py` 와 같은 규칙으로 **환경 변수를 읽지 않는** `/run/user/<uid>/forklift-locks/forklift-real-slam.lock` 이다 — `$XDG_RUNTIME_DIR` 이나 `runtime_dir` 을 다르게 준 두 진입점도 같은 파일에서 만난다(Codex P1-1, 독립 검토 1). `O_CREAT|O_RDWR|O_CLOEXEC`, 0600, `flock(LOCK_EX|LOCK_NB)`, 내용 `"<pid> real_slam_launch <컨테이너 이름>"`, 파일은 지우지 않는다. 잡혀 있으면 `slam_launch:busy:<holder 내용>`. 잠금은 `close` 끝(컨테이너가 없어진 뒤)에 푼다. 프로세스가 죽으면 커널이 푼다. 단독 CLI 도 같은 잠금을 쓰므로, CLI 가 떠 있는 동안 자율 실행은 `busy` 다(의도, 독립 검토 11).
- **남은 컨테이너**: 컨테이너마다 라벨 `forklift.real_slam=<잠금 파일의 실제 경로·장치 번호·inode·boot_id 의 sha256 앞 16 자>` 를 단다 — 같은 파일을 잡은 런처끼리만 같은 라벨이 된다. `/run/user` 가 다른 마운트인 런처(다른 네임스페이스·컨테이너)는 경로 문자열이 같아도 다른 라벨이라 서로의 컨테이너를 지우지 않는다(3 회차 P1). 런처가 컨테이너 안이면(`/.dockerenv`·`/run/.containerenv`) 잠금 공유를 보일 수 없으므로 지우지 않고 경고만 한다. 라벨은 잠근 fd 의 `fstat` 으로 만들고, 지우기 직전에 경로가 아직 그 파일(같은 dev·inode)인지 본다 — 아니면 지우지 않고 경고(4 회차 P1-2). 로그아웃(`/run/user` 정리)·재부팅으로 잠금 세대가 바뀌면 옛 컨테이너는 새 라벨에 안 잡히므로, 세대를 넘는 소유자 라벨 `forklift.real_slam.owner=<uid>@<호스트>` 로 찾아 `other_generation_leftover:<id>` 경고만 낸다(지우지 않음, 4 회차 P2-1). `runtime_dir` 은 이 계정 소유이고 그룹·다른 사용자 쓰기가 없어야 하며, 그 위 폴더마다 이 계정이나 root 소유이고 그룹·다른 사용자 쓰기가 없거나 sticky(`/tmp` 처럼 남의 항목을 못 옮김)여야 한다(아니면 `runtime_dir` 거부 — 재지정한 경로도 기본 `/run/user/<uid>` 와 같은 보장, 4·5 회차 P2-4). 남은 컨테이너 재조회도 `--no-trunc` 전체 ID 로 비교한다(5 회차 P2-2). 잠금을 잡은 뒤 **그 라벨 값**의 컨테이너만(`docker ps -aq --filter label=forklift.real_slam=<값>`) 앞 실행이 남긴 것으로 보고 `docker rm -f` 한다 — 같은 잠금의 살아 있는 실행은 없다는 것이 근거다. 다른 사용자·다른 잠금의 컨테이너는 건드리지 않는다(공용 ws1). 지운 것은 `removed_leftover:<id>`, 지우지 못한 것은 `leftover_left:<id>` 경고이고 시작은 한다(사용자 결정: 자원을 나눈다는 것만으로 거부하지 않음, Codex P1-1).

### 2.4 입력

0. `DOCKER_HOST` 가 `unix://` 가 아닌 값이면 거부(`docker_remote`): 바인드 마운트와 소켓이 다른 기계의 것이 된다(Codex P2-8, 독립 검토 3). docker context 는 `-H` 로 무시하고, 데몬 이름을 호스트 이름과 대조한다(2.2).
1. `prep.site` 가 None 이면 거부(`no_site`). 묶음 폴더는 `prep.site.bundle`, `map_id` 는 `prep.map_id`(S10-A·등록 행과 같은 값, prep 가 이미 대조).
2. **파라미터 사본**: 보고서 경로는 등록 행 `survey_report.path`(번들 뿌리 기준, `real_site.resolve_site` 와 같은 해석) → `<조사 폴더>/site_survey_b<k>.json`. 빌드 번호 `k` 는 그 파일 이름에서, 사본은 `<조사 폴더>/b<k>/inputs/<kinds.slam_params>`. 보고서 바이트는 prep 가 행의 해시로 확인한 것이다(`SiteBundle.report`). `b<k>/inputs` 자체가 링크로 다른 곳을 가리키거나(2 회차 P2-7), 사본의 실제 경로(링크를 따라간)가 그 `inputs/` 아래가 아니거나 `kinds.slam_params` 가 없거나 `..`·절대 경로면 거부(`params_unbound`), 일반 파일이 아니거나(FIFO 등, 막히지 않게 `O_NONBLOCK` 으로 열어 `fstat`) 없으면 `params_missing`, sha256 이 `inputs.files[kinds.slam_params]` 와 다르면 `params_changed` — 파일이 깨지거나 없는 경우라 사용자 결정의 '거부 유지' 쪽이다. **해시를 통과한 바이트를 실행 폴더의 `slam_<12hex>_in/slam.yaml`(0444, 2.5)에 써서 그 파일을 마운트한다**(Codex P2-5: 원래 경로를 마운트하면 해시 뒤 바뀐 내용을 브리지가 읽을 수 있다). 지도 묶음은 브리지가 로드한 뒤 인스턴스가 그래프 파일을 다시 열므로, 등록 뒤 묶음을 고치지 않는다는 등록 산출물 불변 조건에 기댄다(6절). 묶음 뿌리를 옮기면 `b<k>/inputs` 도 같이 옮기고 등록으로 포인터를 다시 써야 한다.
3. **레이저**: `bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m)` 를 `LASER` 에 `[x, y, z, yaw]` 로 넣는다(L4 의 `LASER="[${LASER//,/, }]"` 와 같은 꼴). 값마다 소수점이 있고 지수가 없는 고정소수(`tools/ros_float_list.py` 의 `_fixed` 규칙 — 지수 꼴은 ROS 가 float 으로 읽지 않을 수 있고, 정수가 섞이면 rclpy 가 목록을 거부한다; L4 의 `laser_arg` 는 `repr(float)` 이라 아주 작은 값에서 지수가 나올 수 있다). 유한하지 않은 값은 거부(`laser_invalid`). 클라이언트 hello 도 같은 함수 값이라 브리지의 `laser_matches`(축마다 `LASER_TOL_M`, yaw `LASER_TOL_RAD`)가 통과한다.
4. **저장소**: 이 모듈이 있는 체크아웃의 뿌리(`Path(__file__).parents[3]`). 운영 코드와 브리지 코드가 같은 체크아웃이다.

### 2.5 기록 `<out_dir>/slam/launch.json`

`kind: real_slam_launch/1`, 시작 시각(단조·벽시계), 컨테이너 이름·ID, 이미지 태그·ID, L4 이미지 ID, 코드 해시와 L4 코드 해시, 잠금 경로, `docker_endpoint`·`daemon_name`, 시계 조건(`local_daemon_same_kernel` — 로컬 데몬만 허용한 결과이고, 실행기·스캔 원천·브리지가 같은 `CLOCK_MONOTONIC` 이라는 것은 운영 조립의 '한 호스트' 운용 조건이다. C14 의 Jetson 동시 부하 측정은 따로다 — Codex P2-8), 묶음 폴더·`map_id`·`registration_id`, 파라미터 경로·sha256, `laser_xyz_yaw`, 소켓 경로, docker argv 전체, `bridge_ready` 까지 걸린 시간, 경고, 그리고 `close` 결과. 거부 때도 그때까지의 내용과 `refused: <사유>` 를 쓴다(쓸 수 없으면 거부 사유만 예외로). `<out_dir>/slam/` 은 배타 생성한다(같은 출력 폴더에 두 번 띄우지 않음, 이미 있으면 `out_exists`). 권한은 0750(그룹 쓰기 없음). 마운트할 파라미터 파일은 출력 폴더가 아니라 실행 폴더 `<runtime_dir>/slam_<12hex>_in/`(0700, `/run/user/<uid>` 아래라 이 계정만 바꿀 수 있음)에 `O_EXCL|O_NOFOLLOW` 로 만들어 0444 로 두고, 쓴 뒤 다시 읽어 해시를 대조한다(3 회차 P2-6: 그룹 쓰기 가능한 출력 폴더 부모에서는 `slam/` 째 바꿔치기가 가능하고, docker 는 start 때 마운트를 준비한다). 닫을 때 소켓 폴더와 함께 지운다. `bridge/` 생성 실패는 `out_unwritable`, 실행 폴더·파라미터 파일 실패는 `runtime_dir` 거부(정리 경로를 거침).

### 2.6 거부 목록 (모두 `slam_launch:<what>`)

`timeout_invalid`(`timeout_s` 가 양의 유한수가 아님), `no_site`, `params_unbound`, `params_missing`, `params_changed`, `laser_invalid`, `docker_remote`(`DOCKER_HOST` 가 원격, 데몬 이름 ≠ 호스트 이름), `out_exists`, `out_unwritable`, `socket_path_too_long`, `lock_unavailable`, `busy:<holder>`, `docker_unavailable`(docker 실행 파일 없음·엔드포인트가 소켓 아님·데몬 응답 없음·create 실패나 무응답), `image_missing`, `runtime_dir`, `bridge_exited:<코드>`(준비 전에 끝남, 로그 꼬리를 기록에), `not_ready`(시한), `stopped`(종료 신호), `watcher_lost`(`docker wait` 가 코드 없이 끝남), `internal`. 경고: `image_differs_from_l4`, `code_differs_from_l4`, `removed_leftover:<id>`, `leftover_left:<id>`, `other_generation_leftover:<id>`.

모두 '띄울 수 없음' 또는 '파일이 맞지 않음'이고, 정확도 판정으로 막는 것은 없다(사용자 결정 2026-12-05).

## 3. 시험 (먼저 쓴다)

`tests/unit/live/test_real_slam_launch.py` — 가짜 docker(시험 폴더의 파이썬 스크립트를 `docker=` 로 넘김)로 실제 프로세스를 띄운다. 가짜는 `-H` 를 떼어 기록하고, `info` 에 호스트 이름을, `image inspect` 에 ID 를 내고, `create` 에서는 argv·마운트·라벨을 기록하고 ID 를 내며, `start` 에서 컨테이너를 CLI 와 따로인 프로세스로 띄워 `/run/slam`·`/out` 마운트 경로에 소켓을 만들어 listen 한 뒤 `bridge_ready` 를 쓰고, 연결 하나를 받아 닫히면 끝난다. `wait` 은 그 프로세스가 끝날 때 종료 코드를 내고(없는 컨테이너는 오류), `logs` 는 그 출력을, `ps` 는 라벨로 고른 목록(`--format` 이면 ID·이름)을 낸다(옵션으로: 다른 호스트, create 무응답·실패·응답 뒤 실패, 대기 CLI 즉시 종료, `ps` 실패, 준비 전 종료, 준비 안 함, 연결 뒤에도 안 끝남, SIGTERM 무시, 남은 컨테이너).

- 정상: start → 클라이언트 connect·close → close 가 `how: exited`, `ok`, 소켓 폴더 없음, 잠금 풀림, 기록 완결.
- argv: L4 와 같은 `BRIDGE_SCRIPT` 바이트, 마운트 다섯, `--network none`, `--rm`·`--cidfile` 없음, 소유자 라벨, 이미지 ID, `LASER` 꼴, `start <ID>`·`wait <ID>`·`rm -f <ID>`.
- `L4_BRIDGE_SCRIPT is rsl.BRIDGE_SCRIPT`(조사 쪽 값 불변).
- 거부 각각: 사이트 없음, 파라미터 없음·해시 다름·경로 탈출, 출력 폴더 있음, 긴 경로, 잠금 잡힘(다른 프로세스가 flock), 이미지 없음, 준비 전 종료(코드·로그 꼬리), 시한, stop 신호 — 거부 뒤 컨테이너·폴더·잠금이 남지 않음.
- 정리: 안 끝나는 브리지 → `stopped`, SIGTERM 무시 → `killed`, 두 번째 close 는 같은 결과.
- 남은 컨테이너 제거와 경고, 제거 실패도 경고(시작은 됨).
- 2 회차: 모든 호출이 `-H <엔드포인트>`(fixture 가 `DOCKER_CONTEXT` 를 원격 이름으로 둠), 다른 호스트의 데몬 → `docker_remote` 이고 남은 컨테이너를 지우지 않음, 엔드포인트가 소켓 아님, create 무응답 → `container_left: null`, create 실패, 이미 켜진 `stop` → create 없음, `slam/` 그룹 쓰기 없음·파라미터 0444, `b<k>` 가 링크 → `params_unbound`, 소켓 폴더 삭제 예외에도 잠금 해제·기록, `budget_s` 안에서 끝나는 close, CLI 준비 줄 쓰기 실패 → 브리지 닫고 5.
- 이미지 ID 가 L4 와 다르면 경고만, 시작은 됨.
- CLI: 한 줄 JSON, SIGTERM 에 정리, 종료 코드 0/2/3/4/5.

ws1 실 스택 한 번: 실 이미지·실 `real_slam_bridge` 로 `rsl.start` → **조사 L4 클라이언트**(`tools/real_survey_build.py l4 --socket <launch.socket>`, 실 기록의 시작 정지 구간 스캔·실 시작 자세·`base_from_laser` 를 넣은 hello — `real_slam_stack_check.py` 는 시뮬 `random_m` 좌표를 고정하고 `base_from_laser` 를 보내지 않아 맞지 않는다, Codex P2-6·독립 검토 12)가 같은 소켓으로 세션 한 번 → `rsl.close`. **통과 조건은 L4 종료 코드 0 과 `verdict: pass`**(그 판정 블록의 `map_id` 가 묶음 것), 그리고 close 의 `how: exited`·`ok`·`bridge.failures` 비어 있음이다 — 브리지 종료 코드 0 과 빈 `failures` 만으로는 `map_id`·레이저 불일치 `fault` 도 통과하므로 그것만 보지 않는다(2 회차 P2-6). L4 입력은 원래 L4 가 쓴 그 빌드의 것을 명시한다: 최종 패스 기록 `b1/final/drive/records/survey.jsonl`, 현장 기록 `synth-room_s1/site_record.yaml`, 묶음 `synth-room_s1b1`, 장애물층·차량·라이다·파라미터는 `b1/inputs/` 사본(체크아웃 기본값 아님). `prep` 대용의 라이다·뒷차축 거리도 같은 `b1/inputs/` 사본에서 읽는다. 등록은 필요 없다: 시험 스크립트가 C3c-2b-2 ws1 실행 폴더(`20261205_c3c2b2S4_*`, 지우기 판정은 실패지만 L4 는 돌았다)의 보고서·묶음·파라미터 사본으로 `SiteBundle` 을 직접 만들고 `prep` 대용을 넘긴다(정리 전에 끝낸다). ws1 은 `cpuset=` 으로 Slurm 할당 코어에 묶는다.

**결과(2026-12-05, ws1 잡 24815, 코어 7·19, 최종 코드 667c1391 스냅숏)**: 통과. 기본 경로 그대로(`/run/user/2001/forklift/slam_<12hex>/slam.sock`, 재지정 없음), 데몬 이름 `ws1`·시계 `local_daemon_same_kernel`, 준비 1.0 s. 레이저 `[-0.24, 0.0, 0.3, 0.0]` 은 L4 의 `laser_arg` 와 같은 값. L4 종료 코드 0·`verdict: pass`·`map_id` 가 묶음 것(`56041e91…9c95`). close: `how: exited`·`ok`·`container_left: false`·`accepted: true`·`bridge.failures` 비어 있음(`processed` 4·`skipped` 3). 경고는 `code_differs_from_l4` 하나 — 이 PR 이 코드 해시를 바꾸므로 예상한 것(2.2). 전체 9.5 s.

## 4. 단독 CLI `tools/real_slam_bridge.py`

`--bundle-root $SLAM_BUNDLE_ROOT`(그 안 `current_site.json` 을 `site_pointer.read_pointer` 로 읽음)와 `--out <새 폴더>`, 설정 경로(기본값은 `real_autonomy` 와 같음)로 `prepare_run`(REAL 경로, 보드 없음) → `rsl.start` → 한 줄 JSON `{ok, socket, map_id, registration_id, bundle, params_sha256, image_id, container, warnings}` → 컨테이너가 끝나거나 SIGTERM·SIGINT 까지 기다림 → `rsl.close`. 종료 코드 0 브리지가 끝났고 정리가 깨끗함(판정된 SLAM 세션이 아니다 — 마지막 줄 close 결과의 `bridge.failures` 를 본다), 2 입력 거부(prep·파라미터·출력), 3 환경(docker·엔드포인트·데몬 이름·이미지·잠금·실행 폴더), 4 준비 안 됨(`bridge_exited`·`not_ready`·`stopped`), 5 준비됐지만 정리가 깨끗하지 않음, 또는 준비 줄을 쓸 수 없었음(읽는 쪽이 없으니 바로 닫음). 준비 줄 출력부터 정리 범위 안이다(2 회차 P2-5). 운영 실행 경로가 아니라 하드웨어 날 점검(브리지가 Jetson 이미지에서 뜨는지)과 HIL 용이다.

## 5. 범위 밖

- `real_autonomy` 훅과 순서판 자율 버튼(파이프라인).
- Jetson 의 ROS 이미지 빌드·적재(남은 일 4 번, 따로).
- 브리지 노드 자체 변경(없음).

## 6. 남는 위험

- 묶음 폴더는 바이트를 복사하지 않고 마운트한다. 등록 뒤 묶음을 고치지 않는다는 운용 조건에 기댄다.
- `--network none` 컨테이너 안 DDS·그래프 역직렬화·lifecycle 은 L4·실 스택 시험(amd64)에서 돌아간 구성이다. Jetson(arm64) 이미지에서는 아직 확인하지 않았다(하드웨어 날 점검: 단독 CLI 로 띄우고 L4 클라이언트를 붙인다, 독립 검토 4).
- 실행 계정의 docker 접근(그룹), 재부팅 뒤 `/run/user/<uid>` 존재, rootless·`userns-remap` 데몬(숫자 uid 가 같아도 0700 폴더에 못 씀)은 Jetson 환경 점검 항목이다. 접근 실패는 `bridge_exited`·`runtime_dir` 거부와 로그로 드러난다(독립 검토 2, Codex P2-7).
- time namespace 로 시계가 다른 컨테이너는 잡지 않는다(기본 docker 는 time namespace 를 쓰지 않는다). 데몬 이름 대조는 호스트 이름이 같은 다른 기계를 구별하지 못한다(운영은 Jetson 한 대).
- 기록(`launch.json`·로그)이 있는 `slam/` 은 출력 폴더 부모의 권한을 따른다. 마운트하는 파라미터는 실행 폴더에 있어 이 영향을 받지 않는다.
- 브리지가 준비된 뒤 클라이언트가 연결하지 않고 실행 프로세스가 죽으면(SIGKILL·전원), `close` 가 불리지 않아 브리지는 accept 에서 기다린다. 다음 `start` 가 같은 잠금의 남은 컨테이너로 지운다. 전원 상실·강제 종료 때의 물리 정지는 보드의 링크 단절 정지가 맡는다 — 이 런처 밖(독립 검토 14).
- Jetson 동시 부하(스캔·브리지·실행기)에서의 시간 예산은 C14 측정 항목이다. `--cpus 2` 는 상한이지 보장이 아니다(독립 검토 5).

## 7. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| ① 원자료 재확인(Claude) | L4 `laser_arg` 는 `repr(float)` 이라 아주 작은 값에서 지수 꼴이 나올 수 있다(`tools/ros_float_list.py` 가 막는 꼴). 나머지 인용(`serve` 296–353·303, `bridge_laser_xyz_yaw` 1009, `real_autonomy` 492, L4 `docker run` 207–212, `input_block` 의 `kinds`·`files`·`bridge_image`=이미지 ID)은 맞음 | 2.4-3 고정소수, 시험 |
| ② Codex 적대적 1 회차 | P1-1 잠금 범위(XDG·runtime_dir 마다 다름)보다 삭제 범위(같은 데몬의 라벨 전체)가 넓다. P1-2 브리지 기동 대기 중 등록이 바뀔 수 있다. P2: CLI≠컨테이너 수명·취소 경로, stop 은 상한이 아니고 PID 1 `accept` 는 SIGTERM 으로 안 끝남·sig-proxy, 준비≠SLAM·connect 1 회 5 s·훅 기한, 같은 바이트는 `Config.Cmd` 만 보장(코드 해시), 해시한 파일≠마운트한 파일·링크·FIFO, ws1 시험 클라이언트(`real_slam_stack_check`)가 실 묶음에 맞지 않음·`--cpus`≠할당 코어, Jetson 기본 태그는 amd64·userns·그룹, 시계는 확인한 만큼만, CLI 종료 0 ≠ 세션 성공. P3 바이트 고정 시험, fsencode 길이 | 1-2 순서(검사를 준비 뒤로)·1-6·1-7, 2.1 accepted·budget·events, 2.2 이름 기준 데몬 확인·cidfile·sig-proxy·코드 해시 경고·그룹·아키텍처별 태그, 2.3 고정 잠금 경로·잠금별 라벨·남은 것 경고, 2.4 실행 전용 파라미터 파일·링크·FIFO·`docker_remote`, 2.5 시계 표기, 3 ws1 시험을 L4 클라이언트로, 시험 추가 |
| ④ Codex 적대적 2 회차(코드 포함) | P1 `DOCKER_CONTEXT`·현재 context 로 원격 데몬이 골라지면 로컬 잠금으로 원격의 살아 있는 브리지를 `rm -f` 할 수 있다. P2: `run` CLI 회수 뒤 `ps` 한 번으로 생성 취소를 확정 못 함, 소켓 폴더 삭제 예외가 잠금 해제·기록을 건너뜀·출력 초기화 예외, `budget_s` 가 상한이 아님(최소 0.5 s 올림·무한 `wait`), 준비 표식을 종료·취소·시한보다 먼저 봄·남은 컨테이너 정리가 기동 시간을 다 씀, CLI 준비 줄 실패 때 close 안 함, ws1 시험 통과 조건에 L4 판정 없음·입력 명시, 파라미터 폴더 그룹 쓰기·`b<k>` 링크. P3 계획 3–4 절 문구 | 2.2 `-H` 고정·`docker info` 이름 대조·create/start 분리, 2.1 예산 계산(`_Budget`, `FINAL_CHECK_S`)·대기 순서·`cleanup_errors`, 2.5 `slam/` 0750·`O_EXCL`·create 직전 재대조·`b<k>` 링크 거부, 4 CLI 준비 줄을 정리 범위에, 3 ws1 통과 조건 L4 `verdict: pass`·입력 명시, 시험 11 개 추가, 3–4 절 문구 |
| ⑤ Codex 적대적 3 회차 | P1 호스트 이름이 같아도 같은 잠금 파일이라는 보장이 없음(같은 UTS·docker 소켓, 다른 `/run/user`). P2: 대기(attach) CLI 가 먼저 죽으면 `ps` 실패 한 번에 삭제를 건너뜀, create 비정상 종료 ≠ 생성 실패, 예산의 고정 2 s 대기·짧은 예산에서 삭제 0 회, create 뒤 `stop`·시한 미확인·`--timeout-s nan`, `start -a` 가 서비스 SIGTERM 을 컨테이너에 전달, 출력 폴더 부모 그룹 쓰기로 파라미터 바꿔치기. P3 BrokenPipe 때 종료 코드 120 | 2.3 라벨 = 잠금 파일 실체(dev·inode·boot_id), 컨테이너 안이면 지우지 않음. 2.2 `start`(분리)+`wait`+`logs`+`rm -f <ID>`, CID 파일 ID 로 확정·없으면 null, create 뒤 재확인, `timeout_invalid`. 2.1 예산 몫 `min(5 s, budget/4)`·대기 CLI 회수도 남은 시간 안. 2.5 파라미터를 실행 폴더로. CLI 준비 줄 실패 때 stdout 을 `/dev/null` 로 돌림. 시험 7 개 추가·가짜 docker 를 컨테이너 = 별도 프로세스로 |
| ⑥ Codex 적대적 4 회차 | P1 출력 트리의 CID 파일이 시작·삭제 대상을 정할 수 있음, 라벨을 flock 뒤 경로로 다시 읽음(잠근 inode 와 다를 수 있음). P2: 잠금 세대가 바뀌면 `--rm` 없이 남은 컨테이너가 검색에서 빠짐, 로그 디코딩 예외가 삭제를 건너뜀·watcher_lost 때 로그 끝 누락, 마지막 확인 몫이 실제로 예약되지 않음, 재지정 `runtime_dir` 의 권한 미확인. P3 계획 문구(`start -a`·`--rm`·create 실패 = 없음), 가짜 `wait` 의 없는 ID | 2.2 `--cidfile` 제거 — 내 것은 데몬 목록(라벨+무작위 이름)에서만, create 가 찍은 ID 를 목록과 대조한 뒤 start, 목록 없으면 찍은 ID 만. 2.3 `fstat` 라벨·삭제 전 경로 재확인·소유자 라벨로 옛 세대 경고·`runtime_dir` 소유·권한 확인. 로그 바이트 저장·실패해도 삭제 계속·watcher_lost 는 stop 먼저. 예산: 대기·정지에서 삭제 몫 `min(10, budget/4)` 과 확인 몫 `min(5, budget/4)` 을 떼어 둠. 문구·가짜 docker 정리, 시험 6 개 추가 |
| ⑦ Codex 적대적 5 회차 | P1 없음. P2: close 가 확인한 ID 대신 이름으로 삭제 대상을 고름·목록을 다 잃어도 `false`, 남은 컨테이너 재조회가 축약 ID 라 삭제 실패도 `removed_leftover`, `docker logs` 비정상 종료를 성공으로 봄, 재지정 `runtime_dir` 위 폴더가 쓰기 가능하면 경로 교체. P3 가짜 `wait` 가 지운 뒤 새 대기에 옛 코드 | 확인한 ID 기준 삭제·확인(이름은 ID 없는 create 실패 때만), 재조회 `--no-trunc`(가짜도 축약 흉내), 로그 종료 코드 확인, `runtime_dir` 위 폴더까지 소유·쓰기·sticky 확인, 가짜 `wait` 정리, 시험 4 개 추가 |
| ⑧ Codex 적대적 6 회차 | P1 없음. P2: create 가 찍은 ID 와 목록이 다를 때 정리가 목록의 다른 ID 를 지움, `runtime_dir` 링크 — 검사한 실제 경로와 쓰는 경로가 다름. P3 이름 교체 시험이 실제로 바꾸지 않음, 2.1 문구 | 정리는 찍힌 ID 만, `runtime_dir` 실제 경로로 생성·마운트·길이 재확인, 시험 3 개(ID 불일치·이름 교체·링크), 2.1 문구 |
| ⑨ Codex 적대적 7 회차 | P1 ID 불일치 때 찍힌 ID 로 로그·삭제(다른 실행의 것일 수 있음). P2 링크 경로 길이로 거부(실제 경로는 짧음). P3 이름 교체 시험이 최종 목록에 대상을 남기지 않음, 2.1 close 설명 | 불일치면 아무것도 지우지 않고 `null`·`id_mismatch` 기록, 사전 길이 검사 제거(실제 경로로만), 이름 교체 시험에 삭제 실패를 넣어 `container_left: true` 확인, 2.1 문구, 시험 1 개 추가 |
| ⑩ Codex 적대적 8 회차 | P1 create 직후 목록 조회가 실패하면 확인 안 된 찍힌 ID 로 로그·삭제. P3 2.1 문구(이름 기준·고정 5 s) | 정리는 확인된 ID(`made`)이거나 새 목록이 라벨·이름·(찍힌 ID 와) 일치를 보일 때만 로그·삭제, 아니면 아무것도 안 하고 `null`·`cleanup_listing` 기록. `_remove` 는 확인된 ID 만 받음. 2.1 문구, 시험 1 개 |
| ⑪ Codex 적대적 9 회차 | P2 create 가 ID 를 찍고 실패(비정상 종료·시한)하면 그 ID 를 대조하지 않고 목록의 단일 후보를 채택 | 실패·시한 경로에서도 찍힌 64 자 ID 를 읽어(`_printed_id`, 시한 예외의 stdout 포함) 정리의 대조에 씀, 시험 2 개 |
| ⑫ Codex 적대적 10 회차 | **새 P1/P2 없음**. P3 시한 경로(찍은 뒤 무응답) 회귀 시험 | 시험 추가(가짜 create 가 등록 후 다른 ID 를 찍고 멈춤 → 아무것도 안 건드림·`id_mismatch`) |
| ③ 독립(Codex 새 스레드, agy 한도 소진 — 67 시간 뒤 리셋) | 적히지 않은 전제 15: 같은 잠금(1), 계정·권한(2), 로컬 데몬·한 시계(3), arm64 이미지 동작(4), 동시 부하(5), 훅의 모든 종료 경로(6), 등록과 기동의 직렬화(7), 파라미터 사본 배포(8), 체크아웃·코드 해시(9), listen≠SLAM(10), 첫 연결 소비·CLI 잠금(11), ws1 시험 클라이언트(12), 시작 T·장착(13), 전원 상실 때 물리 정지(14), 정리 상한·종료 코드 0(15) | 1·3·6·7·9·10·11·12·15 는 ② 처리와 같음. 2·4·5·8·13·14 는 6절 남는 위험·Jetson 점검 항목으로(13 은 조사 계획의 운용 절차, 14 는 보드 펌웨어 범위) |
