# 실차 조사 현장 한 장 (손작업 약 13 분)

> **2026-12-08 콘솔 쪽 미완(하드웨어 날 뒤)**: 콘솔 통합 계획 — 하드웨어 날 동작에는 영향 없음. R1/L1 승강(#847)은 놓은 뒤 더 간 거리를 줄자로 적는다.

계획 [`2026-12-03-real-survey-map.md`](2026-12-03-real-survey-map.md) 2 절 가운데 사람 손이 드는 부분만 모았다. 지도 만들기와 판정은 빌드가 한다. 표시 셋을 **기준선 위 정해진 거리**에 붙이므로 줄자로 재서 적는 값이 없다.

**준비물**: 줄자(5 m 이상), 마스킹 테이프, 틀 `config/real/site/line_site_record.template.yaml`·`site_layout.template.yaml`.

**Jetson**: 차의 Jetson 은 `zetin@forklift-jetson.local`(ssh 별칭 `jetson`, 2026-11-22 재설치)이다. hwday 스크립트의 기본값이
이 주소다.

**아침 첫 줄(노트북)**: `bash tools/hwday/sync_main.sh` — 노트북 체크아웃을 main 으로 맞춘다. Jetson 의 `~/forklift` 는 git
체크아웃이 아니다. hwday 스크립트가 노트북 체크아웃의 추적 파일을 tar 로 덮어쓰므로(`jetson_lib.sh` 의 `jsync`) 이 줄이
Jetson 에 갈 코드를 정한다. 노트북 줄은 모두 **메인 체크아웃**(`~/school/2-2/embedded-design/forklift`)에서 돌린다. 이미지
타르볼과 덤퍼가 그 체크아웃의 `data/hwday/` 에만 있다(작업 트리에는 없다).

**아침 둘째 줄(노트북, Jetson 상태)**: `HW_DAY=<날짜> bash tools/hwday/jetson_morning.sh` — 읽기만 한다. 마지막 줄이
`morning ok` 여야 한다. 아니면 그 줄의 이름대로 한다.

- ssh 가 안 되면(끝 코드 2): `HW_DAY=<날짜> bash tools/hwday/jetson_find.sh` 로 주소를 찾는다. 학교 망에서는 mDNS 가 안 될 수
  있다. 찾은 주소는 `data/jetson_check/<날짜>/host.txt` 에 남고, 이후의 hwday 스크립트와 0-S8 계산의 복사가 그 주소를 쓴다.
- `clock_1970:timedatectl`: Jetson 시계가 맞지 않다(pip·cupy 의 TLS 가 실패한다). Jetson 에서 `timedatectl` 로 확인하고 맞춘다.
- `scan_service_not_installed`: `forklift-scan` 이 없다. S7 근거와 스캔 모드 확인을 못 한다(`deploy/jetson/README.md` 로 설치).
- `scan_service_inactive`·`scan_service_failed`: `systemctl --user restart forklift-scan` 뒤 다시 본다(0-A 가 그 소켓을 읽는다).
- `bench_console_holds_the_board`: 벤치 콘솔이 보드를 쥐고 있다. `systemctl --user stop forklift-bench-console`.
- `bench_mode_holds_the_board`: 콘솔 허브가 벤치 모드로 보드를 쥐고 있다. 콘솔 화면에서 원격조종으로 바꾸거나 `deploy/jetson/console_mode.sh teleop`.
- `board_<종류>_image`(`bench`·`diagnostic`·`normal_locked`·`commission_open`·`hil…`): 보드가 `forklift-mcu normal OPEN` 운용 이미지가
  아니다(벤치·진단이면 0-S2 의 `valid` 가 `null`, 그 밖은 실차 실행이 거부한다). 총괄에 알리고 운용 이미지를 굽는다.
- `no_board_device`: 보드 USB 를 꽂는다.
- **Jetson 디스크**: `bash -c 'source tools/hwday/jetson_lib.sh; jssh "df -h ~"'` 의 `Avail` 이 **10G 이상**이어야 한다. 운영 실행의
  `--record-recognition` 이 인식 창마다 깊이 프레임을 남긴다(B 창 약 6 MB, C 창 약 9 MB, 하루 수백 MB). 10G 아래면 총괄에 알리고
  운영 실행에서 `--record-recognition` 을 뺀다. 5 GB 아래로 떨어지면 기록은 스스로 멈추고(그 실행 폴더의
  `recognition/events.jsonl` 에 `stopped disk_low` 한 줄) 운영은 계속된다.
- 0-C 는 보드 없이 한다. 보드를 아직 붙이지 않았으면 `board_*`·`no_board_device` 만 남은 결과로 0-C 를 하고, 보드를 붙인 뒤 0-S2 앞에서 이 줄을 다시 돌려 `morning ok` 를 받는다.

**아침 셋째 줄(노트북, Jetson 코드)**: `HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` — 0-C·0-S2 는 Jetson 의 코드로 돈다(예:
0-S2 의 고장 확인이 쓰는 `WHEEL_FAULTS` 는 #828 에서 들어왔다). 측정 전이라 `jsync` 가드에 걸리지 않고, 이 동기화가 가드의
기준 목록도 남긴다. 덤퍼만 없어 `NOT SYNCED: dumper` 면 그대로 진행한다.

**Jetson(차) 전원을 켤 때마다 — 콘솔 시계(노트북)**: `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` —
Jetson 이 켜지면 콘솔 서비스가 바로 뜨고, 그 뒤 systemd-timesyncd 가 첫 시계 동기를 한다. 그때부터 몇 분 동안 Jetson 시계
(CLOCK_MONOTONIC)가 최대 약 1 % 빠르게·느리게 보정되고, 그동안 켜져 있던 콘솔은 시계 속도 확인이 범위 밖(RATE_OUT)으로 걸려
그 세션 내내 무장을 거부한다(2026-12-08). 이 줄은 첫 동기(`timedatectl` 의 `System clock synchronized: yes`)에서 5 분이 지날
때까지 기다렸다가 콘솔을 한 번 재시작한다. 표의 7 행이 `PASS` 여야 한다. 그 행에 `NTP not synchronized` 가 붙으면 망이 없어
동기가 안 된 것이라 기다리지 않는다 — 나중에 망이 붙어 동기가 되면 5 분 뒤 이 줄을 다시 돌린다. `timedatectl set-ntp false` 는
쓰지 않는다(이 Jetson 은 전원이 꺼지면 시계가 1970 으로 돌아가 기록 시각이 망가진다). 손으로 띄운 다리(0-S8·조사)가 포트를
쥐고 있으면 7 행이 FAIL 이니 다리를 끝낸 뒤 돌린다. 콘솔에 `Jetson 시계 보정(NTP) 중일 수 있습니다` 가 뜨면 이 줄을 돌리고,
되풀이되면 총괄에 알린다.

**Jetson 셸마다 첫 줄**: `export SLAM_BUNDLE_ROOT=$HOME/map_bundles OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && test -d "$SLAM_BUNDLE_ROOT" -a -w "$SLAM_BUNDLE_ROOT" && echo ok`
— 운영 묶음 뿌리다(2026-12-07 Jetson 에서 확인: 로그인 셸에는 이 변수가 없다). 조사·빌드·등록이 모두 이 뿌리를 쓴다. BLAS
스레드 1 은 손으로 띄우는 다리(0-S2·0-S8·조사)도 콘솔 서비스와 같게 둔다. 서비스는 환경 파일(`~/.config/forklift-teleop/env`)로
받지만 손으로 띄운 실행은 그 파일을 읽지 않는다. 그러면 OpenBLAS 가 코어를 모두 채워 루프가 밀릴 수 있다([read-frame-speed
계획](2026-12-07-read-frame-speed.md) 8 절).

**조사 전에 0 절(카메라 장착 → S2·S8 바퀴 → 바닥 kff → S7 장착 → 스캔 모드 → 7a-3, 약 60 분)을 먼저 끝낸다.** 아래 13 분은 조사만이다. 조사
기록은 `lidar.yaml` 의 해시와 `vehicle.yaml` 의 보정 ID 에 묶인다. 지도는 `lidar.yaml` 의 장착값과 `vehicle.yaml` 의 바퀴
값으로 그려지고, 빌드와 등록이 조사 때의 해시·보정 ID 를 지금 것과 대조한다(`settings_vehicle_calibration`, 조사 계획 4 절,
운영 C6). 그래서 0 절이 모두 들어간 뒤의 조사만 등록할 수 있다. 0 절을 건너뛴 조사는 **연습**이다. 조향 지도(`steering_map`)와
승강 값과 바퀴 피드포워드(`wheel_feedforward`, 바닥 kff)도 보정 ID 에 들어가므로 조사 뒤에 바뀌면 그 조사도 다시 한다.

| 순서 | 할 일 | 분 |
|---|---|---|
| 0 | (필요할 때만) 유리·거울 면에 LiDAR 높이로 종이를 붙이고, 바닥의 팔레트를 치운다 | 0–3 |
| 1 | 시작 T 와 기준선 | 3 |
| 2 | 표시 T 셋을 1.0·2.5·4.0 m 에 붙인다 | 2 |
| 3 | 틀 복사, 두 칸 채우기 | 1 |
| 4 | 조사 주행 | 7 |
| | **합계** | **13 (+0–3)** |

## 0. 조사보다 먼저: 카메라 장착, S2·S8 바퀴, 바닥 kff, S7 장착, 스캔 모드, 7a-3 LiDAR 시각 상한 (약 60 분)

계획 [`2026-12-07-7a3-bench-day.md`](2026-12-07-7a3-bench-day.md), 채우는 방법은 [S10 채우기 표](2026-11-27-s10-precondition-fill-order.md) 7·18–20 행. `vehicle.yaml`·`lidar.yaml` 이 바뀌면 거기 묶인 조사 묶음이 무효가 된다. 그래서 순서는 **카메라 장착(0-C) → S2·S8 → 바닥 kff → S7 장착(+`self_mask_deg`) → 스캔 모드 → 7a-3 기입 → 조사**다(총괄 결정 2026-12-07, 바닥 kff 는 2026-12-08). 단 다음 실차 날은 [순서표](2026-12-09-truck-day-order-sheet.md)를 따른다: 첫 운영이 카메라를 쓰지 않으므로 0-C 는 조사 뒤 시간이 남을 때 한다(조사 지도는 `depth.yaml` 에 묶이지 않는다, 2026-12-17). 하드웨어 날 순서표([`2026-11-17-hw-day.md`](2026-11-17-hw-day.md))·[7a-3 계획](2026-12-07-7a3-bench-day.md)의 순서와 다르면 이 절이 정본이다. 맨 앞의 0-C(카메라 장착)는 보드가 필요 없고 인식 비교 촬영의 선행이라 S2 앞에 둔다(하드웨어 날 모의 점검 4, 2026-12-08). `python` 은 저장소 의존성이 있는 파이썬이다(노트북은 conda base). Jetson 줄은 `cd ~/forklift` 에서 돌린다.

**측정값을 쓴 단계 뒤에는 그 파일을 저장소에 넣은 다음에 동기화한다.** `jetson_sync.sh`(와 모든 hwday 스크립트의 `jsync`)는
노트북 체크아웃의 추적 파일로 Jetson 의 `~/forklift` 를 덮는다. Jetson 에서 `config/real` 에 측정값을 쓴 단계(0-C 등)는 그 파일과
기록을 노트북으로 가져와 커밋·머지한 뒤에 동기화한다. 노트북에서 쓴 값은 `jsync` 가 작업 트리 그대로 보낸다. 다만 `sync_main.sh` 는
고친 파일이 남은 체크아웃을 갱신하지 않는다(끝 코드 2). 그래서 다음 `sync_main.sh` 앞에 오는 노트북 측정(0-S8)은 그 자리에서
머지하고, 0-A·0-0·0-5 의 `lidar.yaml` 은 0-6 에서 한 번에 머지한다. `jsync` 는 지난 동기화 뒤 Jetson 에서 바뀌었고 노트북에 없는 `config/real` 파일이 있고 그 내용이 main 이력에도 없으면 아무것도 복사하지 않고
`jsync: refused …` 로 멈춘다(끝 코드 3). 그 파일을 가져와 머지한 뒤 다시 돌린다. 버려도 되는 값이면 `JSYNC_OVERWRITE_CONFIG=1` 을 앞에 붙인다.

**조사 전에 조향 센서와 바퀴의 고장 표시가 없어야 한다.** 특히 조향 센서(`STEER_SENSOR_INVALID`; 조향 KTH 점퍼가 간헐적으로 끊긴
적이 있다)가 연결돼 정상이어야 한다. 승강 센서(`LIFT_SENSOR_INVALID`)는 없어도 조사할 수 있다: #916 뒤의 이미지는 센서가 없어도 무장하고
승강 축만 끄며, 조사 프로그램은 조향·바퀴 표시만 정지로 다룬다(그 전 이미지는 `SENSOR_INVALID` 로 무장을 거부한다). 0-S8 계산은 바퀴 비트(엔코더·좌우 드라이버·좌우
과전류)만 `wheel_fault` 로 거부하고, 그 밖의 비트는 기록에 남기고 `warning: faults_recorded` 로 알린다(총괄 결정 2026-12-08).
조향 센서가 무효인 STATE 는 조향 확인에서 빠지고 `warning: steering_unchecked` 가 나온다(조향을 곧게 두는 것은 손으로 지킨다). 그래도 조사 앞에서 조향 KTH 는 고쳐야 한다.
0-S2 의 확인에서 걸리면 0 절을 멈추고 총괄에 알린다.

승강 감속비 메모(총괄 2026-12-08): 펌웨어의 승강 각도 환산 `sensor_per_joint` 10(`board_config.c`)과 `vehicle.yaml`
`lift.turns_per_m` 4.0(잠정, S3 에서 잼)은 서로 맞지 않는다. 0-S2 는 바퀴만 재고 승강 감속비는 바꾸지 않는다. 어느 쪽이
맞는지는 하드웨어 날 C11 의 0–24.5 cm 줄자·`lift_m` 대조([운영 줄 1.4](2026-12-08-real-hwday-operating-lines.md))가 보여 준다.

| 단계 | 어디서 | 명령 한 줄 | 통과 기준 |
|---|---|---|---|
| 0-C 카메라 장착 (약 10 분, 보드 없이) | Jetson | `systemctl --user stop forklift-console; PYTHONPATH=src .venv/bin/python tools/real_calibrate.py camera-mount --xy <X> <Y> --yaw-deg <요> --nominal-pitch-deg 5.7 --rides-lift yes --lift-at-bottom; echo "CAMERA_MOUNT_EXIT=$?"; systemctl --user start forklift-console` — 먼저 승강이 하한 기계 정지에 있는지 눈으로 확인한다(보드가 붙어 있으면 콘솔로 내린다. 보드가 없는데 정지에 있지 않으면 보드를 붙여 콘솔로 내린 뒤 한다). 차 앞 바닥 약 1.5 m 를 비운다. `X Y` 는 뒤축 중심 바닥점에서 카메라 렌즈까지 줄자로 잰 앞·왼쪽 거리(m), `요` 는 카메라가 차체 앞 방향과 이루는 각(도, 보통 0)이다. 5.7 은 설계상 아래쪽 피치(0.10 rad)로, 측정값이 아니라 바닥 법선을 찾는 ±15° 창의 중심이다. 카메라가 차체에 고정돼 승강을 타지 않으면 `--rides-lift no` 로 하고 `--lift-at-bottom` 을 뺀다. 인식 비교 촬영([현장표](2026-12-07-recognition-compare-field-sheet.md))과 그날 인식의 선행이고 MCU 가 필요 없다 | `CAMERA_MOUNT_EXIT=0` 이고 `.venv/bin/python -c "import yaml; m = yaml.safe_load(open('config/real/depth.yaml'))['mount']; print(m['measured'], m['record'])"` 가 `True {'serial': '<일련번호>', 'sha12': '<12 자리>'}` 를 찍는다. 거부되면 마지막 `refused:` 줄의 이유(바닥 맞춤·승강 위치·카메라 잠금)를 총괄에 보낸다 |
| 0-C 기입 | 노트북(메인 체크아웃) → 에이전트 | `tar -xf <(HW_DAY=<날짜> bash -c 'source tools/hwday/jetson_lib.sh; jssh "cd ~/forklift && tar -cf - config/real/depth.yaml records/calibration/calib_camera-mount_*"')` 로 Jetson 의 `depth.yaml` 과 camera-mount 기록(JSON·`_raw.npz`)을 가져온다. 에이전트가 이 파일들을 PR 하나로 커밋·머지한다(`depth.yaml` 의 `mount.record.sha12` 가 그 기록을 가리킨다). 원격 `tar` 가 실패해도 이 줄의 끝 상태는 0 일 수 있으니, 머지 전에 `sha256sum records/calibration/calib_camera-mount_*.json` 중 하나가 `sha12` 로 시작하는지와 그 JSON 의 `.json` 을 `_raw.npz` 로 바꾼 파일이 있는지 본다 | **0-S2 기입의 `jetson_sync.sh` 보다 먼저 머지한다.** jsync 는 노트북의 추적 파일로 Jetson 의 `~/forklift` 를 덮어서, 그 전에 돌리면 Jetson 에서 잰 장착값이 출하값(`measured: false`)으로 돌아간다. 머지 뒤의 동기화는 0-S2 기입의 것을 그대로 쓴다. 그 전에 메인 체크아웃에 가져온 사본을 치운다: `git checkout -- config/real/depth.yaml` 과 가져온 camera-mount 기록 두 파일(`records/calibration/calib_camera-mount_<그 기록>.json`·`_raw.npz`)을 지운다. 같은 값이 main 에 들어갔고, 남겨 두면 `sync_main.sh` 가 고친 파일 때문에 멈추고(끝 코드 2) 추적되지 않은 사본이 main 으로 옮겨 가는 것을 막는다 |
| 0-S2 바퀴 카운트 (약 5 분) | Jetson | `systemctl --user stop forklift-console; PYTHONPATH=src .venv/bin/python tools/bringup.py cpr --device /dev/forklift-mcu --out ~/s2_cpr_<날짜>_<회차>.jsonl --turns-left 10 --turns-right 10; systemctl --user start forklift-console` — 구동 바퀴를 받침으로 띄우고, 명령이 도는 60 초 안에 두 바퀴를 각각 **앞으로 구르는 방향**으로 손으로 10 바퀴 돌린다(바퀴에 테이프 표시를 붙여 센다). 다시 할 때는 `<회차>` 를 올린다(같은 이름이면 앞 기록에 이어 써 고장 확인이 섞인다) | 마지막 JSON 이 `"valid": true`. `cpr`(바퀴 한 바퀴당 카운트) 두 값을 적는다. 지금 설정 409600(4096 × 100)과 크게 다르면 바퀴 수를 다시 세고 한 번 더 한다. 고장 확인: `PYTHONPATH=src .venv/bin/python -c "import json,sys; from forklift_core.station.calibration import WHEEL_FAULTS as W; s={f for l in open(sys.argv[1]) for f in (json.loads(l).get('fault_flags') or [])}; print('wheel', sorted(s & W), 'other', sorted(s - W))" ~/s2_cpr_<날짜>_<회차>.jsonl` 가 `wheel []` 을 낸다(바퀴 비트가 있으면 0 절을 멈추고 총괄에 알린다). `other` 에 이름이 있으면 그 KTH·승강을 조사 전에 고쳐야 한다(위 고장 문단). S2·S8 은 그대로 진행한다 |
| 0-S2 기입 | 총괄 → 에이전트, 그다음 노트북 | `cpr` 두 값을 총괄에 보낸다. 에이전트가 PR 하나로 `config/real/vehicle.yaml` 을 고치고 머지한다: `wheel_counts.left/right` 는 형식을 그대로 두고(`motor_counts_per_rev: 4096`, 승강·MT 정지 도구가 모터축 해상도를 읽는다) `gear_ratio` 를 `cpr ÷ 4096`, provenance 를 `{source: s2_hand_turn_<날짜>, measured: true, until: none}` 로, 감속비가 100 이 아니면 그 쪽 `encoder_jump_limit` `rad_s` 를 `21.3 × 80 ÷ 감속비` 로(그 절 주석의 규칙) 고치고, 실제 파일 값을 고정한 시험을 같은 PR 에서 맞춘다. 머지 뒤 노트북: `bash tools/hwday/sync_main.sh` → `HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` | 마지막 줄 `synced`. 덤퍼가 아직 없어 `NOT SYNCED: dumper` 만 나오면 코드는 동기화된 것이니 S2·S8 은 진행한다(덤퍼는 빌드 전에만 필요하다). **0-S8 은 이 반영 뒤에** 한다: 0-S8 기록의 머리줄이 이 파일의 해시를 적고 계산이 잰 카운트를 요구한다. 보드는 구워진 CPR(409600)로 바퀴 속도를 제어하고 호스트 동기화로는 바뀌지 않는다. 감속비가 100 과 다르면 조사 주행(폐루프)의 바퀴 속도가 그 비율만큼 어긋난다(0-S8 의 DEGRADE 출력은 개루프라 영향이 없다). **5 % 넘게 다르면 총괄에 알리고, 조사 전에 그 CPR 로 펌웨어를 다시 빌드해 굽는다**(노트북 DFU, 10 분 안쪽; 총괄 결정 2026-12-07). 5 % 이하면 그대로 둔다. 보드의 보정 ID 는 최종 굽기에서 맞춘다(텔레옵·조사는 대조하지 않는다) |
| 0-S8 주행 (약 10 분) | Jetson + 바닥 | `systemctl --user stop forklift-console && PYTHONPATH=src .venv/bin/python tools/teleop_bridge.py --device /dev/forklift-mcu --record ~/s8_<날짜>_<회차>.jsonl --markers` — 바닥에 테이프 두 줄을 줄자로 3 m(2 m 이상) 간격으로 붙이고, 콘솔로 조종한다. 뒷바퀴 접지 중심을 시작 줄에 맞춰 **멈추고 1 초 뒤 Enter**, 조향을 곧게 두고 끝 줄까지 가서 **멈추고 1 초 뒤 Enter**. 세 번 한다(표시 0–1, 2–3, 4–5). Enter 뒤에도 1 초 그대로 둔다. 끝나면 Ctrl-C, `systemctl --user start forklift-console`. 다시 할 때는 `<회차>` 를 올린다(같은 이름이 있으면 다리가 바로 끝난다) | `{"markers": "on"}` 줄이 나온다(아니면 터미널에서 직접 띄운다). 잰 간격(m)을 적는다 |
| 0-S8 계산 | 노트북 | `H=$(head -1 data/jetson_check/<날짜>/host.txt 2>/dev/null); H=${H:-forklift-jetson.local}; SSHPASS="$JETSON_SSH_PASS" sshpass -e scp -o ClearAllForwardings=yes "zetin@${H}:s8_<날짜>_<회차>.jsonl" data/hwday/ && R=data/hwday/s8_<날짜>_<회차>.jsonl && PYTHONPATH=src python tools/real_calibrate.py wheel-radius --vehicle-at-record config/real/vehicle.yaml --trial $R 0 1 <간격> --trial $R 2 3 <간격> --trial $R 4 5 <간격>` | `config written` 이고 끝 코드 0. **곧바로 반영한다**: `git switch -c hwday/s8-<날짜>` → `config/real/vehicle.yaml` 과 `records/calibration/` 의 새 S8 기록을 하나씩 `git add` → 커밋·push·PR·머지 → `bash tools/hwday/sync_main.sh` → `HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh`(`sync_main.sh` 는 고친 파일이 남은 체크아웃을 갱신하지 않으므로 0-K 앞에서 머지해 둔다). 거부(`marker_missing`·정지 없음·세 반지름 1 % 밖·`wheel_fault`)면 0-S8 주행을 다시 한다. 좌우 3 % 밖·모델 0.125 m 의 10 % 밖은 `warning:` 줄과 함께 그대로 기입된다(총괄 결정 2026-12-08). 그 줄이 나오면 값과 함께 총괄에 알린다 |
| 0-K 바닥 kff (약 5 분) | Jetson + 바닥 | 하드웨어 날 순서표 13 행([`2026-11-17-hw-day.md`](2026-11-17-hw-day.md))대로 콘솔(원격조종 DEGRADE, 조향 끔)로 직진하며 duty 상한 0.06·0.08·0.10·없음에서 각 3 s 간다. 0-S8 뒤, 0-A 앞에 한다(총괄 결정 2026-12-08: 조사 뒤에 바꾸면 보정 ID 가 바뀌어 조사 원자료가 결속 거부된다) | 칸마다 출발 여부와 MT rate 를 기록 시각과 함께 적어 총괄에 보낸다. 보드의 `wheel_rate_*` 는 구워진 CPR(409600)로 나눈 값이다. 0-S2 의 CPR 이 다르고 아직 다시 굽지 않았으면 그 rate 에 `409600 ÷ S2 cpr` 을 곱해 보낸다. 사용자가 `wheel_feedforward.duty_per_rad_s`·`start_duty` 를 정하면 에이전트 PR 로 `vehicle.yaml` 에 넣는다. `start_duty` 는 호스트만 읽는다. 순서는 **PR 머지 → `sync_main.sh` → (`duty_per_rad_s` 가 바뀌었거나 0-S2 의 5 % 재굽기가 필요하면) 그 커밋의 메인 체크아웃에서 펌웨어를 빌드해 굽기 → `jetson_sync.sh` → 0-A** 다. 펌웨어 빌드는 `vehicle.yaml` 을 헤더로 굽고 커밋과 바이트가 다른 파일은 거부하므로, 머지 전 파일이나 로컬 수정본으로 굽지 않는다 |
| 0-A S7 장착 (약 10 분) | 노트북 + Jetson | `config/real/lidar.yaml` 의 `mount.xyz`·`yaw_deg`(뒤축 중심 기준, 줄자)와 `self_mask_deg`(마스트·차체가 가리는 각도 구간)를 쓰고 `measured: true` — 방법은 S10 채우기 표 7 행. `self_mask_deg` 의 근거(Jetson, 차 둘레 1 m 안을 비우고 사람도 1 m 밖): `systemctl --user stop forklift-console; S=$(.venv/bin/python tools/scan_service.py --print-scan-dir) && .venv/bin/python tools/scan_check.py --socket $S/scan_sdk.sock --seconds 10 --out ~/near_<날짜>.json > /dev/null; systemctl --user start forklift-console` 가 `near returns within 1 m … sensor deg: [a, b] …` 줄을 낸다. 그 구간(센서 기준 도, 스캔 절반 이상에서 1 m 안 반사)을 보고 손으로 정한다 | `PYTHONPATH=src python -c "from forklift_core.sensors.lidar_cfg import load_lidar_config as l; c=l(); print(c.mount_measured, c.mount, c.mask_rad)"` 가 `True` 와 잰 값을 낸다. 0-6 의 커밋에 이 값도 함께 들어간다 |
| 0-0 스캔 모드 | 노트북 | `HW_DAY=<날짜> bash tools/hwday/jetson_scan_mode.sh` | `scan mode ok`. 아니면 화면 안내대로 전환하고 다시 확인한다(모드를 바꾸는 것도 `lidar.yaml` 을 바꾸므로 0-1 보다 먼저) |
| 0-1 캡처 (100 초) | 노트북 | `HW_DAY=<날짜> bash tools/hwday/jetson_7a3.sh` | 차를 긴 벽이 1–3 m 앞이나 옆에 보이게 세운다(뒤는 안 됨). 화면 신호대로 손으로 돌린다: 20 초 정지 → (왼쪽 30° 3 초, 5 초 정지, 오른쪽으로 되돌림 3 초, 5 초 정지) × 4 → 끝까지 정지. 스크립트가 `forklift-scan` 서비스와 켜져 있는 콘솔(텔레옵·벤치: 카메라가 D435i 를 쥔다)을 멈췄다가 끝에 다시 켠다(같은 장치 링크 `station.yaml` 의 `lidar_device` 를 쓴다). 끝에 `... started again: active` 가 나와야 한다 |
| 0-2 판정 | 0-1 의 마지막 출력 | — | `rx: ok`(넘친 줄 0, `E` 줄 있음, 단위 1000 개 이상) · `shift: ok`(정지 10 초 이상, 양쪽 회전 각 5 초 이상, 벽 80 % 이상, gain 0.8–1.2) · `propose: ok`(`bound_ms` 11 이하; 자이로 자신의 지연은 총괄 가정 5 ms 로 들어간다) |
| 0-3 결정 | 총괄 | — | 기입할 값(ms)과 `decision_id` |
| 0-4 근거 문서 | 노트북 | `cp <캡처>/basis_draft.md docs/validation/<날짜>-7a3-a2m12-timing.md` | 문서 끝 Decision 두 줄을 채우고, 원자료 세 파일은 `gdrive:forklift-archive/` 에 올려 보관명을 적는다 |
| 0-5 기입 | 노트북 | `PYTHONPATH=src python tools/lidar_timing_bench.py write --bound-ms <값> --decision-id <id> --basis-doc docs/validation/<날짜>-7a3-a2m12-timing.md --scans <캡처>/scans.scan.jsonl` | `"verdict": "ok"`(캡처의 모든 프레임이 상한을 받고, 95 % 이상이 상한을 양 끝에 더해도 `scan_period_s` 안). `sha256_after` 를 적어 둔다 |
| 0-6 반영 | 노트북 | `git switch -c hwday/7a3-<날짜>` → 바뀐 파일(`config/real/lidar.yaml`, 0-4 의 근거 문서)을 하나씩 `git add` → 커밋·push·PR·머지 → `bash tools/hwday/sync_main.sh` → `HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` | 마지막 줄 `synced`, `lidar.yaml jetson` 값이 0-5 의 `sha256_after` 와 같다 |

`<캡처>` 는 0-1 이 마지막 줄에 알려 주는 `data/a2m12_check/7a3_<날짜>_<시각>` 이다. 안 될 때:

- `shift` 의 `turn_pos_s`·`turn_neg_s`: 회전이 작거나 빨랐다. 0-1 을 다시 한다.
- `wall_share`·`wall directions`: 벽이 뒤에 있거나 6 m 보다 멀다. 차를 돌려 세우고 0-1 을 다시 한다.
- `rx` 의 `queue_full_lines`·`no_end_line`: 0-1 을 한 번 더 한다. 또 나오면 총괄에 알린다.
- `rx` 의 `no_end_line` 은 0-1 이 이미 실패로 끝낸다(드라이버를 SIGINT 로 끝낸 뒤 `E` 줄을 기다린다).
- `shift` 의 `tau_not_stationary`: 캡처 동안 지연이 2 ms 넘게 움직였다. 0-1 을 한 번 더 한다. 또 나오면 총괄에 알린다.
- `over_budget`: 기입하지 않고 **조사도 멈춘다.** 0-2 의 출력 전체와 `<캡처>` 경로를 **바로 총괄에 보낸다**(실측 스캔 폭은 `<캡처>/scans.scan.jsonl` 에서 읽는다). 총괄이 그날 실측 폭으로 예산을 다시 정한다(예전 문서의 18.4 ms 는 옛 예시라 쓰지 않는다). 값을 받으면 같은 캡처로 다시 판정한다: `PYTHONPATH=src python tools/lidar_timing_bench.py propose --rx <캡처>/rx.json --shift <캡처>/shift.json --latency-timer-ms $(cat <캡처>/latency_timer.txt) --imu-fixed-ms 5 --budget-ms <값> --doc-out <캡처>/basis_draft.md --out <캡처>/propose.json`(`latency_timer.txt` 가 `absent` 면 그 인자를 뺀다). 0-2 의 `bound_ms 11 이하` 는 `<값> 이하` 로 읽고, 0-5 의 `write` 에도 `--budget-ms <값>` 을 준다. 아니면 A·C 를 다시 정한 뒤에 조사한다(7a-3 계획 9). 나중에 기입하면 `lidar.yaml` 해시가 바뀌어 그 조사 묶음을 다시 만들어야 하기 때문이다.

## 1. 시작 T 와 기준선 (3 분)

차를 세울 자리에 T 를 붙인다. 긴 선은 **차 옆면**을 따라, 짧은 선은 **뒷바퀴 접지 중심**에 둔다. 줄자를 시작 짧은 선에서 긴 선을 따라 앞으로 5 m **팽팽히** 당기고, 1 m 마다 테이프로 눌러 기준선으로 남긴다. 기준선이 긴 선과 조금 어긋나도 괜찮다(5° 안, 5 m 끝에서 옆으로 40 cm 안). 표시 전체가 시작점을 중심으로 돈 것과 같아서 빌드의 맞춤이 지운다. 중요한 것은 기준선이 곧은 것이다.

## 2. 표시 T 셋 (2 분)

기준선 위 **1.0 m(M1)·2.5 m(M2)·4.0 m(M3)** 에 짧은 선이 오도록 T 를 붙인다. 긴 선은 기준선을 따른다. 짧은 선 옆에 이름을 적는다. 방이 짧으면 틀의 `zone` 과 표시 거리를 함께 고친다. 이때만 줄자 값을 적는다.

## 3. 현장 기록 (1 분)

틀을 조사 폴더 옆에 복사하고 `site`(예: `lab-a`)와 `date` 두 칸만 채운다. 방이 6.5 × 4 m(`zone` −1–5.5 m × −2–2 m)보다 작으면 `zone` 도 고친다. **조사 뒤에는 고치지 않는다.** 등록이 이 파일의 해시로 지도를 찾기 때문이다.

## 4. 조사 주행 (7 분)

1. Jetson 에서 콘솔 서비스를 멈추고 조사 다리를 띄운다(보드와 포트를 서비스와 함께 쓸 수 없다). 묶음 뿌리는 운영 뿌리(`$SLAM_BUNDLE_ROOT`)이고, 현장 기록은 3 의 파일이다:

   ```bash
   cd ~/forklift && S=$(.venv/bin/python tools/scan_service.py --print-scan-dir) && test -d "$SLAM_BUNDLE_ROOT" && systemctl --user stop forklift-console && PYTHONPATH=src .venv/bin/python tools/teleop_bridge.py --device /dev/forklift-mcu --bundle-root "$SLAM_BUNDLE_ROOT" --survey <이름> --site-record <현장 기록> --survey-socket $S/scan_sdk.sock --scan-socket $S/scan.sock --record ~/hwday/survey_teleop_<이름>.jsonl
   ```

   `--record` 는 명령한 속도와 바퀴를 함께 남긴다(조사 기록에는 명령 속도가 없다). Claude 가 여기서 폐루프 저속 출발을 참고로 본다(큰 조향
   절반 속도는 기본으로 켜져 있고, 안 움직이는 구간은 스스로 원래 속도로 돌린다, [계획](2026-12-18-swing-creep.md)). 손은 더 가지 않는다. 같은 이름의 파일이 있으면 다리가 거부하니 이름을 바꾼다.

   첫 줄에 `{"survey": ".../<이름>_s<n>/survey.jsonl"}` 이 나온다. 이 폴더가 빌드·등록의 `<조사 폴더>` 다. `mount is not measured` 줄이 없어야 한다(있으면 0-A 를 빠뜨린 것). 콘솔(수동 조종 탭)을 **강제 새로고침**(Ctrl+Shift+R; 브라우저가 옛 스크립트를 쥐고 있으면 조사 카드가 안 보인다)한 뒤 조사 카드에서 스캔 수가 늘어나는지 보고, 조종권을 잡고 차를 시작 T 에 맞춰 세운다.
2. **[조사 시작]** 을 누른 뒤 카드가 `출발` 을 보일 때까지(5 초) 그대로 둔다.
3. 기준선을 따라 천천히 앞으로 가며 T 마다 **완전히 멈추고** 그 표시의 **[M1 도착]·[M2 도착]·[M3 도착]** 을 누른 뒤 **2 초 더 그대로** 있다가 출발한다. 빌드는 단추 앞뒤 5 초 안에서 1 초 이상 측정된 정지를 찾는다. 잠깐 멈췄다 바로 떠나면 카드는 받아도 빌드가 그 표시를 놓친다(`mark_*_not_still`). 틀린 표시나 이미 누른 표시는 거부되니 화면 문구를 보고 다시 누른다.
4. 구역을 천천히(0.15 m/s 이하) 한 바퀴 돌고 시작 T 근처로 돌아와 **멈춘 채 2 초** 기다린 뒤 **[조사 끝]** 을 누른다(끝의 정지는 단추 **전에** 있어야 한다).
5. 카드가 `ended`·기록 완료를 보이면 다리를 Ctrl-C 로 끝내고 서비스를 다시 켠다: `systemctl --user start forklift-console`. 조사 폴더에 `survey.jsonl` 과 `survey.jsonl.ok` 가 있어야 한다. [조사 시작] 을 누르지 않은 다리는 끝날 때 폴더째 버려지고, [조사 끝] 전에 끝낸 다리는 끝 없는 기록을 남긴다(빌드가 받지 않는다 — 4 부터 다시).

## 4b. 자동 탐사로 조사 (선택; 자율 조사 계획 2026-10-27 A-v6 PR-4b)

4 의 수동 한 바퀴 대신 탐사기가 M3 부터 구역을 돌고 시작 T 로 돌아온다. 1–2 와 표시 절차는 그대로다. 다른 것만 적는다.

- **바닥**: 구역 + 0.5 m(기본 9 × 6 m)에서 팔레트를 모두 치우고, 구역 안에 차 높이 범위로 튀어나온 것(선반 가로대, 책상 상판 등 LiDAR 면 위로 나온 것)이 없는지 본다. 탐사기는 LiDAR 면 아래·위를 보지 못한다.
- **3**: 틀은 `config/real/site/line_site_record_explore.template.yaml`(구역 −1–7 × −2.5–2.5 m)이다. 방이 작아 `zone` 을 줄이면 탐사기도 그 구역 안에서만 계획한다. 다만 M3 앞으로 1.6 m 는 남긴다(탐사기의 첫 계획).
- **콘솔 허브로 할 때**: 4-1 의 명령 둘 대신 화면 위 조사 이름 옆의 **자동 탐사** 를 켜고 [조사 모드] 를 누른다. 다리가 탐사기를 스스로 띄우고 모드와 함께 끝낸다. 조사 카드가 `자동 탐사 준비됨` 을 보이면 [조사 시작] 을 누른다(그 전에는 단추가 꺼져 있고, 1 분 안에 붙지 않으면 손 조사로 풀린다). M1–M3 까지는 똑같이 손으로 몰고, 끝난 이유는 카드에 나온다. 보고서는 세션 기록 옆 `teleop_explore.json` 이다. 탐사기는 현장 기록의 구역에 매이지 않고 본 벽을 따라 넓혀 가며, 출발점에서 18 m 안에서만 간다. 갈 만한 곳이 없어지면 돌아오고, 못 본 곳은 지도에 표시된다.
- **4-1**(터미널로 할 때): 다리 명령 끝에 `--survey-explore` 를 붙인다(카드에 [자동 탐사] 가 생긴다). 다리가 뜬 뒤 **[조사 시작] 전에** 두 번째 터미널에서 탐사기를 붙인다:

  ```bash
  cd ~/forklift && PYTHONPATH=src .venv/bin/python tools/live_console_probe.py --port 8765 --scenario explore --explore-handoff --explore-inset-per-m 0.05 --explore-inset-max-m 0.6 --explore-path-m 1000 --explore-time-s 7200 --explore-reach-m 18 --report ~/explore_<날짜>_<회차>.json
  ```

  탐사기는 [조사 시작] 을 본 뒤의 2 초 정지로 시작 T 를 잡는다. 시작 뒤에 붙인 탐사기는 `survey_started_before_explorer` 로 아무것도 하지 않고 끝난다.
- **4-3**: [M3 도착] 뒤 2 초가 지나면 **[자동 탐사]** 를 누른다. 조종권이 탐사기로 넘어가고, 차가 서서 둘러보고 움직이기를 되풀이한다. 멈추려면 언제든 [STOP] 을 누른다. **라이다가 못 본 곳은 차를 막지 않는다**(총괄 결정 2026-12-22; 콘솔에 '라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요' 가 뜬다). 본 장애물과 스캔 끊김에는 그대로 선다. 본 장애물은 반사가 끊겨도 기억하고, 라이다가 그 자리를 3 초 동안 들여다봐도 아무것도 없으면 푼다. M1–M3 까지의 손 조종은 수동 조사처럼 장애물도 표시만 한다. 다리에 `--obstacle-stop` 을 붙이면 둘 다 예전처럼 선다. 탐사기는 기본으로 정지 관측 정합(`match`)으로 움직인다. 조사 중에는 SLAM 위치가 없으므로, 서서 본 스캔을 앞서 받아들인 스캔에 맞춰 odom 을 바로잡는다. 정합이 거부된 관측은 그 자리의 odom 을 쓰고 보고서에 경고로 남는다. odom 만 쓰려면 명령에 `--explore-pose odom` 을 붙인다(총괄 결정 2026-12-13). 오차가 쌓이는 만큼 구역 안쪽 여유를 0.05 m/m 씩 최대 0.6 m 까지 늘리고, 30 m 를 달리면 돌아온다. 라이다가 본 것과의 충돌은 허가가 막는다.
- **4-4**: 탐사기가 시작 T 로 돌아와 조종권을 놓고 터미널이 끝나면, 조종권을 다시 잡는다. 조사 카드나 터미널에 **위치 불확실**(`position uncertain`)이 떴으면 탐사기의 "도착" 은 바퀴 계산일 뿐이라 T 와의 어긋남을 꼭 눈으로 본다. T 에 맞는지 보고(어긋나면 텔레옵으로 맞춘다) **멈춘 채 2 초** 기다린 뒤 [조사 끝] 을 누른다. 탐사기 보고서의 `explore.end` 가 `complete`·`partial` 이고 `explore.paused.t` 와 `explore.lease_release.t` 가 모두 `ack` 이면 자동 탐사 통과다. 귀환 뒤 PAUSED 가 거부됐거나(예: 그 사이 STOP 을 누름) 반납 응답이 없으면(예: 그 사이 연결이 끊김. 끊긴 쪽 조종권은 잠시 예약돼 곧바로 되찾지 못할 수 있다) 통과가 아니다. 그 밖(`return_failed`·`aborted`·`odometry_restart` 등)이면 그 자리에서 조종권을 잡고 T 로 몰고 와 끝낸다. 조사 기록은 그대로 빌드한다. 보고서 파일은 조사 폴더 밖(`~`)에 둔다.

## Jetson 에서 빌드 (하드웨어 날 전에 노트북에서 준비)

계획 [`2026-12-07-jetson-survey-runtime.md`](2026-12-07-jetson-survey-runtime.md). 노트북에서 한 번:

1. **사전 준비 완료(확인만)** — 두 태그 타르볼은 2026-12-07 노트북에서 만들어 두었다(`tools/scan_image_save_arm64.sh`). 타르볼이 `lidar.yaml` 의 태그와 그 바탕을 담았는지만 확인한다(두 줄 모두 `OK`; 아니면 그 스크립트를 다시 돌린다):

   ```bash
   m=$(zstd -dc "data/hwday/$(python3 tools/scan_image.py tarball --arch arm64)" | tar -xOf - manifest.json); for t in "$(python3 tools/scan_image.py configured --arch arm64)" "$(python3 tools/scan_image.py base --arch arm64 | cut -d' ' -f1)"; do grep -qF "\"$t\"" <<<"$m" && echo "OK $t" || echo "MISSING $t"; done
   ```
2. **사전 준비 완료(확인만)** — arm64 덤퍼도 2026-12-07 qemu 로 만들어 사용법 확인까지 마쳤다(`tools/slam_graph_dump_prebuild.sh`). `find data/hwday/slam_graph_dump -name slam_graph_dump -perm -u+x` 가 한 줄을 내면 된다(덤퍼 소스나 arm64 이미지가 바뀌었으면 그 스크립트를 다시 돌린다).
3. `HW_DAY=<날짜> bash tools/hwday/jetson_prep.sh` — 저장소·venv 동기화, 이미지 로드(스캔 태그 + 바탕 ID 가 맞아야 준비 완료).
4. 덤퍼 복사: `HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` — 코드와 `data/hwday/slam_graph_dump/<key>/` 를 Jetson 의 `~/.cache/forklift/slam_graph_dump/<key>/` 로 보내고, 빌드가 Jetson 에서 계산할 키(빌드 이미지 + 덤퍼 소스)의 실행 파일이 있는지 본다. `dumper ready: <key> (<이미지>)` 와 마지막 줄 `synced`(2026-12-07: `baa4f6b1230219ca`, `forklift/ros2-dev:jazzy-arm64-738215dc`).

Jetson 에서, 운영 런처와 같은 사용자로 새로 로그인해:

```bash
cd ~/forklift
export VENV_PY=~/forklift/.venv/bin/python DOCKER_HOST=unix:///var/run/docker.sock
docker info > /dev/null && test -d /run/user/$(id -u)
# 가장 긴 소켓 경로가 107 바이트 안인지(조사 폴더·b<k> 는 실제 값으로)
printf %s "$(realpath <조사 폴더>)/b1/control/sock/slam.sock" | wc -c
nice -n 10 "$VENV_PY" tools/real_survey_build.py all <조사 폴더> --site-layout <현장 배치 YAML>
```

- `--site-layout` 은 3 의 현장 기록(`site_record/1`)이 아니라 현장 배치(`site_layout/1`) 파일이다. `config/real/site/site_layout.template.yaml` 을 복사해 `site` 를 현장 기록과 같게 쓴다. 팔레트·하역 자리 목록은 **비워 두어도 등록된다**: 운영 화면의 지도에서 찍는다. 크기는 `config/real/pallet_kinds.yaml` 의 번들 팔레트이고, 받침 위에서 집으면 등록에 `--pick-surface-m` 를 준다(받침 위에 내려놓기는 아직 실차에서 거부되므로 `--drop-surface-m` 는 0 만 된다). 미리 정해 두려면 그 둘의 자리·방향·크기를 줄자로 재어 첫 줄에 적는다(예: `config/real/site/example_site_layout.yaml`). **방향 `yaw_deg` 는 차가 포크를 넣으러 들어가는 방향이다**(출발 때 차가 보는 쪽이 0, 왼쪽이 90). 포켓이 보이는 쪽이 아니다. 출발 자리에서 똑바로 앞에 있는 팔레트면 0 이고, 180 이라고 적으면 차가 팔레트 반대편에서 들어가려 한다. 이 파일은 해시에 묶이지 않아 조사 뒤에 고쳐도 된다.

- 이미지는 운영 런처와 같은 것(arm64 표의 태그)이 기본이다. 운영에서 `FORKLIFT_SLAM_IMAGE` 를 따로 줬다면 `IMAGE=` 도 같게 준다.
- 컨테이너는 CPU 2 개 상한(`CPU_LIMIT`, 빈 값이면 없음), 빌드 전체는 `nice 10`. 빌드는 한 번에 하나만 돌린다.
- 첫 빌드는 차를 세워 둔 채 콘솔을 띄워 놓고 돌려, 틱 지연·남은 RAM·스왑·빌드 시간을 적는다. 콘솔이 밀리면 이후 빌드는 콘솔을 쓰지 않을 때만 돌린다.
- 조사 뒤 확인(빌드 전이나 뒤 아무 때나, 몇 초): `"$VENV_PY" tools/real_survey_build.py scan-losses <조사 폴더>` 의 한 줄을 일지에 붙인다. 달리는 중에 라이다 스캔이 얼마나 빠지는지 센 것이다(`lost` 빠진 번호, `too_long` 주기를 넘어 버려지는 프레임, `old` 다음 스캔이 0.35 s 를 넘겨 온 횟수). 0 이 아니어도 그대로 진행한다. 자율 주행은 그때 잠깐 섰다가 이어 간다. `old` 가 1 분에 한 번보다 잦으면 총괄에 알린다.
- 빌드가 끝나면 `"$VENV_PY" -c "import json,sys; print(json.load(open(sys.argv[1]))['counts'].get('odom_broken', 0))" <build>/first/drive/drive.json` 이 `0` 을 내는지 본다(`<build>` 는 결과 줄의 `build` 경로 `…/b<k>`; 다시 만들면 b2, b3 … 이다). 0 이 아니면 오도메트리가 끊긴 구간(STATE 지연 50 ms 초과 등)의 스캔이 빠진 것이니 총괄에 알린다([책상 리허설](../validation/2026-12-07-desk-survey-rehearsal.md)).

## 등록 (Jetson, 약 1 분)

빌드 결과가 `registrable: true` 이면, 빌드 번호 `<k>`(결과 줄 `build` 경로의 끝 `b<k>` 의 숫자, 예 `…/b2` 면 `2`)로:

```bash
cd ~/forklift && .venv/bin/python tools/real_survey_register.py "$SLAM_BUNDLE_ROOT/<이름>_s<n>" --build <k> --site-layout <현장 배치> --registry "$SLAM_BUNDLE_ROOT/site_registry.yaml" --vehicle config/real/vehicle.yaml --lidar config/real/lidar.yaml; echo "exit $?"
```

`exit 0` 과 마지막 줄 `"ok": true` 면 등록이 끝났고 운영 지도가 이것으로 바뀐다(`current_site.json`). 운영 실행으로 넘어가는 줄과 거부로 남는 선행 조건을 채우는 순서는 [하드웨어 날 현장 줄](2026-12-08-real-hwday-operating-lines.md)에 있다. `warnings` 는 등록 행에 남는다(등록 자신의 `check_plan_failed` 는 결과 줄과 일지에만 남는다). `exit 6` 은 거부다. `reason`·`fix`·`hint` 를 보고 아래 표대로 한다. `exit 7` 은 같은 줄을 한 번 더 돌린다.

## 결과를 보고 할 일

결과 줄의 `registrable` 을 먼저 본다(`docs/plans/2026-12-05-survey-map-warn-not-refuse.md`). `true` 면 등록할 수 있고, `warnings` 는 지도와 함께 등록·운영 기록에 남는다. `false` 면 `fix`·`hint` 가 고치는 길이다.

| 빌드가 말하는 것 | 등록 | 할 일 |
|---|---|---|
| `fit_not_ok`(시작 배치가 0.10 m·5° 를 넘음) | 경고와 함께 등록 | 그대로 써도 된다. 운행 때 재위치·임무 시작 검사에서 멈추면 시작 T 에 다시 세워 4 부터 다시 |
| `site_check_not_ok`(표시 검사 0.10 m·3°, 또는 출발 검사 하나만 넘음) | 경고와 함께 등록 | 표시 T 가 기준선 위 거리에 있는지, 출발 테이프에 정확히 세웠는지 줄자로 확인한다. 고치려면 4 부터 다시 |
| `survey_problems`(조사 중 짧은 이상. `build_problems` 에 이름: `odometry_break`·`start_moved`·`startup_not_still`·`mark_k_not_still`·`marks_unused`·`record_cut`(조사가 끝맺기 전에 끊겨 거기까지로 만듦, 원본은 `survey.cut.jsonl`) 등) | 경고와 함께 등록 | 화면에서 지도 모양이 방과 같은지 본다. 같으면 그대로 쓴다. 벽이 어긋나 있으면 4 부터 다시 |
| `l4_not_passed`(`l4_failed`·`l4_unjudged`) | 경고와 함께 등록 | 첫 조사(`lidar.yaml` 미확정)는 `l4_unjudged` 일 수 있다 |
| `check_plan_failed`(등록, `fix: move_layout`) | 경고와 함께 등록(총괄 결정 2026-12-08) | 배치 파일의 팔레트·하역 자리로 가는 기준 경로가 없다. 운영 실행은 켜지므로 화면의 지도에서 다른 자리에 놓는다. 배치 파일로 고치려면 현장 배치의 팔레트·하역 자리를 옮겨 적고 등록을 다시 한다(같은 지도·빌드, 재조사·재빌드 없음; 다음 `j` 에 새 S10-A). 운영 실행에는 **재등록 결과 줄의 `s10a`** 를 넘긴다(옛 S10-A 는 `s10a_mismatch`). 팔레트 자세가 바뀌었으면 C5 `scan_coverage` 를 새 배치에서 다시 확인해 증빙을 갱신한다 |
| `fix: rebuild` | 거부 | [다시 만들기](재주행 없음, 약 2 분) |
| `fix: resurvey`(`no_scans`) | 거부 | 4 부터 다시 |
| `fix: restore_settings` | 거부 | 조사 때의 lidar·vehicle 설정으로 되돌린 뒤 다시 만들기 |
| `fix: restore_record`(`site_record_changed`) | 거부 | 조사 뒤 YAML 을 고쳤다. 원래 파일로 되돌린 뒤 다시 만들거나 새로 조사한다 |
| `mark_ids`(보고서 없음) | — | 단추를 잘못 눌렀다. 4 부터 다시 |

## 정확도 (줄인 것과 재던 것 비교)

한 표시가 실제와 어긋났을 때 검사가 읽는 값이다(`docs/plans/2026-12-03-real-survey-map.md` 2.2-7, 한도 10 cm).

| 배치 | 한 표시 1 cm | 2 cm | 3 cm | 지도가 시작점 둘레로 1° 돎(직접) |
|---|---|---|---|---|
| 기준선 위 1.0·2.5·4.0 m (이 한 장) | 한 점 빼고 2.0 · 직접 1.0 cm | 4.0 · 2.0 | 6.0 · 3.0 | 7.0 cm |
| 넓은 삼각형, 줄자로 잼(예전 안, 약 45 분) | 1.6 · 1.0 | 3.2 · 2.0 | 4.8 · 3.0 | 7.0 cm |

팽팽한 줄자에 붙인 T 는 1–2 cm 안에 놓인다. 그래서 줄인 안도 한도의 절반 안이다. 시작 배치 오차는 두 안 모두 정확히 읽는다. 잃는 것은 하나다. 검사 점이 기준선 위에만 있어서 기준선 밖 지도의 휨은 표시로 직접 확인하지 못한다. 기준선 밖 확인이 꼭 필요한 현장은 `site_record.template.yaml` 에 표시를 넓은 삼각형으로 두고 x·y 를 줄자로 잰다(약 +30 분).
