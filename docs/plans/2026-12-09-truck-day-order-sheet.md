# 다음 실차 날 순서표 (한 장, 2026-12-09; 두 날로 나눔 2026-12-12; 위에서 아래로 2026-12-17)

> **2 일차 전에 R MT 수리와 ⑧ 확인이 꼭 있어야 한다(총괄 2026-12-12).** ⑧ 이 `wheel_count_sign.right` 를 `measured: true` 로
> 만들지 못하면 C12 가 운영 실행을 거부하고(`precondition:C12:vehicle:wheel_count_sign.right:unmeasured`), 2 일차의 운영 실행과
> ⑩ 은 할 수 없다. 수리가 안 됐으면 2 일차를 미룬다.

**쓰는 법.** 표를 위에서 아래로 따라간다. 1 일차 '꼭 할 것'은 약 3.5 시간이고, ✂ 줄에서는 그만둬도 앞의 것이 남는다. 줄이 안 되면 '안 되면'
칸대로 하고 다음으로 간다. 줄 이름(①·⓪ …)은 다른 문서가 부르는 이름이라 순서와 상관없다. 분은 추정이다.

첫 운영은 **카메라 없이, 포크에 끼워 등록**(⑨d)한다. 그래서 1 일차는 조향 유격(④·④a) → 영점(⑥) → 바퀴·승강 → 조사 지도 순서이고, 카메라 장착(0-C·⑨e)은
시간이 남을 때 한다. 조사·등록·운영의 판정 칸은 [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md)과
[운영 현장 줄](2026-12-08-real-hwday-operating-lines.md)대로 한다.

- **노트북** 줄은 메인 체크아웃(`data/hwday/` 가 있는 곳)에서, **Jetson** 줄은 `cd ~/forklift` 뒤에 친다.
- `<날짜>` 는 `YYYY-MM-DD`. Jetson 셸의 첫 줄은 `export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 이다.
- 텔레옵 기록은 Jetson 의 최신 세션이다: `R=$(ls -t ~/teleop_runs/*/teleop.jsonl | head -1)`.
- 아래 Python 한 줄에서 `S` 는 그 기록의 STATE 행이다:
  `P='import json,sys; S=[r for r in map(json.loads, open(sys.argv[1])) if r.get("t")=="state"]'`.
- **재는 정밀도**: 거리는 줄자 cm, 각도는 도. mm 로 적는 것은 ④ 의 바퀴 유격과 ⑨d·⑨e 의 포크 틈뿐이다.
- **같은 말**: *시작 자리* = 조사 때 T 테이프(뒷바퀴 접지 중심). *팔레트 거리* = 포크 끝에서 팔레트 앞면까지. *앞면* = 동봉 팔레트의 45.5 cm 면(설정 이름 `face_42`).
  *포크 간격* = 두 포크의 가운데끼리 19.0 cm.

## 준비물

| 언제 | 챙길 것 |
|---|---|
| 1 일차 꼭 | 충전한 배터리와 충전기, 노트북과 USB-C 케이블, 조종 패드, 줄자 5 m, 30 cm 자(mm 눈금), 마스킹 테이프, 펜과 종이, 휴대폰(시각·스톱워치), 구동 바퀴를 띄울 받침, 빈 바닥 4 × 6 m(조사는 6.5 × 4 m), 1–3 m 앞이나 옆의 긴 벽(0-1) |
| 1 일차 시간이 남으면 | 동봉 팔레트, 80 cm 이상 곧은 자(또는 각재), 각도기, 멀티미터(③·②a), ST-LINK(②a, 없으면 '생략'), 오실로스코프와 NRST 로 뺀 선(1.1 을 당길 때) |
| 2 일차 꼭 | 1 일차 '꼭' 전부, 동봉 팔레트(승강 시험에도 쓴다), 낙하 방지 블록, 80 cm 이상 곧은 자(틈 재기), 오실로스코프와 NRST 로 뺀 선(1.1) |
| 2 일차 시간이 남으면 | 동봉 팔레트 하나 더(⑩a), 휴대폰 받침대와 바닥에 놓을 자(⑩) |

## 1 일차 — 꼭 할 것 (약 3.5 시간)

| # | 할 일 | 분 | 명령 (한 줄) | 합격 | 안 되면 |
|---|---|---|---|---|---|
| ① | main 맞추기 → Jetson 동기 → 허브·시작 스크립트 재설치 → 콘솔 재시작 | 10 | 노트북: `bash tools/hwday/sync_main.sh && HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` → 끝 줄이 `synced` 이거나 덤퍼만 없는 `NOT SYNCED: dumper` 일 때만 `HW_DAY=<날짜> LEAD_STEPS="3 7" bash tools/hwday/jetson_lead_morning.sh` | `jetson_sync` 가 `synced`(덤퍼만 없는 `NOT SYNCED: dumper` 는 진행; 그 밖의 `NOT SYNCED`·실패면 '안 되면'으로), 표 3 행·7 행 `PASS` | `NOT SYNCED`·실패면 네트워크를 보고 한 번 더 친다. 그래도 안 되면 총괄이 고치는 동안 지난번에 동기한 트리로 ④ 를 먼저 한다(기록만 하는 줄이다) |
| ② | main 펌웨어 굽기(조립 상태) → 보정 ID 확인 | 15 | Jetson(전원 넣을 때 BOOT0): `sudo dfu-util -a 0 -s 0x08000000 -D $BIN && sudo dfu-util -a 0 -s 0x08000000:$(stat -c %s $BIN) -U rb.bin && cmp $BIN rb.bin && echo VERIFY_OK && sudo dfu-util -a 0 -s 0x08000000:4:leave -U lv.bin` → 콘솔 무장 한 번 뒤 `.venv/bin/python -c "$P; print(hex(S[-1]['vehicle_calibration']))" $R` | `VERIFY_OK`(leave 종료 74 는 정상), **`0xbb39fbea`** | DFU 가 안 잡히면 BOOT0 를 누른 채 전원을 다시 넣는다. 두 번 안 되면 옛 이미지로는 **바퀴를 굴리지 않는 ④ 만** 하고, 그 뒤 노트북에 USB 를 꽂아 굽는다. 옛 이미지는 왼쪽 바퀴 부호가 반대일 수 있어 ④a 부터의 기록과 조사가 틀어진다. 굽다가 끊겨 보드가 안 뜨면 같은 줄을 다시 친다 |
| (카메라 끄기) | ④·④a·⑥ 동안 콘솔이 카메라를 놓게 한다(세 줄 앞에 한 번만) | 2 | Jetson `~/.config/forklift-teleop/env` 에 `TELEOP_EXTRA='--camera off'` 를 넣고 노트북: `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` → `HW_DAY=<날짜> bash tools/hwday/jetson_steer_yaw.sh check` | `imu rows` > 0, `console record ... growing` | `console record` 가 없거나 `not growing` 이면 ④ 기록도 남지 않으니 콘솔을 다시 켜고 다시 본다. IMU 쪽만 안 되면 ④ 는 하고, ④a·⑥ 은 건너뛰고 ⑧ 로 간다(유격 보상 없이 운영한다) |
| ④ | **조향 유격 바닥 측정 — 이날 가장 중요한 줄**([현장표](2026-12-09-steering-yaw-field-sheet.md) A) | 30 | DEGRADE 콘솔, 속도 0. 기동 듀티 좌·우 3 번, 30 cm 자로 유격 3 번(바퀴에 자를 대고 스틱을 천천히 움직여 **오른쪽·왼쪽 각각** 바퀴가 움직이기 시작한 순간의 시각을 적는다), 23° 쯤 꺾고 STOP 뒤 2 초 되돌아옴 좌·우 3 번 | 9 묶음의 값과 시각, 유격 3 번의 좌·우 시작 시각을 종이에 적었다(계산은 Claude, 아래 주의) | 시각을 놓친 회만 다시 한다. 눈으로 안 보이면 3 번 기록만 남기고 ④a 로 간다 |
| ④a | 조향 유격 학습기 기록만(보상은 켜지 않음, [3.1b](2026-12-11-play-learner-record-only.md)) | 15 | 노트북: `HW_DAY=<날짜> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh check` → `... start` → 20 초 정지 → 전진만, 0.15 m/s 쯤, 번갈아 세 번씩(약 12 m): **위**=선 채로 오른쪽 약 17°(표시)까지 꺾고 스틱을 놓음 → R2 를 아주 살짝 눌러 조향이 0° 로 돌아가 표시가 멈춘 것을 본 뒤(⑥ 직진과 같음) 2 m 굴림, **아래**=왼쪽 약 17° 에서 같게 → 20 초 정지 → `... stop` → `HW_DAY=<날짜> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh fetch` → `python tools/steer_play_learn_replay.py --teleop data/jetson_check/<날짜>/steer_yaw-play/teleop.jsonl --imu data/jetson_check/<날짜>/steer_yaw-play/imu.jsonl --out data/jetson_check/<날짜>/steer_yaw-play/learn.json` | 당일: 종료 0(`PROBLEM` 없음)이면 기록 확보, `full_play_rad`·`half_up`·`half_down` 을 ④ 의 실측 유격 옆에 종이에 적었다. | `PROBLEM` 이면 `HW_PART=playb` 로 한 번 더 한다. 또 나오면 넘어간다 — ④ 의 종이를 총괄에 보내고, 보상 없이 운영한다(삽입 끝까지 위치 보정은 켜져 있다) |
| ⑥ (줄임) | 조향 영점: 직진 4 번 + ±9° 네 번([현장표](2026-12-09-steering-yaw-field-sheet.md) B 의 일부) | 20 | 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_steer_yaw.sh start 3600` → 주행마다 20 초 손을 뗀 뒤 0.15 m/s 쯤 전진: 직진 3 m 를 위·아래에서 번갈아 2 번씩, 이어 0° 에서 꺾은 +9°·−9°, 23° 까지 더 꺾었다 돌아온 +9°·−9° 를 15 초씩(5 초 이상이면 된다) → 20 초 손을 뗀다. **여기서 시간이 있으면 `stop` 하지 말고** ⑥ (나머지)를 이어서 한다(`stop` 뒤에는 같은 기록을 이을 수 없다) → `... stop` → `... fetch`. 줄자는 **직진 두 번의 간 거리(cm)** 만 잰다 | `fetch` 가 `q0` 를 찍는다(`PROBLEM` 없음) | 지금 표(영점 0)로 간다. 직진만 해서는 영점이 나오지 않으니, 모자라면 직진보다 ±9° 네 번을 먼저 채운다 |
| ✂ | **끊어도 되는 곳 1 (약 1.5 시간). 유격과 영점이 남는다. 나머지는 다음 날 ⑧ 부터 한다** | | | | |
| ⑧ | R MT 수리 뒤 부호 확인(카메라 끄기 줄은 여기서 지우고 콘솔을 다시 켠다) | 5 | DISARM 에서 차를 손으로 1 m 앞으로 민 뒤 `.venv/bin/python -c "$P; print(S[-1]['wheel_count_left']-S[0]['wheel_count_left'], S[-1]['wheel_count_right']-S[0]['wheel_count_right'])" $R` (밀기 직전 콘솔 재시작으로 새 기록) | 두 값 모두 **양수**, 크기 비슷. 양수면 0-S2 PR 에 `measured: true` 를 같이 싣는다(0-S2 가 안 되면 이것만이라도 PR — 없으면 2 일차 운영이 거부된다). R 이 음수면 부호 PR → ② 를 새 ID 로 다시 → 0-S2(아래 주의) | 0 이거나 잡음이면 R MT 배선을 본다. 이날 못 고치면 0-S2 부터의 줄은 하지 않고 '시간이 남으면'의 0-C·⑨e 로 간다(느린 직진은 조사 다리를 쓰므로 이때는 안 된다). 2 일차는 미룬다(맨 위 주의) |
| 0-S2 | 바퀴 카운트: 바퀴를 띄우고 손으로 10 바퀴씩 | 5 + PR | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-S2` 줄 | `valid: true`, `cpr` 두 값을 총괄에 → PR·동기 | 바퀴 수를 다시 세고 한 번 더. 또 안 되면 지금 값으로 간다. 0-S8 계산이 잰 카운트를 요구하므로 0-S8 도 그 '안 되면'대로 간다. 바퀴 고장 비트가 남으면 조사가 무장되지 않으니 총괄에 알린다 |
| 0-S8 | 바퀴 반지름: 3 m 를 세 번 직진 | 10 + PR | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-S8` 줄 | `config written`, 종료 0 → PR·동기 | 주행을 한 번 더. 또 안 되면 지금 반지름(0.125 m)으로 조사까지 간다. 2 일차 정지 시험(1.5)에는 잰 값이 필요하니 **2 일차 1.1 을 시작하기 전에** 다시 재고, 값이 바뀌면 조사를 다시 한다 |
| 0-K | 바닥 kff: 듀티 상한 네 칸에서 3 초씩 직진 | 5 | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-K` 줄 | 칸마다 출발했는지를 총괄에 | 지금 값으로 간다(경고만) |
| ⑧a | 승강 감속비·부호([운영 현장 줄](2026-12-08-real-hwday-operating-lines.md) 1.0) | 10 | 무장 뒤 R1/L1 로 포크를 높이 여섯쯤에 차례로 두고 높이마다 1 초 넘게 멈춘 채 줄자 값(cm)을 적는다, R1 을 짧게 눌러 처음 움직이는 방향을 두 번 본다, 원시 0 근처를 위·아래 천천히 지난다 → Jetson: `.venv/bin/python tools/hwday/lift_ratio.py $R --pick … --tape-cm …` | 끝 0, `ok` true, `max_residual_cm` ≤ 0.5, 원시 0 통과에서 `lift_epoch` 가 늘지 않음 | R1/L1 이 범위 결함으로 막히면 건너뛰고 총괄에 알린다. 조사는 그대로 하되, 승강 값이 나중에 들어가면 조사를 다시 한다 |
| (PR 하나) | ⑥ 영점·0-K·⑧a 값을 `vehicle.yaml` 에 — **조사보다 먼저**(조사 지도가 이 값에 묶인다) | 5 (대기) | Claude 가 PR·머지 → 노트북: `bash tools/hwday/sync_main.sh && HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh` | `synced` | 못 정한 값은 빼고 나머지만 넣는다. 0-S2 의 CPR 이 5 % 넘게 다르거나 kff 가 바뀌었으면 ② 로 한 번 더 굽는다(+10 분) |
| ✂ | **끊어도 되는 곳 2 (약 2.5 시간). 차에서 잴 값은 끝. 조사(약 1 시간)는 2 일차 맨 앞에서 해도 된다** | | | | |
| 0-A | LiDAR 자리·가림 각도: 줄자(cm)와 화면 값 | 10 | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-A` 줄 | `True` 와 잰 값 | 건너뛰지 않는다(조사 지도가 이 파일에 묶인다). `near returns` 줄이 안 나오면 사람이 1 m 밖으로 나가 다시 |
| 0-0 – 0-6 | LiDAR 스캔 모드·시각 상한: 차를 손으로 좌우 30° 네 번 | 20 + PR | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-0 – 0-6` 줄 | `rx`·`shift`·`propose` 모두 `ok`, 0-6 뒤 `synced` | 한 번 더. `over_budget` 이면 출력을 총괄에 보내고 값을 받아 이어 간다 |
| 조사 | 시작 자리 T 와 표시 셋, 한 바퀴 돌고 제자리 | 15 | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 1–4 절 | `survey.jsonl.ok` 가 있다. **시작 자리 T 테이프는 떼지 않는다**(2 일차 운영이 여기서 켜진다) | [조사 시작] 부터 다시(7 분). 수동이 기본이고 자동 탐사(4b)는 하지 않는다 |
| 빌드·등록 | Jetson 에서 지도 만들고 등록(손은 안 간다) | 15 | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 「Jetson 에서 빌드」·「등록」 | `registrable: true`, 등록 `exit 0` | `fix`·`hint` 대로. 조사 기록이 있으면 빌드는 그날 밤이나 2 일차 전에 다시 해도 된다 |
| ✂ | **1 일차 끝 (약 3.5 시간). 여기까지면 2 일차를 시작할 수 있다** | | | | |

## 1 일차 — 시간이 남으면 (위에서부터)

⑥ (나머지)는 ⑥ (줄임)에 이어서, ⑤ 는 ④ 와 같은 콘솔에서, ②a·②b 는 ② 와 같은 DFU 진입에서, ①a·⓪ 은 Jetson 전원을 넣은 직후(① 앞뒤)에만 된다. 나머지는 조사 뒤에 한다.

| # | 할 일 | 분 | 명령 (한 줄) | 합격 | 안 되면 |
|---|---|---|---|---|---|
| 1.1·1.2 당기기 | **2 일차의 1.1·1.2 를 미리**(2 일차가 45 분 줄고, 그만큼이 다시 하는 여유가 된다) | 45 | 조사가 끝난 뒤 [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.1 → 1.2. 오실로스코프가 필요하다. 이미지는 (PR 하나)가 들어간 main 으로 만든다 | 2 일차 1.1·1.2 와 같다 | 2 일차에 한다. 그 뒤 보정 ID 가 바뀌거나(바퀴·승강·조향 표) 펌웨어가 바뀌면 다시 한다 |
| 느린 직진 | IMU·스캔 기록 세 번(자이로로 방향을 잡을지 정하는 자료, 기본은 끔) | 8 | 아래 「팔레트 삽입 전 준비」 4(조사 다리로 기록한다 — 조사 뒤에) | `VERDICT` 줄을 총괄에 | 건너뛴다(끈 채 운영) |
| 0-C | 카메라 장착 피치·높이(⑨e·⑨c 와 IMU 수평 기준의 선행) | 10 | [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절의 `0-C` 두 줄. 그 장은 맨 앞에 두지만 조사 지도는 이 값에 묶이지 않아 여기서 해도 된다 | `CAMERA_MOUNT_EXIT=0` → 값을 노트북으로 가져와 PR(다음 동기 전에) | `refused:` 줄을 총괄에 보내고 넘어간다. 첫 운영은 카메라 없이 되고, IMU 는 세션 우회로 간다 |
| ⑨e | 카메라 장착 맞추기(팔레트 세 자세, 약 10 분, [어디서 어디까지 재는지](2026-12-17-mount-from-pallet.md)). C(카메라로 찾는 등록)를 쓸지 정하는 줄이라 첫 운영에는 필요 없다. 바닥에 선은 긋지 않는다 | 10 | 포크 중심 간격 19.0 cm 를 확인하고 0-C 의 `camera-mount` 를 마친 뒤 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_mount_fit.sh` → 물을 때마다 팔레트를 포크 끝 앞 47 cm 쯤에 놓고(① 가운데 ② 왼쪽 끝을 2 cm 쯤 가깝게, 오른쪽 끝을 2 cm 쯤 멀게 ③ 왼쪽으로 3 cm) 네 값(mm)을 재어 `왼쪽틈 오른쪽틈 왼쪽앞 오른쪽앞` 으로 넣는다. 자를 치우고 Enter. "다시 재 보세요" 가 나오면 다시 재서 넣거나 Enter 로 그대로 간다. 합격이면 끝에 찍힌 `넣을 값` 의 `--xy`·`--yaw-deg` 로 0-C 의 `camera-mount` 를 한 번 더 친다(팔레트는 치운다). 그다음 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_mount_fit.sh check <촬영 폴더>`(저장된 장착으로 마지막 판정). **선택(사진 한 장, 2 분):** 팔레트를 포크 끝 앞 142 cm 에 놓고 `HW_DAY=<날짜> bash tools/hwday/jetson_mount_fit.sh far` — 1.75 m 에서 읽히는지만 본다 | `check` 의 마지막 줄이 `합격`(남은 옆 오차 20 mm 안, 목표 10 mm) — **C 를 시도해도 된다는 뜻이다.** C 로 등록해 처음 들어갈 때도 포크 끝이 15–30 cm 앞일 때 멈춰 틈을 재고(⑨d 의 6·7), 20 mm 안일 때 들어간다. `불합격` 이면 C 를 쓰지 않고 첫 운영은 ⑨d(카메라 없이)로 간다. `판정 못 함` 이면 못 읽은 자세와 폴더를 총괄에 보낸다 | `불합격`·`판정 못 함` 이면 C 를 쓰지 않는다. 첫 운영은 원래 ⑨d(카메라 없이)다 |
| ⑥ (나머지) | 곡선 6 번과 원 1 번(곡률 표·자이로 축척), 헛돎 3 번(따로) | 20 | 현장표 B 6·7 의 ±17°·±26° 와 원. **⑥ (줄임)의 `stop` 앞에서 이어서** 한다(따로 하면 `HW_PART` 를 주고 맞추기는 Claude 가 한다). 조사 뒤에 하면 표는 다음 조사부터 쓴다. 헛돎은 `HW_PART=spin` | `fetch` 종료 0(표 제안, `PROBLEM` 없음), 원의 `turns` 가 360° ± 3° | 지금 표를 그대로 쓴다(영점만 옮긴다) |
| ⑤ | 조향 끝 유지 0.3 확인 | 3 | 스틱 끝까지 3 s(좌·우 한 번씩) → `.venv/bin/python -c "$P; [print(r['mcu_time_us']//1000, r['duty_e4'][2]/1e4, r['current_ma'][2]) for r in S[-1500:] if abs(r['duty_e4'][2])>2000]" $R` | 끝마다 \|듀티\| ≥ 0.8 이 약 0.3 s 뒤 **0.30** 으로 내려가 유지, 전류도 준다 | 끝까지 꺾은 채 3 초 넘게 잡지 않는다. 값을 총괄에 보내고 이어 간다 |
| ③ | 배터리 전압 멀티미터 대조 | 5 | 배터리 단자에 멀티미터, 콘솔의 배터리 V 와 같은 순간에 읽는다 | 차이 ≤ 3 %. 넘으면 `config/real/battery.yaml` 의 `divider_ratio` × (멀티미터 ÷ 콘솔), `measured: true` 를 PR 로(재굽기 없음, 동기 뒤 콘솔 재시작) | 건너뛴다(화면 표시만의 문제다) |
| 감시 값 | 바퀴를 띄우고 R2 끝까지 10 초 한 번(아래 「C13 감시 값」) | 2 | 원격조종 콘솔 | 기록이 남았다 | 건너뛴다(경고만) |
| ②a | DFU 웜 리셋 무코드 시험(③b 소프트웨어 DFU 진입을 다시 정할 근거, 총괄 2026-12-10; 2026-12-13 개정) | 15 | **BOOT0 는 RESET 을 놓은 뒤에 뗀다.** 아래 「②a DFU 웜 리셋 시험」 절의 T1–T6 | T1–T6 의 dmesg 줄·값을 종이에 적어 총괄에 보낸다 — 판정은 뒤에(합격·불합격 없음) | 적지 못한 칸은 '생략' |
| ②b | 허브 굽기 준비(한 번): ROM DFU udev 규칙 설치·확인(③a, `docs/plans/2026-12-10-console-hub.md` 7.5) | 10 | Jetson `~/forklift` 에서 설치(sudo, 원격 sudo 규칙대로 총괄이 하거나 사용자가 친다): `sudo bash deploy/udev/install_dfu_rule.sh` → ② 의 전원 투입 BOOT0 로 DFU 에 들어간 동안, 굽기 **전에** 서비스 계정으로 `bash deploy/udev/check_dfu_rule.sh --dfu` → 보드를 앱으로 되돌린 뒤(전원 껐다 켜기) 보드 등록: `systemctl --user stop forklift-console && .venv/bin/python tools/console_hub.py --state-dir ~/.local/state/forklift-hub --register-board && systemctl --user start forklift-console` | 종료 0(규칙 설치·`forklift-console` 이 dialout·노드 읽기쓰기·ROM DFU 1 대·`dfu-util` 이 장치를 봄). 출력의 sysfs 이름(`1-2.3` 꼴)과 `dfu-util` 의 `path=` 가 같은 꼴인지 적어 총괄에 알린다(허브가 `-p` 를 sysfs 에서 만든다). 다르면 허브 굽기를 쓰지 않고 ② 로 굽는다. 등록은 UID·자리 JSON 을 찍고 종료 0 | 허브 굽기를 쓰지 않고 ② 로 굽는다 |
| ①a | 시계 확인(#890 뒤 첫 실차 날 한 번): timesyncd 켠 채 원격조종 5 분 | 10 | Jetson 전원을 넣은 직후(카메라는 뽑은 채): ① 의 줄에 `LEAD_NTP_SETTLE_S=0` 을 붙여 친 뒤, 원격조종을 시작하면서 Jetson 에서 `python3 -c 'import time; f=lambda: time.clock_gettime(time.CLOCK_MONOTONIC)-time.clock_gettime(time.CLOCK_MONOTONIC_RAW); s=[(time.sleep(10), f())[1] for _ in range(31)]; print(round(max(abs(b-a) for a, b in zip(s, s[1:]))/10*1e6), "ppm")'` 를 띄우고(10 s 마다 MONOTONIC−RAW 를 재 5 분 동안 가장 큰 10 s 속도 차를 방향과 상관없이 찍는다) 콘솔로 5 분 넘게 원격조종(무장·정지 반복). ⓪ 의 30 분이나 ① 의 5 분 대기 뒤에는 첫 동기의 slew 가 이미 끝나 확인이 되지 않는다(그때는 Jetson 을 재부팅하고 이 줄부터) → Jetson: `.venv/bin/python -c 'import json,sys; C=[r for r in map(json.loads, open(sys.argv[1])) if "t" not in r and "rate" in r]; print([r["rate_changed"] for r in C if "rate_changed" in r], round((C[-1]["now_ns"]-C[0]["now_ns"])/6e10, 1))' $R` | 먼저 slew 가 그 5 분 안에 있었는지 본다: 위 `python3` 줄이 찍은 값이 1000 ppm(옛 검사의 문턱 `RATE_RHO_MAX` 0.001, 12-08 밤 재현에서 첫 보정은 약 −1000 ppm) 이상일 때만 판정한다. 그보다 작으면 옛 코드도 RATE_OUT 을 내지 않았을 구간이니 판정 없이 다른 날 Jetson 재부팅 직후 다시 한다. 판정할 때: 목록에 `out_of_range` 가 없고 `verified` 가 있다, 뒤 숫자(분) ≥ 5. 통과하면 총괄에 알린다 — ① 의 5 분 대기와 아래 대체 줄을 빼는 PR 은 그 뒤 | 판정 없이 다른 날 |
| ⓪ | 자이로 편향 데움 곡선(차를 세워 30 분, 차·카메라를 쓰는 첫 일 — ①·①a 바로 뒤) | 45 | 카메라 USB 를 뽑아 1 시간 넘게 식힌 상태(밤새 뽑아 두면 됨, ①·①a 동안에도 뽑아 둔다)에서 Jetson: `systemctl --user stop forklift-console` → 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_gyro_g4.sh prep` → 카메라 USB 를 꽂고 30 초 안에 `HW_DAY=<날짜> bash tools/hwday/jetson_gyro_g4.sh static 1830` → 끝나면 `... status`(`footer written`) → `... fetch` → `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh`(콘솔을 다시 켠다) | `started pid`, 5 분쯤 뒤 `status` 의 `temperature rows` > 0, 끝에 `fetch` 가 `data/jetson_check/<날짜>/gyro_g4/static.jsonl` 저장 | 건너뛴다. 오도메트리 재생은 책상 기록의 데움 모형을 쓴다 |

## 2 일차 — 꼭 할 것 (약 3 시간)

끝은 **팔레트 하나를 집어 내려놓고 출발 자리로 돌아오기 한 번**이다. 조사 지도와 1 일차 값이 있어야 시작한다(1 일차를 ✂ 2 에서 끊었으면 0-A 부터 약 1 시간을 먼저 한다).

| # | 할 일 | 분 | 명령 (한 줄) | 합격 | 안 되면 |
|---|---|---|---|---|---|
| ① | main 맞추기 → Jetson 동기(첫 NTP 대기 5 분 동안 받침대를 준비한다). 끝나면 콘솔을 내린다 | 5 | 1 일차 ① 과 같은 줄 | 1 일차 ① 과 같다 | 1 일차 ① 과 같다 |
| 1.1 | 정지 근거 둘: 워치독 리셋, 외부 리셋 때 출력 차단(받침대, 시험 이미지 굽기 둘 20 분 포함) | 35 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.1 | ① 다음 부팅이 `IWDG`, ② 실측 45.2 ms 이하 | 같은 시험을 한 번 더. 또 안 되면 총괄에 보낸다. 이 줄이 없으면 운영이 거부되니 1.3–1.5 를 먼저 하고 돌아온다 |
| 1.2 | 최종 이미지 굽기 | 10 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.2(굽는 줄은 ②) | `VERIFY_OK`, 보정 ID 가 지금 `vehicle.yaml` 과 같다 | ② 의 DFU 순서로 다시. 이 뒤에 다시 구우면 1.1 부터 다시 본다 |
| 1.3 | 엔코더 고장 알아보기(바퀴를 띄우고 커넥터를 뽑는다) | 5 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.3 | STATE 에 `ENCODER_*` 하나 | 한 번 더. 바퀴가 멈추지 않고 이상하게 돌면 주 전원을 끊는다 |
| 1.4 | 승강 유지: 동봉 팔레트를 올려 목표 높이와 가장 불리한 높이 | 10 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.4(팔레트 하나만, 24.5 cm 행은 하지 않는다) | 줄자와 `lift_m` 차이 1 cm 안, 60 초 처짐이 한도 안 | 한 번 더. 처짐이 한도를 넘으면 값을 총괄에 보낸다(운영이 거부된다). 그동안 1.5 는 한다 |
| 1.5 | 정지 시험 처음: 받침대 다섯 가지 10 분, 바닥 네 번 20 분, 주 전원 차단·Jetson 사라짐 10 분 | 40 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.5. Jetson 재부팅은 맨 끝에 한다(다시 뜨는 동안 1.6 을 시작한다) | 바닥 정지 0.5 초·10 cm 안, 그 장의 `pass` | 그 시험만 한 번 더(약 5 분). 또 넘으면 바닥 주행을 멈추고 총괄에 보낸다 |
| 1.6 | 잰 값 쓰기와 결속 기록(Claude 가 PR, 사람은 기다리는 동안 아래 줄) | 20 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.6 의 1·2·4. 4(결속 기록)는 '마지막 확인' 뒤에 쓴다 | `synced` | 빠진 칸은 `--precheck` 가 이름을 댄다. 그 줄로 돌아간다 |
| (운영 설정) | 운영을 켜기 **전에** 한 번. 1.6 의 PR 을 기다리는 동안 포크 간격(⑨d 1)과 함께 한다 | 1.6 에 포함 | Jetson `~/.config/forklift-operating/env` 에 `OPERATING_EXTRA='--insert-depth-check observe'`(⑩ 의 기록). 터미널에서 직접 띄우면 그 인자를 명령 줄에 더한다 | 운영 화면이 떴다 | `camera:`·`camera_unopenable`·`camera_start_failed` 로 시작이 거부되면 같은 파일에 `OPERATING_IMU=none` 을 넣고(터미널이면 `--imu-device d435i --record-recognition` 대신 `--imu-device none`) 다시 켠다(첫 운영은 카메라를 쓰지 않는다. 인식 기록만 빠진다) |
| 마지막 확인 | 확정한 값 위에서 바닥 정지 두 번(0.132 m/s 통신 끊김·`DISARM`). 처음 시험을 다 되풀이하지 않는다 | 10 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.6 의 3 | 1.5 와 같은 문턱 | 한 번 더 |
| ✂ | **끊어도 되는 곳 (약 2 시간 15 분). 운영이 열린다. 보드를 다시 굽거나 설정 파일을 바꾸지 않으면 다음에 여기서부터 한다** | | | | |
| 첫 실행 카드 | 운영을 처음 켠 뒤 화면에서 누르는 것 | 5 | 차를 시작 자리에 두고 허브에서 [운용] → 포크가 빈 것을 보고 [현장 복구 완료] → [재위치 확인] → `d5_pocket`·`imu` 우회를 켠다(카메라·IMU 로 하는 확인을 이날 쓰지 않는다) | 출발 위치가 확인됐고 '우회 중' 두 개가 보인다 | 거부되면 맨 위 줄에 이유가 나온다. 시작 자리에서 10 cm·3° 넘게 벗어났으면 차를 맞춰 다시 켠다 |
| ⑨d | 포크에 끼운 자리로 팔레트 등록(첫 운영의 기본, 카메라 없이, [설명](2026-12-17-register-on-forks.md)) | 25 | 아래 「⑨d 팔레트 등록」 절의 1–7(끼워 등록 약 10 분, 틈 재기 두 번 약 15 분) | 포크 끝이 팔레트 앞 30–15 cm 일 때 멈춰 잰 틈으로 한 번 맞춘 뒤, 다시 접근해 잰 옆 어긋남이 **20 mm 안** → 첫 운반. 넘으면 한 번 더 맞추고 잰다 | 두 번 넘게 안 맞으면 잰 값을 총괄에 보낸다. 끼우지 못하면 절 끝의 '예비'로 |
| **첫 운반** | **팔레트 하나를 집어 내려놓고 출발 자리로 돌아오기 — 이날의 목표** | 15 | ⑨d 7 의 마지막 [시작]. 시작부터 끝까지 사람은 차에서 떨어져 본다 | 화면에 작업이 끝났다고 나온다. 돌아온 자리는 시작 자리에서 얼마나 벗어났는지 cm 로 적기만 한다(모의 주행에서 1–26 cm) | [정지] 뒤 화면 안내대로. 포크가 팔레트에 들어간 채 섰으면 운영 줄 맨 위 '포크 빼기가 막히면'으로 빼고, 남은 시간이 있으면 ⑨d 2 부터 한 번 더(약 35 분) |
| ✂ | **2 일차 끝 (약 3 시간)** | | | | |

## 2 일차 — 시간이 남으면 (위에서부터)

1.2a 와 `imu-level` 은 적힌 자리에서만 된다. 나머지는 첫 운반이 끝난 뒤에 한다.

| # | 할 일 | 분 | 명령 (한 줄) | 합격 | 안 되면 |
|---|---|---|---|---|---|
| ⑩ | 삽입 깊이 사진(B3, 기록만 — 차의 움직임은 바뀌지 않음, [계획](2026-12-11-real-insert-depth-observe.md)). 운영 실행이 열려야 한다(아래 "운영 실행이 열리는 데 필요한 것") | 10 | [운영 현장 줄](2026-12-08-real-hwday-operating-lines.md)의 운영 실행 줄에 `--insert-depth-check observe` 를 더한다. 허브의 "운용" 버튼으로 띄우면 Jetson `~/.config/forklift-operating/env` 에 `OPERATING_EXTRA='--insert-depth-check observe'` 를 넣는다(그 줄이 없으면 관측이 꺼진 채 돈다). 자율 삽입마다 그 전에: 뒤 차축 아래 바닥 표시, 팔레트 옆면 테이프 표시, 포크 하나에 자, 바닥에 자. 폰을 받침대에 세워 옆에서 삽입 시작부터 들어 올림까지 찍는다(멈추지 않고 바로 들어 올리므로 **포크가 오르기 직전 마지막 프레임**이 참값) | 그 프레임과 삽입 첫 프레임에서 읽은 차축 이동·포크 깊이(mm)를 실행 폴더 이름·그 실행의 몇 번째 삽입인지(1 부터)와 함께 종이에 적었다. 내린 뒤에 잰 값은 따로(`depth_after_lower`). 판정은 뒤에 `run.jsonl` 의 `insert_depth_real` 행·`insert_depth/*.npz` 로(Claude). 실행 중 `insert_depth_would_redrive`·`insert_depth_unmeasured` 경고가 떠도 진행한다 | 사진을 못 찍었으면 운반은 그대로 하고 '참값 없음'으로 적는다 |
| ⑩a | 두 번째 팔레트 이어서 나르기(총괄 2026-12-17). 운영 실행을 끄지 않고 한다 — 첫 팔레트를 내려놓고 차가 돌아온 뒤 | 15 | 콘솔에서 [정지 풀기]가 보이면 누른다 → 팔레트를 **포크 끝에서 앞면까지 2 m**, 차의 정면에 놓고 지도에서 찍는다(1.7 m 보다 가까우면 시작이 거부될 수 있다) → 내려놓을 자리를 첫 팔레트의 **옆으로, 가운데끼리 80 cm 이상** 띄워 찍는다. 첫 팔레트의 앞이나 뒤로 늘어놓지 않는다. 작업 구역 끝에서도 띄운다 → 지도에 "갈 수 있습니다"가 나온 것을 보고 [시작]. "놓은 자리를 확인하고 있습니다"는 좁은 자리에서 1 분 넘게 걸릴 수 있다. 막힌다고 나오거나 너무 오래 걸리면 더 띄워 다시 찍는다 | 두 번째 팔레트를 내려놓고 돌아와 작업이 끝났다고 나왔다. 두 팔레트 사이 거리와 [시작]부터 출발까지 걸린 시간을 적었다. 근거(모의): HIL 에서 옆 80 cm 로 두 개를 이어서 나름(ws1 29703). 뒤로 80 cm(틈 20 cm)는 길이 없고, 구역 끝에서 1.2 m 인 자리는 길 찾기에 약 2 분 반이 걸렸다(노트북). 거부는 1.0 m 에서 35 자세 가운데 14, 1.7 m 부터 0(옆 ±5 cm·방향 ±2°, 노트북) | 팔레트와 내려놓을 자리를 더 띄워 다시 찍는다. 그래도 안 되면 첫 팔레트 운반까지로 마친다 |
| 지도에서 고르기 | 끼우지 않고 지도에서 팔레트를 찍어 나르기 | 20 | ⑨d 의 「예비」 | ⑩a 와 같다 | 끼워 등록하는 ⑨d 로 돌아간다 |
| 높이 고르기 | 받침 위 팔레트 집기 | — | #983 이 들어간 뒤 채운다. 1.4 의 24.5 cm 행과 1.4a 를 1.4 때 같이 해 두어야 한다 | — | 바닥 팔레트만 한다 |
| 반복 주행 | 배치를 바꿔 A–D 를 한 번씩 | 60 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 2 | 한 번마다 완료 여부와 시간을 적는다 | 안 된 배치는 적고 다음 배치로 |
| 카메라로 등록(C) | ⑨e 가 합격일 때만 | 20 | ⑨d 절의 끝 문단 | 멈춰 잰 틈 20 mm 안 | ⑨d 로 돌아간다 |
| 1.2a | 펌웨어 보호 다섯만 남았는지 | 5 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.2a. 하려면 1.2 바로 뒤 | 승강 꺼짐이 보이고 바퀴·조향이 답한다 | 건너뛴다(운영 판정이 읽지 않는다) |
| 1.7 | 원격조종 루프 주기 기록 | 5 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 1.7 | 수치를 총괄에 | 건너뛴다 |
| `imu-level` | IMU 수평 기준(0-C 를 했을 때만) | 3 | [운영 줄](2026-12-08-real-hwday-operating-lines.md) 4 절. **1.6 앞에서만** 한다(뒤에 하면 결속 기록이 깨진다) | 종료 0 | 건너뛴다(세션 `imu` 우회로 운영) |

## 차를 안 쓰는 때·오프라인

⑨–⑨c 는 Jetson 만 쓴다(콘솔을 내린다). PR 을 기다리는 동안 해도 된다. ⑦·⑪·⑫ 는 Claude 가 기록으로 한다.

| # | 할 일 | 분 | 명령 (한 줄) | 합격 | 안 되면 |
|---|---|---|---|---|---|
| ⑨ | Jetson GPU 측정 | 15 | 노트북: `HW_DAY=<날짜> LEAD_STEPS=4 bash tools/hwday/jetson_lead_morning.sh && HW_DAY=<날짜> bash tools/hwday/jetson_gpu_count.sh` | 표 4 행 `PASS`, `jetson_gpu_count` 종료 0(끝에 콘솔을 스스로 다시 켠다) | 다른 때 다시 |
| ⑨a | A2 거리별 빔 잡음(차에 단 채, 홀 벽까지 먼 거리 포함, 헛돎 감시의 잡음 가정 확인, 총괄 2026-12-10) | 10 | 차를 홀 가운데 세워 두고 Jetson: `systemctl --user stop forklift-console forklift-scan`(이 스크립트는 7a-3 캡처와 달리 스캔 서비스를 멈추지 않는다 — 켜 둔 채면 서비스와 같은 A2 를 연다) → 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_a2m12.sh 1` → Jetson: `systemctl --user start forklift-scan` → 노트북: `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` → 결과(`data/a2m12_check/2026-11-17_jetson/run_<시각>/`)를 총괄에 | 1 분 기록이 끝났다(분석은 뒤에, 합격·불합격 없음). 책상 기록(11-17·12-07)은 5 m 넘는 빔이 거의 없어 먼 거리 몫을 채운다 | `forklift-scan` 이 다시 켜졌는지만 보고 넘어간다 |
| ⑨b | Jetson 계산 시간(삽입 깊이 검사, SLAM 창 0.5/0.8 매핑 비용; 차는 서 있으면 되고 하루 끝도 됨, [계획](2026-12-11-jetson-compute-cost.md)) | 20 | 노트북, 전날: `HW_DAY=<날짜> bash tools/hwday/jetson_compute_cost.sh prep` (ws1 접속) → 당일: `bash tools/hwday/sync_main.sh && HW_DAY=<날짜> bash tools/hwday/jetson_compute_cost.sh run` (콘솔 허브를 잠시 끄고 끝에 스스로 다시 켠다). 운영 현장 줄 1.7 의 1 단계와 같은 명령이다 — 한 번만 친다 | 종료 0, `DONE` 과 결과 폴더(`bench.json`·`table.json`)를 총괄에 보냈다(성능 합격·불합격 없음). `DIFFERENT SCANS` 가 나오면 그 줄도 같이 | 다른 때 다시(운영을 막지 않는다) |
| ⑨c | (선택) 비스듬한 팔레트 관측 두 장(총괄 2026-12-17, 0-C 뒤). 실촬영에 비스듬한 앞면이 하나도 없다([찾는 폭 비교](../validation/2026-12-17-pallet-pick-range.md)) | 5 | 동봉 팔레트를 45.5 cm 면 가운데가 렌즈에서 1.60 m 되게 놓고 약 20° 돌린다(바닥 테이프와 각도기, 눈대중이면 된다) → Jetson: `systemctl --user stop forklift-console; cd ~/forklift && OUT=~/recog_runs/oblique_$(date +%Y%m%d_%H%M) && PYTHONPATH=src .venv/bin/python tools/capture_d435i_noise.py --out $OUT/cap --cells config/real/bundled_pallet_oblique_cells.yaml --distance-method tape --color --mount-from config/real/depth.yaml --profile 640x480 --fps 15 --frames 30 --warmup-s 60; echo "OUT=$OUT CAPTURE_EXIT=$?"; systemctl --user start forklift-console` — 첫 물음에 Enter, 팔레트를 약 40° 로 돌리고 둘째 물음에 Enter | `CAPTURE_EXIT=0`, 두 칸(`toy_1p60m_yaw20_640`·`toy_1p60m_yaw40_640`)이 저장됐다. 실제 돌린 각과 `OUT=` 경로를 적는다(판정은 뒤에, 합격·불합격 없음). `camera-mount`(조사 0-C)를 마친 뒤에 한다 | 건너뛴다 |
| ⑦ | 조향 최대 속도 기록 추출 | — | Jetson: `.venv/bin/python tools/steer_rate_from_records.py ~/teleop_runs/teleop_<날짜 YYYYMMDD>_*` | `PREMISE S1 HOLDS`. `DOES NOT HOLD` 면 출력 값을 총괄에(`steering_rate_rad_s` 올리는 PR), `NO VERDICT` 면 끝까지 꺾는 주행을 더 한다 | `steering_rate_rad_s` 는 지금 값 |
| ⑪ | 미지 칸 정지 빈도 세기(기록만, 첫 자율 운반 뒤, Claude) | — | 자율 운반 실행 폴더를 노트북으로 가져와 `run.jsonl` 에서 단계별 `tick.reason` 의 `hold:unknown` 틱, `motion_hold` 의 `questions[decided_by]`(검사 갈래·방향·막은 칸), 스캔별 `inside_free.verdict` 를 같은 시각으로 맞춰 센다 | 단계별 `hold:unknown` 틱 수·비율과 막은 칸이 차체 경계인지를 총괄에 보냈다(판정은 뒤에). 이날은 4b 가 없으므로 `inside_free.verdict` 는 모두 off 다 | 다음 운반 기록으로 |
| ⑫ | 계획 시간(기록만, 첫 자율 운반 뒤, Claude). 옆 팔레트를 돌아가는 길을 찾는 동안 차가 선다 | — | 같은 `run.jsonl` 에서 `plan_wait` 로 이어진 구간의 길이·단계를 뽑고, 임무 결과의 `stop_replans`·`blocked_replans` 줄에서 `second_try_s`(10 s 안에 시간이 모자라 60 s 까지 늘려 다시 찾음)와 답까지 걸린 시간을 본다 | 단계별 가장 긴 계획 대기, `second_try_s` 가 있는 줄의 수와 그 결과를 총괄에 보냈다. 비교: 모의 주행의 귀환 우회 22.5 s(ws1), 노트북 17 s, 세 배 느리게 흉내 내면 31 s([계획](2026-12-17-standing-detour-second-try.md)) | 다음 운반 기록으로 |

## 뒤에 들어올 것 (자리만 — 그 PR 이 main 에 들어간 뒤 맞춘다)

| 무엇 | 고칠 자리 |
|---|---|
| 「먼저 후진하고 들어가기」(#985) | ⑨d 7, 「팔레트 삽입 전 준비」 6(팔레트 거리와 차 뒤 빈 자리), ⑩a 의 2 m |
| 보상 유지, 안 잰 유격의 예비값 0.045 | ④·④a 의 '안 되면', 「팔레트 삽입 전 준비」 1 |
| 계획의 조향 여유와 Jetson 계획 시간 | ⑨b, ⑫ |
| 집는 높이를 화면에서 고르기(#983) | ⑨d 1, ⑩a |

## ②a DFU 웜 리셋 시험 (2026-12-13 개정)

> **누르는 순서: BOOT0 를 누른다 → RESET 을 약 1 s 눌렀다 놓는다 → 0.5 s 뒤에 BOOT0 를 뗀다. BOOT0 를 RESET 보다 먼저 떼면 앱으로 부팅한다.**

BOOT0 는 리셋 해제 뒤 SYSCLK 넷째 상승 에지에 읽힌다(RM0433 Rev 9 p.138). 시험 내내 Jetson 에서
`sudo dmesg -w | grep -iE 'usb|0483|dfu'` 를 띄워 두고, 보이는 줄을 그대로 적는다. 합격·불합격은 없다.

| 시험 | 하는 일 | 적을 것·읽는 법 |
|---|---|---|
| T1 대조 | ②·②b 와 같은 DFU 진입 안에서: BOOT0 누른 채 전원 투입 → `0483:df11` 확인 → 위 순서로 RESET(BOOT0 는 계속 누른 채) | dmesg 에 disconnect 뒤 `0483:df11` 이 **새로** 열거되는가. `lsusb` 에 계속 보이기만 하는 것은 판정이 아니다. 새로 열거되면 리셋 경로·Jetson 은 정상이고 의심은 앱이 남긴 상태로 간다. 안 되면 '앱 실행이 필수 조건' 가설이 내려가고 Jetson·리셋 경로 쪽이다 |
| T2 Jetson | 앱이 돌던 상태(보드 전원 켜짐)에서 위 순서로 누른다 | 아래 dmesg 판정 칸 |
| T3 노트북 | 같은 누름을 USB-C 를 노트북에 꽂고(노트북 `sudo dmesg -w`) | 같은 판정 칸. T2 와 다르면 Jetson 요인 |
| T4 ROM ID·REV_ID | ST-LINK 가 있으면 `STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r16 0x1FF1E7FE 1 -r32 0x5C001000 1` | ROM ID 의 부트로더 버전 바이트(0x90·0x91·0x92 …)와 REV_ID = DBGMCU_IDC[31:16](0x1003 rev Y/W, 0x2001 X, 0x2003 V). ST-LINK 가 없으면 '생략' |
| T5 스코프 | NRST 해제에 맞춰 PB0·PB15·PB11 파형. 스코프가 없으면 '생략' 이라 적는다(멀티미터는 오래 이어지는 low 만 잡는다) | 예상 PB0 low, PB15·PB11 high. PB15·PB11 이 low 면 그 시각과 함께 적는다 |
| T6 (옛 ⓒ) | T1 의 DFU 동안 멀티미터로 PB10·PA6 전압과 전원 공급기 전류 | 값만 적는다(ROM 이 이 핀을 다시 잡는 상태) |

T2·T3 dmesg 판정 칸:

| 보이는 것 | 뜻 |
|---|---|
| 아무 이벤트 없음 | 호스트가 새 USB 연결을 보지 못했다 |
| `-71`·`-110`·`device descriptor read` 오류 | 열거 중 통신 실패 |
| `forklift-mcu` 가 다시 나옴 | 앱으로 부팅했다(BOOT0 를 일찍 뗐다 — 순서를 다시) |
| `0483:df11` 이 나왔다가 사라짐 | DFU 열거 뒤 끊김 |
| `0483:df11` 이 새로 열거됨 | DFU 정상 |

- **POR 대조 주의**: '전원 투입' 비교를 다시 할 때 USB VBUS 가 WeAct D10 을 거쳐 보드 5 V 를 살릴 수 있다. 주전원만 껐다면 MCU 3.3 V 가
  실제로 0 V 근처까지 내려갔는지 멀티미터로 보고 적는다. 안 내려갔으면 그 시험은 POR 이 아니다.
- T1 에서 DFU 가 다시 나오지 않으면 ② 굽기 전에 BOOT0 를 누른 채 전원을 껐다 켜 DFU 에 다시 들어간다.
- 후보 순위(2026-12-13, Codex 검토 반영): 호스트·USB 재열거 → 누르는 순서 → PB15·PB11 low(ROM V9.1·V9.2 는 PB15 GND 때 USB 예외가
  없다) → CRS-SOF(REV_ID 0x1003 일 때만) → ROM 이 다른 인터페이스에 붙음(보드에 0x7F·I2C 주소·SPI 동기를 보낼 구동원이 없어 낮다).
  근거는 AN2606 Rev 71 표 145–146(pp.342–349), RM0433 Rev 9 pp.138·308, ES0392 Rev 16 §2.2.3(p.12), DRV8244-Q1 SLVSG24C pp.14·42·48,
  메인보드 회로도 V1.0 1·2 쪽이다.

## ⑨d 팔레트 등록 (첫 운영의 기본, 총괄 2026-12-17)

**전제:** 삽입 끝까지 위치를 보정하는 변경이 들어간 main 이어야 한다. 버튼 아래에 "들어가는 동안 위치 보정이 꺼져 있습니다" 경고가
보이면 삽입하지 말고 총괄에 알린다. 조향 유격 보상도 켜져 있어야 한다.

1. **운영을 켜기 전에** 포크 중심 간격을 잰다. 19.0 cm 가 아니면 19.0 cm 로 맞춘다(다른 간격으로 쓸 때만 `config/real/vehicle.yaml` 의
   `fork_spacing.m` 을 고친다. 켠 뒤에 고치면 그 실행에는 안 들어간다). 차를 **조사 때의 시작 자리**에 조향을 곧게 해서 세우고 운영 화면을 켠 뒤 차 위치를 확인한다. 운영은 이 자리에서만 켜진다(10 cm,
   3° 안). 무장하지 않는다. 첫 운영이면 `d5_pocket`·`imu` 우회도 켠다(2 일차 '첫 실행 카드'). 팔레트는 시작 자리의 **포크 끝에서 앞면까지 2 m 쯤** 되게 곧장 앞에, 45.5 cm 면이 차를
   보게 둔다(2 m 면 옆 5 cm·2° 어긋나도 물러서지 않고 곧장 앞으로 간다. 좁으면 1.3 m 까지 되고, 그때는 앞뒤로 오갈 수 있다).
   이 차의 첫 운영 실행이면 "포크가 비어 있는지 보세요"가 먼저 나온다(복구 기록이 아직 없어서이고 고장이 아니다). **차를 밀기 전에**, 포크가
   빈 채로 [현장 복구 완료] → [재위치 확인]까지 누른다. 재위치를 확인하기 전에는 3 의 등록이 거부된다. 차를 이미 밀었어도
   같은 순서로 누르되, [우회: 시작 자세로 선언]은 누르지 않는다(차를 시작 자리에 있는 것으로 친다).
2. 바퀴가 곧게 놓였는지 보고, 차를 손으로 곧게 밀어 포크를 팔레트에 끼운다(모터가 꺼진 상태에서 손으로 밀린다 — 사용자 확인
   2026-12-17). 포크마다 좌우 틈을 같게 맞추고, 포크가 들어간 깊이를 줄자로 잰다(팔레트 앞면 → 포크 끝, cm).
3. 5 초쯤 건드리지 않고 깊이를 넣은 뒤 「포크에 끼운 팔레트를 여기로 등록」을 누른다. "바뀌는 중이었습니다"가 나오면 몇 초 뒤 다시
   누른다. 바닥에 **팔레트 앞면 모서리 두 곳을 테이프로 표시**한다.
4. 차를 손으로 곧게 뒤로 밀어 시작 자리 쯤까지 뺀다. 정확히 돌아올 필요는 없다: 시작 자리 10 cm 조건은 **운영 화면을 켤 때만** 걸리고,
   그 뒤의 [시작]에서는 경고("출발점에서 …벗어남")만 나온다.
5. 팔레트가 테이프에 그대로 있는지 본다. 끌려 움직였으면 **테이프에 다시 맞춰 놓는다**(다시 등록하지 않는다).
6. 틈 재서 맞추기([설명](2026-12-17-gap-correction.md)): 내려놓을 자리를 지도에서 찍고 [시작]을 누른다. **포크 끝이 팔레트 앞 30–15 cm 일 때
   [정지]** 를 누른다. 곧은 자를 왼쪽 포크의 왼쪽 옆면에 대고 앞면까지 이어 포켓 바깥 벽까지의 **왼쪽 틈**(mm)을, 오른쪽 포크의 오른쪽
   옆면으로 **오른쪽 틈**을 잰다(벽 밖이면 음수). 가운데면 양쪽이 46 mm 쯤이다. 화면의 "포크 중심 간격 … cm 기준" 이 실제와 다르면
   앞면까지 거리 두 칸은 비운다(방향 계산에만 쓰는 값이다). 두 값을 넣으면 화면이 옆 어긋남을 보인다. 「잰 틈만큼 팔레트 옮기기」를 누른다(30 mm 넘게
   옮기면 경고만 나온다 — 잰 값을 한 번 본다).
7. 판정: **"팔레트를 … mm 옮겼습니다" 를 본 뒤에** 차를 손으로 곧게 뒤로 밀어 포크 끝이 팔레트에서 2 m 쯤(시작 자리 쯤) 떨어지게 한다. 바닥 테이프는 필요 없다.
   [정지 풀기] → [시작]으로 다시 접근해 같은 자리에서 [정지]하고 두 틈을 잰다. **옆 어긋남 20 mm 안이면** 값을 옮기지 말고 다시 뒤로 밀어
   [정지 풀기] → [시작]해 삽입까지 간다. ⑩ 의 사진을 이 삽입에서 찍으려면 그 [시작] 앞에 자·테이프·휴대폰을 놓는다(없어도 된다). 넘으면 한 번 더 옮기고 7 을 되풀이한다. 두 번 넘게 안 맞으면 총괄에 알린다.
   뒤로 밀지 않고 [시작]하면 "팔레트가 너무 가까워 시작하지 못했습니다" 가 나온다. 「후진해서 맞추기」가 main 에 들어간 뒤에는 차가 스스로
   0.8–1.1 m 물러났다가 들어온다(차 뒤 1.3 m 를 비운다).
   멈춘 뒤 **화면에 [현장 복구 완료]가 보이면**(잰 거리와 상관없이, 대개 10 cm 안에서 멈췄을 때) 프로그램은 포켓에 들어간
   것으로 본다: 포크를 뺀 뒤 [현장 복구 완료] → [정지 풀기] → [재위치 확인]을 하고, 등록이 지워졌으므로 2 부터 다시 한다.

**예비(끼우지 못할 때).** 팔레트를 지도에서 눈대중으로 찍어 놓고(차 앞 곧장, 2 m) 6·7 로 맞춘다. 이때는 포크 끝 둘에서 앞면까지의 거리(선택
칸 둘)도 **반드시** 넣어 방향과 앞뒤 자리까지 고친다(비우면 눈대중의 앞뒤 오차가 삽입 깊이에 그대로 남는다). 화면의 포크 중심 간격이 실제와
다르면 비우지 말고, 간격을 맞추거나 설정을 고쳐 운영을 다시 켠 뒤 잰다. 30 mm 경고는 그대로 지나간다. 원격조종으로 바꿔 빼지 않는다 — 운영을 다시 켜려면 시작 자리로 돌아와야 한다.

카메라로 찾는 등록(C)은 ⑨e 가 합격일 때만 시도하고, 처음 들어갈 때 6·7 처럼 멈춰 잰 틈이 20 mm 안일 때 들어간다.

## 줄마다 짧은 주의

- ⓪ 은 ①·①a 바로 뒤, 카메라를 쓰는 다른 일보다 먼저 한다. 콘솔(허브)은 Jetson 부팅 때 스스로 켜지고, 카메라가 꽂힌 채
  켜진 콘솔은 D435i 를 잡아 `imu_record` 가 카메라를 열지 못한다. 그래서 `static` 전에 콘솔을 내리고 `fetch` 뒤에 다시 켠다
  (첫 NTP 동기에서 30 분 넘게 지나 5 분 대기는 바로 지나간다). `prep` 은 노트북 체크아웃을 그대로 Jetson 에 복사하므로 ① 의
  `sync_main.sh` 뒤에 친다. 30 분 동안 차·포크·카메라를 건드리지 않고
  차에 기대지도 않는다(노트북 쪽 일만 한다). 데움 모양이 측정 대상이라 차가운 카메라로 시작한다. 꽂은 시각을 적어 둔다. 오도메트리 재생의 데움
  모형(책상 기록 y 축 A = +0.0318 °/s, τ = 451 s, 온도 없음)을 차에 단 카메라의 실측으로 바꾸는 근거다. 10 분(약 1.3τ)으로는 A·τ 맞춤이 약하고 도구의
  최소가 30 분(약 4τ)이라 30 분으로 잡았다. 시간이 남으면 60 분(`static`)이 낫다.
- ① `jetson_sync` 는 Jetson 의 `~/forklift` 를 덮는다. Jetson 에서 손으로 고친 값이 있으면 main 에 먼저 머지한다. 3 행
  (`console_mode.sh teleop`)은 동기한 트리에서 허브 유닛과 세 시작 스크립트(`~/.config/forklift-*/`)를 다시 설치한다. 동기한 날에는
  빼지 않는다(빼면 허브는 새 코드로 돌지만 시작 스크립트는 옛 것으로 남는다, 예: #921 의 `CONSOLE_HUB_WEB_ROOT`). Jetson 전원을 다시
  넣을 때마다 `LEAD_STEPS=7` 줄을 다시 친다(동기하지 않았으면 재설치는 필요 없다). 이 줄이 첫 NTP 동기 뒤 5 분을 기다려 RATE_OUT 을 피한다. `timedatectl set-ntp false` 는
  쓰지 않는다(시계가 1970 으로 돌아간다).
- ①a #890(2026-12-10)부터 원격조종 링크는 지연·속도를 CLOCK_MONOTONIC_RAW 로 잰다. 그래서 NTP slew 로는 RATE_OUT 이 나지 않아야
  한다. 다만 실차에서는 아직 확인하지 않았다. 확인 전까지 ① 의 5 분 대기와 아래 대체 줄은 예비로 남긴다. ①a 는 slew 가 실제로 일어나는 첫 동기 직후에
  돌려야 의미가 있다. `LEAD_NTP_SETTLE_S=0` 이 그 대기를 끈다. 그래서 ①a 를 하는 날의 순서는 Jetson 전원(카메라 뽑은 채) → ①
  (`LEAD_NTP_SETTLE_S=0`) → ①a → ⓪ 이다(2026-12-12 모의 점검: ⓪ 을 먼저 하면 첫 동기가 30 분 넘게 지나 slew 를 볼 수 없다). ①a 에서 RATE_OUT 이 나면 아래 대체 줄대로 하고 기록 `$R` 을 총괄에
  보낸다. 자율 주행 경로는 아직 MCU 시계 속도를 따로 검사하지 않는다(후속 PR). 이 확인은 원격조종 콘솔에만 해당한다.
- ① **그래도 RATE_OUT 이 뜨면(대체 줄):** Jetson 에서 `sudo systemctl stop systemd-timesyncd` → 노트북에서 다시
  `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh`. 시계는 이미 맞춰진 상태이고 그날만 멈춘다(재부팅하면
  원래대로 돌아온다). 12-08 밤에는 5 분을 기다리고 켰는데도 약 10 분 뒤 다음 NTP poll 의 slew 로 RATE_OUT 이 다시 났다(무장 대기
  `clock_rate`). 사용자 승인으로 이렇게 멈춘 뒤로는 다시 나지 않았다. 근본 수정(링크 시각을 CLOCK_MONOTONIC_RAW 로,
  [계획](2026-12-08-host-clock-monotonic-raw.md))은 #890 으로 main 에 들어갔다. 실차 확인은 ①a.
- ② `$BIN` 은 총괄이 main 에서 만든 bin(`arm-none-eabi-objcopy -O binary`)이다. `0xbb39fbea` 는 main `1b2564359` 의 `vehicle.yaml`
  보정 ID(`bb39fbeab1747893`) 앞 32 비트다(main `fea65d600` 에서도 같다, 2026-12-12 확인). `vehicle.yaml` 이 바뀌면 값도 바뀐다 — 노트북에서
  `PYTHONPATH=src python -c "from pathlib import Path; from forklift_core.plant.real_vehicle import load_real_vehicle as L; print(L(Path('config/real/vehicle.yaml')).calibration_id[:8])"`.
- ②·②a T1·T6·②b 확인은 **한 번의 DFU 진입**에서 한다: ②b 규칙 설치 → 전원 투입 BOOT0 → ②b `check_dfu_rule.sh --dfu`·②a T6
  측정 → ②a T1(BOOT0 를 누른 채 RESET, DFU 재열거 확인) → ② 굽기·대조·leave → 전원 껐다 켜기 → ②b 보드 등록. 표 순서대로 ② 를 먼저 끝내면 ②b 를 위해 DFU 에 다시 들어가야 한다.
- ④ 의 계산(Claude): 적은 시각의 KTH q 에서 ⑥ 의 영점 `q0` 를 빼 방향별 반유격 `half_up`·`half_down` 과 오차 `e_up`·`e_down` 을 낸다
  ([유격 보상](2026-12-12-real-play-compensation.md) D1). 그래서 ④ 의 값은 ⑥ (줄임)까지 해야 나온다.
- ④a 의 최종 판정(Claude): ④ 의 유격을 `--floor-play-rad` 로, ⑥ 의 줄자 확인값을 `--distance-scale` 로 넣어 다시 돌린 결과가 종료 0 이고
  `crossing.verdict` 가 `crossed` 일 때만 쓴다. 보상 항목은 `python tools/play_compensation_entry.py --half-up … --half-down … --e-up … --e-down …
  --full-play-upper … --learn unloaded_forward=data/jetson_check/<날짜>/steer_yaw-play/learn.json --record … --lead "lead <날짜>"
  --source hwday_<날짜>_row4_row4a` 로 만든다. 학습 반유격이 ④ 의 값과 오차 안인 조건만 들어가고 나머지는 꺼진 채 경고한다. `e` 가 약 0.010 rad 를
  넘으면(정착 뒤 허용 폭 5 mrad 를 더해 0.015) 실행 조립이 외곽 여유로 거부한다. 크게 다르면 보상을 켜지 않는다. 총괄 동의 뒤 `vehicle.yaml` PR 이고,
  보정 ID 에 들지 않으므로 조사 뒤에 머지해도 된다(결속 기록 1.6 보다는 먼저). 후진 조건은 같은 순서를 후진으로 `HW_PART=playr`(약 10 분, 선택), 적재
  두 조건은 이날 하지 않는다(같은 계획 4b).
- ⑥ (줄임)은 영점만 정한다. 맞추기는 두 접근(위·아래) 각각에서 곡률 부호가 양쪽 다 있어야 영점을 내므로, 직진만으로는 `no q0` 로 끝나고 ±9° 네 번이
  꼭 필요하다(`steer_yaw.fit`; 합성 자료로 확인 2026-12-17: 직진만이면 없음, ±9° 네 번을 더하면 열 번을 다 한 것과 같은 영점). 이때 나온 제안 표는
  9° 밖을 이어 그은 것이라 쓰지 않고, 지금 표의 영점만 옮긴다. 표를 바꾸려면 ⑥ (나머지)가 있어야 한다.
- ⑥ 은 카메라를 IMU 에 쓰므로 영상 콘솔은 끈다(현장표 0 단계). ⑦ 은 ④–⑥ 뒤 그날 기록 전체로 한 번 친다.
- ⑤ 끝 유지 값(0.8 넘게 0.3 s → 0.3, 5 mrad 움직이면 풀림)은 운영 이미지에만 있다. 시운전 이미지에서는 나오지 않는다.
- ⑧a 값은 0-K 와 같은 PR 로 조사 전에 머지하고, 굽기는 최종 굽기에서 한다. 막혔을 때의 벤치 이미지 경로(1.0 의 '막히면')는 굽기가 두 번 더 들어 이날은
  하지 않는다. ⑧a 는 L2a(다회전 `lift_m`·승강 PI)가 켜질 네 값 중 셋(`turns_per_m`·`count_sign`·`duty_sign`)과 `travel_m` 을 정한다. 넷이 다 `measured: true` 여야 켜지고, 승강 높이 기능과 4b 의 높이 환산(`counts_per_m`)이 이 값을 쓴다. 보정 ID 를 바꾸므로 ⑧ 처럼 조사보다 먼저 한다. 켜진 이미지에서는 원점이 MCU 전원을 넣을 때의 포크 높이라 **포크를 바닥까지 내린 뒤 전원을 넣는다**.
- **4b(차체 안 칸 FREE 승인)는 이날 하지 않는다**(총괄 2026-12-12). 승인 게이트는 `counts_per_m`·`reading_error_m`·`lift_speed_bound_mps` 가 모두 있어야 켜지는데(`inside_free_gate.py` 199·214), 뒤의 둘은 행 3b 의 값이고 3b 를 잴 벤치 이미지 `kth_burst`(승강 다회전 L1b)가 main 에 없다. null 로 승인하면 층 파일만 바뀌고 게이트는 꺼진 채다. 그래서 이날 귀환이 차체 경계의 미지 칸으로 서면 이미 정한 원격조종 보조 귀환으로 마친다. 4b 를 할 날의 선행 조건과 위치: 3b 와 ⑧a 가 측정됐고, **최종 굽기·S5 뒤, 운영 현장 줄 1.6 결속 기록 직전**에 하며, 그 뒤 운영 실행까지 보드를 재부팅하지 않는다 — 승인이 `obstacle_layer_real.yaml`(stop_files 해시)을 고쳐 `s5_safety`·`stop_model`·`jetson_load` 결속을 깨고, 승인은 `boot_id` 에 묶여 재부팅(전원·재굽기·배터리 교체) 뒤에는 꺼지기 때문이다. 다시 승인하면 층 해시가 또 바뀌어 세 결속을 다시 쓴다.
- **⑥ 의 영점·표도 보정 ID 를 바꾼다.** 보정 ID 는 `vehicle.yaml` 의 `steering_map`(각도·곡률 표), `lift`, `wheel_count_sign`,
  `wheel_radius`, `wheel_counts`, 기본값과 다른 kff 를 해시한다(`real_vehicle.py` `resolved_values`). 그래서 ⑥ 의 값·⑧a 도
  조사 0 절의 S2·S8·kff 처럼 **조사 전에** 머지한다(조사 지도가 그 ID 에 묶인다). S2 → S8 → kff 는 조사 현장 한 장의 순서대로
  하나씩 머지한다(S8 계산이 S2 를 넣은 `vehicle.yaml` 의 해시를 대조한다). ⑧a 는 S2 뒤에 하고, ⑥ 값·⑧a 는 kff 와
  PR 하나로 낸다. ⑧ 이 양수면 0-S2 PR 에 같이 싣고, R 부호를 바꿀 때만 0-S2 앞의 따로 된 PR·굽기다. 텔레옵·조사는 보드 ID 를 대조하지 않으므로 굽기는 최종 굽기(운영 현장 줄 1.2)로 미뤄도
  되지만, S2 의 CPR 이 5 % 넘게 다르거나 kff 의 `duty_per_rad_s` 가 바뀌었으면 폐루프 조사 주행 전에 한 번 더 굽는다(⑧ 의
  R 부호 굽기는 0-S2 앞에서 이미 했다).
- **`vehicle.yaml` 의 모든 수정은 운영 현장 줄 1.6 의 결속 기록보다 먼저 끝낸다.** `vehicle.yaml` 은 `stop_files` 다섯 파일의
  하나라, ④a 의 `play_compensation` PR 이나 ⑦ 의 `steering_rate_rad_s` PR 이 그 뒤에 들어가면 `s5_safety`·`stop_model`·
  `jetson_load` 를 다시 쓴다(보정 ID 는 바뀌지 않는다: `steering_control` 은 ID 에 들지 않는다).
- ⑧ 은 R MT 가 고쳐진 뒤에만 한다. 양수면 `wheel_count_sign.right` 의 `value: 1` 은 두고 provenance 를 `measured: true`(출처 `hwday_<날짜>_row8`)로
  고친다(재굽기 없음, C12 가 연다). 음수면 `right: {value: -1, provenance: {…, measured: true}}` 로 고치고 다시 굽는다. 부호를 바꾸면 보정 ID 가 바뀌어 조사 지도 묶음도 다시 만들어야 하고, 옛 부호로 구운 보드에서는
  0-S2 의 손 돌리기가 `direction_mismatch` 로 실패한다. 그래서 조사 0 절의 0-S2 보다 먼저 한다.

## 두 날로 나눔 (총괄 2026-12-12, 날짜는 사용자가 정한다)

⑩·⑪ 은 자율 운반이 있어야 하고, 운영 실행은 C2·C3·C11·C13 이 채워져야 열린다(`real_preconditions.py` `operating_preconditions`, 운영 현장 줄 1 절).

| 묶음 | 손이 가는 시간(추정) |
|---|---|
| 1 일차 앞부분(① – ⑥ (줄임)) | 약 92 분 |
| 바퀴·승강(⑧ – PR 하나) | 약 40 분 + PR 대기 |
| 조사(0-A – 등록) | 약 60 분 + PR 대기 |
| PR·동기 대기 네 번(0-S2, 0-S8, 값 하나로, 0-6) | 약 20 분 |
| **1 일차 '꼭 할 것'** | **약 210 분(3.5 시간)** |
| 시간이 남으면(모두) | 약 125–150 분 |
| **2 일차 '꼭 할 것'** | **약 180 분(3 시간)**, 다시 하는 여유는 들어 있지 않다 |
| 2 일차 시간이 남으면(모두) | 약 140 분 |
| 차 안 쓰는 때 | 약 50–90 분 |

**2 일차의 옛 245 분에 들어 있던 것(2026-12-12 셈).** 1.1 35(시험 이미지 굽기 둘 포함), 1.2·1.2a 15, 1.3 5, 1.4 20(팔레트 둘), 1.5 40, 1.6 20, 최종 S5 30, 1.7 5,
`imu-level` 3, 운영 실행 A–D × 팔레트 둘 70. 합 243. **안 되면 다시 하는 여유는 0 분이었고, 되풀이 주행이 약 70 분이었다.** 지금 '꼭 할 것'에도 여유는 없다.
흔히 다시 할 것을 한 번씩 더 하면 약 35 분이다: 바닥 정지 5, 승강 5, 틈 재기 7–10, 첫 운반 15. 그만큼을 얻으려면 1 일차에 1.1·1.2 를 당긴다(45 분).

C14(운영 현장 줄 3 절, 약 20 분)는 재생 IMU 상한 PR 뒤에만 2 일차에 더한다.

**C13 감시 값(watch `current`·`wheel`).** 재는 줄이 없다. 사용자 방침(2026-12-05: 정확도·품질 미달은 경고와 기록 뒤 진행)과
총괄 결정(2026-12-12)에 따라 둘의 `measured: false` 는 운영 시작 **경고**다(`NOMINAL_WARN`, `precondition:C13:watch:current|wheel:unmeasured`
가 `operating_warnings` 에 나온다). 감시 자체(3.8 A·0.05 m/s 등 멈추는 보호)는 적힌 값으로 그대로 켜져 있다. 예외 줄·결정 ID 는
필요 없다. 값은 아래 기록으로 Claude 가 제안하고 총괄이 정한다.

**(선택) 1 일차 끝 감시 값 기록(손작업 0–5 분).** 그날 원격조종 기록(⑥·0-S8·⑧a 의 `~/teleop_runs`)에 채널별 `current_ma`
와 바퀴 목표·실측 속도가 이미 있다. 더 할 손작업은 필요하면 바퀴를 띄우고 R2 끝까지 10 초 한 번(무부하 최대 전류·속도)뿐이다.
값과 규칙(정상 주행 최대 대비 여유)은 Claude 가 그 기록으로 제안하고 총괄이 정한다. 정해지면 `safety_watch.yaml` 을 1.6 전에
고친다(`stop_files` 라 결속 전에).

### 팔레트 삽입 전 준비 (2 일차 운영 실행 앞, 총괄 2026-12-17)

모의 주행에서 조향 유격(반폭 0.0585 rad)을 보상하지 않은 차는 자기가 똑바르다고 믿은 채 포크 끝이 17 cm 어긋나게 들어갔다. 유격 값을
정확히 넣으면 0.8 cm, 실제보다 작게(0.045) 넣으면 3.5 cm 였다(번들 팔레트의 여유는 한쪽 4.5 cm).

1. **④·④a·⑥ (줄임)을 1 일차 맨 앞에 둔 까닭이다.** 값을 `vehicle.yaml` `steering_control.play_compensation` 에 넣고 시작한다. 재지 못했거나 값이
   이상하면 넣지 않은 채 진행한다 — 막지 않는다. 그때는 '삽입 끝까지 보정'(아래 2)이 켜져 있는지 꼭 본다.
2. **삽입 끝까지 SLAM 보정을 받는다**(`--insert-follow-slam`, 기본 켜짐, 포켓 확인 D5 를 우회할 때만,
   [계획](2026-12-17-insert-follow-slam.md)). 포크가 여유를 벗어나거나 위치가 튀면 스스로 선다. 화면이 '물러난 뒤 [시작]'이라고 하면 포크가
   아직 밖이고, '사람이 포크를 빼 주세요'라고 하면 안이다.
3. **팔레트 놓기**: 포크 간격을 재어 19.0 cm 로 맞춘다(0.5 cm 넘게 다르면 다시, ⑨d 1 에서 한 번). 포크는 **45.5 cm 쪽 면**으로 들어간다. 29.5 cm 쪽 면은 쓰지
   않는다(다리 간격이 12.0 cm 라 포크가 들어가지 않는다).
4. **느린 직진 기록**(1 일차 '시간이 남으면', 약 8 분). 스캔은 조사 다리로만 남으므로 조사 4-1 의 명령을 이름은 `slow` 로 바꾸고 끝에 `--camera off` 를 붙여 띄운다(원격조종 콘솔에는
   [조사 시작]이 없다). Jetson 두 번째 터미널: `cd ~/forklift && PYTHONPATH=src .venv/bin/python tools/imu_record.py --out ~/slow_<날짜>.jsonl --seconds 600`. [조사 시작] →
   20 초 가만히 → 0.06 m/s(팔레트 접근 속도)로 1.5 m 직진 → 20 초 가만히를 3 번 → [조사 끝]. 표시 단추는 누르지 않고 빌드·등록도 하지 않는다. 그동안 주변 사람과 물건은
   움직이지 않는다. 두 파일을 노트북으로 가져와 판정한다(Claude): `PYTHONPATH=src python docs/validation/2026-12-17-insert-drift/moving_slam.py <survey.jsonl> <slow_….jsonl>` 의 끝줄 `VERDICT` 를 총괄에 보낸다.
   방향을 자이로로 잡을지는 2 일차 운영 전에 이 줄로 정한다(기준은 [계획](2026-12-17-insert-follow-slam.md) 2 절, 기본은 끔).
5. **운영 실행의 시간 한도**: 지도에서 찍기(#959)가 들어간 main 은 생략해도 1 시간이다. 그보다 옛 트리로 돌리면 팔레트를 놓고 찍는 시간까지
   합쳐 약 22 분에 끝나 귀환 도중에 끊길 수 있으니, Jetson `~/.config/forklift-operating/env` 의 `OPERATING_EXTRA` 에 `--duration-s 3600` 을 더한다.

6. **시작 자리**: 출발점 뒤축에서 팔레트 중심까지 4.0 m. 자리가 안 나오면 3.6 m 이상. 손으로 놓은 오차는 옆 7 cm·방향 3° 안.
7. **바퀴 엔코더 끊김 세기(1 일차 원격조종 기록, 차 없이).** 보드가 바퀴 값을 한도보다 오래 못 읽으면 위치를 잃고 작업이 끝난다(모의 주행에서는
   모형 프로세스가 55 ms 멈춰 한 번 났다). 실차에서 얼마나 나는지 Jetson 에서 센다:
   `.venv/bin/python -c "$P; g=['ENCODER_GAP' in r['fault_flags'] for r in S]; d=[b['mcu_time_us']-a['mcu_time_us'] for a,b in zip(S,S[1:]) if a['boot_id']==b['boot_id']]; print('ENCODER_GAP', sum(b and not a for a,b in zip([False]+g,g)), '번, STATE 사이 최대', max(d)/1000, 'ms,', round(sum(d)/6e7,1), '분')" $R`
   0 번이 정상이다. 한 번이라도 나면 줄 전체를 총괄에 보낸다. 엔코더를 읽은 간격 자체는 기록에 없어, 최대값은 보드가 STATE 를 보낸 간격이다.
8. **화면이 끊겼을 때**: 차는 선 채로 최대 10 초 동안 구동 허가가 켜져 있다. 그동안 차에 손대지 않는다. 급하면 주 전원을 끊는다(이 차에는 따로 된 비상정지가 없다).
9. **걸리는 시간**: 팔레트 하나에 13–15 분으로 잡는다(모의 주행 760·910 초, 그중 귀환이 약 6 분). 귀환이 느린 것은 고장이 아니다. 배터리는 시작 전에
   충전하고, 팔레트 사이에 콘솔의 배터리 V 를 적는다.

### 운영 실행이 열리는 데 필요한 것 (main `fea65d600` 설정으로 `operating_preconditions` 를 돌린 거부 16 개; 그중 watch `current`·`wheel` 둘은 2026-12-12 부터 경고라 지금은 14 개)

| 거부 | 채우는 줄 |
|---|---|
| C1 `board:no_state`·`no_usb_product`·`no_usb_serial` | 보드를 붙이면 사라진다 |
| C5 `lidar:first_beam_err_s`·`basis`·`applies_to` | 조사 0 절 0-1–0-6(7a-3) |
| C2 `s5_safety`·`iwdg_evidence` | 운영 현장 줄 1.1·1.5·1.6 |
| C3 `fault_detection` | 1.3 |
| C11 `lift` | 1.4 — 처음 한 번, 대표 팔레트로(사용자 결정 2026-12-12). 기록이 없으면 거부, 시험한 팔레트(`test_pallet`)와 이번 운반 팔레트가 다르면 거부 대신 C11 경고(두 팔레트 이름이 콘솔에 나온다) |
| C13 `stop_model`, layer `latency_s`·`decel_mps2` | 1.5·1.6 |
| C12 `vehicle:wheel_count_sign.right` | ⑧ — R MT 수리가 선행이다. 안 되면 2 일차 운영 실행 불가(맨 위 주의) |

이 밖에 운영 ARM·제출은 C7(`imu:unqualified`, `imu.yaml` 지연 상한 미측정)에 걸린다. 운영 현장 줄 4 절대로 세션 `imu` 우회를
쓰거나 적격 IMU 근거가 있어야 운반이 돈다. 우회로 돌면 IMU 가 루프에 들어가지 않아 ⑩ 의 깊이 판정은 `unmeasured`(`tilt_unknown`)로 남는다 — 그날 ⑩ 은 사진·자 기록과 원자료 수집까지이고, 판정은 적격 IMU 뒤에 한다.

## 근거

- ⓪ [자이로 G4 측정](2026-12-02-gyro-g4-measurement.md) 1–5 절, [오도메트리 계획](2026-12-09-real-odometry-imu-lidar.md)(재생의 데움 모형)
- ① [조사 현장 한 장](2026-12-03-real-survey-field-sheet.md) 0 절, `tools/hwday/jetson_lead_morning.sh` 7 단계(#861)
- ② [주말 벤치 인계](2026-11-27-weekend-bench-handoff.md) 5.3, 조립 상태 굽기(사용자 2026-12-08)
- ③ [배터리 전압](2026-12-08-battery-voltage.md) 5 절
- ④ [조향 유격·yaw 계획](2026-12-09-steering-backlash-and-yaw.md) ①
- ⑤ #874(끝 정지 유지), 같은 계획 0 절
- ⑥ [조향 yaw 현장표](2026-12-09-steering-yaw-field-sheet.md), #880
- ⑦ `tools/steer_rate_from_records.py`(#869, 전제 S1)
- ⑧ `config/real/vehicle.yaml` `wheel_count_sign`(#873)
- ⑨ [GPU RANSAC 세기](2026-12-09-gpu-ransac-count.md) 5 절, `tools/hwday/jetson_gpu.sh`
- ⑧a [운영 현장 줄](2026-12-08-real-hwday-operating-lines.md) 1.0, [L2a 계획](2026-12-08-lift-l2a-multiturn-control.md)
- ⑩ [B3 삽입 깊이 관측](2026-12-11-real-insert-depth-observe.md) 1·3 절, `tools/insert_depth_rerun.py`
- ⑪·4b 조사: HIL 보존 기록 4판에서 내부 FREE 를 끈 두 판만 운반 3.9–4.3 %·귀환 6.9–10.2 % 의 틱이 `hold:unknown`(대부분 후진 정지 원호, 막은 칸은 차체 경계), 켠 두 판은 0(실차-인식 조사, 총괄 2026-12-12)
