# 다음 실차 날 순서표 (한 장, 2026-12-09)

흩어진 절차를 그날 치는 순서대로 모았다. 줄마다 명령 한 줄과 합격 기준만 쓴다. 자세한 근거는 끝의 링크에 있다. 이 장은
[조사 현장 한 장](2026-12-03-real-survey-field-sheet.md)·[운영 현장 줄](2026-12-08-real-hwday-operating-lines.md)을 대신하지
않는다 — 조사·등록·운영 판정 칸은 그 두 장대로 한다.

- **노트북** 줄은 메인 체크아웃(`data/hwday/` 가 있는 곳)에서, **Jetson** 줄은 `cd ~/forklift` 뒤에 친다.
- `<날짜>` 는 `YYYY-MM-DD`. Jetson 셸의 첫 줄은 `export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 이다.
- 텔레옵 기록은 Jetson 의 최신 세션이다: `R=$(ls -t ~/teleop_runs/*/teleop.jsonl | head -1)`.
- 아래 Python 한 줄에서 `S` 는 그 기록의 STATE 행이다:
  `P='import json,sys; S=[r for r in map(json.loads, open(sys.argv[1])) if r.get("t")=="state"]'`.

| # | 할 일 | 명령 (한 줄) | 합격 |
|---|---|---|---|
| ⓪ | 자이로 편향 데움 곡선(차를 세워 30 분, 하루 첫 일) | 카메라 USB 를 뽑아 1 시간 넘게 식힌 상태(밤새 뽑아 두면 됨)에서 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_gyro_g4.sh prep` → 카메라 USB 를 꽂고 30 초 안에 `HW_DAY=<날짜> bash tools/hwday/jetson_gyro_g4.sh static 1830` → 끝나면 `... status`(`footer written`) → `... fetch` | `started pid`, 5 분쯤 뒤 `status` 의 `temperature rows` > 0, 끝에 `fetch` 가 `data/jetson_check/<날짜>/gyro_g4/static.jsonl` 저장 |
| ① | main 맞추기 → Jetson 동기 → 콘솔 재시작 | 노트북: `bash tools/hwday/sync_main.sh && HW_DAY=<날짜> bash tools/hwday/jetson_sync.sh; HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` | `jetson_sync` 가 `synced`(덤퍼만 없는 `NOT SYNCED: dumper` 는 진행), 표 7 행 `PASS` |
| ①a | 시계 확인(#890 뒤 첫 실차 날 한 번): timesyncd 켠 채 원격조종 5 분 | Jetson 전원을 넣은 직후, 5 분 대기 없이 노트북: `HW_DAY=<날짜> LEAD_NTP_SETTLE_S=0 LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` → 콘솔로 5 분 넘게 원격조종(무장·정지 반복) → Jetson: `.venv/bin/python -c 'import json,sys; C=[r for r in map(json.loads, open(sys.argv[1])) if "t" not in r and "rate" in r]; print([r["rate_changed"] for r in C if "rate_changed" in r], round((C[-1]["now_ns"]-C[0]["now_ns"])/6e10, 1))' $R` | 목록에 `out_of_range` 가 없고 `verified` 가 있다, 뒤 숫자(분) ≥ 5. 통과하면 총괄에 알린다 — ① 의 5 분 대기와 아래 대체 줄을 빼는 PR 은 그 뒤 |
| ② | main 펌웨어 굽기(조립 상태) → 보정 ID 확인 | Jetson(전원 넣을 때 BOOT0): `sudo dfu-util -a 0 -s 0x08000000 -D $BIN && sudo dfu-util -a 0 -s 0x08000000:$(stat -c %s $BIN) -U rb.bin && cmp $BIN rb.bin && echo VERIFY_OK && sudo dfu-util -a 0 -s 0x08000000:4:leave -U lv.bin` → 콘솔 무장 한 번 뒤 `.venv/bin/python -c "$P; print(hex(S[-1]['vehicle_calibration']))" $R` | `VERIFY_OK`(leave 종료 74 는 정상), **`0xbb39fbea`** |
| ③ | 배터리 전압 멀티미터 대조 | 배터리 단자에 멀티미터, 콘솔의 배터리 V 와 같은 순간에 읽는다 | 차이 ≤ 3 %. 넘으면 `config/real/battery.yaml` 의 `divider_ratio` × (멀티미터 ÷ 콘솔), `measured: true` 를 PR 로(재굽기 없음, 동기 뒤 콘솔 재시작) |
| ④ | 조향 유격 바닥 측정(약 20 분) | DEGRADE 콘솔, 속도 0. 기동 듀티 좌·우 3 번, 30 cm 자로 유격 3 번, ±0.4 꺾고 STOP 뒤 2 s 되돌아옴 좌·우 3 번 | 9 묶음의 값과 시각을 종이에 적었다(판정은 뒤에 기록으로) |
| ⑤ | 조향 끝 유지 0.3 확인 | 스틱 끝까지 3 s(좌·우 한 번씩) → `.venv/bin/python -c "$P; [print(r['mcu_time_us']//1000, r['duty_e4'][2]/1e4, r['current_ma'][2]) for r in S[-1500:] if abs(r['duty_e4'][2])>2000]" $R` | 끝마다 \|듀티\| ≥ 0.8 이 약 0.3 s 뒤 **0.30** 으로 내려가 유지, 전류도 준다 |
| ⑥ | 조향 yaw 현장표 | 노트북: `HW_DAY=<날짜> bash tools/hwday/jetson_steer_yaw.sh check` → [현장표](2026-12-09-steering-yaw-field-sheet.md) 대로 직진 6·호 10·원 1, 헛돎 3 은 `HW_PART=spin` 따로 | `fetch` 가 종료 0(q₀·표 제안, `PROBLEM` 없음), 원의 `turns` 가 360° ± 3°(약 1 %, 이 장의 눈대중) 안 — 벗어나면 값을 총괄에 |
| ⑦ | 조향 최대 속도 기록 추출 | Jetson: `.venv/bin/python tools/steer_rate_from_records.py ~/teleop_runs/teleop_<날짜 YYYYMMDD>_*` | `PREMISE S1 HOLDS`. `DOES NOT HOLD` 면 출력 값을 총괄에(`steering_rate_rad_s` 올리는 PR), `NO VERDICT` 면 끝까지 꺾는 주행을 더 한다 |
| ⑧ | R MT 수리 뒤 부호 확인 | DISARM 에서 차를 손으로 1 m 앞으로 민 뒤 `.venv/bin/python -c "$P; print(S[-1]['wheel_count_left']-S[0]['wheel_count_left'], S[-1]['wheel_count_right']-S[0]['wheel_count_right'])" $R` (밀기 직전 콘솔 재시작으로 새 기록) | 두 값 모두 **양수**, 크기 비슷. R 이 음수면 `vehicle.yaml` `wheel_count_sign.right: -1`(`measured: true`) PR → 재굽기 → ② 를 새 ID 로 다시. R 이 0·잡음이면 수리 미완 |
| ⑨ | Jetson GPU 측정 | 노트북: `HW_DAY=<날짜> LEAD_STEPS=4 bash tools/hwday/jetson_lead_morning.sh && HW_DAY=<날짜> bash tools/hwday/jetson_gpu_count.sh` | 표 4 행 `PASS`, `jetson_gpu_count` 종료 0(끝에 콘솔을 스스로 다시 켠다) |
| ⑩ | 삽입 깊이 LiDAR 기록(약 5 분, 조사가 끝난 뒤) | Jetson: 조사 줄(현장 한 장 4-1)과 같은 다리를 버릴 뿌리로 띄운다 — `mkdir -p ~/insert_check && S=$(.venv/bin/python tools/scan_service.py --print-scan-dir) && systemctl --user stop forklift-teleop-console && PYTHONPATH=src .venv/bin/python tools/teleop_bridge.py --device /dev/forklift-mcu --bundle-root ~/insert_check --survey ins_<날짜> --site-record <조사의 현장 기록> --survey-socket $S/scan_sdk.sock --scan-socket $S/scan.sock` → [조사 시작] → 바닥 팔레트 앞 약 1 m 에서 포크를 맞추고 천천히 가 포크 끝이 앞면 직전에서 멈춘다(2 초) → 줄자로 **포크 끝–앞면** → 천천히 끝까지 넣고 멈춘다(2 초) → 줄자로 **넣은 깊이** → [조사 끝] → Ctrl-C, `systemctl --user start forklift-teleop-console` | 다리가 첫 줄에 낸 `.../ins_<날짜>_s<n>/survey.jsonl` 과 `.ok` 가 있고, 조사 카드의 스캔 수가 두 멈춤 동안에도 늘었다(`.ok` 는 스캔 0 장이어도 생긴다), 줄자 두 값과 두 멈춤의 시각을 적었다 |

## 줄마다 짧은 주의

- ⓪ 은 ① 보다 먼저 한다. ① 이 켜는 콘솔이 D435i 를 잡으면 `imu_record` 가 카메라를 열지 못한다. 30 분 동안 차·포크·카메라를 건드리지 않고
  차에 기대지도 않는다(노트북 쪽 일만 한다). 데움 모양이 측정 대상이라 차가운 카메라로 시작한다. 꽂은 시각을 적어 둔다. 오도메트리 재생의 데움
  모형(책상 기록 y 축 A = +0.0318 °/s, τ = 451 s, 온도 없음)을 차에 단 카메라의 실측으로 바꾸는 근거다. 10 분(약 1.3τ)으로는 A·τ 맞춤이 약하고 도구의
  최소가 30 분(약 4τ)이라 30 분으로 잡았다. 시간이 남으면 60 분(`static`)이 낫다.
- ① `jetson_sync` 는 Jetson 의 `~/forklift` 를 덮는다. Jetson 에서 손으로 고친 값이 있으면 main 에 먼저 머지한다. Jetson 전원을 다시
  넣을 때마다 `LEAD_STEPS=7` 줄을 다시 친다. 이 줄이 첫 NTP 동기 뒤 5 분을 기다려 RATE_OUT 을 피한다. `timedatectl set-ntp false` 는
  쓰지 않는다(시계가 1970 으로 돌아간다).
- ①a #890(2026-12-10)부터 원격조종 링크는 지연·속도를 CLOCK_MONOTONIC_RAW 로 잰다. 그래서 NTP slew 로는 RATE_OUT 이 나지 않아야
  한다. 다만 실차에서는 아직 확인하지 않았다. 확인 전까지 ① 의 5 분 대기와 아래 대체 줄은 예비로 남긴다. ①a 는 slew 가 실제로 일어나는 첫 동기 직후에
  돌려야 의미가 있다. `LEAD_NTP_SETTLE_S=0` 이 그 대기를 끈다. ①a 에서 RATE_OUT 이 나면 아래 대체 줄대로 하고 기록 `$R` 을 총괄에
  보낸다. 자율 주행 경로는 아직 MCU 시계 속도를 따로 검사하지 않는다(후속 PR). 이 확인은 원격조종 콘솔에만 해당한다.
- ① **그래도 RATE_OUT 이 뜨면(대체 줄):** Jetson 에서 `sudo systemctl stop systemd-timesyncd` → 노트북에서 다시
  `HW_DAY=<날짜> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh`. 시계는 이미 맞춰진 상태이고 그날만 멈춘다(재부팅하면
  원래대로 돌아온다). 12-08 밤에는 5 분을 기다리고 켰는데도 약 10 분 뒤 다음 NTP poll 의 slew 로 RATE_OUT 이 다시 났다(무장 대기
  `clock_rate`). 사용자 승인으로 이렇게 멈춘 뒤로는 다시 나지 않았다. 근본 수정(링크 시각을 CLOCK_MONOTONIC_RAW 로,
  [계획](2026-12-08-host-clock-monotonic-raw.md))은 #890 으로 main 에 들어갔다. 실차 확인은 ①a.
- ② `$BIN` 은 총괄이 main 에서 만든 bin(`arm-none-eabi-objcopy -O binary`)이다. `0xbb39fbea` 는 main `1b2564359` 의 `vehicle.yaml`
  보정 ID(`bb39fbeab1747893`) 앞 32 비트다. `vehicle.yaml` 이 바뀌면 값도 바뀐다 — 노트북에서
  `PYTHONPATH=src python -c "from pathlib import Path; from forklift_core.plant.real_vehicle import load_real_vehicle as L; print(L(Path('config/real/vehicle.yaml')).calibration_id[:8])"`.
- ④·⑤·⑥ 은 같은 콘솔 세션에서 해도 된다. ⑥ 은 카메라를 IMU 에 쓰므로 영상 콘솔은 끈다(현장표 0 단계). ⑦ 은 ④–⑥ 이 끝난 뒤
  그날 기록 전체로 한 번 친다.
- ⑤ 끝 유지 값(0.8 넘게 0.3 s → 0.3, 5 mrad 움직이면 풀림)은 운영 이미지에만 있다. 시운전 이미지에서는 나오지 않는다.
- ⑧ 은 R MT 가 고쳐진 뒤에만 한다. 부호를 바꾸면 보정 ID 가 바뀌어 조사 지도 묶음도 다시 만들어야 한다. 그래서 가능하면 조사보다
  먼저 한다.
- ⑩ 은 조사(현장 한 장 4)를 등록할 묶음 뿌리가 아닌 `~/insert_check` 에 쓴다 — 운영 묶음에 섞이지 않는다. 표시 단추(M1–M3)는
  누르지 않는다(빌드하지 않는 기록이다). 두 멈춤 사이의 LiDAR 스캔 둘을 맞춘 이동이 줄자의 합(포크 끝–앞면 + 넣은 깊이)과 몇 mm 차이인지가
  [삽입 깊이 확인 계획](2026-12-10-insert-depth-lidar-check.md) A 단계의 실차 값이다(시뮬에서는 3 mm 이내).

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
- ⑩ [삽입 깊이 확인 계획](2026-12-10-insert-depth-lidar-check.md) A 단계, 조사 다리(현장 한 장 4)
