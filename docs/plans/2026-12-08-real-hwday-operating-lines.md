# 실차 하드웨어 날 현장 줄 — 거부 칸 채우기, 등록 → 운영, C14, imu-level (2026-12-08)

[조사 현장 한 장](2026-12-03-real-survey-field-sheet.md)(0 절·조사·빌드·등록)의 다음 장이다. 그날 명령을 이 순서대로 친다. 각
칸의 판정 기준과 근거는 [S10 선행 조건 채우는 순서](2026-11-27-s10-precondition-fill-order.md)에 있고, 이 장은 그 표를 그날의
명령 줄로 옮긴 것이다. 하드웨어 날 모의 점검(2026-12-08) 1·2·9·21 번의 후속이다.

> **포크 빼기가 막히면(맨 위 줄, 총괄 2026-12-08).** 내일은 [포크 빼기] 버튼이 없다(항목 7 #845 는 머지 전). 콘솔에
> "포크 빼기 경로가 막혔습니다 · 현장 복구 절차로 마칩니다"가 뜨면 ① 운영 실행이 끝나기를 기다린다(끝나지 않으면 콘솔 STOP.
> 손 줄로 띄웠으면 그다음 Ctrl-C, 허브면 ② 의 모드 전환이 실행까지 끝낸다). 삽입 기록은 열린 채로 남는다. ② 허브의 [운용]으로 띄웠으면 허브에서
> **[원격조종]을 누르고** 원격조종 화면이 뜬 것을 본다(허브가 이미 떠 있어 아래 `start` 는 아무것도 하지 않는다). 손 줄로 띄웠으면
> `systemctl --user start forklift-console`. 열린 기록 경고가 떠도 그대로 쓴다.
> ③ 포크가 바닥 높이인지 보고, L2 로 천천히 곧게 후진해 포크 끝이 팔레트에서 완전히 나올 때까지 뺀다(조향은 가운데, 팔레트가
> 따라 끌리면 멈추고 손으로 잡는다). ④ 손 줄이면
> `systemctl --user stop forklift-console`(허브면 그대로 둔다). ⑤ 운영 실행을 다시 띄우면(허브면 [운용]) 열린 기록에서
> 현장 복구가 복원된다. DISARM 상태에서 콘솔의 [현장 복구 #N 완료]를 눌러 기록을 닫고 다음 실행으로 간다.

- 기준: main `5c87446d`. 사용자 결정(2026-12-08)에 따라 실행 전 점검은 측정·기록 칸(C5 `scan_load`·`scan_coverage`,
  C9, C10, C12 `wheel_feedforward`, C14, `firmware_build` 기록 쪽)을 **경고**로 연다. 이 변경은 콘솔-실차자율의 항목 1 PR 이
  넣는다. 거부로 남는 칸은 C2(S5 정지 시험·IWDG)·C3·C13(정지 모델·예산·감시)·C11 보드 상한 넷이다. 1 절이 그 넷을 그날
  채우는 순서다.
- Jetson 줄은 `cd ~/forklift` 에서 친다. 셸마다 첫 줄로 `export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 을 친다. 제어 루프가 있는
  프로세스는 BLAS 스레드가 1 이어야 하기 때문이다(점검 10 번, `2026-12-07-read-frame-speed.md` 8 절). 서비스 환경 파일
  (`~/.config/forklift-teleop/env`)은 손으로 띄운 줄에는 적용되지 않는다.
- `SLAM_BUNDLE_ROOT` 는 조사 현장 한 장의 "Jetson 셸마다 첫 줄"로 정한다.
- **이 장의 손작업은 텔레옵 서비스를 내린 채로 한다.** 앞 장의 조사가 끝에서 `forklift-console` 을 다시 켜므로, 시작 전에
  `systemctl --user stop forklift-console` 을 치고 이 장이 끝나면 `systemctl --user start forklift-console` 로 되돌린다.
  서비스가 MCU 와 카메라를 쥐고 있으면 `bringup`·사전 점검·운영 실행·관측이 장치 잠금에, `imu-level` 이 카메라 잠금에 걸린다.
  스캔 서비스(`forklift-scan`)는 관측과 운영에 필요하므로 켜 둔다. 예외는 콘솔이 있어야 하는 칸이다. 1.2a 의 일반 ARM 확인,
  1.4 의 승강 높이 맞추기, 1.5 받침대의 콘솔 STOP·게임패드 놓음 시험, 1.7 의 원격조종에서만 콘솔을 켜고, 끝나면 다시 내려 MCU 를
  넘긴 뒤 다음 보드 줄을 친다(예: 1.2a 뒤 1.3 의 `bringup` 전에 `systemctl --user stop forklift-console`).
- 보드 줄의 `D` 는 실행마다 새 폴더다: `D=~/hwday/<이름>_$(date +%H%M%S) && mkdir -p $D`.

## 0. 설정 파일을 먼저 확정하고, 결속 항목은 맨 끝에 쓴다

`s5_safety`·`stop_model`·`jetson_load` 는 정지 설정 다섯 파일의 sha256(`stop_files`)에 묶인다. 다섯 파일은
`obstacle_layer_real.yaml`·`obstacle_layer.yaml`·`obstacle_odometry_age_team_spec.json`·`vehicle.yaml`·`safety_watch.yaml` 이다
(`real_preconditions.py` 73·315–318). 그래서 아래 **파일 수정이 모두 끝난 뒤에** 세 항목을 기록하고, C14 실행도 그 확정본
위에서 한다. 하나라도 그 뒤에 바뀌면 세 항목을 다시 쓴다.

| 바꾸는 파일 | 무엇이 바꾸나 |
|---|---|
| `vehicle.yaml` | S2·S8 바퀴, 바닥 kff(조사 앞, 총괄 2026-12-08), 승강 예비 측정(1.0, 선택, 조사 앞) |
| `lidar.yaml` | S7 장착, 7a-3 (`stop_model`·`scan_load`·`scan_coverage` 와 조사 결속도 바뀐다) |
| `safety_watch.yaml` | **imu-level**(4 절), watch `current`(S3)·`wheel`(S8) |
| `obstacle_layer_real.yaml` | layer `latency_s`·`decel_mps2`(S5) |
| `obstacle_layer.yaml` | `latency_budget`(S5) |

`station/invalidation.py` 의 무효 경고는 lidar·vehicle·watch·depth 만 본다. 두 층 파일은 경고 없이 결속을 깨므로 직접 챙긴다.

## 1. 거부로 남는 칸 — 그날 채우는 순서

순서는 C2 IWDG(시험 이미지, 최종 굽기 **전**) → 최종 이미지 굽기 → C3 → C11 → 초기 S5(C13 값을 정함) → C13 파일 수정 → 최종 S5
재확인 → 결속 항목 기록이다. 보드 줄은 MCU 가 붙은 Jetson 에서 치고, 장치는 `/dev/forklift-mcu` 다.

### 1.0 승강 감속비·부호 예비 측정 — S2 뒤, 조사 앞 (약 10 분, 총괄 2026-12-08; 2026-12-12 '선택'에서 다음 날 할 일로)

- 왜: 승강 KTH 는 모터축이라 bc0f97f8 의 `STATE lift_m`(한 바퀴 안의 각도)은 감긴다. L2a(`2026-12-08-lift-l2a-multiturn-control.md`)
  는 `vehicle.yaml` `lift` 의 `turns_per_m`·`count_sign`·`duty_sign`·`travel_m` 이 **모두** `measured: true` 일 때만
  다회전 `lift_m`·승강 PI 를 켠다. 하나라도 아니면 승강은 bc0f97f8 그대로다. 승강 높이 기능과 4b 의 높이 환산이 이 값을 쓰므로 다음 날 한다(총괄
  2026-12-12). 아래 '막히면'의 벤치 이미지 경로는 굽기가 두 번 더 들어 선택으로 남고, 그 경로로 가야 하면 그날은 건너뛰고
  1.4 는 지금 글대로 한다. L2a 가 머지된 main 으로 굽는 이미지에만 효과가 있다.
- 언제: 조사 현장 한 장 0 절의 **0-S2 측정 뒤, 조사 전**. `lift` 절은 보정 ID 에 들어가고 조사 지도는 그 ID 에 묶인다
  (`station/invalidation.py` 58–64). 조사 뒤에 바꾸면 조사를 다시 해야 한다. 값은 0-S2 기입 PR 이나 0-K kff PR 에 같이 싣는다.
- 재기: bc0f97f8, 0-S2 뒤 텔레옵 콘솔 서비스를 다시 켜서 새 세션 기록(`~/teleop_runs/teleop_<날짜>_<pid>/teleop.jsonl`,
  `lift_count` 가 남는다)을 쓴다. 무장한 뒤 R1/L1 로 포크를 0·5·10·15·20·24.5 cm 정도에 차례로 둔다. 높이마다 **1 초 넘게
  멈춘 채** 줄자 값을 순서대로 적는다. 서로 다른 높이 **셋 이상**이 있어야 도구가 값을 낸다.
  - bc0f97f8 의 `lift_m` 은 모터축 한 바퀴 안의 각도라, 쓸 수 있는 범위가 센서 약 0.41 바퀴뿐이다. 그래서 R1/L1 이 줄자 높이에
    못 미쳐 멈추거나 승강 범위 결함이 날 수 있다. 그렇게 멈춘 곳은 위 끝이 아니다.
  - **막히면(총괄 2026-12-08): 손으로 돌리지 않는다.** 같은 보드에 벤치 이미지(`FW_BUILD=commission FW_MOTOR_OUTPUT=1
    FW_BENCH=1`, 빌드·굽기는 `2026-11-27-weekend-bench-handoff.md` 5.1·5.3, 굽기는 총괄)를 굽고 벤치 콘솔
    (`deploy/jetson/console_mode.sh bench`)에서 H 축 `duty` 펄스(`lift_range` 우회)로 포크를 조금씩 올린다. 펄스마다 실행이
    끝나 0.5 초 넘게 멈춘 뒤 줄자 값을 적는다. 벤치 이미지도 `STATE.lift_count`(L1a 누적)를 보내고, 벤치 콘솔은 실행마다
    `<runs-root>/<mode>_H_<시각>/run.jsonl` 에 STATE 행을 남긴다. 계산은 그 파일들을 **실행 순서대로** 준다
    (`lift_ratio.py <run1> <run2> … --rest-s 0.5 --pick … --tape-cm …`). 실행 사이 MCU 를 껐다 켜면 boot 가 바뀌어 마지막
    boot 만 읽히므로 한 전원 안에서 잰다. 펄스가 빨라 `lift_epoch` 가 바뀌면 고른 구간이 거부되니 듀티를 낮춰 다시 잰다.
    `duty_sign` 은 이 경로가 더 깨끗하다: 멈춘 포크에 **양의 펄스**를 줬을 때 오르면 +1, 내려가면 −1(눈, 두 번). 측정이 끝나면
    다음 굽기(L2a 이미지, 1.2)로 운영 이미지에 돌아간다.
  - `duty_sign`(눈): 포크가 멈춘 상태에서 R1 을 짧게(0.5–1 초) 누를 때 포크가 **처음 움직이는 방향**을 본다. bc0f97f8 은 R1
    에서 양의 듀티를 내므로 처음에 오르면 `duty_sign` +1, 내려가면 −1 이다(한 바퀴 안 각도의 부호가 반대면 그 뒤 계속 밀려
    범위 결함이 날 수 있다 — 처음 방향만 본다). 두 번 보고 적는다. 범위 결함이 나면 승강 각이 범위 안으로 돌아왔을 때만
    CLEAR·재무장이 된다(범위 밖이면 `SENSOR_INVALID` 로 거부). 계속 범위 밖이면 위 벤치 이미지 경로로 넘어간다.
- 계산(Jetson): 먼저 `.venv/bin/python tools/hwday/lift_ratio.py <기록>` 로 멈춘 구간 목록(번호·시각·카운트)을 본다. 줄자를 적은
  순서와 맞는 번호를 골라 `.venv/bin/python tools/hwday/lift_ratio.py <기록> --pick 0,1,2,3,4,5 --tape-cm 0,5,10,15,20,24.5`
  를 친다(서로 다른 구간 셋 이상). 통과 기준은 끝이 0 이고 JSON 의 `ok` 가 true, `max_residual_cm` ≤ 0.5 인 것이다.
  도구의 `duty_sign` 은 눈으로 본 값의 대조다. 출력이 꺼진(|듀티| ≤ 1 %) 채 0.3 초 넘게 멈춘 포크에서 한 방향 구동으로
  3 mm 넘게 오른 것이 둘 이상이고 모두 같을 때만 나오고(`powered_rises`), 아니면 `null` 이다. 값이 나왔는데 눈과 다르면
  `duty_sign` 을 적지 않는다(`measured: false`). 고른 구간 사이에 카운트 상실(`lift_epoch`
  변화)이 있으면 도구가 `lift_epoch_changed` 로 거부한다. 그때는 다시 잰다. 출력의 `turns_per_m`·`count_sign`·`duty_sign`
  을 총괄에 보낸다.
- 기입: 에이전트가 PR 로 `vehicle.yaml` `lift` 를 고친다. `turns_per_m`(소수 넷째 자리)·`count_sign`·`duty_sign` 의 값과
  provenance 를 `{source: hwday_lift_premeasure_<날짜>, measured: true, until: none}` 로 쓴다. `travel_m` 은 [−0.01, 0.25] 를 두되,
  0.25 m 까지 기구가 걸림 없이 오른 것을 **눈으로** 봤으면 `measured: true` 로 쓴다. 기구 위 끝이 그 아래면 그 높이 − 0.005 m
  로 쓴다. R1/L1 이 멈춘 높이는 기구 끝이 아니므로 `travel_m` 에 쓰지 않는다.
  `duty_sign` 은 눈으로 본 값이 두 번 같고 도구 값이 그와 같거나 `null` 일 때 쓴다. 눈으로 못 봤거나 도구와
  다르면 `measured: false` 로 남고, 그러면 L2a 는 켜지지 않는다.
- **원시 0 근처 저속 통과 확인(총괄 2026-12-08, 기입 전에 한 번):** 같은 기록에서 원시 각도(`lift_count` mod 4096)가 0 근처인
  높이를 위·아래 양방향으로 천천히 몇 번 지나며 `lift_epoch` 와 `lift_status` 의 상실 원인을 본다. 지날 때 `lift_epoch` 가 늘면
  (원인 3 = 0x0000 만 간격 초과) 기입 PR 을 내지 말고 총괄에 알린다 — L2a 는 0x0000 유예 없이 L1a 틈 규칙을 그대로 써서, 이
  상실이 잦으면 다회전을 켤 수 없다(L2a 계획 2.2 끝·4 절).
- 그 뒤: 최종 굽기(1.2)가 이 값을 굽는다. L2a 가 켜진 이미지에서는 1.4 의 `lift_m` 이 다회전 높이다. 원점은 MCU 전원을 넣을 때의
  포크 높이이므로 **포크를 바닥까지 내린 뒤 MCU 전원을 넣는다**. 리셋(IWDG·소프트웨어) 뒤나 카운트 상실 뒤에는 그 부팅 동안
  승강이 무효다. DEGRADE 원격조종에서 L1 로 눈으로 보며 내린 뒤 MCU 전원을 껐다 켠다(L2a 계획 2.2).

### 1.1 C2 `iwdg_evidence` ① 워치독 (최종 굽기 전, 약 10 분)

총괄 결정(2026-12-17): C2 의 리셋 근거는 **워치독이 리셋하는 것(여기)과 리셋 때 바퀴가 서는 것을 눈으로 본 것(1.3 ②)** 둘로 한다. 오실로스코프와
45.2 ms 측정은 하지 않는다. 이 보드에서 워치독 리셋을 본 기록이 아직 없고, 리셋 버튼으로는 워치독이 도는지 알 수 없어 이 줄은 남긴다.

- `fw-stall` 이미지(`build_fw stall -DFW_TEST_IWDG_STALL=5`, `2026-11-12-arrival-day-procedure.md` 56, 출력 잠금)를 굽고 친다.
  ```bash
  .venv/bin/python tools/bringup.py record --device /dev/forklift-mcu --out $D/run.jsonl --seconds 30 --markers
  # 전원을 넣고 STATE 가 들어오기 시작하면 Enter 한 번(사건 0)
  .venv/bin/python tools/bringup.py analyze --record $D/run.jsonl --marker 0 --kind iwdg | tee $D/result.json
  ```
  표시 뒤 약 5 s 에 STATE 가 끊기고 다음 부팅이 `new_boot_reset_cause == "IWDG"` 이면 된다.
- 기록의 `binds.commit` 은 **최종 이미지의 커밋**이어야 한다(`real_preconditions.py` `_bind_bad`). 그래서 굽기 전에 최종 커밋을 정해 둔다.
- 멈춘 순간부터 리셋까지(계산 47.6–53.8 ms) 출력은 마지막 값을 유지한다.

### 1.2 최종 이미지 굽기 → C12 `firmware_build`

최종 이미지를 한 번 굽는다. 보드 승강 상한 0.02 m/s 와 `autonomy.yaml` `lift_rate_mps`(0.02 이하로 고치는 일은 콘솔-실차자율의
항목 1 PR)를 맞춘 뒤에 굽는다. C12 기록은 경고 쪽으로 열리지만, C11 은 `firmware_build.binds.board_lift_rate_max_mps` 를
읽으므로(`real_preconditions.py` 606–610) 이 값은 쓴다. 이 뒤로 다시 구우면 C1·C2·C3·C11·C12 를 다시 확인한다.

### 1.2a 펌웨어 멈추는 보호 다섯만 확인 (1.2 직후, 약 5 분)

`2026-12-11-fw-minimal-stops.md` 3 의 실차 확인이다. 이 이미지에서 펌웨어가 스스로 차를 세우는 것은 명령 끊김·과전류/드라이버·
조향 끝·비상정지·주기 초과뿐이고, 나머지는 그 부품만 끄고 STATE 비트로 알린다.

- 승강 KTH 커넥터를 뺀 채 전원을 넣고 텔레옵 콘솔에서 일반 ARM 을 한다. DISARMED 에서 받아들여져야 한다(거부되면 이 이미지가
  아니다). 바퀴(R2·L2)와 조향(왼쪽 스틱)이 답하고, 콘솔 맨 위 줄에 `승강 꺼짐(센서 무효)` 이 보이면 된다. DISARM 뒤 KTH 를 다시
  꽂는다(승강 다회전 이미지는 원점이 그 전원 동안 없어지므로 승강 높이를 쓰려면 MCU 전원을 다시 넣는다).
- 과전류 래치 뒤 CLEAR 가 센서·전류 측정 무효에서도 받아들여지는 것은 C·HIL 시험으로 확인했다(`test_drive.c`
  `clear_takes_a_cut_kth`). 실차에서 일부러 과전류를 내지 않는다.

### 1.3 C3 `fault_detection` (약 5 분)

- 엔코더 고장 주입: 차를 띄우고 돌리는 동안 엔코더 커넥터를 뽑는다(또는 A/B 를 바꾼다). 이 이미지에서는 `FAULT` 가 아니라 그
  바퀴가 그 무장 동안 개루프(보드 피드포워드)로 바뀌고 STATE 에 `ENCODER_STUCK_*`·`ENCODER_JUMP_*`·`ENCODER_POLARITY_*` 중 하나가
  뜨면 된다(`2026-12-11-fw-minimal-stops.md` 행 14–15, 콘솔 맨 위 줄 `왼쪽 바퀴 개루프(…)`). 다른 바퀴는 폐루프로 남는다.
  ```bash
  .venv/bin/python tools/bringup.py step --device /dev/forklift-mcu --out $D/run.jsonl --wheel left --target 0.8
  ```
- 래치가 없으므로 CLEAR 는 필요 없다. 엔코더를 원복하고 DISARM → 다시 ARM 하면 그 바퀴는 폐루프로 돌아온다(비트는 마지막 발생
  1 s 뒤 사라진다).
- 입력 나이 초과 정지: 실차용 도구가 없다(`--hil-inject` 는 HIL 전용, `real_autonomy.py` 1473–1475). 총괄 결정(2026-12-08)으로
  HIL 근거 `approved_limited` 다. 실차 재확인은 도구가 생기면 한다.
  ```yaml
  fault_detection:
    status: approved_limited
    decision_id: lead-2026-12-08-c3-hil
    evidence: docs/validation/<날짜>-real-c3-fault-detection.md   # 엔코더 주입 기록 + HIL 입력 나이 정지 시험
    date: 2026-12-..
    binds: {board_serial: "<USB 일련번호>", product: "<USB 제품 문자열>"}  # STATE 에는 product 가 없다 (판정은 열린 장치의 USB 값과 대조)
  ```

**② 리셋하면 바퀴가 서는지(약 5 분, C2 `iwdg_evidence` 의 둘째 근거).** 최종 이미지 그대로, 바퀴를 띄우고 **포크를 바닥까지 내린 채** 한다(리셋 동안 승강 힘도 빠진다).
- 폰으로 바퀴를 찍으면서 위 `step` 줄을 다시 치고, 바퀴가 도는 동안 NRST 선(WeAct 헤더 U2 9 번)을 GND 에 잠깐 댄다. 구동 중에 보드 위 버튼을 손으로 누르지 않는다. 주 전원
  스위치는 손에 둔다. USB 가 끊겨 도구가 중단되는 것이 정상이다.
- 합격: 바퀴가 앞뒤로 튀지 않고 힘이 빠져 1 초 안에 서고, 다시 켜진 뒤 ARM 없이 돌지 않는다. `record --seconds 10` 에서 `boot_id` 가 새것이고 `reset_cause` 가 `PIN` 이다.
- 끝나면 USB 까지 뽑아 MCU 전원을 껐다 켜고 `reset_cause` 가 `POWER` 인 것을 본다(승강 다회전 이미지는 전원을 새로 넣은 부팅에서만 높이를 안다). 통신을 끊었을 때 서는 것은 1.5 의 받침대 시험이 본다.
- 이 시험이 말하는 것은 바퀴의 움직임과 다시 무장되지 않는 것까지다. 눈으로 못 보는 것: 드라이버가 꺼지기까지의 짧은 틈(반대 방향 펄스, 꺼지는 데 걸린 시간, 전류가 사라지는 시간;
  모터 출력 설계 4.1). 바퀴가 움직일 만큼 길면 ② 에서 튀거나 늦게 서는 것으로 보인다. 파형은 시간이 남을 때 이 시험에 오실로스코프를 대어 본다(MTR_SLEEP low·모터 전류 0, 45.2 ms 안).

### 1.4 C11 `lift` (약 10 분, 낙하 방지 블록과 함께)

- 처음 한 번, 대표 팔레트로 한다(사용자 결정 2026-12-12). 다른 팔레트를 운반하면 거부 대신 운영 시작 C11 경고(시험한
  팔레트와 이번 팔레트 이름)로 진행한다. 기록이 없거나 `test_pallet` 이 비면 그대로 거부다.

- 최종 이미지에서 한다(C11 은 그 보드의 일련번호에 묶인다). `bringup.py commission` 은 시운전 이미지에서만 돌고 최종 정상
  이미지에서는 ARM 전에 거부된다(`bringup.py` 840). 그래서 승강 시운전 축으로 높이를 잡아 보는 것은 최종 굽기 **앞**의 예비
  시험으로만 한다.
- 최종 이미지에서 높이를 올리는 수단은 텔레옵 콘솔의 R1(올림)·L1(내림)(사용자 결정 2026-12-08, 콘솔-실차자율이 여는 기능)이나
  손이다. 시험 팔레트를 포크에 올리고 목표 높이(`lift_target_m` × 100 cm)와 가장 불리한 높이까지 띄운다.
- 높이마다 순서는 이렇다. ① 콘솔이 그 높이를 잡고 있는 동안(전원 켬, 무장) 줄자 값과 콘솔 화면의 `STATE lift_m` 을 **같은
  시점에** 적는다(바닥과 목표 높이). 이 줄자 값이 처짐의 기준이다. 콘솔을 내리면 DISARM 으로 승강 위치 제어가 풀려 이미
  내려갈 수 있으므로, 콘솔을 내린 뒤의 높이를 기준으로 쓰지 않는다. ② 받침을 빼고 **주 전원을 끈 뒤** 60 s 뒤의 높이를 줄자로
  재고, ① 의 기준과의 차이를 `sag_cm_after_60s` 로 적는다. 아래 `record` 줄은 콘솔이 없을 때(바닥 원점 확인 등) STATE 를
  읽는 보조 수단이다.
  ```bash
  .venv/bin/python tools/bringup.py record --device /dev/forklift-mcu --out $D/run.jsonl --seconds 3
  .venv/bin/python -c "import json,sys; r=[json.loads(l) for l in open(sys.argv[1])]; print([x.get('lift_m') for x in r if x.get('t')=='state'][-1])" $D/run.jsonl
  ```
- 처짐 한도(총괄 2026-12-08, 동봉 팔레트 한정): `sag_limit_cm = (3.70 + pallet_mass_kg) × 9.81 / 3838 × 100` 을 0.1 cm
  단위로 올림한다. `sag_limit_decision_id: lead-2026-12-08-c11-sag-light`, `status: approved_limited`·`decision_id` 같은 값이다.
  더 무거운 짐은 실측 뒤 다시 정한다.
- 형식(`real_preconditions.py` 617–655):
  ```yaml
  lift:
    status: approved_limited
    decision_id: lead-2026-12-08-c11-sag-light
    evidence: docs/validation/<날짜>-real-c11-lift.md
    date: 2026-12-..
    binds: {board_serial: "<USB 일련번호>", lift_target_m: 0.20, lift_rate_mps: <autonomy.yaml 값>,
            test_pallet: "<S10-A pallet.id>", lift_mechanism: "<기구>", pallet_mass_kg: <kg>,
            vehicle_calibration_id: "<다회전 승강일 때만: firmware_build 의 firmware_vehicle_calibration_id 와 같은 값>"}
    origin: {state_lift_m_at_floor: <|값| ≤ 0.005>, tape_cm_at_target: <cm>, state_lift_m_at_target: <m>}
    hold:
      - {raised_cm: <목표>, sag_cm_after_60s: <cm>}
      - {raised_cm: <가장 불리>, sag_cm_after_60s: <cm>, worst: true, worst_reason: "<이유>"}
    sag_limit_cm: <cm>
    sag_limit_decision_id: lead-2026-12-08-c11-sag-light
  ```
  `test_pallet` 에는 실제로 시험에 쓴 대표 팔레트의 이름(S10-A 등록본의 `pallet.id` 형식)을 쓴다. 이번 운반 팔레트와 다르면
  C11 경고로 진행한다(사용자 결정 2026-12-12).
- **0.245 m 행(17-a 받침 집기, 총괄 결정 2026-12-08).** 받침(컨베이어 0.13 m)에서 집는 작업은 운반 높이를 0.24 m 로 올린다.
  `STATE lift_m` 은 다회전 누적이 아니라 한 바퀴 안의 각도(`lift.position`)라, 아직 재지 않은 감속비에서는 높이에 따라 값이
  한 바퀴 돌아(감김) 엉뚱하게 읽힐 수 있다. 그래서 운영 판정은 줄자와 `lift_m` 이 같이 맞은 `hold` 행 가운데 가장 높은 행까지만
  운반 높이를 연다(`precondition:C11:lift:carry_unproven`, `real_lift_plan.carry_refusal`: 행의 `|state_lift_m − raised_cm/100|`
  ≤ 0.01 m 이고, 그 행이 여는 높이는 줄자 값과 `state_lift_m` 가운데 낮은 쪽까지).
  - 0 에서 0.245 m 까지 5 cm 마다(0·5·10·15·20·24.5 cm) 줄자 cm 와 `lift_m` 을 **같이** 적는다(위 `record` 두 줄). 값이 줄자를
    따라 고르게 늘어야 한다.
  - 24.5 cm 에서는 위의 ①·② 를 그대로 해서 `hold` 에 한 행을 더 쓴다. 이 행만 `state_lift_m` 을 같이 적는다(모든 `hold` 행은
    처짐 값이 있어야 하고, 처짐 한도도 이 행에 똑같이 걸린다):
    ```yaml
      - {raised_cm: 24.5, sag_cm_after_60s: <cm>, state_lift_m: <m>}
    ```
    이 행이 감김 없이 맞고 줄자·`lift_m` 둘 다 0.24 m 이상이면 0.24 가 열린다. 없거나 어긋나면 받침 집기는 운영 판정에서
    거부된다. 그때는 `site_layout` 의 팔레트를 바닥(`surface_m: 0`)에 두고 다시 등록해 바닥 작업으로 돌린다. 받침 집기는
    등록 팔레트로 제출하는 A 경로만 되고, 인식(B/C) 제출은 제출에서 거부된다.
  - **값이 한 바퀴 돌아 뛰거나(예: 20 cm 에서 0.2 근처였는데 24.5 cm 에서 0.0x) 비율이 크게 어긋나면(`turns_per_m` 4 인 경우)
    그 자리에서 총괄에 알린다.** 그때는 바닥 운반 높이 0.20 도 같은 문제를 안고 있어, L2(다회전 높이를 STATE 에 싣는 펌웨어)가
    하드웨어 날 뒤 일로 넘어간다.
  - L1a 의 다회전 누적(`lift_count`)은 `STATE lift_m` 에 들어가지 않는다(1.0 을 넣고 L2a 가 켜진 이미지는 예외: 그때 `lift_m` 은
    다회전 높이다). 위 판정은 `lift_m` 만 본다.
  - 행이 없거나 모자라 거부되면 점검 줄(`--precheck`) JSON 의 `hints` 와 운영 실행의 끝 행·stderr 에 할 일(이 행 더하기
    또는 바닥으로 다시 등록)이 같이 나온다. 이 거부는 조립 단계라 콘솔이 뜨기 전에 실행이 끝난다.

### 1.4a S9a 적재 짧은 확인 (받침 집기를 할 때만, 약 5 분, 17-c)

받침 집기는 팔레트를 0.24 m 까지 들고 운반한다. 이 높이로 짐을 들고 달려 본 적이 없으므로, 첫 받침 운영 실행 **전에** 한 번
원격조종으로 짧게 확인한다. 바닥 작업만 하는 날이면 건너뛴다.

- C11 의 24.5 cm 행 바로 뒤에 이어서 한다(팔레트가 이미 포크 위에 있다). 시험 팔레트에 운영과 같은 짐을 얹는다.
- 텔레옵 콘솔에서 R1 으로 줄자 24 cm 까지 올린다. 원격조종은 기울기 감시가 꺼져 있으므로 기울기는 사람이 본다. 휴대폰
  수평계 앱을 차체 윗면 가운데에 두고 화면이 보이게 둔다.
- 순서는 셋이다. 각각 끝나면 멈춰 3 초 기다린다.
  1. 그 자리에 10 초 서 있기.
  2. R2 를 살짝 눌러 아주 느리게 1 m 직진하고 멈추기(멈출 때 R2 를 천천히 뗀다).
  3. 왼쪽 스틱을 반쯤 꺾고 아주 느리게 좌로 한 번, 우로 한 번 완만하게 돌기(각 1 m 정도).
- 팔레트가 포크 위에서 미끄러지거나 한쪽 바퀴가 뜨거나 기울기가 5 도를 넘으면 바로 ○(STOP) 를 누르고 L1 으로 내린다.
- 끝나면 L1 으로 바닥까지 내리고 한 줄 적는다. 예: `s9a 24cm 짐 1.0kg 정지 ok 직진 ok 곡선 ok 최대기울기 2도 미끄러짐 없음`
  → `~/hwday/s9a.txt`.
- 셋 다 문제없으면 받침 운영 실행으로 간다. 하나라도 걸리면 그날 받침 집기는 하지 않고 팔레트를 바닥(`surface_m: 0`)으로
  다시 등록해 바닥 작업만 한다. 걸린 내용은 총괄에 알린다.
- 이 확인은 운영 판정이 읽지 않는다(시작 경고 `raised_surface_real` 의 `no_s9a_tip_test` 는 그대로 남는다). 사람이 보고
  정하는 단계다.

### 1.5 S5 정지 시험 (최종 이미지, 바닥) — 초기 측정과 최종 재확인

S5 는 두 번 한다. **초기 S5** 에서 C13 의 정지 모델 값을 얻고, 1.6 에서 파일을 확정한 뒤 **최종 S5** 에서 그 확정본으로 다시
확인한다. 확정 뒤에 옛 S5 결과에 새 해시를 붙이면 해시 대조는 통과하지만, 확정본에서 S5 를 확인했다는 근거가 빠진다.

- 받침대에서 다섯 가지(만료·통신 끊김·DISARM·콘솔 STOP·게임패드 놓음)를 한 번씩 한 뒤 바닥으로 간다.
- 시험마다 두 단계다. `scenario` 로 기록하고, 영상·줄자로 잰 값을 넣어 같은 기록을 `analyze --floor` 로 판정한다.
  ```bash
  # ① 기록: 바닥 0.05 m/s 에서 링크 끊김(최대 유효시간 DRIVE 직후). 같은 줄에 --kind disarm 으로 한 번 더.
  #    0.132 m/s 는 --rate 1.06 으로 두 가지를 한 번씩 더
  .venv/bin/python tools/bringup.py scenario --device /dev/forklift-mcu --out $D/run.jsonl --kind tx_cut --floor \
    --power-switch-reachable --rate 0.4
  # ② 판정: 잰 값을 넣는다(없으면 unavailable)
  .venv/bin/python tools/bringup.py analyze --record $D/run.jsonl --kind tx_cut --floor \
    --output-response-ms <X|unavailable> --stop-time-ms <X> --stop-distance-mm <X> | tee $D/result.json
  ```
  합격은 `external.<항목>.pass == true` 다. `tx_cut` 은 출력 반응 문턱이 없어(`pass: null`) 바닥 정지 시간 500 ms·거리 100 mm
  와 `analyze` 출력의 `run_result.worst_case_met == true` 로 본다. `disarm` 은 `--kind disarm` 으로 판정한다. 출력 반응은
  오실로스코프가 없으면 `--output-response-ms unavailable` 로 두고 `software.duty_zero_ms` ≤ 100(보드가 STATE 로 알린 출력)으로 본다(총괄 2026-12-17 의 '눈으로' 를 따름).
- **두 번째도 넘으면 속도를 낮춰 다시 잰다(총괄 2026-12-17).** `--rate 0.55`(0.06 m/s 이상)로 재고, `autonomy.yaml` 의 `speeds` 를 0.06 으로 낮춰 진행한다. 절차와 설정은
  순서표 「정지가 길면 속도를 낮춘다」. 0.06 m/s 에서도 10 cm 를 넘으면(계속 가는 차) 그날 멈춘다.
- **시험 속도는 `--rate` 가 아니라 사건 직전 STATE 의 바퀴 속도 × S8 실측 반경으로 확인한다.** `scenario` 는 양쪽 바퀴가
  `--rate` 로 1 초 달린 뒤 시험을 시작하고(2026-12-17; 그 전에는 50 % 를 넘는 순간 시작했다) 그때 속도를 결과의 `rate_at_event_rad_s` 로 낸다. 그 확인한
  속도로 C9 `s10_speed` 의 시험 속도와 C13 `decel_mps2` 를 정한다(`2026-11-18-v1-estop-waiver.md` 59).
- 초기 S5 의 정지 반응 시간과 바닥 정지 거리에서 C13 layer `latency_s`·`decel_mps2` 를 정한다. C9 의 시험 속도는 최종 S5 를
  통과한 속도다.
- `latency_budget` 은 정지 시험 값이 아니다. 스캔부터 장애물 층 결과를 처음 쓰는 틱까지의 한도이고, 실행기가 정지 지연에
  더한다(`obstacle_layer.yaml` 7, `real_layer.py` 215). 총괄 결정(2026-12-08)으로 0.10 s 를 `config_exceptions`
  (`lead-2026-12-08-c13-budget`)로 승인했다(이 PR 에서 넣음). provenance 는 `measured: false` 그대로 둔다. 3 절 C14 실행에서
  층 마감 위반이 0 인지 보고, 나오면 0.15 s 로 올리고 정지 지연을 다시 계산해 총괄에 알린다.
- `s5_safety: pass` 에는 Jetson 강제 재부팅 정지와 최종 이미지 주 전원 차단도 들어간다. 총괄 결정(2026-12-08)으로 손 절차다.
  받침대에 바퀴를 띄우고 최종 이미지로 저속 주행하는 중에 ① 주 전원 스위치를 끈다 ② 무장 중 Jetson 에서 `sudo reboot` 한다를
  한 번씩 한다. 둘 다 영상으로 남기고 판정은 '바퀴 정지·재무장 안 됨'이다. `fw-open` 결과로 대신하지 않는다. 주행은 콘솔 R2 로
  한다(텔레옵 서비스 켬).
  - **Jetson 재부팅은 '갑자기 사라짐'이어야 한다.** 텔레옵 서비스는 SIGTERM 을 받으면 MCU 에 DISARM 을 보내므로
    (`teleop_bridge.py` 882), `sudo reboot` 만으로는 정상 DISARM 정지와 구별되지 않는다. 그래서 Jetson 의 MCU USB 케이블을
    주행 중에 뽑거나(호스트 소실), `systemctl --user kill -s KILL forklift-console` 로 브리지를 SIGKILL 한 뒤 재부팅한다.
    **합격 조건(STATE)**: 주입 직전의 `ARMED` STATE 와 복구 뒤 첫 STATE 가 **같은 `boot_id`·`arm_gen`** 이고, 그 STATE 의
    `fault_flags` 에 `COMMAND_TIMEOUT` 이 있어야 한다(`drive.c` 1458·2724). `DISARMED` 만 보이면 명령 만료·정상 DISARM·MCU
    재부팅을 구별할 수 없다. MCU 가 재부팅됐거나(`boot_id` 바뀜) 그 STATE 를 얻지 못하면 판정 보류로 두고 다시 한다. 텔레옵
    기록(`--record`)을 켠 채 하면 주입 직전 STATE 가 남는다.
  - 두 시험 모두 전원 복구·재부팅 뒤 **새 ARM 없이** 정지 상태가 유지되는지(`DISARMED` 또는 래치)와, 그동안 포크가 어떻게
    움직였는지(내려앉음 여부)를 근거에 남긴다(`2026-11-26-real-operating-assembly.md` 311).
  - 재부팅 뒤 Jetson 이 다시 뜨면 텔레옵 서비스를 내렸다가 다음 줄로 간다. 콘솔을 다시 쓸 때는 노트북에서
    `HW_DAY=<날> LEAD_STEPS=7 bash tools/hwday/jetson_lead_morning.sh` 로 켠다(재부팅 뒤 첫 NTP 동기에서 5 분을 기다린다 —
    순서표 ①a 로 실차 확인이 끝나기 전에는 이 대기를 빼지 않는다. 시계가 아직 동기되지 않았으면 이 줄은 기다리지 않으므로, 그 세션에서 `clock_rate` 로 무장이 풀리면 순서표 ① 의 대체 줄대로 한다).

### 1.6 C13 파일 수정 → 결속 항목 기록 (날 D)

1. 값을 쓴다. 잰 값은 `provenance.measured: true` 를 단다(판정은 그것만 본다, `real_preconditions.py` 572). 총괄이 정한 값
   (`latency_budget` 등)은 provenance 의 출처를 그대로 두고 `s10_preconditions.yaml` 의 `config_exceptions` 에 올린다
   (`real_preconditions.py` 531). `latency_budget` 은 이미 올라 있다(`lead-2026-12-08-c13-budget`). 값을 0.15 s 로 바꾸면 총괄의
   새 결정 ID 로 바꾼다.
   - `obstacle_layer_real.yaml` `permission.latency_s`·`decel_mps2` 와 그 `stop_model` provenance
   - `obstacle_layer.yaml` `latency_budget.seconds` 와 provenance (`tools/real_layer_budget.py` 는 층 계산 시간만 재므로 이
     값의 근거가 아니다)
   - `safety_watch.yaml` `current`(S3)·`wheel`(S8). **이 두 값을 재는 줄은 이 장에도 순서표에도 없다**(2026-12-12 모의 점검:
     S3 무부하 최대 속도·전류 측정 줄이 없고, `wheel` 문턱을 S8 기록에서 내는 방법도 적혀 있지 않다). 둘 다 `measured: false`
     이어도 거부가 아니라 운영 시작 경고다(`precondition:C13:watch:current|wheel:unmeasured`, `NOMINAL_WARN`, 총괄 2026-12-12).
     값은 순서표 "C13 감시 값" 대로 1 일차 기록으로 정하고, 정하면 이 단계 전에 고친다.
2. 0 절의 파일과 4 절 `imu-level`(`safety_watch.yaml` 을 바꾼다)이 모두 확정됐는지 본 뒤 다섯 해시를 낸다.
   ```bash
   sha256sum config/real/obstacle_layer_real.yaml config/real/obstacle_layer.yaml \
     config/obstacle_odometry_age_team_spec.json "$(readlink -f config/real/vehicle.yaml)" config/real/safety_watch.yaml \
     config/real/lidar.yaml
   ```
3. 최종 S5 를 이 확정본 위에서 돌린다: **바닥 0.132 m/s(1.5 에서 낮췄으면 0.06 m/s)에서 통신 끊김·`DISARM` 한 번씩, 약 10 분**([S10 채우기 표](2026-11-27-s10-precondition-fill-order.md) 10 행의
   축약 재확인). 받침대 다섯 가지와 주 전원 차단·Jetson 사라짐은 같은 이미지로 한 1.5 의 기록을 쓴다(1.6 은 보드를 바꾸지 않는다). C14(3 절)는 운영 판정의 경고 항목이고, 재생 IMU 상한 PR 전에는 재생이 거부되므로
   그 PR 이 들어간 날에만 같은 확정본 위에서 돌린다.
4. 마지막으로 `s10_preconditions.yaml` 에 `s5_safety`(binds `board_serial`·`product`·`stop_files`)·`stop_model`(binds
   `stop_files`·`lidar_sha256`)·`jetson_load` 를 쓴다. `stop_files` 의 키는 `layer`·`budget`·`odometry_age`·`vehicle`·`watch`다.

### 1.7 원격조종 루프 주기 기록 (약 5 분, 판정 없음 — 총괄 2026-12-11)

스캔 허가가 새 층마다 곡률 묶음의 호를 다시 설치하는 시간이 주 루프 한 주기에 들어간다
(`docs/plans/2026-12-11-teleop-permit-cycle.md`). 그 값을 실차에서 기록만 한다. 멈추지 않는다.

1. 차 정지(Jetson 전원만, 실차 날 전에도 된다; 순서표 ⑨b 를 이미 쳤으면 건너뛴다): `HW_DAY=<날> bash tools/hwday/jetson_compute_cost.sh run`.
   결과 폴더의 `permit_install.txt` 에 호 3·18·34·65 개 묶음의 양방향 설치 시간이 있다(순서표 ⑨b 와 같은 실행).
2. 콘솔을 켜고(`systemctl --user start forklift-console`) 원격조종(운영 브리지, 바닥): 직진 → 반 조향 → 끝 조향을 각각 몇 초씩 몰고 STOP 한다.
3. 그 기록으로 `python tools/hwday/teleop_cycle_summary.py <기록.jsonl>` 를 돌려 다음을 적는다.
   - 커널(`numba` 여야 한다)
   - 무장 중 `cycle_gap_ms` 최대
   - 1 s 창 안 40 ms 초과 최대 개수(3 이면 `loop_slow` 로 멈춘다)
   - 무장 주기 시작 간격 최대(`armed_cycle_interval_ms_max`: DRIVE 송신 간격의 위쪽 근사이지 송신 시각 자체가 아니다)
   - 설치 횟수·호 수 최대·설치 시간 최대
4. 수치는 총괄에 보낸다. 비동기 설치 재설계와 호 줄이기 중 무엇을 할지는 총괄이 정한다.

## 2. 등록 → 운영 인계와 운영 명령 줄

등록(조사 현장 한 장의 "등록")이 쓰는 것은 다음과 같다(`real_survey_register.py` 135·298·500, `site_pointer.py` 22–37).

- `<조사 폴더>/s10a_b<k>_r<j>.yaml` — 운영 S10-A. 묶음 뿌리 바로 밑이 아니라 조사 폴더 안이다.
- `<조사 폴더>/site_record.yaml`, `$SLAM_BUNDLE_ROOT/site_registry.yaml`
- `$SLAM_BUNDLE_ROOT/current_site.json` — 지금 운영 현장. 위 세 경로와 해시가 들어 있다.

**콘솔 허브의 "운용" 버튼(허브 PR-3)이 기본 경로다.** 콘솔 맨 위 모드 막대에서 운용을 누르면 허브가 원격조종을 닫고
`operating_console_run.sh` 로 아래 둘째 줄과 같은 운영 실행을 띄운다(포인터의 네 경로, 실행마다 새 폴더
`~/hwday/operating/run_<시각>_<pid>/`, 자체 SLAM 브리지, 10 GiB 아래면 `--record-recognition` 뺌). 거부되면 맨 위 줄에
거부 목록이 그대로 나오고, 실행이 끝나면 "다시 켜기"로 다음 실행을 띄운다. 설정은 `~/.config/forklift-operating/env`
(`SLAM_BUNDLE_ROOT` 는 없으면 원격조종 env 의 값). 아래 손 줄은 허브 없이 돌릴 때(콘솔을 내린 채)와 띄워 둔 브리지
소켓을 넘길 때 쓴다.

**그 차의 첫 운영 실행에서는 "포크가 비어 있는지 보세요"가 한 번 나온다.** 복구 기록(`~/.local/state/forklift/recovery_record.json`)이
아직 없으면 포크 상태를 모르는 것으로 시작하기 때문이다(고장이 아니다). 화면을 켠 직후,
차가 출발 자리에 있고 포크가 빈 채로 [현장 복구 완료]와 [재위치 확인]을 누른다. 차를 밀거나 팔레트를 끼우는 것은 그다음이다.
먼저 밀었어도 [재위치 확인]은 SLAM 이 아는 지금 자리로 받는다(출발 자리에서 벗어났다는 경고만 나온다). [우회: 시작 자세로 선언]은 차를
출발 자리에 있는 것으로 치므로 민 뒤에는 누르지 않는다. 포크를 넣은 채 끝났거나
기록을 닫지 못한 실행 다음에도 같은 화면이 나온다.

```bash
# 터미널 1: 운영 브리지(현재 현장의 묶음·파라미터·레이저로 뜬다). 준비되면 JSON 한 줄의 "socket" 을 읽는다
.venv/bin/python tools/real_slam_bridge.py --bundle-root "$SLAM_BUNDLE_ROOT" --out ~/hwday/slam_$(date +%H%M%S)

# 터미널 2: 아래 두 준비 줄을 이 터미널에서 친다(eval 과 대입은 친 셸에만 남는다)
# 포인터에서 경로를 읽는다(운영 실행은 이 경로를 그대로 받아야 한다)
eval "$(.venv/bin/python -c 'import json,os,shlex; p=json.load(open(os.environ["SLAM_BUNDLE_ROOT"]+"/current_site.json")); [print(f"{k.upper()}={shlex.quote(str(p[k]))}") for k in ("s10a","site_record","registry","bundle_root")]')"
SCAN_DIR=$(.venv/bin/python tools/scan_service.py --print-scan-dir)
# 실행 전 점검(보드는 읽기만 한다) → 운영 실행
.venv/bin/python tools/real_autonomy.py --run --client real --device /dev/forklift-mcu --precheck --s10a "$S10A"
.venv/bin/python tools/real_autonomy.py --run --client real --device /dev/forklift-mcu \
  --scan-socket "$SCAN_DIR/scan_sdk.sock" --slam-bridge <터미널 1 의 socket> \
  --s10a "$S10A" --site-record "$SITE_RECORD" --registry "$REGISTRY" --bundle-root "$BUNDLE_ROOT" \
  --imu-device d435i --record-recognition --out-dir ~/hwday/run_$(date +%H%M%S)
```

- `--registry` 기본값은 시뮬레이션 등록부(`config/slam_map_bundles.yaml`)이고, `--s10a` 기본값은 `config/real/s10a.yaml` 이다
  (`real_autonomy.py` 226·1516·1524). 둘 다 **반드시 등록본을 준다**.
- `--record-recognition` 은 인식 관측마다 그 입력 전체(창의 깊이 프레임·정지 자세·보정·범위·결정값·`frames_wanted`)와
  결과를 `<out-dir>/recognition/obs_<순번>_<B|C>.pkl` 로 남긴다. 실차 관문을 오프라인으로 재현하는 평가 도구의 원자료다
  (총괄 2026-12-08). 쓰기는 별도 스레드이고 제어 루프를 기다리게 하지 않는다. 그 디스크의 여유가 5 GB 아래로 떨어지면 기록만
  멈추고 운영은 계속된다. 그 경고·실패는 `recognition/events.jsonl` 에, 기록 상태(`written`·`dropped`·`stopped`)는
  `run.jsonl` 끝 행의 `recognition_record` 에 남는다. 아침 점검의 Jetson 디스크가 10G 아래면 이 인자를 뺀다.
- `--out-dir` 은 새 폴더여야 한다. `--duration-s` 는 생략하면 1 시간이다. 콘솔을 랩톱에서 보려면
  `--host <Jetson 주소> --console-lan --console-origin-host <Jetson 주소>` 를 더하고 랩톱 브라우저로
  `http://<Jetson 주소>:<포트>/` 를 연다. origin 은 브라우저 주소창의 호스트라 랩톱 주소가 아니다(`console/live/server.py` 110·317).
- 브리지는 연결 하나를 받고 그 연결이 닫히면 끝난다. 실행마다 터미널 1 을 다시 띄운다. 등록을 다시 했으면 `eval` 줄부터
  다시 한다(포인터가 바뀐다).
- 운영 A–D 는 실행 인자로 고르지 않는다. 브리프의 네 경우는 팔레트·장애물·시작 위치의 배치로 정해지고, 콘솔에서 등록 팔레트로
  제출하면 A 경로(등록 자세), 인식으로 제출하면 B/C 경로(실차-인식 범위)다. 배치를 바꿀 때마다 등록(`check_pallet_pose`·
  `destination` 은 `site_layout` 의 첫 팔레트·하역지에서 온다)을 다시 하고 위 줄을 다시 친다.
- **받침 높이(17-a).** `site_layout` 의 팔레트와 하역 자리에는 `surface_m`(받침 높이 m, 바닥이면 0)이 꼭 있어야 하고(없으면
  등록이 `SiteFileRefused` 로 멈춘다) 등록이 S10-A 의 `pallet.surface_m`·`destination.surface_m` 으로 옮긴다. 받침에서 집어
  바닥에 놓는 것(예: 0.13 → 0)만 된다. 받침에 놓기(`destination.surface_m` > 0)는 거부된다. 받침 집기는 D5 포켓 확인이 바닥
  기준이라 `d5_pocket` 우회로만 돈다. **이 PR 전에 등록한 S10-A 는 `surface_m` 이 없어 거부되므로 다시 등록한다.**
- **(선택) 인식 참값 한 줄.** 인식으로 제출하는 B–C 장면 한두 개에서만 한다. 운영 실행을 치기 전, 차가 출발 자리에
  멈춰 있을 때 줄자로 한 번 잰다. 두 포크 끝의 가운데에서 팔레트 앞면 중앙까지 앞뒤 거리(cm), 좌우 거리(cm, 팔레트가
  차 중심선보다 왼쪽이면 +), 팔레트 앞면이 차와 정면에서 틀어진 각도(도, 위에서 보아 반시계면 +, 각도기나 휴대폰 각도
  앱)를 잰다. 실행을 친 뒤 `~/hwday/truth_tape.txt` 에 한 줄로 적는다. 예: `run_143005 앞 182 좌 +3 각 -2 toy`.
  인식 관측 시점의 참값은 이 값과 기록된 주행 자세로 평가 도구가 계산한다(총괄 2026-12-08). 여러 번 재지 않는다.
- 운영 실행은 S10-A 를 **등록된 경로 그대로** 받는다. 자동 기동 PR 의 `current_site_refusal` 은 경로와 바이트를 둘 다
  대조하므로, 3 절의 `config/real` 사본을 운영 `--s10a` 에 주면 그 PR 뒤에는 거부된다.

## 3. C14 `jetson_load` — 관측 → 재생 HIL → 판정 (한 덩어리, 약 20 분)

모두 Jetson 에서 한다. 0 절의 파일이 확정되고 등록이 끝난 뒤에 돌린다.

1. **등록 S10-A 의 `config/real` 사본.** 재생은 `config/real/` **바로 아래**가 아닌 설정을 읽으면 기록에 `not_for_judgement`·
   `synthetic_inputs` 를 단다. 판정은 `Path(path).resolve().parent == config/real` 이므로 하위 폴더와 심볼릭 링크는 안 된다
   (`replay_assembly.py` 46–65). 그러면 판정 도구가 `undecidable: rehearsal` 로 낸다(`jetson_load_check.py` 265–267).
   ```bash
   cp --no-preserve=all "$S10A" config/real/s10a_registered.yaml && cmp "$S10A" config/real/s10a_registered.yaml && echo same
   ```
   사본은 재생 HIL 에만 쓴다(2 절 끝). 등록을 다시 하면 사본도 다시 만든다. 기본 `config/real/s10a.yaml` 은 덮어쓰지 않는다.
2. **관측 실행**(차는 움직이지 않는다. DISARM 만 쓴다). 브리지는 2 절 터미널 1 처럼 새로 띄운다.
   ```bash
   .venv/bin/python tools/real_observe.py --device /dev/forklift-mcu --out ~/hwday/obs_$(date +%H%M%S).jsonl --seconds 120 \
     --scan-socket "$SCAN_DIR/scan_sdk.sock" --imu --owner d435i \
     --slam <터미널 1 의 socket> --slam-bundle <터미널 1 준비 줄의 bundle> --s10a "$S10A"
   ```
   차는 **등록된 시작 T 위에** 세워 둔다(재생 HIL 이 그 시작점에서 재위치를 확인한다). `exit 0` 이고 `<out>.ok` 가 생기면
   기록은 끝난 것이지만 재생 자격까지 보장하지는 않는다. 재생은 유한 지연 상한이 있는 첫 STATE 부터 40 s 이상과, 시작 구간
   12.5–19 s 에 같은 세대의 운용 가능 스캔 7 개 이상을 요구한다(`replay_record.py` 475). 120 s 는 이 여유를 둔 길이다.
3. **재생 HIL**(장치 없음, MCU 모형 `build/rehearsal_mcu_model/mcu_model` 은 `tools/hwday/jetson_setup.sh` 가 만든다).
   브리지를 다시 새로 띄운다.
   ```bash
   .venv/bin/python tools/real_autonomy.py --run --hil --hil-model build/rehearsal_mcu_model/mcu_model \
     --hil-slam-bridge <새 socket> --replay ~/hwday/obs_<…>.jsonl --duration-s 120 \
     --s10a config/real/s10a_registered.yaml --out-dir ~/hwday/c14_$(date +%H%M%S)
   ```
   재생은 콘솔을 열고 기다린다. **DRIVE 표본은 작업을 제출해야 생긴다.** 콘솔(2 절의 LAN 인자를 같이 주거나 Jetson 에서
   loopback)에서 조종권 잡기 → 시작 재위치 확인 → 팔레트 등록 → 시작 확인(`operator_start`) → 작업 제출 순서로 한다. 팔레트
   등록이 없으면 콘솔이 제출을 막고, 시작 확인이 없으면 실행기가 `not_ready:operator_start:unconfirmed` 로 거부한다
   (`tests/integration/test_real_run_hil_slam.py` 105·224 의 순서). 120 s 안에 정상 DRIVE 후보가 관문에 500 개 이상(50 Hz 로 10 s 이상 주행) 닿아야 한다.

   `imu: required`(`autonomy.yaml`)이면 `imu.yaml` 의 지연 상한이 있어야 재생이 열린다. 총괄 결정(2026-12-08)으로 재생에는
   **가정 5 ms 를 가정 표시로** 허용한다. 지금 재생 조립은 `timing.measured` 만 보고(`replay_assembly.py` 113–133)
   `basis: engineering` 승인은 읽지 않는다. 재생 IMU 원천(`replay_sources.py` 261)도 승인 없이
   `ImuSource(operating=True)` 를 만들어 `imu_source:delay_unmeasured` 로 다시 막힌다(`imu_source.py` 211–221). 그래서 이 줄은
   그 승인을 조립 검사와 재생 원천 생성 **둘 다**에 넘기는 작은 PR 뒤에 열린다. 그 PR 전에는
   `replay_needs_bound:…:delay_bound` 로 거부된다.
4. **판정**(파일만 읽는다).
   ```bash
   .venv/bin/python tools/jetson_load_check.py ~/hwday/c14_<…> --lidar config/real/lidar.yaml --json ~/hwday/c14_<…>/c14.json
   ```
   `exit 0` 이 통과, 1 실패, 2 판정 불가다. `gate.candidates` 가 500 이상인지 함께 본다. 출력의 `proposed_entry` 는 요약이지
   기록 형식이 아니다(`jetson_load_check.py` 330). 통과했으면 1.6 의 4 단계에서 아래 형식으로 옮긴다. `evidence` 는 저장소
   안에 실제로 있는 파일이어야 하므로(`real_preconditions.py` 467–486) 판정 JSON 과 실행 폴더 위치를 적은 검증 문서를 먼저
   만든다.
   ```yaml
   jetson_load:
     status: pass
     evidence: docs/validation/<날짜>-real-c14-jetson-load.md
     date: 2026-12-..
     binds: <proposed_entry.binds 를 그대로: stop_files·scan_image_tag·scan_image·scan_mode·scan_ranges·no_return_policy_sha256>
   ```

## 4. D435i 수평 기준 — `imu-level` (약 3 분, MCU 없음)

`safety_watch.yaml` 의 `imu.level_ref` 를 쓴다. ARM 의 `imu_not_level`(기준에서 5° 이내, `safety_watch.yaml` 46)이 이 값을 본다.
**`safety_watch.yaml` 을 바꾸므로 0 절의 결속 항목보다 먼저** 한다.

```bash
# 선행: camera-mount 가 끝나 있어야 한다(아니면 mount_not_measured). 차를 시작 테이프 위에 세우고 데크에 수평계를 올린다
.venv/bin/python tools/real_calibrate.py imu-level --deck-level-deg <수평계 값, ≤ 0.5>
```

- 5 s 연속 정지 구간을 받는다. `exit 0` 이면 기록됐고 2 면 거부(아무것도 안 씀), 4·5 는 기록 뒤 후처리 실패다
  (`real_calibrate.py` 640–651·717–719). 출력의 `voids:` 줄을 0 절 표와 대조한다.
- 다시 장착했으면 `invalidate-mount` → 재장착 → `camera-mount` → `imu-level` 순서다(`real_calibrate.py` 11–12).
- `imu-level` 만으로는 `imu:unqualified` 가 풀리지 않는다(C7 은 `imu.yaml` 지연 상한도 본다). **짧은 길은 `imu-stand` 하나다**(2026-12-22):
  평평한 바닥에 약 10 초 세워 두면 수평 기준과 지연 상한을 함께 쓴다. 수평계와 `camera-mount` 는 필요 없다. 이 절처럼 0 절의 결속
  항목보다 먼저 한다([근거와 하는 법](../validation/2026-12-22-imu-standing-tilt.md)). 안 되면 세션 `imu` 우회가 있다.

## 5. 총괄 결정 (2026-12-08)

[결정 기록](../validation/2026-12-08-hwday-lead-decisions.md). 반영 위치는 다음과 같다.
- C2: 손 절차 → 1.5
- C3: `lead-2026-12-08-c3-hil` → 1.3
- C11: `lead-2026-12-08-c11-sag-light` → 1.4
- C13: `lead-2026-12-08-c13-budget` → 1.5·1.6, `config_exceptions`

## 6. 자체 검토

- 인자·줄 번호는 API 크레딧 조사 두 건(sonnet, 읽기 전용)의 인용을 Claude 가 코드에서 다시 확인했다.
- Codex 1 회차: P1 0, P2 8. 처리 내용은 다음과 같다. ① 텔레옵 서비스 인계를 머리에 넣었다. ② C3 `step` 의 필수 인자와 `D` 만들기를
  넣었고, C11 은 최종 이미지에서 콘솔 R1/L1·손으로 높이를 잡고 `record` 로 `lift_m` 을 읽게 바꿨다(`commission` 은 굽기 전
  예비로만). ③ S5 를 `scenario` 기록 → `analyze --floor` 판정 두 단계로 나눴고 `tx_cut` 의 합격 조건을 고쳤다. ④ 초기 S5 와
  최종 S5 를 나눴고, `latency_budget` 은 정지 시험 값이 아님을 적었으며, Jetson 재부팅·주 전원 미해결을 `s5_safety` 앞 조건으로
  올렸다. ⑤ LAN origin 을 Jetson 주소로 고쳤다. ⑥ 재생 중 콘솔 조작(조종권 → 재위치 확인 → 제출)과 `gate.candidates` 확인,
  관측 위치·재생 자격을 넣었다. ⑦ 가정 IMU 상한은 조립 검사와 재생 원천을 둘 다 바꿔야 함을 적었다. ⑧ `jetson_load` 기록
  형식과 저장소 안 근거 문서를 적었다. `$B1` 줄의 zsh 단어 분할 결함은 Claude 가 먼저 찾아 셸별 `export` 로 고쳤다.
- Codex 2 회차: P1 0, P2 5. ① C3 뒤 `clear-faults` 로 래치 해제, ② C11 에서 줄자·STATE 대조를 전원 차단 앞으로, ③ S5 받침대의
  콘솔 시험 때 서비스 켜고 끄기, ④ `latency_budget` 결정값은 `config_exceptions` 로, ⑤ 재생 HIL 콘솔 순서에 팔레트 등록·시작 확인을
  넣었다.
- Codex 3 회차(마지막): P1 0, P2 1 — S5 시험 속도를 사건 직전 STATE 와 S8 반경으로 확인하는 줄을 넣었다. 검토 3 회로 수렴.
