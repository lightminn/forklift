# 실차 하드웨어 날 현장 줄 — 거부 칸 채우기, 등록 → 운영, C14, imu-level (2026-12-08)

[조사 현장 한 장](2026-12-03-real-survey-field-sheet.md)(0 절·조사·빌드·등록)의 다음 장이다. 그날 명령을 이 순서대로 친다. 각
칸의 판정 기준과 근거는 [S10 선행 조건 채우는 순서](2026-11-27-s10-precondition-fill-order.md)에 있고, 이 장은 그 표를 그날의
명령 줄로 옮긴 것이다. 하드웨어 날 모의 점검(2026-12-08) 1·2·9·21 번의 후속이다.

- 기준: main `5c87446d`. 사용자 결정(2026-12-08)에 따라 실행 전 점검은 측정·기록 칸(C5 `scan_load`·`scan_coverage`,
  C9, C10, C12 `wheel_feedforward`, C14, `firmware_build` 기록 쪽)을 **경고**로 연다. 이 변경은 콘솔-실차자율의 항목 1 PR 이
  넣는다. 거부로 남는 칸은 C2(S5 정지 시험·IWDG)·C3·C13(정지 모델·예산·감시)·C11 보드 상한 넷이다. 1 절이 그 넷을 그날
  채우는 순서다.
- Jetson 줄은 `cd ~/forklift` 에서 친다. 앞에 `B1='env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1'` 를 한 번 두고 파이썬 줄마다
  `$B1 .venv/bin/python …` 로 띄운다. 제어 루프가 있는 프로세스는 BLAS 스레드가 1 이어야 하기 때문이다(점검 10 번,
  `2026-12-07-read-frame-speed.md` 8 절). 서비스 환경 파일(`~/.config/forklift-teleop/env`)은 손으로 띄운 줄에는 적용되지 않는다.
- `SLAM_BUNDLE_ROOT` 는 조사 현장 한 장의 "Jetson 셸마다 첫 줄"로 정한다.

## 0. 설정 파일을 먼저 확정하고, 결속 항목은 맨 끝에 쓴다

`s5_safety`·`stop_model`·`jetson_load` 는 정지 설정 다섯 파일의 sha256(`stop_files`)에 묶인다. 다섯 파일은
`obstacle_layer_real.yaml`·`obstacle_layer.yaml`·`obstacle_odometry_age_team_spec.json`·`vehicle.yaml`·`safety_watch.yaml` 이다
(`real_preconditions.py` 73·315–318). 그래서 아래 **파일 수정이 모두 끝난 뒤에** 세 항목을 기록하고, C14 실행도 그 확정본
위에서 한다. 하나라도 그 뒤에 바뀌면 세 항목을 다시 쓴다.

| 바꾸는 파일 | 무엇이 바꾸나 |
|---|---|
| `vehicle.yaml` | S2·S8 바퀴, 바닥 kff(조사 앞, 총괄 2026-12-08) |
| `lidar.yaml` | S7 장착, 7a-3 (`stop_model`·`scan_load`·`scan_coverage` 와 조사 결속도 바뀐다) |
| `safety_watch.yaml` | **imu-level**(4 절), watch `current`(S3)·`wheel`(S8) |
| `obstacle_layer_real.yaml` | layer `latency_s`·`decel_mps2`(S5) |
| `obstacle_layer.yaml` | `latency_budget`(S5) |

`station/invalidation.py` 의 무효 경고는 lidar·vehicle·watch·depth 만 본다. 두 층 파일은 경고 없이 결속을 깨므로 직접 챙긴다.

## 1. 거부로 남는 칸 — 그날 채우는 순서

순서는 C2 IWDG(시험 이미지, 최종 굽기 **전**) → 최종 이미지 굽기 → C3 → C11 → S5 측정(C2 `s5_safety`·C13 값) → C13 파일 수정 →
결속 항목 기록이다. 보드 줄은 MCU 가 붙은 Jetson 에서 치고, 장치는 `/dev/forklift-mcu` 다. `D=` 는 실행마다 새 폴더다.

### 1.1 C2 `iwdg_evidence` (최종 굽기 전, 약 15 분)

- ① 제어 주기 정지 → IWDG 리셋: `fw-stall` 이미지(`build_fw stall -DFW_TEST_IWDG_STALL=5`, `2026-11-12-arrival-day-procedure.md`
  56)를 굽고 친다.
  ```bash
  $B1 .venv/bin/python tools/bringup.py record --device /dev/forklift-mcu --out $D/run.jsonl --seconds 30 --markers
  # 전원을 넣고 STATE 가 들어오기 시작하면 Enter 한 번(사건 0)
  $B1 .venv/bin/python tools/bringup.py analyze --record $D/run.jsonl --marker 0 --kind iwdg | tee $D/result.json
  ```
  표시 뒤 약 5 s 에 STATE 가 끊기고 다음 부팅이 `new_boot_reset_cause == "IWDG"` 이면 된다.
- ② 외부 리셋 → 출력 차단: `fw-open` 받침대에서 외부 NRST 버튼(U2 9 번–GND 로 뺀 선)으로 한다. 오실로스코프가 필요하다.
  ```bash
  $B1 .venv/bin/python tools/bringup.py commission --device /dev/forklift-mcu --out $D/run.jsonl --axis L --duty 0.05 \
    --seconds 1.5 --power-switch-in-hand --markers   # 바퀴가 도는 동안 NRST 를 누르는 순간 Enter
  $B1 .venv/bin/python tools/bringup.py analyze --record $D/run.jsonl --kind iwdg --marker 0 | tee $D/result.json
  ```
  도구 결과는 `aborted == "authorization_revoked"` 가 정상이다. 합격은 MTR_SLEEP low·모터 전류 0 을 스코프로 보고 판정한다.
- 합격은 53.8 ms + 1 ms + ② 실측 ≤ 100 ms 이다(② 실측 ≤ 45.2 ms). 기록의 `binds.commit` 은 **최종 이미지의 커밋**이어야 한다
  (`real_preconditions.py` 423–427). 그래서 ①② 를 굽기 전에 최종 커밋을 정해 둔다.

### 1.2 최종 이미지 굽기 → C12 `firmware_build`

최종 이미지를 한 번 굽는다. 보드 승강 상한 0.02 m/s 와 `autonomy.yaml` `lift_rate_mps`(0.02 이하로 고치는 일은 콘솔-실차자율의
항목 1 PR)를 맞춘 뒤에 굽는다. C12 기록은 경고 쪽으로 열리지만, C11 은 `firmware_build.binds.board_lift_rate_max_mps` 를
읽으므로(`real_preconditions.py` 606–610) 이 값은 쓴다. 이 뒤로 다시 구우면 C1·C2·C3·C11·C12 를 다시 확인한다.

### 1.3 C3 `fault_detection` (약 5 분)

- 엔코더 고장 주입: 차를 띄우고 `bringup.py step --wheel left --target 0.8` 로 돌리는 동안 엔코더 커넥터를 뽑는다(또는 A/B 를
  바꾼다). 정해진 시간 안에 `FAULT` 가 걸리면 된다(`2026-11-12-arrival-day-procedure.md` 323–328).
- 입력 나이 초과 정지: **실차용 도구와 절차가 없다.** `--hil-inject` 는 HIL 전용이다(`real_autonomy.py` 1473–1475). 3 절의
  "그날 정할 것"에 올린다.
- binds 는 `board_serial`·`product` 다.

### 1.4 C11 `lift` (약 10 분, 낙하 방지 블록과 함께)

- 시험 팔레트를 포크에 올리고 목표 높이(`lift_target_m` × 100 cm)와 가장 불리한 높이까지 띄운다. 수단은 승강 시운전 축
  (`bringup.py commission --axis H --duty … --seconds … --window LO HI --power-switch-in-hand`)이나 손이다.
- 높이마다 받침을 빼고 **주 전원을 끈 뒤** 60 s 뒤의 처짐을 줄자로 cm 단위로 잰다. 바닥과 목표 높이에서 줄자 값과 `STATE lift_m`
  을 같이 적는다.
- 처짐 한도는 총괄 결정(`sag_limit_decision_id`)이다. 측정 전에 받아 둔다.
- 형식(`real_preconditions.py` 617–655):
  ```yaml
  lift:
    status: pass
    evidence: docs/validation/<날짜>-real-c11-lift.md
    date: 2026-12-..
    binds: {board_serial: "<USB 일련번호>", lift_target_m: 0.20, lift_rate_mps: <autonomy.yaml 값>,
            test_pallet: "<S10-A pallet.id>", lift_mechanism: "<기구>", pallet_mass_kg: <kg>}
    origin: {state_lift_m_at_floor: <|값| ≤ 0.005>, tape_cm_at_target: <cm>, state_lift_m_at_target: <m>}
    hold:
      - {raised_cm: <목표>, sag_cm_after_60s: <cm>}
      - {raised_cm: <가장 불리>, sag_cm_after_60s: <cm>, worst: true, worst_reason: "<이유>"}
    sag_limit_cm: <cm>
    sag_limit_decision_id: "<총괄 결정 ID>"
  ```
  `test_pallet` 은 운영 실행이 읽는 S10-A(2 절의 등록본)의 `pallet.id` 와 같아야 하므로 등록 뒤에 쓴다.

### 1.5 S5 정지 시험 (최종 이미지, 바닥) → C2 `s5_safety`·C13 값

- 받침대에서 다섯 가지(만료·통신 끊김·DISARM·콘솔 STOP·게임패드 놓음)를 한 번씩 한 뒤 바닥으로 간다.
  ```bash
  # 바닥 0.05 m/s: 링크 끊김(최대 유효시간 DRIVE 직후)과 DISARM 을 한 번씩
  $B1 .venv/bin/python tools/bringup.py scenario --device /dev/forklift-mcu --out $D/run.jsonl --kind tx_cut --floor \
    --power-switch-reachable --rate 0.4 --output-response-ms <X> --stop-time-ms <X> --stop-distance-mm <X>
  # 같은 줄에 --kind disarm. 0.132 m/s 는 --rate 1.06 으로 같은 두 가지를 한 번씩 더
  ```
  합격은 `external.<항목>.pass == true` 이고, `tx_cut` 은 `worst_case.met == true` 여야 한다. 문턱은 출력 반응 100 ms, 정지
  500 ms·100 mm 다(`bringup.py` 131–134).
- 이 기록에서 C13 의 layer `latency_s`(정지 반응)·`decel_mps2`(바닥 정지 거리에서 계산)와 `latency_budget` 을 정한다. C9
  `s10_speed` 의 시험 속도도 이 시험을 통과한 속도다.
- Jetson 강제 재부팅 정지와 최종 이미지의 주 전원 차단은 **절차가 없다**(주 전원 절차는 `fw-open` 받침대용이고 Jetson 재부팅은
  "미완료"로 남아 있다, `2026-11-12-arrival-day-procedure.md` 377–396). 3 절에 올린다.

### 1.6 C13 파일 수정 → 결속 항목 기록 (날 D)

1. 값을 쓴다. 모두 `provenance.measured: true` 를 단다(판정은 그것만 본다, `real_preconditions.py` 572).
   - `obstacle_layer_real.yaml` `permission.latency_s`·`decel_mps2` 와 그 `stop_model` provenance
   - `obstacle_layer.yaml` `latency_budget.seconds` 와 provenance (`tools/real_layer_budget.py` 는 층 계산 시간만 재므로 이
     값의 근거가 아니다)
   - `safety_watch.yaml` `current`(S3)·`wheel`(S8)
2. 0 절의 파일이 모두 확정됐는지 본 뒤 다섯 해시를 낸다.
   ```bash
   sha256sum config/real/obstacle_layer_real.yaml config/real/obstacle_layer.yaml \
     config/obstacle_odometry_age_team_spec.json "$(readlink -f config/real/vehicle.yaml)" config/real/safety_watch.yaml \
     config/real/lidar.yaml
   ```
3. C14(3 절)를 이 확정본 위에서 돌린다.
4. 마지막으로 `s10_preconditions.yaml` 에 `s5_safety`(binds `board_serial`·`product`·`stop_files`)·`stop_model`(binds
   `stop_files`·`lidar_sha256`)·`jetson_load` 를 쓴다. `stop_files` 의 키는 `layer`·`budget`·`odometry_age`·`vehicle`·`watch`다.

## 2. 등록 → 운영 인계와 운영 명령 줄

등록(조사 현장 한 장의 "등록")이 쓰는 것은 다음과 같다(`real_survey_register.py` 135·298·500, `site_pointer.py` 22–37).

- `<조사 폴더>/s10a_b<k>_r<j>.yaml` — 운영 S10-A. 묶음 뿌리 바로 밑이 아니라 조사 폴더 안이다.
- `<조사 폴더>/site_record.yaml`, `$SLAM_BUNDLE_ROOT/site_registry.yaml`
- `$SLAM_BUNDLE_ROOT/current_site.json` — 지금 운영 현장. 위 세 경로와 해시가 들어 있다.

운영 실행은 아직 이 포인터를 읽지 않고 SLAM 브리지도 띄우지 않는다. 그래서 그날은 **터미널 둘**로 돌린다. 이 임시 절차는
자동 기동과 `current_site_refusal` 을 넣는 다음 PR 이 머지되면 바뀐다. 그 PR 뒤에도 띄워 둔 브리지 소켓을 넘기는 길은 남는다.

```bash
# 포인터에서 경로를 읽는다(운영 실행은 이 경로를 그대로 받아야 한다)
eval "$(.venv/bin/python -c 'import json,os,shlex; p=json.load(open(os.environ["SLAM_BUNDLE_ROOT"]+"/current_site.json")); [print(f"{k.upper()}={shlex.quote(str(p[k]))}") for k in ("s10a","site_record","registry","bundle_root")]')"
SCAN_DIR=$(.venv/bin/python tools/scan_service.py --print-scan-dir)

# 터미널 1: 운영 브리지(현재 현장의 묶음·파라미터·레이저로 뜬다). 준비되면 JSON 한 줄의 "socket" 을 읽는다
$B1 .venv/bin/python tools/real_slam_bridge.py --bundle-root "$SLAM_BUNDLE_ROOT" --out ~/hwday/slam_$(date +%H%M%S)

# 터미널 2: 실행 전 점검(보드는 읽기만 한다) → 운영 실행
$B1 .venv/bin/python tools/real_autonomy.py --run --client real --device /dev/forklift-mcu --precheck --s10a "$S10A"
$B1 .venv/bin/python tools/real_autonomy.py --run --client real --device /dev/forklift-mcu \
  --scan-socket "$SCAN_DIR/scan_sdk.sock" --slam-bridge <터미널 1 의 socket> \
  --s10a "$S10A" --site-record "$SITE_RECORD" --registry "$REGISTRY" --bundle-root "$BUNDLE_ROOT" \
  --imu-device d435i --out-dir ~/hwday/run_$(date +%H%M%S)
```

- `--registry` 기본값은 시뮬레이션 등록부(`config/slam_map_bundles.yaml`)이고, `--s10a` 기본값은 `config/real/s10a.yaml` 이다
  (`real_autonomy.py` 226·1516·1524). 둘 다 **반드시 등록본을 준다**.
- `--out-dir` 은 새 폴더여야 한다. `--duration-s` 는 생략하면 계산된다. 콘솔을 랩톱에서 보려면
  `--host <Jetson 주소> --console-lan --console-origin-host <랩톱 주소>` 를 더한다.
- 브리지는 연결 하나를 받고 그 연결이 닫히면 끝난다. 실행마다 터미널 1 을 다시 띄운다. 등록을 다시 했으면 `eval` 줄부터
  다시 한다(포인터가 바뀐다).
- 운영 A–D 는 실행 인자로 고르지 않는다. 브리프의 네 경우는 팔레트·장애물·시작 위치의 배치로 정해지고, 콘솔에서 등록 팔레트로
  제출하면 A 경로(등록 자세), 인식으로 제출하면 B/C 경로(실차-인식 범위)다. 배치를 바꿀 때마다 등록(`check_pallet_pose`·
  `destination` 은 `site_layout` 의 첫 팔레트·하역지에서 온다)을 다시 하고 위 줄을 다시 친다.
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
   $B1 .venv/bin/python tools/real_observe.py --device /dev/forklift-mcu --out ~/hwday/obs_$(date +%H%M%S).jsonl --seconds 120 \
     --scan-socket "$SCAN_DIR/scan_sdk.sock" --imu --owner d435i \
     --slam <터미널 1 의 socket> --slam-bundle <터미널 1 준비 줄의 bundle> --s10a "$S10A"
   ```
   `exit 0` 이고 `<out>.ok` 가 생기면 된다. 재생은 첫 유효 STATE 뒤 40 s 이상을 요구하므로 120 s 로 잡는다. 판정 도구는
   DRIVE 후보 500 개 이상(50 Hz 로 10 s 이상)을 요구한다.
3. **재생 HIL**(장치 없음, MCU 모형 `build/rehearsal_mcu_model/mcu_model` 은 `tools/hwday/jetson_setup.sh` 가 만든다).
   브리지를 다시 새로 띄운다.
   ```bash
   $B1 .venv/bin/python tools/real_autonomy.py --run --hil --hil-model build/rehearsal_mcu_model/mcu_model \
     --hil-slam-bridge <새 socket> --replay ~/hwday/obs_<…>.jsonl --duration-s 120 \
     --s10a config/real/s10a_registered.yaml --out-dir ~/hwday/c14_$(date +%H%M%S)
   ```
   `imu: required`(`autonomy.yaml`)이면 `imu.yaml` 의 지연 상한이 있어야 재생이 열린다. 총괄 결정(2026-12-08)으로 재생에는
   **가정 5 ms 를 가정 표시로** 허용한다. 지금 재생 조립은 `timing.measured` 만 보고(`replay_assembly.py` 113–133)
   `basis: engineering` 승인은 읽지 않는다. 그래서 이 줄은 그 승인을 재생에서 읽게 하는 작은 PR 뒤에 열린다. 그 PR 전에는
   `replay_needs_bound:…:delay_bound` 로 거부된다.
4. **판정**(파일만 읽는다).
   ```bash
   .venv/bin/python tools/jetson_load_check.py ~/hwday/c14_<…> --lidar config/real/lidar.yaml --json ~/hwday/c14_<…>/c14.json
   ```
   `exit 0` 이 통과, 1 실패, 2 판정 불가다. 출력의 `proposed_entry` 를 1.6 의 4 단계에서 `jetson_load` 로 옮긴다(binds
   `stop_files`·`scan_image_tag`·`scan_image`·`scan_mode`·`scan_ranges`·`no_return_policy_sha256`).

## 4. D435i 수평 기준 — `imu-level` (약 3 분, MCU 없음)

`safety_watch.yaml` 의 `imu.level_ref` 를 쓴다. ARM 의 `imu_not_level`(기준에서 5° 이내, `safety_watch.yaml` 46)이 이 값을 본다.
**`safety_watch.yaml` 을 바꾸므로 0 절의 결속 항목보다 먼저** 한다.

```bash
# 선행: camera-mount 가 끝나 있어야 한다(아니면 mount_not_measured). 차를 시작 테이프 위에 세우고 데크에 수평계를 올린다
$B1 .venv/bin/python tools/real_calibrate.py imu-level --deck-level-deg <수평계 값, ≤ 0.5>
```

- 5 s 연속 정지 구간을 받는다. `exit 0` 이면 기록됐고 2 면 거부(아무것도 안 씀), 4·5 는 기록 뒤 후처리 실패다
  (`real_calibrate.py` 640–651·717–719). 출력의 `voids:` 줄을 0 절 표와 대조한다.
- 다시 장착했으면 `invalidate-mount` → 재장착 → `camera-mount` → `imu-level` 순서다(`real_calibrate.py` 11–12).
- 기본 구성에서는 `imu-level` 보다 앞에서 `imu:unqualified`(C7: `imu.yaml` 지연 상한)로 먼저 걸린다. 둘 다 세션 `imu` 우회가
  있다.

## 5. 그날 정할 것 (총괄)

- C2 `s5_safety` 의 Jetson 강제 재부팅 정지와 최종 이미지 주 전원 차단: 도구·절차가 없다. 기존 `fw-open` 받침대 주 전원 결과로
  대신할지, 그날 손 절차(스위치 + 영상)로 할지.
- C3 입력 나이 초과 정지: 실차에서 일으킬 수단이 없다. HIL 근거로 `approved_limited`(`decision_id`)를 줄지.
- C11 처짐 한도(`sag_limit_decision_id`).
