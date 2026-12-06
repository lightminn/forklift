# A2M12 Standard 모드 준비 · C14 승인 키 (2026-12-07)

총괄 결정(2026-12-07):
- ① 하드웨어 날 첫 `scan_sdk_info` 의 `ans_type` 이 Ultra(0x84)면 Standard(0x81)로 바꿔 운용한다. 사용자 결정(무반사 빔 지움, 5b)이 실제로 동작하게 하려는 것이다. 소프트웨어는 미리 준비하고, 손작업은 모드 전환 한 줄로 끝낸다. SLAM 시작 자격은 하드웨어 날 정상 흐름(시작 위치 확인)에서 자동으로 확인된다.
- ② C14 `jetson_load` 승인 키에 스캔 이미지 태그·`scan_mode`·no_return 정책 해시를 넣는다. nan0 에서 얻은 승인이 nr1 운용에 재사용되지 않게 하려는 것이다. 측정은 기존 C14 절차 그대로 하고 손작업은 늘리지 않는다.

## 1. 근거 — 모드별 사실

| 모드 | ans_type | 표본 주기 | 표본/s | 회전당 독립 표본(10 Hz) | 표본 간격 | 드라이버가 내는 슬롯 | 출처 |
|---|---|---|---|---|---|---|---|
| Sensitivity | 0x84 (Ultra capsule) | 63 µs | 15,873 | ≈1,587 | 0.227° | 1,800 (0.2°, ×5 배수) | 공개 실측(A2M12 펌웨어 1.32, model 0x2C, hw 6), 데이터시트 Enhanced 16 kHz·0.225° |
| Standard | 0x81 (일반 노드) | 252 µs | 3,968 | ≈397 | 0.907° | 720 (0.5°, ×2 배수) | 공개 실측(같은 장치). 데이터시트는 Enhanced 모드만 적고 "이전 SDK 규약 지원"이라고만 한다 |

- **출처**:
  - takumi-abe/M5Stack_RPLiDAR README "A2M12 scan modes observed"(2026-12-07 확인).
  - Slamtec A2M12 데이터시트(RobotShop 사본, 2022-04 판) Specification 표.
  - 둘 다 우리 장치를 잰 값이 아니다. 정본은 하드웨어 날 첫 `scan_sdk_info` 다.
- **슬롯**:
  - 고정 커밋 `sllidar_node.cpp` 439–443 은 `angle_compensate` 배수를 `size_t(⌊1e6/us_per_sample/10⌋/360 + 1)` 로 정한다. 그래서 회전당 슬롯은 360 × 배수다.
  - 표본 하나가 배수만큼 이웃 슬롯을 같은 값으로 채운다(497–510). Standard 에서는 표본 하나가 0.5° 슬롯 두 칸을 채운다.
  - 하드웨어 날 판정 `beams_min 400`(judge.py)과 5a 의 유효 50 % 는 이 슬롯을 센다. 그래서 Standard 에서도 판정은 통과하지만, 독립 관측의 밀도를 증명하지는 않는다.
- **nr1**: 0x81 은 규약상 일반 측정 응답이라 패치 0003 이 `nr1` 을 낸다(0x81·0x82·0x83·0x85 → nr1, Ultra 0x84·0x86 → nan0, 5b).
- **스캔 커버리지**(독립 표본 기준, 층 격자 0.05 m):
  - Standard 의 표본 간격은 r × 0.01583 rad 이다. 3.16 m 안에서는 격자 한 칸보다 촘촘하고, 표시 상한 5 m 에서는 7.9 cm(1.6 칸)다. Sensitivity 는 12.7 m 까지 한 칸 안이다.
  - 허가 lookahead 3.0 m 는 뒤차축을 따라 잰 경로 길이다. 그래서 포크 끝을 포함한 검사 영역은 센서에서 3.16 m 를 넘을 수 있다.
  - `close_gap_m` 은 이미 OCCUPIED 로 표시된 칸 사이만 메운다. 빠진 표적이나 FREE 폭은 되살리지 않는다.
  - 무반사 규칙의 `edge1`·`pad1` 은 각각 `1° + 발행 슬롯 간격` 이다(`lidar_cfg` 의 `edge_deg`·`mask_pad_deg` + 한 슬롯). Standard 720 슬롯이면 약 1.50°, Sensitivity 1,800 슬롯이면 약 1.20° 다. 20° 구역 안에는 Standard 의 독립 표본이 약 22 개 있다.
  - 그래서 Standard 에서는 먼 곳의 가는 물체가 한 스캔에서 빠질 수 있다. 50 %·SLAM 상수를 미리 바꿀 근거는 없다.
  - 대신 C5 `scan_coverage` 확인에 다음을 넣는다(4 절): 실측 회전율, 전·후진 경계 방향의 빈 통로, 좁은 표적. L4 자격과 실제 시작 검사도 같은 Standard 스트림으로 확인한다.
- **타이밍 상한**:
  - `timing.first_beam_err_s`·`basis`·`applies_to` 는 지금 모두 null 이고, 벤치 전이다.
  - 상한은 원천 사실이 `applies_to`(image_id·usb·host·ans_type·sample_period_us·baudrate)와 같은 프레임에만 쓰인다(`frame_bound`). 그래서 Sensitivity 에서 잰 상한은 Standard 프레임(0x81)에 `source_mismatch` 로 쓰이지 않는다.
  - 순서를 **모드 확정 → 7a-3 벤치(상한) → 조사·등록 → C5·C14** 로 고정한다.
  - 새로 넣는 검사 하나: `applies_to.ans_type` 은 `scan_mode` 표의 ans_type 과 같아야 한다. 다르면 설정 오류로 거부한다. `sample_period_us` 는 공개값이라 강제하지 않는다.
  - 상한이 이미 적힌 상태에서는 전환을 거부하고, 무엇을 비워야 하는지 알린다(아래 2-2).

## 2. 변경

1. `config/real/lidar.yaml`: 최상위 `scan_mode: Sensitivity` 한 곳과 `scan_modes:` 표(Sensitivity·Standard 각각의 `ans_type`·`sample_period_us`)를 넣는다. 1 절 근거는 주석으로 남긴다.
2. `tools/scan_image.py`:
   - `scan-mode` 는 YAML 라이브러리 없이 읽는다(Jetson 시스템 python).
   - **`set-scan-mode <모드>`** 는 표에 있는 모드만 받고, 그 한 줄만 바꾼다(주석 유지).
   - 타이밍 상한(`basis`·`applies_to`)이 적혀 있으면 다른 모드로의 전환을 거부하고, 비울 항목과 재벤치를 안내한다.
   - 하드웨어 날 손작업은 `python3 tools/scan_image.py set-scan-mode Standard` 한 줄이다.
3. `tools/ros2_dev.sh`: 드라이버 `scan_mode:=` 를 `scan_image.py scan-mode` 에서 읽고, 시작 줄에 모드를 찍는다.
4. `lidar_cfg.lidar_config_from`:
   - `scan_mode` 가 표에 있어야 한다.
   - 각 행은 `ans_type`·`sample_period_us` 둘을 가져야 한다.
   - `applies_to` 가 있으면 그 `ans_type` 이 모드의 것과 같아야 한다.
   - `LidarConfig.scan_mode`·`scan_mode_facts` 를 추가한다. 키가 없는 파일(시험 픽스처)은 모드 None 으로 읽는다.
5. 첫 확인(Codex r1 P2-3):
   - 새 `tools/hwday/a2m12_mode.sh` 가 **자기 드라이버를 sdk 원천으로** 10 초 띄운다. 거기서 `scan_check.py --mode-check` 가 `scan_sdk_info` 를 lidar.yaml 과 대조해 판정을 낸다.
   - 판정은 `ok`, `ultra_no_clearing`(전환 한 줄 출력), `mode_facts_mismatch`, `start_changed`, `sdk_stalled`(sdk 스트림이 창 끝 1 s 전에 끊김), `no_nr1`, `no_sdk_info` 이다. 아무것도 받지 못한 경우는 따로 exit 3, 검사 자체가 실패하면(판정 없음) exit 4 다.
   - `start_changed` 는 창 안의 드라이버 시작(`source` 의 run·start)이 둘 이상이거나, 정보가 없거나 끊긴 시작이 있거나, 정보가 서로 다를 때다. 어느 시작의 응답인지 모르므로 다른 판정보다 먼저 낸다(Codex 구현 r1 P2-3).
   - 실행에 쓴 lidar.yaml 의 sha256 을 기록한다.
   - 판정 대상인 a2m12_run·probe·permit 은 raw 원천 그대로 둔다. 7b 허가는 sdk 프레임을 쓰지 않는다.
   - `jetson_a2m12.sh` 는 Jetson 실측 뒤 같은 확인을 Jetson 에서 한 번 더 돌린다(P2-4). 동기화된 lidar.yaml 과 새로 띄운 드라이버로 확인한다.
   - 판정은 경고·안내일 뿐이고 스크립트를 멈추지 않는다. 확인 자체의 실패는 별도 경고로 낸다.
   - 7a-3 벤치 직전, Jetson 에 `forklift-scan.service` 를 설치한 뒤 `tools/hwday/jetson_scan_mode.sh`(hw-day 10a)가 서비스를 재시작하고 새 run 의 `scan_sdk.sock` 에서 같은 확인을 한다. 다른 run 의 스캔이면 경고한다. 임시 드라이버로는 전환 전에 떠 있던 서비스의 모드를 알 수 없기 때문이다(Codex 구현 r1 P2-4).
6. (넣지 않음) 층의 `no_return_unsupported` 사건에 ans_type 을 싣는 것. 층 스캔 객체(장애물 격자)를 건드리게 되므로 빼고, 하드웨어 날 판정은 5 가 맡는다.
7. C14: `ITEMS["jetson_load"]` binds 에 다음을 더한다.
   - `scan_image_tag`: lidar.yaml `scan_image` 의 그 기계 아키텍처 값. 운영과 gather 는 같은 Jetson 에서 돌므로 arm64 다.
   - `scan_image`: 실행된 이미지 ID. C5 와 같은 키이고 `applies_to.image_id` 와 비교한다. `FORKLIFT_ROS2_SCAN_IMAGE` 로 다른 이미지가 돈 경우를 막는다(P2-1).
   - `scan_mode`.
   - `scan_ranges`: 측정 실행의 `scan_sdk_info` 가 보인 형식. 모드의 것이어야 한다. Ultra 행은 nan0, 그 밖은 nr1 이다(P2-1).
   - `no_return_policy_sha256`: 운영 실행과 같은 규칙 `run_no_return_policy` 로 lidar·차체·층 바이트에서 만든 `policy_head` 를, 정렬한 JSON 의 sha256. 지움이 꺼져 있어도 해시가 있다.
   - `gather` 가 이 사실들을 모으고, 읽기에 실패하면 None 이 되어 불일치로 판정된다.
   - C14 측정 내용에는 5b 의 층 마감도 넣는다(P2-2). 승격과 계획용 스냅숏이 함께 돈 구간에서 마지막 빔부터 첫 사용까지의 지연과 마감 위반을 같은 부하 실행에 남긴다. 현장 명령은 늘리지 않는다. 채우기 순서 31 행을 고친다.
8. 문서:
   - `docs/hardware.md`: Standard 행과 슬롯 설명.
   - `docs/plans/2026-11-17-hw-day.md`: 2 단계 뒤 모드 확인과 전환 한 줄. 전환은 **노트북 하드웨어 작업 트리**(jsync 원본)에서 한다(P2-4). 전환한 뒤에는 모드 확인을 다시 하고, 벤치·조사·등록을 새로 하고, 그날 결과 PR 로 커밋한다. 다음 `sync_main.sh` 는 로컬 수정이 있으면 멈춘다.
   - `docs/plans/2026-11-20-arrival-day-sequence.md` 의 옛 타르볼 이름을 태그 기준으로 고친다(총괄 2026-12-07).
   - 채우기 순서 9 행(C5 커버리지)과 31 행(C14).
9. `tools/scan_image_build_arm64.sh`:
   - buildx 가 없으면 기존 빌더로 돌린다. CPU·메모리 상한은 기존 빌더 분기에만 적용되고, buildx 분기는 nice 만 쓴다(P3).
   - ranges 시험 확인을 넣는다. 이 스크립트는 태그 입력이 아니다.
   - 2026-12-07 노트북 빌드는 기존 빌더로 했다(이미지 `sha256:60f040628605…`, 약 6 분).

## 3. 하지 않는 것

- 기본 모드는 Sensitivity 그대로 둔다(총괄: 0x84 일 때만 전환).
- 상한 값과 applies_to 실값은 기입하지 않는다(벤치 몫).
- SLAM 시작 판정 코드, 5a 50 %, 5b 규칙 상수는 바꾸지 않는다.
- 러너·미션 코어·장애물 격자는 바꾸지 않는다. 재생 게이트 대상이 아니다(Codex 동의).
- **C14 층 마감 실측 도구는 이 PR 에 없다 — 후속: 하드웨어 날 기록에서 마감 위반이 보이면 배정(총괄 2026-12-07).** Codex 구현 r1 P2-2 의 지적은 이렇다. 31 행이 요구하는 같은 부하 실행의 첫 사용 지연·마감 위반 수와 무반사 승격·계획용 스냅숏의 동시 실행 여부를 남길 경로가 없다. `real_observe` 는 `RealLayer` 작업자를 돌리지 않고, 운영 러너는 C14 가 통과한 뒤에만 조립되며, 틱 기록에도 그 항목이 없다. 총괄 판단: 실행 중 층 지연 초과는 이미 `layer_latency_exceeded` 래치가 멈추는 쪽에서 잡고, 하드웨어 날 운영 실행 기록이 그 증거가 된다. 그래서 지금 따로 배정하지 않는다. 단, 세션 우회 `layer_timing` 을 켠 실행에서는 이 래치가 멈추지 않으므로(`real_layer.watchdog`) 그 실행의 기록은 증거로 쓰지 않는다.

## 4. 하드웨어 날 확인 (C5 `scan_coverage` 에 더함 — Standard 로 전환했을 때)

- 실측 회전율과 표본 주기(`scan_sdk_info`).
- 빈 통로에서 전진·후진 경계 방향(구역 경계에 걸리는 차량 정면·후면)의 FREE 와 무반사 지움.
- 1.5–3.5 m 의 좁은 표적(지름 5 cm 안팎)이 매 스캔 표시되는지.
- 같은 Standard 스트림으로 조사 L4 자격과 실제 시작 검사(SLAM 시작 자격)를 확인한다.

## 5. 시험(먼저)

- `scan_image.py`:
  - `scan-mode` 가 yaml.safe_load 와 같은 값을 읽는다.
  - `set-scan-mode Standard` 는 그 줄만 바꾸고, 되돌리면 바이트가 같다.
  - 주석을 유지하고, 표에 없는 모드와 반복·누락 줄을 거부한다.
  - 상한이 적혀 있으면 전환을 거부한다(`basis` 또는 `applies_to` 매핑).
  - CLI 인자를 검사한다.
- `lidar_cfg`: 표에 없는 모드와 잘못된 행을 거부한다. `applies_to.ans_type` 이 모드와 다르면 거부하고, 같으면 통과한다. 키가 없는 파일은 모드 None 이다.
- `scan_check --mode-check`: Ultra+지움 → 전환 줄. Standard+nr1 → ok. Standard 파일에 0x84 → mismatch(전환 줄 아님). 0x81 이면서 nan0 이거나 ranges 없음 → `no_nr1`. 창 안에서 시작이 바뀜 → `start_changed`. raw → `no_sdk_info`. 지움이 꺼진 Ultra → ok. 판정 대상 스크립트는 raw 원천이다.
- C14:
  - binds 가 지금 사실과 같으면 통과한다.
  - 모드(Standard 전환), 태그, 이미지 ID, ranges, 정책(지움 0·1.2, 장착 위치, 층 최소 거리) 중 하나만 바뀌어도 거부한다.
  - 옛 기록은 키마다 missing 으로 거부한다. 아키텍처를 모르면 태그 불일치다.
- 런처: `scan_mode:=<lidar.yaml 값>` 과 시작 줄. 하드웨어 날 스크립트·절차에 옛 타르볼·태그 이름이 없다.

## 6. 자체 검토

| 회차 | 검토자 | 지적 | 처리 |
|---|---|---|---|
| 원자료 | 직접 | 표본 주기(공개 실측 README), 데이터시트 16 kHz·0.225°, `sllidar_node.cpp` 439–443·497–510 의 슬롯 배수(Standard 720·Sensitivity 1,800), judge.py `beams_min 400`, 층 격자 0.05 m·lookahead 3.0 m·close_gap 0.25 m 를 원본에서 다시 읽음 | 1 절 표·커버리지 수치를 슬롯 기준으로 고침 |
| Codex r1 | 적대적 검토 | P1 없음. P2-1 C14 가 측정 원천(이미지 ID·ranges)을 묶지 않음 | 7: `scan_image`·`scan_ranges` 결속 추가 |
| | | P2-2 C14 절차가 5b 층 마감을 안 잼 | 7·31 행: 같은 부하 실행에 첫 사용 지연·마감 위반 |
| | | P2-3 `a_first_scans` 를 sdk 로 바꾸면 효과가 없거나 판정이 깨짐 | 5: 별도 스크립트·자기 드라이버, 판정 대상은 raw |
| | | P2-4 전환 적용 지점·Jetson 재확인·새 조사·등록 | 5·8: 노트북 트리에서 전환, Jetson 재확인, 벤치·조사·등록 다시 |
| | | P2-5 상한이 적힌 뒤 전환하면 진단까지 막힘 | 2: 전환 거부 + 안내 |
| | | P2-6 0.907° 로 커버리지를 보장 못 함(슬롯 복제, edge/pad, 3 m 는 경로 길이) | 1·4 절 고침, C5 확인 항목 추가, 상수 변경 없음 |
| | | P3 ranges 까지 확인·빌드 상한 범위 | `no_nr1`·`start_changed`, 9 에 적용 범위 명시 |
| Codex 구현 r1 | 적대적 검토 | P1 없음. P2-1 줄 파서가 YAML 이 읽는 다른 표기(`timing: {...}`, 4칸 들여쓰기, 블록형 `scan_modes`, `Sensitivity#tail`)를 상한 없음·다른 값으로 읽음 | `scan_image.py`: 한 표기만 따르고 나머지는 거부, 상한 부재를 못 읽으면 쓰지 않음, PyYAML 이 있으면 교차 대조 |
| | | P2-2 C14 층 마감을 남길 경로가 없음 | 3 절 후속 항목. 총괄 2026-12-07: `layer_latency_exceeded` 래치가 실행 중 초과를 잡고 하드웨어 날 기록이 증거가 되므로, 위반이 보이면 그때 배정 |
| | | P2-3 같은 정보의 재시작·뒤쪽 시작의 정보 없음을 `ok` 로 봄 | `sdk_info_seen` 이 (run, start)별로 묶고 시작 수·정보 없는 시작·정보가 끊긴 시작을 셈, `start_changed` 를 먼저 판정, 화면 문구를 `ranges nr1` 로 좁힘 |
| | | P2-4 임시 드라이버로는 설치된 서비스의 모드를 모름, 검사 실패가 가려짐 | `scan_service_mode.sh`(Jetson: 서비스 재시작 → 새 run → 그 `scan_sdk.sock`, 다른 run 이면 경고) + `jetson_scan_mode.sh`(hw-day 10a, 벤치 직전), JSON 을 먼저 쓰고 판정 줄은 그 뒤, 검사 실패는 따로 경고(exit 4) |
| | | P2-5 장착 보정이 C14 무효화를 안내하지 않음 | `no_return_policy_sha256_of` 로 보정 전후 정책 해시 비교, C14 가 옛 정책에 묶여 있으면 한 줄 |
| | | P3 `expected_ranges` 가 패치 허용 목록과 다름, 커버리지 문구 두 곳 | `NR1_ANS` 대조(그 밖은 nan0), lidar.yaml 주석·1 절 edge/pad 문구 고침 |
| Codex 구현 r2 | 적대적 검토 | P1 없음. P2-1 PyYAML 이 없으면 `"timing":`·따옴표 붙은 두 번째 `scan_mode` 를 줄 파서가 못 봄 | 최상위 줄은 모두 따옴표 없는 `key:` 한 번씩(그 밖 거부), 쓰기(`set-scan-mode`)는 PyYAML 필수(노트북 python3 에 있음), 런처의 읽기는 줄 파서만으로 |
| | | P2-2 Jetson 검사가 서비스가 실제로 읽은 설정·검사 끝의 실행을 묶지 않음 | 서비스가 시작마다 `service_status.json` 에 체크아웃·lidar.yaml sha256 을 남기고, 검사는 그 해시를 기록, 체크아웃이 다르면 경고, 끝에 같은 run 이 살아 있어야 판정 줄 출력 |
| | | P2-3 10a 와 7a-3 벤치 사이 드라이버 인계 없음 | hw-day 10a: 확인 → 서비스 정지 → 진단 변수를 켠 벤치 → 변수 제거 확인 → 서비스 시작 → 10a 다시 |
| | | P2-4 운영 `--layer` 가 다르면 보정 뒤 C14 안내가 빠짐 | `real_calibrate --layer`(기본 obstacle_layer_real.yaml) |
| | | 기존 P2-2 에 대해: 래치가 보일 때만 배정하면 닫히지 않음 — 짧은 마감 위반은 `layer_overdue` 로 회복되고, 래치가 없다는 것만으로는 승격·계획이 함께 돌았는지 모름 | **의견이 갈림.** 총괄 결정(래치·현장 기록으로 보고 후속 배정)을 따르고 Codex 의견을 총괄에 전달 |
| | | P3 `systemctl` 오류를 모두 미설치로 표시, 상태 읽기 실패 무시; 옛 정책 해시를 못 읽었을 때 `None == None` | `LoadState` 로 버스 실패와 미설치 구분, 상태 파일 파싱 실패 구분; 옛·새 정책 중 하나라도 못 구하면 "비교 못 함" 줄 |
| Codex 구현 r3 | 적대적 검토 | P1 없음. P2-1 기록한 해시가 런처·검사가 읽은 바이트와 묶이지 않음(서비스·런처·검사가 따로 읽음) | `scan_image.py scan-mode --sha`(한 번 읽은 바이트의 모드와 해시), 런처가 소켓 폴더에 `scan_launch.json`(run·모드·해시), `scan_check` 가 판정한 바이트의 해시를 요약에 남김, 검사는 둘이 같아야 판정. 서비스 상태에서 해시는 뺌(체크아웃만) |
| | | P2-2 끝에 다시 읽은 `running` 행이 드라이버 생존의 증거가 아님 | 서비스가 정리 전에 `stopping` 을 쓰고, 검사는 창이 끝난 뒤에 쓴 같은 run 의 `running` 행(`mono` 가 그 뒤)을 요구. 마지막 프레임 → 런처 종료 → 느린 정리 순서를 시험 |
| | | P3 공백 있는 경로가 `read` 로 갈라짐 | 체크아웃 비교를 Python 안에서 |
| Codex 구현 r4 | 적대적 검토 | P1 없음. P2-1 `scan_launch.json` 이 조사 소켓 이름과 겹칠 수 있음 | 이름을 `_scan_launch.json`(소켓 이름 규칙상 쓸 수 없는 이름)으로, 옛 이름의 파일은 건드리지 않음을 시험 |
| | | P2-2 창 뒤의 `running` 은 SDK 스트림 생존의 증거가 아님(raw 만 살아도 씀) | `scan_check` 가 같은 run 의 마지막 sdk 정보 프레임이 창 끝 1 s 안에 왔는지 보고, 아니면 `sdk_stalled` 판정 |
| | | P3 기록 쓰기 실패와 이름 변경 실패의 처리가 다름 | 둘 다 경고(드라이버는 시작, 모드 확인은 판정 없음) |
| Codex 구현 r5 | 적대적 검토 | P1 없음. P2 큐에 쌓인 오래된 sdk 프레임이 늦게 읽혀 신선하게 보임 | 어댑터 수신 시각(`recv_mono_ns`, 같은 CLOCK_MONOTONIC)과 마지막 poll 전에 정한 창 끝으로 비교 |
| | | P3 임시 파일 정리 실패가 여전히 시작을 막음 | `rm -f … || true`, mv·rm 둘 다 실패하는 시험 |
