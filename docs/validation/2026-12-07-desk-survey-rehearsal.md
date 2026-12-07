# 사무실 조사 책상 리허설 — Jetson 에서 조사 → 빌드 → 등록 (2026-12-07)

총괄 지시(2026-12-07): 하드웨어 날 사무실 조사의 줄([현장표](../plans/2026-12-03-real-survey-field-sheet.md))이 차의 Jetson 에서
한 줄씩 도는지 미리 본다. 총괄이 Jetson 에서 명령을 돌렸고, 이 문서는 그 결과와 기록 분석이다. 차는 책상 위에 세워 둔 채였고
무장하지 않았다. 그래서 이 리허설은 조사 기록·빌드·등록 경로의 확인이고, 주행이나 지도 품질의 확인이 아니다.

**장비.** Jetson `forklift-jetson`(사용자 `zetin`, R39.2.1), 보드 `/dev/forklift-mcu`, A2M12 스캔 서비스(`forklift-scan`), 조사 묶음
뿌리 `~/rehearsal/bundles`. `lidar.yaml` 의 장착은 아직 재지 않았다(S7 전). 다리에는 허가용으로만 `--lidar-mount 0.22,0,1.05,0` 을
줬다. 조사 머리줄에는 `lidar.yaml` 의 식별만 들어가므로 지도는 `lidar.yaml` 의 명목 장착(빌드 기준 `laser_xyz_yaw` −0.12, 0,
1.05, 0)으로 그려졌다. 보드 STATE 에는 내내 `LIFT_SENSOR_INVALID` 가 있었다(승강 센서 미연결).

| 단계 | 하는 일 |
|---|---|
| R2 | 조사 다리를 띄우고 콘솔 조사 카드로 [조사 시작] → M1·M2·M3 → [조사 끝] |
| R3 | `tools/real_survey_build.py all <조사 폴더> --site-layout <배치>` |
| R4 | `tools/real_survey_register.py` 로 등록 |

## 1 회차 — main 46b15453

- **R2 통과.** 콘솔 조사 카드는 브라우저 강제 새로고침(Ctrl+Shift+R) 뒤에 보였다(옛 `main.js` 가 캐시에 있었다). 다리의 끝줄은
  `ended`, 표시 3 개(M1·M2·M3), 스캔 517, dropped 0, write_errors 0, record complete true 였다. 텔레옵 루프 overruns 는 616 이었다.
  `survey.jsonl` 과 `.ok` 가 남았다.
- **R3 실패.** 약 20 s 만에 끝났다. 끝줄은 `{"registrable": false, "ok": false, "reason": "build_incomplete: final,fit,site_check,l4"}` 였다.
  - 덤퍼는 미리 만든 것이 쓰였다.
  - 첫 주행(`first/drive.json`)이 스캔을 **4 개만** 보냈다.
  - 문제는 `marks_share_a_still` ×2, `startup_not_still`, 끝 문제 `end_no_scan` 이었다.
- **R4.** 빌드 산출물(`site_survey_b1.json`)이 없어 입력 단계에서 끝났다(exit 2).

## 원인 — STATE 지연 상한

빌드는 STATE 하나하나의 `delay_bound_s` 가 `RUN_STATE_DELAY_S`(0.05 s) 이하일 때만 그 STATE 로 스캔의 자리를 정한다
(`odom_history.odom_entry` 의 `included`). 1 회차 기록에서는 이 값을 넘은 STATE 가 27 % 였다. 그 STATE 를 지나는 스캔은
`pick_odom` 이 `broken` 으로 버렸다(126 개). 그래서 [조사 시작] 뒤 시작 정지 2 s 안에서 시작 스캔 다섯을 채우지 못했다
(`startup_not_still`). 끝 노드와 키프레임은 시작 다섯 뒤에만 고르므로 `end_no_scan` 이 나왔고, 스캔도 4 개만 갔다.

지연의 출처는 다리가 시리얼을 읽는 간격이다. 한 번 읽을 때 STATE 가 2 개(20 ms)가 아니라 5–7 개(50–70 ms)씩 들어왔다. 이렇게
묶인 STATE 의 앞쪽 것은 늦게 찍힌다. Jetson 이 reference 커널이었고, 텔레옵 루프의 스캔 층 갱신(스캔마다 50–76 ms)이 50 Hz 주기
안에서 돌았다. 그래서 루프가 자주 밀렸다(overruns 616).

같은 기록을 상한 0.1 s 로 다시 고르면 STATE 가 모두 들어간다. 시작 다섯이 차고 끝 노드도 나가며, 남는 문제는 책상이라 생기는
`marks_share_a_still` 둘뿐이다. 이 비교와 원인은 Codex 교차검증(2026-12-07)에서도 재현됐다.

## 2 회차 — main 7f6edb39 (#812 스캔 작업자, #815 numba)

스캔 층 갱신을 작업 스레드로 옮긴 #812 와 커널을 numba 로 바꾼 #815 를 Jetson 에 반영하고 R2·R3 를 다시 했다. 시작 문구는
`kernels: numba (warm-up 0.4 s, cache fresh 3)` 였다.

- **R2 통과.** 표시 3 개, 스캔 363, dropped 0, record complete true. overruns 는 28 이었다(1 회차 616).
- **R3.** 끝줄은 여전히 `build_incomplete: final,fit,site_check,l4` 다. 그러나 첫 주행은 스캔 5 개를 보냈고(processed 2, skipped 3),
  문제는 `marks_share_a_still` 둘뿐이며 `end_problems` 는 비었다. `startup_not_still` 과 `end_no_scan` 은 사라졌다.
- R4 는 다시 보고받지 않았다. 빌드 산출물이 없으니 1 회차와 같다.

**측정** (아래 스크립트. 구간은 [조사 시작] 2 s 전부터 [조사 끝]까지):

| | 1 회차 `desk_s1` | 2 회차 `desk_s2` |
|---|---|---|
| 구간 / STATE | 12.46 s / 1446 | 12.51 s / 1451 |
| `delay_bound_s` 최소 · 중앙 · 90 % · 99 % · 최대 (ms) | 10.7 · 32.6 · 65.2 · 75.2 · 80.1 | 10.5 · 22.2 · 30.0 · 33.2 · 34.3 |
| 50 ms 초과 | 397 개 (27.5 %) | 0 개 |
| 빌드가 쓰는 STATE (`included`) | 72.5 % | 100 % |
| 한 번 읽을 때 STATE 수 (읽기 횟수) | 2 개 186 · 5 개 15 · 6 개 135 · 7 개 26 (그 밖 3) | 2 개 705 · 3 개 13 · 1 개 2 |
| 상한 0.05 s 에서 보낸 스캔 / `odom_broken` | 4 / 126 | 5 / 0 |
| 상한 0.05 s 의 문제 | `marks_share_a_still` ×2, `startup_not_still`, `end_no_scan` | `marks_share_a_still` ×2 |
| 상한 0.1 s 로 다시 고르면 | 5 개, `marks_share_a_still` ×2 | 같음 |

**결정 (총괄, 2026-12-07).**

- 조사 빌드에 따로 STATE 지연 상한을 두는 안((나))은 하지 않는다.
- 다리에서 STATE 를 별도 스레드로 받는 안((다))도 하지 않는다.
- 2 회차의 측정은 차를 세워 두고 무장하지 않은 상태다. 하드웨어 날 첫 실제 조사의 빌드에서 `drive.json` 의 `counts` 에
  `odom_broken` 이 0 인지 본다. 0 이 아니면 총괄에 알린다(현장표 빌드 단계).
  - 총괄이 같은 브랜치 계열로 잰 무장 중 50 Hz 주기는 p99 23.8 ms, 최대 27.9 ms 였다.

## 책상의 한계

차가 움직이지 않으므로 다음은 이 리허설로 확인되지 않았다.

- 세 표시가 한 정지 구간을 같이 쓴다(`marks_share_a_still`). 그래서 빌드는 표시 맞춤(fit)부터 진행할 수 없다.
- 키프레임이 생기지 않는다. 끝 노드는 시작 다섯 바로 뒤의 스캔에 붙는다(`after_end_node` 147).
- 그래서 `final`·`fit`·`site_check`·`l4` 와 등록(R4)은 실제 조사에서 처음 본다.

## 이 리허설로 바뀐 것

- #811(46b15453): 콘솔 조사 카드를 새로 만들었다(1 회차 첫 시도에서 콘솔에 조사 단추가 없었다). hwday Jetson 기본 주소를
  `zetin@forklift-jetson.local` 로 바꾸고, `jetson_sync.sh` 를 더했다. 현장표에 `SLAM_BUNDLE_ROOT`, 등록 단계, 배치 조건을 넣었다.
- #813(d7063a15): 현장표 순서를 S2·S8 → S7 → 스캔 모드 → 7a-3 → 조사로 바꿨다. 보드 고장 표시 확인(`LIFT_SENSOR_INVALID`)과
  콘솔 강제 새로고침 줄을 넣었다. `scan_check` 에 1 m 안 반사 각도 구간을 더했다.
- #814(d06b2df0): 감속비가 80 과 5 % 넘게 다르면 다시 굽는다.
- 이 문서의 PR: 현장표 빌드 단계에 `odom_broken` 확인 줄을 넣었다.

## 자료와 재현

원자료는 [`assets/2026-12-07-desk-survey-rehearsal/`](assets/2026-12-07-desk-survey-rehearsal/)에 있다. Jetson 원본은
`~/rehearsal/bundles/desk_s1/b1/survey/survey.jsonl` 과 `~/rehearsal/bundles/desk_s2/survey.jsonl` 이다. 압축을 푼 기록의
sha256 은 각 `drive.json` 의 `records[0].sha256` 과 같다.

| 파일 | md5 | 내용 |
|---|---|---|
| `desk_s1_survey.jsonl.zst` | d378b63aa818aa3c67d3a499d2ec0aba | 1 회차 조사 기록 (풀면 8.3 MB, md5 8a80812e3331802ad24f864215efbbd1, sha256 07e687b2…) |
| `desk_s2_survey.jsonl.zst` | c346723be737c7fb323d8d90987f18c9 | 2 회차 조사 기록 (풀면 5.8 MB, md5 892fee61678ecefa0305c8700487cfcf, sha256 e3d7253f…) |
| `desk_s1_drive.json` | c5910a2b74b74c3b4da8bbab8f686ec3 | 1 회차 R3 첫 주행 결과 |
| `desk_s2_drive.json` | 54d6dd79e36bf15601a937d4d5ee5e2a | 2 회차 R3 첫 주행 결과 |
| `measure_desk_survey.py` | — | 위 측정표의 계산 |

```bash
# 저장소 뿌리에서, 저장소 설정(config/real/vehicle.yaml·lidar.yaml)으로
PYTHONPATH=src python docs/validation/assets/2026-12-07-desk-survey-rehearsal/measure_desk_survey.py \
    docs/validation/assets/2026-12-07-desk-survey-rehearsal/desk_s2_survey.jsonl.zst --also-bound-s 0.1
```

입력 출처는 실물(live) 기록이고, 측정은 그 기록의 재생이다. 계산은 노트북(conda base)에서 했다. 두 기록 모두 조사
머리줄의 보정 ID 는 `32e546c55a3d38ce` 다.
