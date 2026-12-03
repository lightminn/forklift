> **G4 전 예비 C.** 이 등록으로 낸 결과는 사전 등록 판정(계획 v5 9.5)의 정식 결과로 세지 않는다. 정식 판정은 G4 모형으로 C 를 다시 내서 한다.

# 자이로 v5 단계 C — G4 전 예비 실행 등록 (2026-12-03)

- 계획: [`2026-10-21-gyro-heading-odometry.md`](2026-10-21-gyro-heading-odometry.md) 9 장(v5).
- 지시: 사용자 "걍 C 내봐"(2026-12-03, 총괄 forklift-main 전달). 9.7 순서(G4 → B → A4 G4 모형 재실행 → A6 → A7 → C) 가운데 G4·B·A4 재실행을 건너뛰고, 지금 있는 모형으로 C 를 낸다.
- 9.4 의 팔·지표·seed, 9.5 의 판정 규칙, 9.6 의 묶음 규칙은 그대로 쓴다. 다른 것은 자이로 팔의 모형과 그 나이 표뿐이다.

## 1. 자이로 팔의 모형

| 파일 | 내용 | sha256 |
|---|---|---|
| `config/gyro_model_d435i_v5_prelim_c.yaml` | 10-27 모형(`gyro_model_d435i_static_20261023.yaml`, 10-23 정지 책상 기록 적합)의 수치 그대로 + `rate_source: pose_delta`, `warm_up: exponential`, `warm_up_powered_s: 0`, `bias_estimator: E2` | `cde2a678…`(`GyroModel.load` 해시) |
| `config/obstacle_odometry_age_team_spec_gyro_v5_prelim_c.json` | A6 나이 표(ws1 잡 23601) | `0d899fa5…` |
| `config/obstacle_layer_single_team_spec_gyro_v5_prelim_c.yaml` | 조향 팔의 층(`obstacle_layer_single_team_spec.yaml`)과 `odometry_age` 만 다름 | `2b344b41…` |

- 데움은 10-27 적합의 A 0.0318 °/s·τ 451.4 s 를 포화형으로 수직축에만 넣는다. 10-27 적합의 종류가 지수형이었다.
- E2 는 A4 를 10-27 모형으로 돌렸을 때의 예비 선택이다([결과](../validation/2026-12-03-gyro-a4-screen-1027.md): 방향 최대 중앙값 0.270 rad, 조향 0.332 rad).
- `tests/unit/test_gyro_model_v5_prelim_c.py` 가 세 가지를 고정한다:
  - 10-27 과 다른 필드는 넷뿐이다.
  - 나이 표가 러너의 표 계약(`odometry_table_problem`)을 통과한다.
  - 층이 조향 팔과 나이 표만 다르다.

## 2. 한 선행

- **A6 나이 표.** `tools/p0a_measure.py age --odometry-heading gyro --gyro-model config/gyro_model_d435i_v5_prelim_c.yaml --draws 5` 를 V-G2 1 차 조향 s0–s2 에 돌렸다.
  - 입력: 10-27 때와 같다. gdrive `ws1-cleanup-20261028-e/e28_c1_gyro_fit.tar.zst` 를 md5 일치 확인 뒤 풀었고, 끝나고 지웠다.
  - 15 회 모두 첫 편향을 잡았다. 편향 갱신은 실행마다 10·254·259 회다.
  - 누적 상한: 5 s 0.0090 m·0.0100 rad, 10 s 0.0300 m·0.0190 rad. 10-27 표는 0.0105 m·0.0138 rad, 0.0341 m·0.0266 rad 였다.
  - 같은 잡에서 10-27 모형의 표를 이 트리로 다시 만들었다. 커밋된 표와 숫자·잡음 기록·실행별 최대·갱신 횟수가 모두 같았다(A7 의 옛 모형 재현).
- **C 등록.** 3 절.

## 3. 뺀 선행과 그 영향

- **G4 실측과 B 맞추기를 뺐다.**
  - 자이로 팔의 잡음·편향·데움·걷기·LSB 는 10-23 정지 책상 기록(2.2 h) 값이고, 축척·장착은 가정값이다.
  - 그래서 결과는 "10-27 모형 + 시뮬" 의 비교다. G4 모형(데움 종류·A·τ·걷기)으로 바뀌면 달라질 수 있다.
- **A4 의 G4 모형 재실행을 뺐다.**
  - 추정기는 10-27 모형에서 뽑은 E2 다.
  - G4 모형에서 다른 추정기가 뽑히면, 이 결과는 정식 자이로 팔을 대표하지 않는다.
- **A7 재생 게이트를 다시 돌리지 않았다.**
  - 이번 변경은 설정·나이 표·시험·문서뿐이다. 러너·미션 코어·장애물 층 코드는 그대로이고, 실행 코드는 main `441ff563` 이다.
  - A1–A3 의 게이트는 #702 에서 통과했다.
  - 옛 모형 나이 표 재현은 2 절에서 다시 확인했다.
  - 실행이 틀릴 영향은 없다.
- **최종 트리 전체 시험을 C 뒤로 미뤘다.**
  - C 묶음이 도는 동안 그 옆에 CPU 잡을 내지 않는다는 규칙 때문이다. C 가 끝난 뒤 이 브랜치의 PR 에서 한 번 돌린다.
  - 실행 코드는 main 그대로라 실행에는 영향이 없다.
- **C-a 의 강체 기준 실행(`RIGID_RUN`)을 넣지 않았다.**
  - 순회 조사는 장면을 내보내지 않는다. 그래서 `moving` 검사는 미실행이 되고 `survey_report.ok` 가 거짓일 수 있다.
  - 9.5 의 "비교에 쓸 수 있는 조사 지도" 조건에는 `moving` 이 없다. 그래서 판정에는 영향이 없다(자율 조사 계획 2026-10-27 의 처리와 같다).
  - 그 대신 순회·번들이 성공해도 런처가 종료 코드 1 을 낼 수 있다(`survey_report.ok` 거짓). 그러니 Slurm 의 FAILED 만 보고 다시 돌리지 않는다. 판정은 `survey_report` 의 9.5 항목으로 한다.

## 4. 등록

- **스냅숏.** 실행은 이 문서를 담은 커밋의 스냅숏 하나에서 두 팔 모두 돌린다. 이름과 커밋은 결과 문서에 적는다.
- **seed.** 9.4 그대로다.
  - C-b: line_1 30–34(예비 45), line_2 35–39(예비 46), aisle_rack 40–44(예비 47).
  - C-a: 홀 20–27(예비 28·29).
  - C0: riib line_1 seed 99, 조사 seed 98.
  - v1–v4 의 조사는 SEED 0–5 를, T2 는 riib seed 0–6 을 썼다. 위 seed 는 이 계획과 T2 가 쓰지 않은 것이다.
- **riib 장면.**
  - `tools/riibotics_isaac_scenes.py --slot-markers --rack --side-room` 을 이 계획의 첫 스냅숏(`gv5c_5c65191c`)에서 만들었다. 장면 생성 코드는 실행 스냅숏과 같다.
  - 위치: ws1 `test_runs/riibotics/scenes_gv5c_5c65191c`.
  - 런처 기본(`MARKERS`·`RACK`·`BOTTOM_DECK=auto`·`SIDE=auto`)으로 실제 장면은 `line_1_m_side`(`52d93e76…`)·`line_2_m_side`(`6f906e7e…`)·`aisle_rack`(`73a8404d…`)이다.
- **조사 장면과 순회.** V-G2 3 차의 방법(계획 4.3·4.5)을 그대로 쓴다.
  - 장면: [`scenes.py`](../validation/2026-12-03-gyro-c-prelim/scenes.py) 가 V-G2 2 차 조향 SEED 0 실행의 인자와 그 seed 로 `bay_planning_sweep.factory_scene` 을 이 트리에서 돌린다. 옛 스냅숏 안을 가리키던 `factory_layout` 은 이 스냅숏의 같은 파일로 읽는다.
  - 순회: `survey_tour.py plan --tour config/slam_survey_tour.yaml --reference-run <U16> --margin-m 0.3 --refine 6`([`tours.sbatch`](../validation/2026-12-03-gyro-c-prelim/tours.sbatch)).
  - U16 과 V-G2 2 차 실행 인자는 gdrive `ws1-cleanup-20261022` 보관본에서 필요한 파일만 md5 확인 뒤 되살렸다(ws1 `test_runs/gyro_v5_c_prelim/restore/`).
  - 같은 seed 의 두 팔은 같은 순회 파일을 쓴다. 장면 해시가 Isaac 실행과 맞는지는 각 조사의 `tour_scene_matches` 가 확인하고, C0 에서 먼저 본다.
  - 순회 결과(파일 sha256·길이·판정 칸·준비 완료 조건)는 5 절에 적는다.
- **런처 인자.**
  - riib: [`make_runs.py`](../validation/2026-12-03-gyro-c-prelim/make_runs.py) 의 목록을 `tools/isaac_bundle.py` 로 돌리고, 내부 재시도는 `--retries 2` 다. 두 팔 모두 런처 기본이고, 자이로 팔만 `GYRO=measured GYRO_MODEL=… GYRO_LAYER=…` 를 더한다.
  - riib 목록은 제출 전에 매번 `tools/isaac_bundle.py check --kind riib` 를 통과시킨다. 묶음은 그 검사가 남긴 `.preflight.json` 이 없으면 거부한다.
  - 조사: `deploy/console/slam_survey.sbatch` 를 돌린다. 배속은 C0 에서 0.4, C-a 는 0.3 이다(6 절). 같은 seed 의 두 팔은 포트를 따로 준다.
  - 조사 제출 줄은 스냅숏 루트에서, 런처가 읽는 환경 변수를 모두 지운 뒤 등록한 값만 넣어 낸다. 그래서 제출하는 셸에 남은 `FACTOR`·`EXTRA_ARGS`·`SCENE_FILE` 등이 두 팔을 함께 바꾸지 못한다.
  - 짝 재실행은 `_r1`, `_r2`, … 로 이름을 늘려 앞 실행의 폴더와 겹치지 않게 한다.
- **순서와 디스크.**
  - C0 → C-b 다섯 묶음(6 실행씩, 장면 순서) → C0b → C-a 여덟 묶음(한 짝씩, 6 절) 순서로 낸다. 재실행은 그 뒤에 낸다.
  - 묶음마다 제출 직전에 `df -h /home` 으로 "묶음 최대 + 3 GB" 가 있는지 확인한다. 묶음 최대는 C0 에서 잰 실행 크기로 다시 잡는다.
  - 끝난 묶음은 판정 입력만 ws1 에 남긴다:
    - C-b: 실행마다 `run/result.json`·`riib_defaults.txt`, 묶음마다 `results.jsonl`(내부 재시도와 `infra_failed` 기록).
    - C-a: `survey_report.json`·`bundle/manifest.json`·`env.sh`·`probe.json`·`epoch_1/run/result.json`, 그리고 잡마다 `sacct` 상태(`CANCELLED`·`NODE_FAIL` 구별용)를 적은 파일.
  - 판정기에 넣을 `gyro_v5_runs/1` 목록(짝마다 시도 순서와 `external`)은 이 보존 파일에서 만든다. 정리를 넘기기 전에 그 묶음의 외부 실패 증거를 목록에 옮긴다.
  - 나머지는 정리 세션(ws1-정리-1203)이 gdrive 로 보관한다(md5 확인 뒤 원본 삭제).
  - C 묶음이 도는 동안 ws1 에 CPU 잡을 내지 않는다.
- **판정.** `tools/gyro_v5_judge.py`(9.5 그대로)를 돌린다. 결과 문서의 첫 줄에도 "G4 전 예비 C" 라고 적는다.

## 5. 순회

- ws1 잡 23614, 스냅숏 `gv5c_8c8b97c8`. 출력은 `test_runs/gyro_v5_c_prelim/tours/`(`scene_s*.json`·`tour_s*.npz`·`.stdout`), 표는 [`tour_table.py`](../validation/2026-12-03-gyro-c-prelim/tour_table.py) 로 만들었다.
- 순회 설정 sha256 은 `08d346c2…` 로 V-G2 2·3 차와 같다. U16 관측 위치 7 개가 판정 영역에 들어간다.
- F2 는 "계획 성공이고, 판정 칸 전체가 계획 반경 `CELL_RADIUS_M` − 0.3 = 2.5232 m 안" 이라는 조건이다. 모든 seed 가 채웠다.
- 장면 기하에서 옛 실행과 다른 키는 `lidar_keepout_m`·`lidar_plane_m` 둘이다. 둘 다 옛 실행 뒤에 생긴 필드다.

| SEED | 장면 해시 | 순회 파일 sha256 | 길이 | waypoint | 전환점 / 후진 | 판정 칸 | 계획 경로의 가장 먼 칸 | F2 |
|---|---|---|---|---|---|---|---|---|
| 20 | `72cb32bd…` | `666a312b…` | 318.5 m | 35 | 50 / 69.6 m | 9667 | 2.5225 m | ok |
| 21 | `377907d2…` | `4a46a53e…` | 320.5 m | 36 | 52 / 75.3 m | 9601 | 2.4250 m | ok |
| 22 | `021043dc…` | `ea3fdcad…` | 318.7 m | 35 | 50 / 69.1 m | 9640 | 2.5161 m | ok |
| 23 | `acfa4492…` | `46f73d7e…` | 317.0 m | 35 | 50 / 69.0 m | 9624 | 2.5161 m | ok |
| 24 | `11113003…` | `b26133c8…` | 318.9 m | 35 | 52 / 69.2 m | 9663 | 2.4859 m | ok |
| 25 | `9cfe0b04…` | `32b43efe…` | 319.2 m | 35 | 52 / 69.6 m | 9619 | 2.3930 m | ok |
| 26 | `364b3d72…` | `ee9e43a0…` | 318.8 m | 35 | 52 / 69.3 m | 9648 | 2.5225 m | ok |
| 27 | `b58f7c03…` | `8af4d030…` | 318.5 m | 35 | 52 / 69.0 m | 9654 | 2.3930 m | ok |
| 28 | `ec9f7a04…` | `b6265737…` | 318.7 m | 35 | 50 / 69.1 m | 9674 | 2.5161 m | ok |
| 29 | `683001f7…` | `23cea549…` | 318.4 m | 35 | 50 / 61.4 m | 9607 | 2.4232 m | ok |
| 98 (C0) | `d57a7fdb…` | `e08a7feb…` | 330.4 m | 37 | 56 / 74.4 m | 9667 | 2.5225 m | ok |

## 6. C0 결과와 C-a 조건 변경 (C-a 결과 전, 2026-12-03)

C0 는 판정에 넣지 않는다. 스냅숏은 `gv5c_2f6e78a1` 이고, 출력은 ws1 `test_runs/gyro_v5_c_prelim/{cb,ca}/c0_*` 이다. [`c0_check.py`](../validation/2026-12-03-gyro-c-prelim/c0_check.py) 는 판정기의 읽기·A0 검사를 그대로 쓴다.

- **riib 한 짝**(잡 23625, line_1 seed 99 → `line_1_m_side`, `BOTTOM_DECK=structure`).
  - A0 불일치는 없다(`setup_mismatch` = []). 두 팔 모두 complete 다.
  - 위치 최대: 조향 0.032 m, 자이로 0.037 m. 여유 감소: 1.0 mm, 4.8 mm. 금지 접촉: 0, 0.
  - 자이로 팔은 모형 `cde2a678…` 을 적었고, 나이 표는 거부되지 않았다. 첫 편향은 0.5 s(블록 1/1)다.
  - 실행당 약 0.23 GB 다.
- **조사 자이로**(잡 23627, 배속 0.4).
  - 59 분에 도착했다(330 m). 번들 저장·다시 읽기를 마쳤고, 노드 732/732 가 대응했다.
  - 덮개·`tour_scene_matches`·`judged_matches_tour` 가 모두 참이다. 9.5 의 비교 가능한 지도다.
  - 위치 최대는 0.161 m 다(9.5 의 0.10 은 본 표본 Ca2 중앙값의 기준이다). `moving` 미실행과 함께 `survey_report.ok` 가 거짓이라 Slurm 상태는 FAILED 다. 3 절대로 다시 돌리지 않는다.
  - 약 0.45 GB 다.
- **조사 조향**(잡 23626, 배속 0.4, 같은 시각 제출).
  - 시한 3 h 에 209/330 m 에서 끊겼다. epoch `result.json` 은 없다.
  - 추적기 실패 3 회가 재계획 3 회로 이어졌다. 그 밖의 순회 사건은 없다.
  - 텔레옵 상태의 58 % 가 `teleop_forbidden: pacing` 이었다(허가 한도 0, `drive_forbidden`). 중재기는 배속이 맞지 않으면 텔레옵을 막는다.
  - 벽시계로 나눈 사실:

    | 구간 | 길이 | 동시에 돈 잡 | pacing 거부(벽시계 비율) | 실시간 배율 중앙값 |
    |---|---|---|---|---|
    | 1 | 19 분 | riib 묶음(2 세션)과 자이로 조사 | 0.89 | 0.364 |
    | 2 | 38 분 | 자이로 조사만 | 0.40 | 0.369 |
    | 3 | 120 분 | 다른 사용자(ksw)의 12 CPU 잡 23637(10:32 시작) | 0.59 | 0.368 |

  - 같은 시간대 자이로 세션은 실시간 배율 중앙값 0.386, 거부 17/31 619 상태였다.
  - 원인은 가르지 않았다. 노드 부하와 함께 변하지만, 자이로만 있던 구간에도 거부가 40 % 였다. 두 팔의 틱 연산·추종·재계획이 다를 수 있다(Codex).
- **C-a 조건 변경.** C-a 결과 전에 정했다. 총괄은 "FACTOR 0.3·시한 4 h" 를 예비 C 의 실행 조건 변경으로 승인했다.
  - 두 팔 모두 `FACTOR=0.3` 이다(V-G2 3 차의 값; 9.6 의 0.4 대신).
  - 시한 5 h 는 승인한 4 h 와 따로 내가 정했고, 총괄에 알렸다. 근거는 두 환산이다. 하나는 자이로 59 분을 배율만으로 바꾼 약 79 분이다. 다른 하나는 0.4 조향 실행의 진행률을 그대로 늘린 약 4 h 44 분이다(Codex 환산). 0.3 에서 실제로 얼마나 걸리는지는 C0b 에서 본다.
  - 5 h 는 일찍 끝난 실행을 더 붙잡지 않는다. 다만 ws1 대기를 늘릴 수 있고, 4–5 h 사이에 끝나는 실행은 판정 입력이 된다(Codex).
  - 동시는 한 짝(2 세션)씩이다. 4 세션 동시로 두 짝을 잃으면 Ca1 의 최소 7 짝을 못 채운다(Codex). 생성기는 조사 목록 한 번에 seed 하나만 받는다(재실행 포함).
  - C0 조사 줄(`survey c0`)은 원래 조건(배속 0.4·3 h)을 그대로 재현한다. 새 조건 확인은 `c0b` 가 따로 폴더를 쓴다.
  - C-b 나 다른 C 잡과 겹치지 않게 낸다. 제출 직전 `squeue` 로 다른 사용자의 큰 CPU 잡을 보고 결과 문서에 적는다. 그 잡을 멈출 권한은 없다.
  - 본 실행·예비·재실행 모두 같은 조건이다(A0). 결과는 "배속 0.3 조건의 G4 전 예비 C" 로 적는다.
  - C-a 전에 **C0b**(seed 98 두 팔, 새 조건)를 내서 도착·번들 다시 읽기·장면·판정 칸 일치와 pacing 거부 시간을 확인한다.
  - C-a 는 한 짝씩 여덟 묶음이라 벽시계로 약 8 × 1.5–5 h 다.
- **외부 실패 표시.** 판정기 목록의 `external` 에는 `bundle_infra`, 그리고 sacct 의 `CANCELLED`·`NODE_FAIL` 만 넣는다. `FAILED`·`TIMEOUT` 은 원래 상태를 따로 보존하고 `external` 은 null 로 둔다(Codex: 그 둘을 넣으면 판정기가 외부 실패로 받아 9.5 와 다르게 예비 seed 교체를 요구한다). 그러면 결과 파일이 없는 시한 초과는 원인 불명 누락으로 같은 seed 를 한 번 다시 돌리게 된다.

## 7. 자체 검토

등록 변경에 대해 Codex 검토를 한 번 받았다(총괄 지시). P1 은 없었다. P2 3 건과 P3 2 건은 모두 반영했다.

- P2 판정기 목록과 외부 실패 증거 보존이 빠져 있었다. → 4 절 보존 목록에 `results.jsonl`·`sacct` 상태를 넣고, `gyro_v5_runs/1` 목록을 그것에서 만들게 했다.
- P2 조사 제출이 스냅숏 루트와 등록 값을 보장하지 않았다. → 생성기가 스냅숏에 `cd` 하고, 런처가 읽는 변수를 모두 지운 뒤 낸다. C0 는 고치기 전에 냈지만, 비대화형 ssh 셸에서 스냅숏 루트로 냈으므로 해당 변수가 없었다.
- P2 riib 목록의 사전 검사가 절차에 없었다. → 4 절에 넣었다. C0 목록은 제출 전에 검사를 통과했다("0 problems").
- P3 같은 seed 를 두 번째로 다시 돌릴 때 이름이 겹쳤다. → `_rN`.
- P3 `RIGID_RUN` 을 빼면 런처가 종료 코드 1 을 낼 수 있다. → 3 절에 적었다.
- Codex 는 C0·본 실행·예비 seed 11 개의 CPU 장면을 다시 만들었다. 표의 장면 해시와 모두 같았다. `tour_scene_matches` 는 `scenario` 만 해시하므로, 새 기하 키 둘은 해시를 바꾸지 않는다. Isaac 쪽 일치는 C0 의 `tour_scene_matches`·`judged_matches_tour` 로 본다.
