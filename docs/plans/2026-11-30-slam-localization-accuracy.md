# SLAM 위치 추정 정확도 조건별 시험 (2026-11-30, 계획)

- 배정(총괄 forklift-main, 사용자 승인): 11주차 피드백(`docs/references/week11_feedback.md` — "SLAM 을 통한 자기 위치 판정 정확하게 등등 다양하게 더 정확하게 테스트", "논문 더 찾아보기")에 대응한다. 학교 수준으로 단순하게 한다: 조건 수를 키우지 않고 대표 조건을 고른다.
- 이 계획은 **기술 기록용 측정**이다. 운영 기본값을 바꾸거나 승격하지 않는다. 읽기 규칙(4 절)은 결과를 보기 전에 이 커밋으로 고정한다.
- 대상: 운영 기본 경로 — 라이브 콘솔 런처(`deploy/console/isaac_live.sbatch`)가 등록 조사 지도(`config/slam_map_bundles.yaml`)로 위치 추정하고, 오도메트리는 `team_spec_quantized` 다.

## 1. 기존 결과와 이번에 채우는 빈칸

| 기록 | 무엇을 쟀나 | 이번과의 차이 |
|---|---|---|
| 2026-09-26 홀 SLAM, 2026-10-04 온라인 폐루프 | 지도 작성(온라인) 모드, 홀 116 m 루프·운반 | 위치 추정 모드가 아니다. 운영 경로는 이제 지도 작성 → 위치 추정으로 나뉘었다(2026-11-14 사용자 결정). |
| 2026-10-28 B-P1, 10-29 B-P1b | 정지 스캔 전역 정합(재위치) — line_m·random_m 은 **개발** 40 곳씩(임계값을 고른 자료), 검증은 홀 | 등록 장면(line_m·random_m)의 **라이브** 재위치 결과가 없다. 정지 텔레포트 스캔이라 라이브 경로(브리지·기한·잡음)를 지나지 않았다. |
| 2026-10-29 B-P2d, 11-16 앞뒤 이동 | 홀 seed 5 지도에서 라이브 재위치 93 곳, 출발 직후 10 s 정지 오차 | 홀만 했다. 운영 지도의 "작은 장면은 자체 검증 없음"(CLAUDE.md 결정 항목)이 그대로 남아 있다. |
| 2026-10-26 계획 5b·5d(위치 추정 기본 채택 근거) | line_m·random_m, seed 1–4, 1 시간 고정 순환, 위치 추정 대 지도 작성. 위치 추정(L) 세션 전체 적용 자세 위치 중앙 0.031–0.038 m·최대 0.065–0.116 m, 방향 최대 0.032–0.042 rad(그 계획 5b 절) | 그때 설정(`D7_HOLD` 끔, 강체 타이어, 층 예산 없음). 지금 운영 기본(`D7_HOLD=on`, F2 타이어, 층 예산, K1 등)에서 다시 잰 적이 없다. 오차를 **움직임 종류별·거리별**로 나눈 적이 없다. 정적 세계만 쟀다. |
| 2026-11-10 hall 재생, 11-13 S2·S3 | 오프라인 재생(지도 작성·위치 추정), 개루프 | Isaac 폐루프가 아니다. |

빈칸 세 가지를 채운다.

1. 지금 운영 기본값 그대로의 **주행 중** 위치 추정 오차를 움직임 종류(정지·전진 직진·전진 곡선·후진)와 이동 거리·시간에 따라 나눠서 본다.
2. 조사 뒤 **환경이 바뀐**(지도에 없는 물체가 생긴) 경우의 오차.
3. 등록 장면에서 **처음 쓰는 출발 위치**의 라이브 재위치 성공률.

짐(팔레트) 배치 변화는 따로 팔을 만들지 않는다. LiDAR 평면이 1.05 m(`config/obstacle_layer_single_team_spec.yaml`)이고 팔레트(EPAL 6, 높이 약 0.144 m)는 그 아래라서, 팔레트를 옮겨도 위치 추정이 보는 장면은 바뀌지 않는다. 이 사실과 함께, 임무가 진행되며 팔레트가 옮겨지는 동안의 오차를 임무 순번별로 보고만 한다(5.3).

## 2. 조건표

| 팔 | 장면 | 무엇이 다른가 | 세션 | 실행 형태 |
|---|---|---|---|---|
| N 기준 | line_m, random_m | 운영 기본값 그대로, 알려진 출발(등록 출발) | 장면당 seed 0–3, 4 세션 → 8 | `test_runs/live/ct1_queue.sbatch` SCENARIO=queue, 장면별 CYCLE(아래), `MAP_BUNDLE=registry`. 세션당 임무 3 개 |
| O 환경 변화 | line_m, random_m | N 과 같고, 장면에 지도에 없는 키 큰 기둥 6 개를 더함(2.1) | 장면당 seed 0–3 → 8 | N 과 같은 런처. 지도는 같은 등록 묶음 폴더를 손으로 지정. 러너 새 옵션 하나 필요(6.2) |
| S 출발 위치 | line_m, random_m | 새로 뽑은 출발 12 곳에서 무인 재위치, 확정 뒤 10 s 정지 | 장면당 12 → 24 | `deploy/console/reloc_session.sh`(B-P2d 와 같은 형태), `MAP_BUNDLE=registry`, `START_POSE`, `RELOC_UNATTENDED=1`, `MAX_EPOCHS=1` |

- CYCLE 은 지난 기준선 L 묶음과 같다: line_m `P-1:D-1,P-2:D-2,P-3:D-3`, random_m `P-4:D-1,P-5:D-2,P-3:D-3`(`docs/validation/2026-11-15-post-fix-baseline/make_runs.py`).
- 운영 모드(비결정)로 돌린다. seed 는 잡음과 Isaac 시작만 바꾼다. 같은 seed 의 N·O 는 같은 임무 목록의 짝이지만, 비결정 실행이라 궤적까지 같지는 않다(4.2 읽기에서 이를 감안).
- 오도메트리 축은 넣지 않는다. 등록 묶음이 `team_spec_quantized` 로 만들어졌고, 지도는 오도메트리 모델과 묶여 있다(`config/slam_map_bundles.yaml`, CLAUDE.md: reported 시기 묶음은 `ENCODER_MODEL=reported` 로만). 다른 모델은 새 조사가 필요해 이번 범위 밖이다.
- 홀은 넣지 않는다. 등록 행이 없어 라이브 위치 추정이 지도 작성 대체로 돈다.

### 2.1 O 팔의 환경 변화

- 장면 파일(`*_session.json`)의 `visuals` 에 상자 6 개를 더한 사본을 만든다(`tools/slam_scene_variant.py`, 6.1). 크기 0.6 × 0.6 m, 높이 1.5 m — LiDAR 평면(`config/isaac_slam_lidar.yaml` `mount_xyz_m` z 1.05 m)과 차체 기울기 여유 띠(장애물 층 `band_top` 1.15 m)를 넘는다. 장면 모드(`SCENE_FILE`)에서는 런처가 `--min-obstacle-height-m` 를 넘기지 않으므로 소품이 높이로 빠지지는 않는다(`isaac_live.sbatch` 427–428).
- 위치(세계 좌표, base 기준이 아닌 상자 중심): 4 개는 계획기 경계(`bounds`) 밖이지만 조사 지도에서 빈칸으로 보이던 북쪽 구역(y 3.5–6.5), 2 개는 경계 안 경로에서 먼 곳. 정확한 좌표는 도구 실행 전에 지도 위에 그려 확인하고(조사 지도의 빈칸·경로·출발에서 1.0 m 이상 떨어짐) 사전 등록 커밋에 넣는다. 경계 안 2 개는 `static_props` 에도 넣어 계획기가 피하게 한다 — 위치 추정만 보려는 것이고, 임무가 기둥에 막혀 실패하는 것은 이 시험이 묻는 것이 아니다.
- 지도는 바꾸지 않는다(원래 장면의 등록 묶음). 그래서 위치 추정이 받는 스캔에는 지도에 없는 점이 생긴다. 이것이 "조사 뒤 물건이 놓인 창고"의 대표 조건이다.
- 크기는 한 단계만 둔다(6 개). 몇 개부터 나빠지는지는 이번에 묻지 않는다.

### 2.2 S 팔의 출발

- `forklift_core.localization.relocalization_samples.sample_starts` 로 등록 묶음의 격자에서 뽑는다. 층 A/A/B/C 순, 차체가 빈칸에만 서고 장면의 낮은 소품(팔레트) 직사각형을 피함(`tools/global_match_capture.py keep_out_rectangles`), seed 20261130.
- **B-P1 개발 출발(`docs/validation/assets/b-p1/dev0_line_m.json`·`dev1_random_m.json`, 이 지도와 map id 가 같다)과 레이저 위치 1.5 m 이상, 서로도 1.5 m 이상.** B-P1 의 3 m 간격은 이 작은 지도에서 개발 출발을 빼면 1 곳만 남는다(2026-11-30 계산: 간격 3.0 m 1·1 곳, 2.0 m 6·5 곳, 1.5 m 22·18 곳). 그래서 개발과 같은 1.5 m 를 쓰고, 공간 상관이 남는다는 한계를 적는다(7 절).
- 장면당 12 곳(뽑힌 순서의 앞 12). 목록을 파일로 만들어 사전 등록 커밋에 넣는다.

## 3. 지표

모든 오차는 Isaac 참값(`truth_base`)과의 차이다. 지도 좌표계는 세계 좌표계와 같게 만들어져 있다(조사 지도의 출발을 세계 출발로 둠, V2′ 수락 검사 지도–세계 최대 0.09 m). 그래서 **주 지표는 정렬하지 않는다**: 제어가 실제로 겪는 오차이고, 지도–세계 차이도 그 안에 들어간다.

### 3.1 주행 중 오차(N·O)

- **적용 자세**(주 지표): `spool` 의 `slam.control` 행 [t, 추정 x, y, yaw, 참값 x, y, yaw] — 매 제어 틱에 제어가 쓴 자세(`tools/slam_live_compare.py` 와 같은 정의). 위치 오차 = 평면 거리, 방향 오차 = |각 차이|.
- **응답 자세**(보조): processed 키프레임마다 `compose(map_from_odom, odom_base)` 대 `truth_base`(`slam.records`).
- **오도메트리만**(대조): 같은 키프레임의 `odom_base` 대 `truth_base`. 오도메트리는 세계 출발에서 시작하므로 정렬 없이 비교된다. SLAM 이 무엇을 덜어 주는지 보이려는 것이다.
- 통계: 세션별 평균·RMSE·중앙값·p90·최대(위치), 중앙값·p90·최대(방향). 팔·장면별로는 **세션 값을 모아** 범위(최소–최대)와 세션 평균을 적는다 — 틱끼리는 서로 독립이 아니므로 세션이 단위다. 모든 틱을 합친 분포는 그림용으로만 쓴다.
- **ATE**: 적용 자세 위치 오차의 RMSE(정렬 없음)를 ATE 로 부른다. 문헌과 비교하려고 SE(2) 최소자승 정렬 뒤 RMSE 도 보조로 적는다(정렬 전후 차이가 지도–세계 편차를 보여 준다).
- **RPE**(1 m·5 m 구간, 거리 기준 — KITTI 식을 지게차 규모로 줄임, 8 절): 참값 경로 길이로 구간을 끊고(1 m 는 1.0 m 마다, 5 m 는 5.0 m 마다), 구간 시작 i·끝 j 의 상대 이동 (추정 i→j) 과 (참값 i→j) 의 차 — 위치(m, 구간 길이로 나눈 % 도 함께)와 방향(rad)을 따로. 세션별 중앙값·p90·최대. 보정 점프는 이 지표에 그대로 드러난다.
- **움직임 종류별**: 참값으로 틱마다 분류한다(0.5 s 창의 참값 차분). 전진 속도 v = 이동 벡터의 차 진행 방향 성분 / 시간, 회전율 ω.
  - 정지: |v| < 0.02 m/s 이고 |ω| < 0.02 rad/s
  - 후진: v ≤ −0.02 m/s (곡선 여부와 상관없이)
  - 전진 곡선: v ≥ 0.02 m/s 이고 |ω| ≥ 0.15 rad/s
  - 전진 직진: v ≥ 0.02 m/s 이고 |ω| < 0.15 rad/s
  - 그 밖(서서 조향만 등): 기타로 세고 표에는 개수만 적는다.
  - 종류마다 세션별 중앙값·p90·최대와 틱 수. 문턱은 이 커밋으로 고정한다.
- **임무 단계별**: 기록의 `phase` 를 빈 차 주행(접근·관측·복귀 등)과 적재 주행(운반)으로 묶어 같은 통계. 묶는 표는 도구에 상수로 둔다.
- **표류**: (a) 세션 시작부터의 시뮬 시간 60 s 칸마다 적용 위치 오차 중앙값, (b) 누적 참값 이동 거리 5 m 칸마다 같은 값, (c) 세션별로 오차 대 시간의 최소자승 기울기(m/분)와 오도메트리만 오차의 기울기. 기울기는 기술용이고 판정에 쓰지 않는다.
- **임무 순번별**: 1·2·3 번째 임무 동안의 적용 위치 오차 p90(팔레트가 옮겨지는 동안, 1 절 끝).
- **도킹 정지 오차**: 궤적 전체와 따로, 임무마다 하역이 끝난 시점(`mission_end` 의 `ended_s` 직전 정지 틱)과 집기 삽입이 끝난 시점의 적용 위치·방향 오차. 하역 오차(`delivery_error_m`, 팔레트 기준)와 나란히 적는다(8 절 Röwekämper 등: 정지 지점 반복 정확도를 궤적 오차와 따로 봄).

### 3.2 재위치(S)

- B-P2d 와 같은 정의를 그대로 쓴다(`tools/reloc_judge.py`): 성공(정합기 확정, 확정 자세가 참값에서 0.30 m·0.10 rad 안, 10 s 정지 통과), 틀린 확정(확정했는데 0.30 m 또는 0.10 rad 밖), 운용자 요청(무인이라 실패로 셈), 유효·무효 구분.
- 성공한 세션의 출발 틱 오차(위치·방향) 중앙값·최대, 확정까지 걸린 시간 중앙값·최대.
- 보조 등급(기록만): 성공 가운데 출발 틱 오차가 도킹 등급(0.05 m·0.05 rad) 안인 수. 성공 문턱 0.30 m·0.10 rad 는 B-P2d 와 같게 두고 바꾸지 않는다.

## 4. 읽기 규칙 (결과 보기 전 고정)

판정은 "통과/불통과"를 승격에 쓰지 않는다. 같은 규칙으로 읽어 결과 문서의 문장을 정해 두려는 것이다.

### 4.1 운영 기준 안에 드는가 (N, O 각각)

- 기준: V5 운영 한계 — 적용 위치 최대 ≤ 0.15 m, 방향 최대 ≤ 0.05 rad(`tools/slam_live_compare.py` `POSITION_MAX_M`·`YAW_MAX_RAD`, PR #62).
- 세션마다 판정하고 k/8 로 적는다. 하역 도킹이 요구하는 0.08 m(5d 하역 기준)를 넘는 틱의 비율도 함께 적는다.
- 위치 추정을 끝낸 세션(`slam_link_failed`·`localization_stale`·`slam_not_localized`·지도 거부)은 그 자체로 "기준 밖"으로 센다.

### 4.2 환경 변화의 영향 (O 대 N)

- 짝: 같은 장면·seed 의 N·O(8 짝). 각 짝의 Δ = O 의 세션 p90(적용 위치) − N 의 세션 p90.
- "변화의 영향이 보인다": 8 짝 중 6 짝 이상에서 Δ > +0.01 m.
- "영향이 보이지 않는다": Δ > +0.01 m 인 짝이 2 개 이하이고, O 8 세션 모두 4.1 기준 안.
- 그 밖: "갈린다"(짝별로 보고).
- 0.01 m 는 지난 5b 의 위치 추정 네 세션(같은 설정, 장면·seed 만 다름) 적용 위치 중앙값의 폭(0.031–0.038 m, 0.007 m)보다 조금 크게 잡았다. 짝 수가 적어 검정은 하지 않는다. 비결정 실행이라 같은 seed 라도 경로가 갈릴 수 있고, 그러면 짝 비교에 실행 차이가 섞인다 — 결과 문서에 짝별 주행 거리와 임무 결과를 같이 적는다.
- 보조: 기둥이 스캔에 들어온 틱(참값 자세에서 기둥까지 12 m 안·가림 무시)과 아닌 틱의 오차를 O 안에서 나눠 적는다(기록만).

### 4.3 재위치 (S)

- 장면별 성공 k/12 와 Clopper-Pearson 95 % 양측 구간, 틀린 확정 수와 단측 95 % 상한(0 건이면 12 곳에서 22.1 %).
- 읽기: 틀린 확정이 하나라도 있으면 "등록 장면에서 틀린 확정이 나왔다"를 첫 줄에 적는다. 등록 행의 `start_relocalizable` 을 바꿀지는 이 결과로 정하지 않는다(총괄 결정 사항).

### 4.4 무효와 재실행

- 인프라 실패(Isaac 기동 실패, 멈춤 감시로 끝남, 렌더 동기 실패, 묶음 runner 의 time_left)는 무효다. 묶음의 `--retries 2` 로 다시 돈 결과를 쓴다. 그래도 무효면 무효로 적고 분모에서 뺀다.
- 임무 실패는 무효가 아니다. 실패 시각까지의 기록을 쓰고, 실패를 표에 적는다.

## 5. 실행

### 5.1 순서

1. 도구(6.1)와 러너 옵션(6.2)을 한 PR 로 만들고 ws1 시험·재생 게이트 29/29 를 통과시킨다. 머지 전에 Isaac 시범(아래 2)이 러너 새 경로를 지난다.
2. **시범**(seed 9, 표에 넣지 않음): N line_m 1, O random_m 1, S 장면별 1 = 4 세션. 확인할 것 — 기록 경로 대조, 도구가 세 팔을 모두 읽는가, O 세션에서 지도 거부 없이 위치 추정이 시작하는가, 세션당 디스크·시간·VRAM.
3. 사전 등록 커밋: 기둥 좌표, S 출발 목록, 실행 목록(`RUNS_*.jsonl`), 도구 해시를 이 문서의 부록에 넣고 커밋한다.
4. 본 배치: N+O 16 세션 한 목록, S 24 세션 한 목록. `tools/isaac_bundle.py check` 뒤 `deploy/slurm/isaac_bundle.sbatch` 로 낸다(종류 live, 3 슬롯 shard 4).
5. 집계·결과 문서·PR.

### 5.2 ws1 규모

- 세션 시간(실측 근거): 3 임무 라이브 세션은 지난 기준선 L 묶음 32 세션이 두 잡 × 3 슬롯에서 2 h 14–16 min(잡 19313·19314) → 슬롯당 약 25 분. 재위치 hold 세션은 B-P2d 93 세션이 한 잡 3 슬롯에서 1 h 36 min(잡 13214), 앞뒤 이동 93 세션 1 h 43 min(19426) → 슬롯당 약 3.1–3.3 분(홀 지도; 작은 지도라 정합은 더 빠를 수 있음).
- N+O 16 세션: 두 GPU 에 두 잡(같은 `--claim-dir`)이면 3 차례 ≈ 80 분, 한 GPU 면 6 차례 ≈ 160 분.
- S 24 세션: 한 잡 3 슬롯 8 차례 × 3–4 분 ≈ 25–35 분.
- 시범 ≈ 30 분, 재생 게이트(CPU 배열 29) 별도.
- 합계 GPU 약 2 h(두 GPU) – 3.5 h(한 GPU). 측정 배치(실시간 측정)가 아니므로 큐가 빌 때까지 기다리지 않는다. 다만 다른 세션의 실시간 측정 잡이 있으면 총괄에 먼저 묻는다.
- 자원(`isaac_bundle.py sizes live`): 잡당 shard 4·CPU 8·19G. 시간은 `sizes --runs --jobs --run-min` 이 찍는 값.

### 5.3 디스크 (ws1 /home 여유 약 23 GB, 이 작업 15 GB 이하)

- 근거: 1 시간·30 임무 위치 추정 세션 하나가 zstd 압축으로 3.1 GB 였고(`gdrive:forklift-archive/ws1-s3conf2-3a37e216`), 큰 파일 대부분이 인식 프레임 `recognition_missions/*/recognition/frame_*.npz`(장당 약 0.94 MB)와 `live_log.jsonl`(185 MB)이었다. 3 임무 세션은 그 1/10 정도로 보고 0.3–0.6 GB 로 잡는다. N+O 16 세션 ≈ 5–10 GB, S 24 세션 ≈ 1–3 GB.
- 시범에서 세션 크기를 잰다. 본 배치 예상이 12 GB 를 넘으면 N+O 를 두 차례로 나누고 그 사이에 집계를 먼저 돌린 뒤 인식 프레임을 지운다.
- 남길 것: `result.json`, `spool/`(slam.records·slam.control), `live_log.jsonl`, `bridge/records.jsonl`, `missions/*/result.json`, `probe.json`, 묶음 `results.jsonl`, 집계 출력. **지울 것**: `recognition_missions/*/recognition/frame_*.npz`(인식 판정용이고 이 시험에 쓰지 않는다; 근접 추적의 `pocket_frames` 는 지우지 않는다). 지우기는 집계가 끝난 뒤, 목록을 남기고 한다.
- 끝난 묶음은 바로 gdrive 보관 대상으로 총괄에 목록을 보낸다(보관·삭제는 정리 세션).

## 6. 바꾸는 코드

### 6.1 평가 도구 (러너 밖)

- `tools/slam_loc_accuracy.py`: 에폭 run 폴더(들)를 읽어 3.1 지표를 JSON 으로 낸다. 로더는 `tools/slam_live_compare.load` 를 그대로 쓴다. `summary` 하위 명령은 팔·장면별 표와 4.1·4.2 읽기를 낸다. 그림(오차 대 시간, 움직임 종류별 상자 그림)은 `--plot`.
- `tools/slam_scene_variant.py`: 장면 파일 + 상자 목록(JSON) → 사본. 원본의 다른 항목은 바이트 단위로 보존하고, 사본에 `source.variant` 로 원본 sha256 과 상자 목록을 적는다.
- S 의 출발 목록은 기존 `relocalization_samples` 를 부르는 작은 스크립트로 만든다(이 계획의 자산 폴더, `docs/validation/2026-11-30-slam-loc-accuracy/`).
- 시험(`tests/unit/`): 합성 기록으로 정렬 없는 오차·RPE 구간·움직임 분류·표류 칸·읽기 규칙 경계값, 장면 사본의 보존.

### 6.2 러너 옵션 하나 (재생 게이트 필요)

- 지금 러너는 위치 추정 실행의 장면 파일이 조사 때와 내용이 다르면 `slam_map_mismatch` 로 거부한다(`slam_map.run_mismatches`, `sim/isaac/run_transport.py` 5084). O 팔은 정확히 그 상황을 만들어야 한다.
- 새 옵션 `--slam-map-scene-change "<이유>"`(기본 없음 = 지금과 같음). 주면 불일치 목록 중 **장면 파일 내용**과 **장면 USD 내용** 두 항목만 받아들이고, 받아들인 항목과 이유를 `result.json` 의 `slam_map.accepted_mismatches` 에 남긴다. seed·공유 입력 파일·LiDAR 관련 인자 불일치는 그대로 거부한다.
- 경계 호출을 더하지 않는다(인자 비교만). 근접 계약 `near_tracking.py` 의 인자 표에 끔 값으로 등록한다. 런처는 `EXTRA_ARGS` 로 넘긴다. O 팔은 `MAP_BUNDLE=<등록 폴더>`·`EXPECTED_MAP_ID`·`MAP_START_POSE`(등록 행 값)를 손으로 준다 — `registry` 는 장면 해시로 행을 찾으므로 사본 장면에서는 멈춘다.
- 러너를 건드리므로 머지 전 재생 게이트 29/29(`deploy/slurm/replay_gate.sbatch`, `SETUP_INPUTS=recorded`)와 시범의 O 세션(새 경로를 지나는 Isaac 1 회)이 필요하다.

## 7. 한계

- 시뮬레이션이다. LiDAR 잡음은 러너의 합성 잡음, 바닥은 평평하고, 오도메트리는 모델(`team_spec_quantized`)이다. 실차 정확도의 증거가 아니다.
- 장면은 두 개이고 둘 다 같은 홀 안의 작은 구역이다. 특징이 적은 넓은 홀(벽과 표지판 몇 개)이라 결과가 이 지도에 묶인다.
- 세션 수가 장면·팔마다 4(N·O)·12(S)라 구간이 넓다. 공간 상관(S 의 1.5 m 간격)으로 유효 표본은 더 작을 수 있다.
- S 출발은 개발 출발과 1.5 m 떨어졌지만 같은 지도다. B-P1 임계값을 고른 지도이므로 홀 검증보다 낙관적일 수 있다.
- O 는 물체를 **더하는** 변화 한 단계뿐이다. 지도에 있던 물체가 **사라지는** 경우와 변화 크기에 따른 추세는 재지 않는다.
- 오도메트리 모델·속도·실차 센서 규격은 축에 없다.

## 8. 문헌 근거

agy(Claude Opus 5.5 High) 웹 조사(2026-11-30). 서지는 DOI·arXiv·공식 저장소에서 확인한 것만 적는다. 수치를 인용할 때는 원문을 다시 확인한다(조사가 "미확인"으로 표시한 수치는 쓰지 않는다).

| 근거 | 서지 | 이 시험에 쓴 점 |
|---|---|---|
| ATE·RPE 정의 | Sturm et al., "A benchmark for the evaluation of RGB-D SLAM systems", IROS 2012, doi:10.1109/IROS.2012.6385773 | ATE(전역)·RPE(국소 표류)를 둘 다, 대표값 RMSE |
| 상대 오차 | Kümmerle et al., "On measuring the accuracy of SLAM algorithms", Autonomous Robots 2009, doi:10.1007/s10514-009-9155-6 | RPE 를 위치·방향으로 나눠 보고 |
| 정렬 원칙 | Zhang & Scaramuzza, "A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry", IROS 2018, doi:10.1109/IROS.2018.8593941 | 관측되지 않는 자유도만 정렬 — 지도=세계로 고정된 이 시험은 정렬 없음이 주 지표, SE(2) 정렬은 보조. 세션 단위 상자 그림 |
| 거리 기준 구간 | Geiger et al., "Are we ready for autonomous driving? The KITTI vision benchmark suite", CVPR 2012, doi:10.1109/CVPR.2012.6248074 | RPE 를 시간이 아닌 주행 거리로(1 m·5 m 로 축소) |
| 도구 | evo(github.com/MichaelGrupp/evo), rpg_trajectory_evaluation(github.com/uzh-rpg/rpg_trajectory_evaluation) | 정렬 없음 옵션이 표준 도구에 있는 정의임을 확인(도구는 쓰지 않고 같은 정의를 직접 계산) |
| 대상 SLAM | Macenski & Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", JOSS 2021, doi:10.21105/joss.02783 | 위치 추정 모드가 저장된 자세 그래프 위의 정합이고 좋은 오도메트리를 전제함 — 오도메트리 대조 지표를 둔 이유 |
| 2D SLAM 비교 | Hess et al., "Real-time loop closure in 2D LIDAR SLAM", ICRA 2016, doi:10.1109/ICRA.2016.7487258; Santos et al., "An evaluation of 2D SLAM techniques available in ROS", SSRR 2013, doi:10.1109/SSRR.2013.6719348 | 시뮬레이션 참값 대비 2D SLAM 평가 관행 |
| 지게차 정확도 | Vasiljević et al., "High-accuracy vehicle localization for autonomous warehousing", RCIM 2016, doi:10.1016/j.rcim.2016.05.001; Röwekämper et al., "On the position accuracy of mobile robot localization based on particle filters combined with scan matching", IROS 2012, doi:10.1109/IROS.2012.6385988 | 지게차는 cm 이하가 목표 — 도킹 정지 오차를 궤적 오차와 따로 봄 |
| 바뀌는 창고 | Valencia et al., "Localization in highly dynamic environments using dual-timescale NDT-MCL", ICRA 2014, doi:10.1109/ICRA.2014.6907433; Tipaldi et al., "Lifelong localization in changing environments", IJRR 2013, doi:10.1177/0278364913502830; Andreasson et al., "Autonomous Transport Vehicles: Where We Are and What Is Missing", IEEE RAM 2015, doi:10.1109/MRA.2014.2381357 | 지도 작성 뒤 환경이 바뀌는 조건(O 팔)을 넣은 이유. 문헌은 변화 정도를 단계로 두지만 이번은 한 단계만(학교 규모) |
| 재위치 평가 | Thrun et al., "Robust Monte Carlo localization for mobile robots", AI 2001, doi:10.1016/S0004-3702(01)00069-8; Sattler et al., "Benchmarking 6DOF Outdoor Visual Localization in Changing Conditions", CVPR 2018, doi:10.1109/CVPR.2018.00897; Chen et al., "Range Image-based LiDAR Localization for Autonomous Vehicles", ICRA 2021, doi:10.1109/ICRA48506.2021.9561335 | 추적·전역 위치 추정을 나눠 시험. 성공률을 거리·각도 문턱 등급으로(성공 0.30 m·0.10 rad + 도킹 등급 0.05 m·0.05 rad), 성공 세션의 오차를 따로 |
| 반복·통계 | Prokhorov et al., "Measuring robustness of Visual SLAM", MVA 2019, doi:10.23919/MVA.2019.8758020; Agresti & Coull, The American Statistician 1998, doi:10.2307/2685469; Amigoni et al., "Good Experimental Methodologies for Robotic Mapping", ICRA 2007, doi:10.1109/ROBOT.2007.364121 | 무작위성이 있으면 반복 실행의 중앙값·분포로. 비율은 보정된 구간과 함께(이 저장소의 관례대로 Clopper-Pearson). 매개변수·seed·장면 해시 기록 |

- 문헌과 다르게 한 점: 문헌은 조건마다 10 회 이상 반복을 권하지만(Prokhorov et al.) 이번은 장면·팔마다 4 세션(S 는 12 곳)이다 — 학교 규모 제약이고 7 절 한계에 적었다. slam_toolbox 의 위치 추정 모드에는 자동 전역 탐색이 없지만, 이 저장소는 자체 전역 정합기(`global_match`)로 출발을 찾으므로 S 팔은 초기 오차 주입 시험이 아니라 B-P2d 와 같은 무인 재위치 시험이다.

## 9. 자체 검토

(독립 검토 ①–③ 의 지적과 처리를 여기에 적는다.)
