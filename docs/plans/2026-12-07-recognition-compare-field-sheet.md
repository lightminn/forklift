# 하드웨어 날 인식 640/848 비교 촬영 현장표 (10 분)

설계 [`2026-12-03-p8b-synthetic-bundled-recognition.md`](../design/2026-12-03-p8b-synthetic-bundled-recognition.md) 6 절 5·6 항(판정 기준 아님, 총괄 승인 2026-12-07)을 현장에서 그대로 따라 할 수 있게 적은 표다. 운용 B 1.75 m 와 C 0.8 m 두 자리만, 실장착·15 fps 로 640×480 과 848×480 에서 한 번씩 찍는다. 현장에서는 촬영만 하고, B 결정·C 결정·B→C 인계와 C 막힘 몫은 원격 계산 호스트에서 판정한다. 행 0 의 13 칸(848×480@30, `bundled_pallet_capture_cells.yaml`)과는 다른 촬영이고, 결과 폴더도 따로 쓴다.

## 미리 (10 분 밖)

- 행 0 의 `camera-mount`(현장표 [0-C](2026-12-03-real-survey-field-sheet.md), 보드 없이 약 10 분)를 마쳐 Jetson 의 `config/real/depth.yaml` 에 `mount.measured: true` 가 있어야 한다. 아래 명령의 `--mount-from` 이 이 값을 그대로 읽으므로 장착 숫자를 손으로 치지 않는다. 측정 전이면 거부한다. 도구는 `camera-mount` 를 잰 카메라(`mount.record.serial`)만 열고, 그 카메라가 꽂혀 있지 않으면 예열 전에 거부한다. 카메라가 승강을 타면(`rides_lift`) 승강을 `camera-mount` 를 잰 높이(하단 정지)에 둔다. 도구가 시작할 때 이것을 알려 준다.
- 동봉 팔레트를 42 cm 면이 차를 향하게 정면으로 놓는다. 바닥에 테이프를 붙인다.
  - 팔레트 앞면 선.
  - 렌즈–앞면 1.75 m 가 되는 차체 자리(B)와 0.80 m 자리(C). 각 자리에 차체 기준점(base_link 원점의 바닥 점)과 차체 방향을 표시한다.
  - 두 자리가 곧게 0.95 m 떨어지게 둔다. 그러면 C 칸의 둘째 질문 답이 `0.95 0 0` 이다.
- 거리는 줄자 cm 로 잰다. 1 cm 안으로 맞추면 된다.
- 카메라는 USB 3 케이블로 Jetson 에 바로 꽂는다. USB 2 케이블이나 허브를 거치면 640 은 찍혀도 848×480 이 열리지 않을 수 있다.

## 현장 (Jetson, `~/forklift`)

1. 콘솔에서 DISARM 한다. 차는 손으로 민다(행 0 과 같음).
2. 콘솔을 내리고, 촬영 → 콘솔 다시 올리기를 한 줄로 한다. 촬영이 실패해도 마지막 `start` 는 돈다. 그래서 줄 전체의 종료 상태는 콘솔 `start` 의 것이고, 촬영 결과는 줄이 찍는 `CAPTURE_EXIT=` 로 본다(0 이 아니면 실패). 단 `Ctrl+C` 로 끊으면 셸이 줄 전체를 멈추므로 `systemctl --user start forklift-teleop-console` 를 따로 친다.

   ```bash
   systemctl --user stop forklift-teleop-console; cd ~/forklift && OUT=~/recog_runs/cmp_$(date +%Y%m%d_%H%M) && PYTHONPATH=src .venv/bin/python tools/capture_d435i_noise.py --out $OUT/cap --cells config/real/bundled_pallet_compare_cells.yaml --distance-method tape --color --mount-from config/real/depth.yaml --profile 640x480 --profile 848x480 --fps 15 --frames 30 --warmup-s 60; echo "OUT=$OUT CAPTURE_EXIT=$?"; systemctl --user start forklift-teleop-console
   ```

3. 도구가 프로필마다 카메라를 한 번 열고 60 s 예열한 뒤 칸마다 묻는다. 순서는 640 B → 640 C → 848 B → 848 C 다.
   - B 칸: 차를 B 자리에 두고 Enter. 줄자 참 자세를 잰 경우에만 `x y 요`(팔레트 앞면 중심, base_link, m m deg)를 친다. 이 비교는 참 자세 없이도 된다.
   - C 칸: 팔레트는 그대로 두고 차만 C 자리로 민 뒤 Enter. 둘째 질문 'C pose in its B pose' 에는 `0.95 0 0` 을 친다(곧게 민 경우).
   - 640 C 다음에는 차를 B 자리로 되돌린 뒤 848 B 를 찍는다.
   - 끝나면 `CAPTURE_EXIT=0` 이어야 하고, `saved` 줄이 프로필마다 하나씩, 모두 네 칸(`toy_1p75m_cmp_B_640`, `toy_0p80m_cmp_C_640`, `_848` 두 개)이 나와야 한다. 마지막에 찍힌 `OUT=` 경로를 적는다.

시간(2026-12-07 Jetson 리허설, 빈 장면): 촬영 줄 전체 2 분 47 초(예열 60 s × 2 포함). 칸마다 차를 미는 시간을 더해 약 6 분이다. 예열 동안 차를 B 자리에 둔다.

## 판정 (현장 10 분 밖, Jetson 이 아니라 원격 계산 호스트에서)

판정은 Jetson 에서 돌리지 않는다. 같은 리허설 자료로 `operate` 가 Jetson 에서는 300 s 안에 끝나지 않았고, 원격 계산 호스트(2 CPU)에서는 약 2 분이었다(프로파일러 포함 138 s). 프레임 읽기 한 번이 그 호스트에서 약 2.5 s 이고, 그 대부분(92 %)이 기하 제안(`geometric_proposals.propose`)이다. 짝마다 B 10 프레임과 C 단독 기록 15 프레임을 읽고, B 가 후보를 내면 후보마다 C 15 프레임을 더 읽는다. 콘솔이 다시 올라온 Jetson 에서 판정을 함께 돌리면 다른 하드웨어 시험과 CPU 를 다툰다.

1. `$OUT/cap` 을 원격 계산 호스트의 실행 산출물 폴더(`artifacts/<날짜>_recog_compare/cap`)로 복사한다.
2. 그 호스트에서 같은 커밋의 `src`·`tools`·`config` 를 풀어 놓고 Slurm 잡 하나로 판정한다(2 CPU·4 GB·30 분이면 충분하다).

   ```bash
   PYTHONPATH=src:. python tools/recognition_rejudge.py operate <artifacts 폴더>/cap --out <artifacts 폴더>/judge
   ```

3. 판정 출력은 프로필마다 한 줄이다. 그 줄을 그대로 적는다.

   ```
   pair cmp_1p75   toy_1p75m_cmp_B_640      B candidate       C c_result  C alone 15/15 frames read, 0 blocked
   pair cmp_1p75   toy_1p75m_cmp_B_848      B none            C -  C alone 15/15 frames read, 3 blocked
   ```

   - `B` 와 `C` 는 운용 경로 그대로 낸 B 결정과 B→C 인계 결과다.
   - `C alone` 은 B 와 상관없이 C 칸만 읽은 기록이다(B 가 아무것도 못 찾아도 남는다). C 칸을 읽지 못하면(연속 15 프레임이 없거나 프레임 파일이 깨짐) `C alone not read: <이유>` 가 나오고 B 결과는 그대로 남는다. C 막힘 몫의 원값은 `judge/operate.json` 의 `pairs[].c_alone.frames[].reads[].openings[]`(개구마다 관측 광선·막힘 몫·날 자리 칸)와 B 를 거친 갈래의 `pairs[].c[].blockage` 에 있다.

## 결과의 쓰임

기본값은 640×480@15 그대로다. 두 프로필의 B 결정·C 결정·B→C 인계를 비교해 기본값을 정한다(설계 6.6, 848 을 채택할 때의 조건부 후속도 거기). 막힘 몫 문턱을 넣을지는 `C alone` 과 갈래의 막힘 몫 분포를 보고 정한다(설계 6.5). 결과 폴더(`$OUT`)는 원자료이므로 지우지 않고 ws1·드라이브 보관 규칙을 따른다.
