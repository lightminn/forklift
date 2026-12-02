# G4 자이로 실측 절차 (한 장)

작성일 2026-12-02 · 상위: [자이로 계획](2026-10-21-gyro-heading-odometry.md) 9.2 · 사용자 결정(2026-12-02): 다음에 Jetson 을 켜는 날 사용자와 함께 한다.

**무엇을 재나.** D435i 자이로의 잡음·편향·데움(정지 기록)과 축척(탁자 회전), 그리고 차 위 장착 기울기(정지 기록의 중력)다. 재는 것은 카메라 자신의
센서와 줄자·자뿐이다. 차는 달리지 않는다.

**시간.** 손작업 약 15 분, 그 밖에는 기다림(정지 기록 60 분, 바쁘면 30 분)이다.

**준비물.** 차(Jetson 켬, 평평한 바닥), D435i(평소 장착 자리), 노트북, 곧은 자 또는 책(30 cm 이상), 테이프.

## 순서

1. **카메라를 식혀 둔다.** 시작 1 시간 전부터 D435i USB 를 뽑아 둔다. 데워지는 모양이 측정 대상이라 차가운 상태에서 시작해야 한다.
2. **차를 세운다.** 평평한 바닥, 포크 가장 낮게, 카메라는 평소 장착 그대로 둔다.
3. **장치 확인(노트북, 1 분).** USB 를 Jetson 에 꽂고 바로 실행한다. 이 일은 Claude 가 해도 된다.
   ```bash
   bash tools/hwday/jetson_gyro_g4.sh check
   ```
   출력 머리줄에 `imu_type`(BMI055 또는 BMI085)과 `firmware` 가 찍힌다. `imu_type` 이 없으면 카메라 상자나 밑면 라벨의 제품 코드를 사진으로 남긴다
   (K38179-100 = BMI055, K38179-110 = BMI085).
4. **정지 기록 시작(바로 이어서).**
   ```bash
   bash tools/hwday/jetson_gyro_g4.sh static        # 60 분. 시간이 없으면: ... static 1830 (30 분, 최소)
   ```
   끝나는 시각이 찍힌다. **그동안 차·포크·카메라를 건드리지 않고 차에 기대지 않는다.** 깊이 스트림이 함께 돌아 카메라가 평소처럼 데워지고 온도도 기록된다.
   중간 확인은 `... status` 로 한다(5 분 넘는 간격으로).
5. **기록 가져오기.** 끝나면 `bash tools/hwday/jetson_gyro_g4.sh fetch` 를 실행한다. `data/jetson_check/<날짜>/gyro_g4/static.jsonl` 에 저장된다(60 분이면
   약 0.4 GB).
6. **탁자 회전(손작업 약 10 분).** 차는 Ackermann 이라 제자리에서 돌 수 없다. 그래서 축척은 카메라만 손으로 돌려서 잰다.
   - 카메라를 떼어 노트북 USB 3 에 꽂는다. 평평한 탁자에 곧은 자를 테이프로 붙인다. 카메라는 바로 세우고(렌즈가 수평으로 앞을 봄) 몸통 긴 옆면을
     자에 붙여 둔다.
   - 기록을 시작한다(8 분).
     ```bash
     PYTHONPATH=src /home/light/anaconda3/bin/python tools/imu_record.py --out data/jetson_check/<날짜>/gyro_g4/turns.jsonl --seconds 480
     ```
   - **30 초 가만히 → 반시계 3 바퀴(위에서 볼 때) → 자에 다시 붙이고 30 초 가만히 → 시계 3 바퀴 → 30 초 → 반시계 3 바퀴 → 30 초 → 시계 3 바퀴 → 끝날 때까지
     가만히.**
   - 돌리는 동안에는 탁자에서 들지 않고 평평하게 돈다. 한 바퀴에 5–10 초쯤이면 된다. 손을 바꿔 잡느라 잠깐(5 초 안) 멈추는 것은 괜찮다. 가만히 두는 30 초
     동안에는 손을 뗀다.
   - 방향을 번갈아 돌리므로 케이블은 3 바퀴 넘게 감기지 않는다.
   - 끝에 자에 딱 붙지 않았으면, 카메라 양 끝에서 자까지의 틈을 줄자로 재어 적는다(mm, 회전마다).
7. **카메라를 원래 자리에 원래 나사로 다시 단다.**
8. **맞추기(노트북, 몇 분; Claude 가 해도 된다).**
   ```bash
   D=data/jetson_check/<날짜>/gyro_g4
   PYTHONPATH=src /home/light/anaconda3/bin/python tools/fit_gyro_turns.py $D/turns.jsonl --turns ccw:3,cw:3,ccw:3,cw:3 --out $D/turns.json
   PYTHONPATH=src /home/light/anaconda3/bin/python tools/fit_gyro_static.py $D/static.jsonl --detrend-warmup --settled-from-s 0 \
       --turns $D/turns.json --mount-from-record --nominal-pitch-rad 0.10 \
       --out-json $D/fit.json --out-model config/gyro_model_d435i_g4_<날짜>.yaml
   ```
   6 에서 틈을 적었으면 `--residual-deg` 로 넣는다(회전마다, 그 회전 방향으로 더 돈 각이 +; 각 ≈ 틈 차이 ÷ 카메라 길이 90 mm 의 라디안을 도로).
   도구가 거부하면(회전 수가 다름, 카메라가 서 있지 않음, 장착각 20° 넘음 등) 메시지를 그대로 Claude 에게 넘긴다. 다시 재지 않고, 그 값은 계획 9.2 대로
   예전 값을 쓴다.

## 끝난 뒤

- 원기록(`static.jsonl`·`turns.jsonl`)은 gdrive `forklift-archive/` 에 올리고, 맞춘 결과와 작은 파일은 저장소의 검증 문서로 남긴다(Claude).
- 그다음은 계획 9.7 순서대로다. 모형으로 오프라인 선별과 나이 표를 만들고, 판정 규칙을 확인한 뒤 Isaac 비교를 등록한다.

## 안 되면

- `check` 에서 pyrealsense2 가 없다고 나오면 Jetson 에서 하지 않는다. 카메라를 장착한 채 노트북에 꽂고 4 의 기록을 노트북에서 돌린다(명령은 6 과 같고
  `--out .../static.jsonl --seconds 3630 --depth config/real/depth.yaml`). 노트북은 차 옆 바닥에 두고, 그동안 건드리지 않는다.
- 정지 기록이 30 분 전에 끊기면 그 기록은 버리고, 그날 다시 시작하지 않는다(카메라가 이미 데워졌다). 다음에 Jetson 을 켜는 날 한다.
