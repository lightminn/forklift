# G4 자이로 실측 절차 (한 장)

작성일 2026-12-02 · 상위: [자이로 계획](2026-10-21-gyro-heading-odometry.md) 9.2 · 사용자 결정(2026-12-02): 다음에 Jetson 을 켜는 날 사용자와 함께 한다.

**무엇을 재나.** D435i 자이로의 잡음·편향·데움(정지 기록)과 축척(탁자 회전), 그리고 차 위 장착 기울기(정지 기록의 중력)다. 재는 것은 카메라 자신의
센서와 줄자·자뿐이다. 차는 달리지 않는다.

**시간.** 손작업 약 15 분, 그 밖에는 기다림(정지 기록 60 분, 바쁘면 30 분)이다.

**준비물.** 차(Jetson 켬, 평평한 바닥), D435i(평소 장착 자리), 노트북, 곧은 자 또는 책(30 cm 이상), 테이프, 펜.

아래 명령은 노트북의 저장소 폴더에서, 먼저 `export HW_DAY=$(date +%F)` 를 한 셸에서 실행한다(Claude 가 해도 된다).

## 순서

1. **장치 확인 뒤 카메라를 식힌다.** 먼저 USB 를 Jetson 에 꽂고 `bash tools/hwday/jetson_gyro_g4.sh check` 를 돌린다(1 분, 코드 동기화 포함). 출력
   머리줄에 `imu_type`(BMI055 또는 BMI085)과 `firmware` 가 찍힌다. `imu_type` 이 없으면 카메라 상자나 밑면 라벨의 제품 코드를 사진으로 남긴다
   (K38179-100 = BMI055, K38179-110 = BMI085). 그다음 **USB 를 뽑고 1 시간 식힌다.** 데워지는 모양이 측정 대상이라 차가운 상태에서 시작해야 한다.
   식히는 동안 `bash tools/hwday/jetson_gyro_g4.sh prep` 으로 동기화와 pyrealsense2 를 한 번 더 확인한다(카메라 없이). 막히면 맨 아래 "안 되면" 으로 간다.
2. **차를 세운다.** 평평한 바닥, 포크 가장 낮게, 카메라는 평소 장착 그대로 둔다. 카메라 브래킷과 차체 경계에 펜으로 표시선을 긋는다(7 에서 다시 달 때
   맞춘다).
3. **USB 를 꽂고 곧바로 정지 기록을 시작한다.** 꽂은 시각을 적고, 30 초 안에 실행한다.
   ```bash
   bash tools/hwday/jetson_gyro_g4.sh static        # 60 분. 시간이 없으면: ... static 1830 (30 분, 최소)
   ```
   `started pid ...` 와 끝나는 시각이 찍혀야 한다(`FAILED` 면 그 출력을 Claude 에게 넘긴다). 꽂은 시각과 기록 머리줄의 시작 시각 차이(보통 30 초 안)는
   검증 문서에 적는다. 1 분을 넘으면 데움 앞부분을 놓친 것이라 그 사실을 모형 머리말에 적는다.
4. **기다린다.** **그동안 차·포크·카메라를 건드리지 않고 차에 기대지
   않는다.** 깊이 스트림이 함께 돌아 카메라가 평소처럼 데워지고 온도도 기록된다. 5 분쯤 뒤 `... status` 한 번으로 `RUNNING` 과 `temperature rows` 가
   0 보다 큰지 본다(그 뒤로도 확인은 5 분 넘는 간격으로).
5. **기록 가져오기.** `status` 에 `footer written` 이 나오면 `bash tools/hwday/jetson_gyro_g4.sh fetch` 를 실행한다. 아직 도는 기록은 가져오지 않고,
   sha256 이 맞아야 `data/jetson_check/$HW_DAY/gyro_g4/static.jsonl` 로 저장된다(60 분이면 약 0.4 GB).
6. **탁자 회전(손작업 약 10 분).** 차는 Ackermann 이라 제자리에서 돌 수 없다. 그래서 축척은 카메라만 손으로 돌려서 잰다.
   - 카메라를 떼어 노트북 USB 3 에 꽂는다. 평평한 탁자에 곧은 자를 테이프로 붙인다. 카메라는 바로 세우고(렌즈가 수평으로 앞을 봄) 몸통 긴 옆면을
     자에 붙여 둔다. 케이블은 위로 느슨하게 늘어뜨려 탁자에 끌리지 않게 한다.
   - 기록을 시작한다(8 분).
     ```bash
     PYTHONPATH=src /home/light/anaconda3/bin/python tools/imu_record.py --out data/jetson_check/$HW_DAY/gyro_g4/turns.jsonl \
         --seconds 480 --depth config/real/depth.yaml
     ```
   - **30 초 가만히 → 반시계 3 바퀴(위에서 볼 때) → 자에 다시 붙이고 30 초 가만히 → 시계 3 바퀴 → 30 초 → 반시계 3 바퀴 → 30 초 → 시계 3 바퀴 → 끝날 때까지
     가만히.** 바퀴 끝에 자에 다시 붙이는 것까지가 그 회전이다. 손은 가만히 두는 30 초 동안 뗀다.
   - 돌리는 동안에는 탁자에서 들지 않고 평평하게 돈다. 한 바퀴에 5–10 초쯤이면 된다. 손을 바꿔 잡느라 잠깐(5 초 안) 멈추는 것은 괜찮다.
   - 방향을 번갈아 돌리므로 케이블은 3 바퀴 넘게 감기지 않는다.
   - 끝에 자에 딱 붙지 않았으면, 카메라 앞·뒤 끝에서 자까지의 틈을 줄자로 재어 적는다(mm, 회전마다).
   - **바로 회전 맞추기를 돌린다**(8 의 첫 줄). 끝줄이 `ACCEPTED` 면 된다. 끝줄이 `REFUSED` 면(회전 수 오류 같은 도구 오류도 `REFUSED` 로 끝난다) 그 자리에서 한 번만 다시 잰다(새 파일 이름 `turns2.jsonl`, 8 에서도 그 이름으로). 두 번 다 거부되면 그대로 8 로 간다 — 축척·장착만 예전 값이 된다.
7. **카메라를 원래 자리에 다시 단다.** 2 의 표시선에 맞추고 원래 나사로 조인다. Jetson 에 다시 꽂고 `bash tools/hwday/jetson_gyro_g4.sh remount`
   (1 분 가만히), 끝나면 `... fetch` 를 한 번 더 한다.
8. **맞추기(노트북, 몇 분; Claude 가 해도 된다).**
   ```bash
   D=data/jetson_check/$HW_DAY/gyro_g4
   PYTHONPATH=src /home/light/anaconda3/bin/python tools/fit_gyro_turns.py $D/turns.jsonl --turns ccw:3,cw:3,ccw:3,cw:3 --out $D/turns.json
   PYTHONPATH=src /home/light/anaconda3/bin/python tools/fit_gyro_static.py $D/static.jsonl --detrend-warmup --settled-from-s 0 \
       --turns $D/turns.json --mount-from-record --remount $D/remount.jsonl --nominal-pitch-rad 0.10 \
       --out-json $D/fit.json --out-model config/gyro_model_d435i_g4_$HW_DAY.yaml
   ```
   6 에서 틈을 적었으면 회전 맞추기에 `--residual-deg=a,b,c,d` 로 넣는다. 틈으로 본 각(°) ≈ (앞 틈 − 뒤 틈) ÷ 카메라 길이 90 mm × 57.3 이고,
   회전마다 넣는 값은 (그 회전 끝의 각 − 그 회전 시작의 각)을 그 회전 방향으로 더 돈 쪽이 + 가 되게 부호를 붙인 것이다. 시작의 각은 직전 회전 끝의
   각이다(첫 회전은 자에 붙여 0).
   도구는 이렇게 거부한다. 정지 기록이 G4 기록이 아니면(꼬리줄 없음, 30 분 미만, 깊이 프레임 0, 샘플 유실·시계 끊김) 모형을 만들지 않는다. 회전 결과가
   어긋나면(두 방향 불일치, 바퀴 수 틀림, 다른 카메라) 축척만, 장착각이 안 맞으면(부호 미확정, 20° 넘음, 다시 단 뒤 1° 넘게 다름) 장착각만 예전 값을
   쓰고 그 이유를 모형 파일에 적는다. 메시지는 그대로 Claude 에게 넘긴다.

## 끝난 뒤

- 원기록(`static.jsonl`·`turns.jsonl`·`remount.jsonl`)은 gdrive `forklift-archive/` 에 올리고, 맞춘 결과와 작은 파일은 저장소의 검증 문서로 남긴다(Claude).
- 그다음은 계획 9.7 순서대로다. 모형으로 오프라인 선별과 나이 표를 만들고, 판정 규칙을 확인한 뒤 Isaac 비교를 등록한다.

## 안 되면

- `prep` 에서 pyrealsense2 가 없다고 나오면 Jetson 에서 하지 않는다. 카메라를 장착한 채 노트북에 꽂고 3 의 기록을 노트북에서 돌린다(명령은 6 과 같고
  `--out .../static.jsonl --seconds 3630 --depth config/real/depth.yaml`). 노트북은 차 옆 바닥에 두고, 그동안 건드리지 않는다. 7 의 다시 달기 확인도
  노트북에서 `--out .../remount.jsonl --seconds 60` 으로 한다.
- 정지 기록이 30 분 전에 끊기면 그 기록은 버리고, 그날 다시 시작하지 않는다(카메라가 이미 데워졌다). 다음에 Jetson 을 켜는 날 한다.
