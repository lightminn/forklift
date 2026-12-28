# 운용 모드를 실차에서 처음 켜는 날 (2026-12-24, 12-27 고침)

지도에서 팔레트와 내릴 곳을 찍고 [시작]을 한 번 누르면 차가 가서 카메라로 보고, 들고, 나르고, 내려놓고, 처음 자리로 돌아온다. 모의에서는 끝까지 간다.
차에 올릴 커밋은 main `598103b89` 다. 실차에서는 아직 켠 적이 없다. 아래 시간은 계산을 Jetson 만큼 늦춘 모의에서 잰 것이라 실차에서는 다를 수 있다.

## 화면에서 할 것

**먼저 차 옆에서.** 한 사람은 늘 차 옆에서 STOP 을 잡는다. 포크를 비워 바닥까지 내린다. 팔레트는 차 앞 2 m 쯤에 똑바로 놓는다. 지나갈 자리의 낮은 상자와
가구를 치운다. 라이다는 바닥에서 1.05 m 높이만 보므로 그보다 낮은 것은 모르고 그대로 간다. 차를 옮겨 둘 자리는 따로 없다. 작업이 끝나면 지금 선 자리로
돌아온다.
팔레트가 차 바로 앞이면 차가 스스로 물러났다가 들어간다. 찍지 않은 팔레트는 차가 모른다.

**비울 자리와 놓을 거리.** 줄자로 재서 이보다 넓게 둔다. 모의에서 된 거리이고 실차에서는 아직 안 쟀다.

| 어디 | 얼마나 |
|---|---|
| 팔레트 앞면에서 차 쪽으로 | 3 m 를 비운다. 똑바로 다시 집는 데 필요한 최소 2.45 m 에 여유를 붙인 값이다. 모의에서 뒤에 장애물을 두고 완주한 가장 좁은 자리는 앞면에서 장애물까지 똑바로 2.41 m, 45 cm 비켜서 2.66 m 였다 |
| 그 3 m 길의 양옆 | 팔레트 옆면을 곧게 이은 선에서 60 cm 씩 비운다. 벽과 기둥도 같다. 모의에서 기둥이 57 cm 떨어졌을 때 네 번 이어 옮겼고, 47 cm 에서는 접근하다 한 번 막혔다 |
| 팔레트가 차 바로 앞일 때 차 뒤 | 똑바로 앞이면 차 뒤 끝에서 0.75 m, 옆으로 비켜 있으면 1.0 m 를 비운다 |
| 팔레트와 팔레트 사이 | 50 cm 넘게 띄운다 |
| 차가 피해 가야 하는 장애물 | 바닥에서 1.2 m 보다 높은 것을 쓴다. 라이다는 1.05 m 높이만 본다 |

| # | 누를 것 | 정상일 때 보이는 것 | 걸리는 시간 |
|---|---|---|---|
| 1 | [정비]를 열면 맨 위에 '팔레트 옮기는 방법' 두 칸이 있다. 그 가운데 **운용 모드**. 콘솔을 다시 켤 때마다 한 번(켜면 늘 '한 바퀴'다) | 운용 모드 칸이 눌린 모양이 된다. 흐려서 안 눌리면 칸 아래에 까닭이 나온다 | 바로 |
| 2 | [처음] → [팔레트 옮기기]. 바로 앞의 [한 곳으로 보내기]는 팔레트 없이 차만 보내는 것이다 | "팔레트가 있는 자리를 누르세요" | 바로 |
| 3 | 팔레트 앞면을 누른 채 포크가 들어갈 쪽으로 끈다. 5 cm, 3° 쯤 틀려도 앞에서 카메라로 다시 본다 | "내릴 곳을 누르세요" | |
| 4 | 내릴 곳을 누른 채 차가 들어갈 쪽으로 끈다 | "이대로 옮길까요?" | |
| 5 | **[시작]** 한 번. 처음에는 버튼이 [포크 비었음, 시작]일 수 있다. 포크가 빈 것을 보고 누른다 | "차의 자리를 찾고 있습니다" → "길을 찾고 있습니다. 보통 30초 안에 찾습니다" → 차가 움직인다 | **서 있는 시간은 20–30초로 본다**(4.5배 느린 모의에서 19초와 21초. 차에서는 아직 안 쟀다). 몇 초째인지 화면에 나온다. 1분이 지나면 "아직 길을 못 찾았습니다"로 바뀌지만 계속 찾는 중이다. 3분까지는 기다린다 |
| 6 | 첫 번만: 움직이기 시작하면 STOP 을 한 번 눌러 바로 서는지 본다. 그 작업은 거기서 끝난다. [정지 풀고 시작]을 눌러 처음부터 다시 한다 | 바로 선다 | 다시 20–30초 |
| 7 | (없음) 차 옆에서 본다 | 팔레트 앞으로 가기 → 서서 카메라로 보기 → 포크 넣기 → 들기 → 내릴 곳으로 → 내려놓기 → 처음 자리로 | 한 작업에 **10분 안팎**. 도중에 길을 찾느라 10–30초씩 서기도 한다 |
| 8 | 끝나면 [더 옮기기]로 다음 것을 찍는다 | "다 옮겼습니다" | 다음 것도 [시작] 뒤 20–30초쯤 서 있는다 |

포크가 팔레트에 닿을 것 같거나 이상하면 바로 **STOP** 이다. 들렸는지는 차가 재지 못하니 눈으로 본다.

**팔레트와 내릴 곳은 지도를 만들 때 정한 구역 안에서만 된다.** 한 바퀴는 지도 전체를 다니지만 운용 모드는 등록한 구역만 다닌다. 앞에 맞춰 서는 자리까지
들어와야 하므로, 구역 끝에서 팔레트 중심까지 아래만큼은 떼고 돌아 들어갈 자리로 1 m 쯤 더 둔다(동봉 팔레트, 화면의 검사 함수로 계산한 값. 벽과 물건은 넣지 않았다).

| 구역 끝에서 팔레트 중심까지 | 집을 팔레트 | 내릴 곳 |
|---|---|---|
| 차가 들어오는 쪽(팔레트 앞면 쪽) | 2.6 m | 2.3 m |
| 팔레트 뒤쪽 | 0.2 m | 0.3 m |
| 양옆 | 0.5 m | 0.5 m |

2026-12-28 의 지도는 구역이 x −3..10, y −4..3 이었고, 한 바퀴로 놓은 (11.14, 1.98, −90°) 은 구역 밖이라 운용 모드로는 집을 수 없는 자리였다. 이럴 때는 한 바퀴로
구역 안에 옮겨 놓고 차도 구역 안에 세운 뒤 운용 모드를 켠다. 구역은 등록한 뒤에 고칠 수 없다. 넓히려면 넓은 구역으로 지도를 다시 만든다.

## 안 될 때 누를 것

| 화면에 나온 것 | 할 것 |
|---|---|
| 차가 있는 곳을 골라 주세요 | 지도에서 차가 실제로 있는 쪽을 누른다. 둘 다 아니면 [이 중에 없음]을 누르고, 있는 곳을 누른 채 포크 쪽으로 끈다 |
| 내릴 곳을(팔레트 자리를) 옮겨야 합니다 | 까닭이 아래에 나온다. 지도에서 끌어 옮기고 [시작] |
| 지도에서 다니기로 한 곳 밖입니다 | 팔레트나 내릴 곳이 구역 밖이다. 위의 거리만큼 안쪽으로 옮긴다 |
| 운용 모드 칸이 흐리다 | 칸 아래의 글대로 한다. '콘솔이 운용 모드 없이 켜져 있습니다'면 총괄에 말한다 |
| 길을 찾는다고 나온 지 3분이 넘었다 | STOP. 차 둘레와 팔레트 앞을 치우거나 자리를 옮기고 [시작] |
| 앞이 막혀 서 있습니다, 라이다 앞을 봐 주세요 | 막은 것을 치운다. 누르지 않아도 스스로 이어 간다 |
| 팔레트를 봐 주세요 | 카메라로 못 읽었다. 팔레트를 바로 놓고 [다시 읽고 들어가기] |
| 팔레트 앞에서 멈췄습니다 | 아래의 까닭을 보고 차 앞뒤를 본 뒤, 같은 카드의 [정지 풀고 시작]이나 [다시 시작] |
| 카메라가 켜지지 않았습니다 | 카메라 USB 선을 보고 [다시 켜기]. [카메라 없이 가기]는 누르지 않는다 |
| 차를 보고 답해 주세요 | 차 옆에서 보고 [예]나 [아니오] |
| 운용 모드를 켜지 못했습니다, 하던 일이 멈췄습니다 | 화면의 글을 적는다. 차를 보고 화면에 나온 버튼을 한 번 누른다. 또 그러면 총괄에 말한다 |
| 팔레트를 들고 있을 수 있습니다 | [포크 비었음, 시작]을 누르지 않는다. [운전하기]로 내려놓고 뒤로 빠져나온 뒤에 누른다 |

여기까지가 화면에서 할 것 전부다.

---

## 총괄이 칠 것

차가 서 있고 아무도 몰지 않을 때 위에서 아래로 한다. 굽기는 필요 없다.

| # | 할 일 | 되면 | 안 되면 |
|---|---|---|---|
| 1 | 차에 올리고 콘솔을 다시 켠다 (가) | 마지막 줄 `synced`, 콘솔 `active` | 동기만 다시 |
| 2 | 계산 시간 셋을 잰다. 바퀴는 돌지 않는다, 2 분 (나) | 첫 명령의 세 줄 모두 `late` 가 거의 0. 둘째 명령의 두 줄에서 `s` 를 적고 `"route_search": "compiled"` 인지 본다(노트북 0.3 초와 0.4 초. 빠른 검사가 없던 12-21 의 Jetson 은 3.6 초와 4.6 초). 셋째 명령은 두 줄의 값을 적는다 | 첫 사용의 90 % 가 200 ms 를, 길 찾기가 6 초를 넘거나, `"python"` 이면 적는다. 차가 자주 서거나 오래 서 있지만 가기는 한다 |
| 3 | 차에 있는 지도 `261224-1_s1` 을 등록한다 (다) | 마지막 줄 `"ok": true` (`config_changed` 경고는 괜찮다) | `reason` 을 적는다. 라이다 자리, 차체, 바퀴 보정이 바뀌었거나 방이 크게 바뀌었으면 팔레트를 치우고 콘솔에서 지도를 새로 만든 뒤 다시 한다 |
| 4 | 운용 설정 두 줄 (라). 처음 한 번만 | `grep` 이 두 줄을 보여 주고, `SLAM_BUNDLE_ROOT` 가 다에서 나온 지도 폴더와 같다 | |
| 5 | 가까운 자리에서 몇 번 읽어 본다. 콘솔의 카메라는 꺼 둔다. 팔레트를 똑바로 두고 **카메라 렌즈에서 앞면까지** 0.65, 0.68, 0.72 m 에서 세 번씩 (사) | 거리마다 읽은 수를 적는다. 차가 스스로 서는 자리는 0.68 m 다 | 한 거리에서 세 번 다 못 읽으면 적고 넘어간다 |
| 6 | 사용자가 화면에서 할 것을 한다. 차가 서 있는 동안 1 분 뒤 주기를 읽는다 (바) | 최대가 60 ms 아래 | 자꾸 넘으면 적는다. 차가 자주 서지만 가기는 한다 |
| 7 | 끝나면 내린 자리와 돌아온 자리의 어긋남(cm), 기록 폴더 이름을 적는다 (마) | | |

**가. 올리기** (노트북 메인 체크아웃, bash. 차가 서 있고 아무도 몰지 않을 때)

```bash
export HW_DAY=<날짜> SSHPASS="$JETSON_SSH_PASS"
bash tools/hwday/jetson_find.sh; IP=$(cat data/jetson_check/$HW_DAY/host.txt)
git fetch -q && git checkout --detach origin/fix/one-missed-tick
bash tools/hwday/jetson_sync.sh
sshpass -e ssh -o ClearAllForwardings=yes zetin@$IP 'systemctl --user restart forklift-console; sleep 15; systemctl --user is-active forklift-console'
```

올릴 커밋은 이 브랜치의 끝이다. 총괄이 알린 번호와 `git log -1 --oneline` 이 같은지 본다.

아래 나–마는 그 Jetson 에 붙은 셸에서 친다.

**나. 계산 시간**

```bash
cd ~/forklift && .venv/bin/python tools/hwday/layer_cost.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python tools/hwday/plan_time_bench.py --places easy
```

셋째 명령은 다가가다 앞뒤를 바꿀 때 한 제어 주기에 도는 계산이다. 올릴 커밋은 `at once` 로 돈다. `one by one` 은 고치기 전 것으로, 서버에서 20 ms 안팎이었고 Jetson 은 80–100 ms 로 추정했다(늦은 주기 한도 60 ms). 두 줄의 값을 적는다. `not in this version` 이 나오면 커밋이 잘못 올라간 것이니 가를 다시 한다.

```bash
cd ~/forklift && PYTHONPATH=src OPENBLAS_NUM_THREADS=1 taskset -c 1,2 .venv/bin/python - <<'PY'
import time, numpy as np
from forklift_core.planning import b_approach as ba
def ms(f):
    took = []
    for _ in range(20):
        t = time.perf_counter(); f(); took.append(1e3 * (time.perf_counter() - t))
    return f"p50 {sorted(took)[10]:.1f} max {max(took):.1f} ms"
for length in (2, 5):
    x = np.arange(0.0, length + 0.01, 0.02); leg = np.column_stack((x, 0 * x, 0 * x)); way = leg[:75] + 0.003
    new = getattr(ba, "path_deviations", None)
    print(f"next leg {length} m: one by one", ms(lambda: [ba.path_deviation(leg, tuple(p)) for p in way]),
          "| at once", ms(lambda: new(leg, way)) if new else "not in this version")
PY
```

운용 모드를 한 번 켠 뒤에는, 그 실행이 정말 빠른 검사로 길을 찾는지 기록에서 본다. `"route_search": "compiled"` 면 된다. `"python"` 이면 가의 동기를 다시 하고, 그 출력의 `SLOW` 줄을 총괄에 보낸다.

```bash
grep -m1 -o '"route_search": "[a-z]*"' "$(ls -td ~/hwday/operating/run_* | head -1)/run.jsonl"
```

**다. 등록** (빌드가 가장 새로운 지도를 고른다. 둘째 줄이 `261224-1_s1` 로 끝나는 폴더인지 본다. 아니면 `S=` 와 `K=` 를 직접 적는다)

```bash
cd ~/forklift; set -a; . ~/.config/forklift-teleop/env; . ~/.config/forklift-console/env; set +a
B="${CONSOLE_BUNDLE_ROOT:-$SLAM_BUNDLE_ROOT}"; echo "지도 폴더 $B"
R=$(ls -t "$B"/*_s*/site_survey_b*.json | head -1); S=$(dirname "$R"); K=${R##*_b}; K=${K%.json}; echo "$S 빌드 $K, 배치 $CONSOLE_SITE_LAYOUT"
.venv/bin/python tools/real_survey_register.py "$S" --build "$K" --site-layout "$CONSOLE_SITE_LAYOUT" --registry "$B/site_registry.yaml" --vehicle config/real/vehicle.yaml --lidar config/real/lidar.yaml | tail -1
```

**라. 운용 설정**

```bash
E=~/.config/forklift-operating/env; mkdir -p ~/.config/forklift-operating; touch $E
grep -q '^OPERATING_EXTRA=' $E || echo "OPERATING_EXTRA='--attended lead-2026-12-22-attended'" >> $E
B=$(set -a; . ~/.config/forklift-teleop/env; . ~/.config/forklift-console/env; echo "${CONSOLE_BUNDLE_ROOT:-$SLAM_BUNDLE_ROOT}")
sed -i '/^SLAM_BUNDLE_ROOT=/d' $E; echo "SLAM_BUNDLE_ROOT='$B'" >> $E
grep -E '^(OPERATING_EXTRA|SLAM_BUNDLE_ROOT)=' $E
```

이미 `OPERATING_EXTRA` 줄이 있는데 `--attended` 가 없으면 그 줄의 따옴표 안에 더한다. 허브가 운용을 켤 때마다 읽으므로 콘솔은 다시 켜지 않는다.
카메라가 아예 열리지 않으면 그 까닭을 총괄에 보낸다. `OPERATING_IMU=none` 으로 켜면 카메라로 읽지 못하므로 쓰지 않는다.

**마. 기록**

```bash
ls -td ~/hwday/operating/run_* | head -1
```

**바. 주기** (1 분치 `tick` 의 간격: 최대와 60 ms 를 넘은 수)

```bash
cd ~/forklift && .venv/bin/python tools/hwday/tick_intervals.py "$(ls -td ~/hwday/operating/run_* | head -1)/run.jsonl"
```

판마다 걸린 시간, 선 시간, 보기·거절·구간 수, 구간 끝 5 cm, 자이로가 맡은 붙들기는 아래 명령이 12-28 의 두 판과 모의 옆에 나란히 찍는다. 받아 온 기록 폴더를 주어도 된다.

```bash
cd ~/forklift && .venv/bin/python tools/hwday/round_table.py "$(ls -td ~/hwday/operating/run_* | head -1)"
```

표 아래에 "팔레트 앞에 선 자리"가 한 줄 더 나온다. 옆의 가운데 값이 0 cm 근처면 라이다 방향 고침이 실차에서 맞은 것이다(12-28 에는 +2.0 cm, 모의에서는 고치면
+1.7 → +0.2 cm). 읽은 보기가 몇 번뿐이면 1–2 cm 는 우연일 수 있다.

**사. 가까운 자리에서 읽기** (한 번에 세 번 본다. 거리를 바꿀 때마다 `D` 를 고친다)

```bash
cd ~/forklift; D=070; for i in 1 2 3; do .venv/bin/python tools/hwday/pallet_look.py --out ~/hwday_looks/near_${D}_$i | tail -3; done
```

## 뒤에 볼 것

`run.jsonl` 에서 `layer_overdue`·`snapshot_installing`·`scan_stale` 로 선 시간, `corrections_carried`, 주기 최대와 60 ms 를 넘은 수, 첫 사용 시간을 모의와 견준다
([지도 기한 기록](../validation/2026-12-24-layer-budget-020.md)). 되돌리려면 가에서 `598103b89` 대신 전에 차에 있던 커밋(`020424bdb`)을 쓴다.
