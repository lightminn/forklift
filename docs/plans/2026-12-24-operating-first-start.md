# 운용 모드를 실차에서 처음 켜는 날: 명령 순서 한 장 (2026-12-24)

지도에서 팔레트와 내릴 자리를 찍고 [시작]을 누르면 차가 가서 들고, 나르고, 내려놓고, [시작]을 누른 자리로 돌아오는 실행이다(허브의 [운용]). 실차에서는
아직 켠 적이 없다. 모의에서는 끝까지 간다. 사람이 차 옆에서 STOP 을 잡는다. 굽기는 필요 없다.

**전제.** 운용 속도 PR 이 든 main. 차는 평평한 바닥에, 둘레는 1 m 넘게 비운다. 배터리를 다 채운다.

**지도는 차에 있는 것을 쓴다.** 12-24 에 만든 지도(`261224-1_s1`)를 등록한다. 그 뒤 `config/real/lidar.yaml` 의 빈 방향 거리(1.5 → 2.0 m)가 바뀌었지만,
이 값은 지도 그림에 들어가지 않아 경고(`config_changed`)만 남고 등록된다. 라이다 자리나 방향, 차체, 바퀴 보정이 바뀌었으면 거부된다. 그때만 방을 다시
돌아 지도를 새로 만든다(3b). 방의 가구가 크게 바뀌었을 때도 새로 만든다.

| # | 할 일 | 어디서 | 되면 | 안 되면 |
|---|---|---|---|---|
| 1 | main 을 차에 올리고 콘솔을 다시 켠다 (아래 가) | 노트북 | 마지막 줄 `synced`, 콘솔 `active` | 동기만 다시 |
| 2 | 장애물 지도 계산 시간을 잰다. 바퀴는 돌지 않는다, 1 분 (아래 나) | Jetson | 세 줄 모두 `late` 가 거의 0 | 첫 사용의 90 % 가 200 ms 를 넘으면 값을 총괄에 보낸다. 차가 자주 서지만 가기는 한다 |
| 2b | 길 찾기에 걸리는 시간을 잰다. 바퀴는 돌지 않는다, 1 분 안쪽 (아래 나) | Jetson | 두 줄의 `s` 를 적는다. 노트북은 0.8 초와 1.1 초, 12-21 의 Jetson 은 3.6 초와 4.6 초였다 | 6 초를 넘으면 값을 총괄에 보낸다. 모의의 '느린 판'은 4 배로 놓고 돌렸다 |
| 3 | 차에 있는 지도를 운용 모드에 등록한다 (아래 다) | Jetson | 마지막 줄 `"ok": true` (`config_changed` 경고는 괜찮다) | `reason` 을 총괄에 보내고 3b |
| 3b | 3 이 안 될 때만: 출발 자리에 차를 세우고 팔레트를 치운 뒤 콘솔에서 지도를 만들고 3 을 다시 한다 | 화면 | "지도 완성" | 다시 만든다 |
| 4 | (할 일 없음) 차를 지도의 출발 자리로 옮기지 않아도 된다. 운용이 켜지면 지금 선 자리를 스스로 찾는다 | | | |
| 5 | 운용 설정 한 줄 (아래 라). 처음 한 번만 | Jetson | `grep` 이 한 줄을 보여 준다 | |
| 5b | 가까운 자리에서 몇 번 읽어 본다. 바퀴는 돌지 않는다. 포크를 비워 바닥까지 내리고 팔레트를 차 앞에 똑바로 놓는다. **카메라 렌즈에서 팔레트 앞면까지** 0.65, 0.68, 0.72 m 로 옮겨 가며 세 번씩 (아래 사). 콘솔의 카메라는 꺼 둔다 | 차 옆·Jetson | 거리마다 몇 번 읽었는지 적는다. 차가 스스로 서는 자리는 0.68 m 이다 | 한 거리에서 세 번 다 못 읽으면 적어서 총괄에 보낸다. 다음으로 넘어가도 된다 |
| 6 | 차는 선 자리에 그대로 두고 포크를 비워 바닥까지 내린다. 팔레트를 **정면 2 m, 똑바로** 놓는다. 작업이 끝나면 차는 [시작]을 누른 자리로 돌아온다 | 차 옆 | | 화면이 차의 자리를 물으면 지도에서 맞는 자리를 고른다 |
| 7 | 예전 화면(`/old`)의 [운용] → [조종 권한 받기] → [현장 복구 완료](차에 기록이 없는 첫 실행에만 나온다. 포크가 빈 것을 보고 누른다) → [재위치 확인] | 화면 | 위치가 확인됐다고 나온다 | 켠 직후 10 초쯤은 위치를 잡는 중이다. 세워 두고 기다린다 |
| 8 | 지도에서 팔레트 자리와 방향, 내릴 자리를 찍는다. 방향은 **차가 들어가는 쪽**이다. 5 cm, 3° 쯤 어긋나도 앞에서 카메라로 다시 읽는다 | 화면 | 두 자리 모두 갈 수 있다고 나온다 | 다른 자리로 옮긴다 |
| 9 | 세워 둔 채 1 분 뒤 카메라가 켜진 주기를 읽는다 (아래 바). 화면에 'IMU 기울기 기준이 없거나' 가 나올 때만 우회 `imu` 를 켠다 | Jetson | 최대가 60 ms 아래 | 60 ms 를 자꾸 넘으면 값을 총괄에 보낸다. 차가 자주 서지만 가기는 한다 |
| 10 | [시작] 한 번. 처음 몇 초는 경로를 계산하느라 서 있다. 달리기 시작하면 **STOP 을 한 번 눌러 서는지 보고** 다시 [시작]. 팔레트 앞에서 서서 카메라로 읽고 스스로 들어간다. 못 읽으면 앞으로 가서 다시 보고, 더 갈 자리가 없으면 선 채로 두 번, 10 cm 물러나 한 번 더 본다 | 화면 | 팔레트 앞까지 가서 읽고 들어간다 | 못 읽은 까닭이 화면에 나온다. 팔레트를 바로 놓고 [다시 읽고 들어가기] |
| 11 | 들고, 나르고, 내리고, 빠져나오는 것은 묻지 않고 이어 간다. 들렸는지는 재지 못하므로 눈으로 본다. 차가 스스로 모를 때만 서서 묻는다 | 화면·차 옆 | 작업이 끝났다고 나온다 | STOP. 팔레트가 들려 있으면 후진하지 않고 총괄에 말한다 |
| 12 | 내린 자리와 돌아온 자리의 어긋남을 cm 로 적는다. 기록 폴더 이름도 적는다 (아래 마) | 차 옆 | | |

들어가다 포크가 팔레트에 닿을 것 같으면 바로 STOP 이다. 넣는 자리는 팔레트 앞에서 카메라로 읽은 값이다. 지도에서 찍은 자리는 그 앞까지 가는 데만 쓴다
([한 번 누르기](2026-12-25-one-press-camera.md)). `d5_pocket` 우회는 켜지 않는다.

## 명령

**가. 올리기** (노트북 메인 체크아웃, bash. 차가 서 있고 아무도 몰지 않을 때)

```bash
export HW_DAY=<날짜> SSHPASS="$JETSON_SSH_PASS"
bash tools/hwday/jetson_find.sh; IP=$(cat data/jetson_check/$HW_DAY/host.txt)
git fetch -q && git checkout --detach origin/main
bash tools/hwday/jetson_sync.sh
sshpass -e ssh -o ClearAllForwardings=yes zetin@$IP 'systemctl --user restart forklift-console; sleep 15; systemctl --user is-active forklift-console'
```

아래 나–마는 그 Jetson 에 붙은 셸에서 친다.

**나. 계산 시간**

```bash
cd ~/forklift && .venv/bin/python tools/hwday/layer_cost.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python tools/hwday/plan_time_bench.py --places easy
```

**다. 등록** (빌드가 가장 새로운 지도를 고른다. 첫 줄이 `261224-1_s1` 인지 본다. 아니면 `S=` 와 `K=` 를 직접 적는다)

```bash
cd ~/forklift; set -a; . ~/.config/forklift-teleop/env; . ~/.config/forklift-console/env; set +a
R=$(ls -t "$SLAM_BUNDLE_ROOT"/*_s*/site_survey_b*.json | head -1); S=$(dirname "$R"); K=${R##*_b}; K=${K%.json}; echo "$S 빌드 $K, 배치 $CONSOLE_SITE_LAYOUT"
.venv/bin/python tools/real_survey_register.py "$S" --build "$K" --site-layout "$CONSOLE_SITE_LAYOUT" --registry "$SLAM_BUNDLE_ROOT/site_registry.yaml" --vehicle config/real/vehicle.yaml --lidar config/real/lidar.yaml | tail -1
```

**라. 운용 설정**

```bash
E=~/.config/forklift-operating/env; mkdir -p ~/.config/forklift-operating; touch $E
grep -q '^OPERATING_EXTRA=' $E || echo "OPERATING_EXTRA='--attended lead-2026-12-22-attended'" >> $E
grep '^OPERATING_EXTRA=' $E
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

**사. 가까운 자리에서 읽기** (한 번에 세 번 본다. 거리를 바꿀 때마다 `D` 를 고친다)

```bash
cd ~/forklift; D=070; for i in 1 2 3; do .venv/bin/python tools/hwday/pallet_look.py --out ~/hwday_looks/near_${D}_$i | tail -3; done
```

## 뒤에 볼 것

`run.jsonl` 에서 `layer_overdue`·`snapshot_installing`·`scan_stale` 로 선 시간, `corrections_carried`, 주기 최대와 60 ms 를 넘은 수, 첫 사용 시간을 모의와 견준다
([지도 기한 기록](../validation/2026-12-24-layer-budget-020.md)). 되돌리려면 가에서 `origin/main` 대신 전에 차에 있던 커밋을 쓴다.
