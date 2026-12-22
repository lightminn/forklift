# 지도에서 팔레트 찍기 (콘솔 화면)

2026-12-22 · 화면: `console/web/js/goto.js`, `goto_dom.js` · 받는 쪽: `tools/hwday/pallet_go.py go --pallet X Y YAW` ([계획](../plans/2026-12-22-pallet-align-insert.md))

## 1. 화면이 하는 일

- 지도 이동 세션(`--drive-map`)의 "찍은 곳으로 이동" 카드에 [팔레트 찍기] 가 있다. 켜면 지도를 누르는 것이 팔레트 찍기가 된다. 누른 곳이 앞면의 가운데, 끈 방향이 포크가 들어가는 방향이다. 12 px 보다 짧게 끌면 찍지 않고 까닭을 보인다.
- 지도에 팔레트 상자(들어가는 면은 굵게), 그 앞에 차가 설 자리(점선), 카메라에서 앞면까지의 화살표를 그린다. 카드에 X, Y, YAW 와 복사할 글 `--pallet X Y YAW` 를 보인다. 그림은 반올림한 뒤의 값(1 cm, 0.1°)으로 그리므로 복사한 글과 같은 자리다. 누른 곳은 누른 순간의 지도 좌표로 정하고(차를 따라 지도가 움직여도 그대로), 카드의 숫자는 손을 뗀 뒤에 바뀐다(좁은 화면에서 카드가 커지며 지도가 밀리지 않게).
- 찍은 팔레트는 [팔레트 지우기], 다시 찍기, 다른 지도로 바뀔 때만 없어진다. STOP, 이동, 같은 지도의 새 세션에는 남는다. 화면을 새로 고치면 없어진다.
- 갈 곳 찍기와 [이동] 은 그대로다. `goto_set` 에 팔레트 상자를 넣지 않으므로 **[이동] 의 길은 찍은 팔레트를 피하지 않는다**(카드에 적는다). `pallet_go.py` 는 상자를 넣는다.
- 차가 설 자리가 지도 구역 밖이거나 끝에서 0.2 m(길 계획이 두는 간격) 안이면 경고한다. 지도의 벽에 걸치는지는 화면이 보지 않는다. `pallet_go.py` 는 옮겨진 자리가 팔레트에 맞출 수 없는 자리면 출발하지 않는다.
- 화면은 이 숫자로 아무것도 시작하지 않는다.

## 2. 같은 셈

`pallet_go.py` 의 `marked()` 와 화면의 `marked()` 는 `tests/fixtures/pallet_mark/cases.json` 하나로 묶는다. 표는 `python tools/pallet_mark_cases.py` 가 `marked()` 로 만든다. `tests/unit/tools/test_pallet_mark_cases.py` 가 표와 지금의 `marked()` 를, `console/web/test/goto.test.mjs` 가 표와 화면을 견준다. 팔레트 규격·카메라 장착·차체 모델이 바뀌면 앞의 시험이 떨어진다. 표를 다시 쓰고 `goto.js` 의 `PALLET` 을 표에 맞춘다.

## 3. 허브가 일을 시작하려면 받아야 할 메시지 (정의만, 연결 안 함)

지금 허브(`tools/console_hub.py`)는 이 메시지를 모르고 화면도 보내지 않는다. `/hub/api` 의 다른 요청과 같은 틀이다.

```json
{"t": "pallet_go", "epoch": 12, "client_id": "page-…", "request_id": "r-…",
 "map_id": "…", "pallet": {"x_m": 3.60, "y_m": -1.20, "yaw_deg": 90.0}, "until": "lift", "lift_cm": 6}
```

| 필드 | 뜻 |
|---|---|
| `epoch`, `client_id`, `request_id` | 다른 허브 요청과 같다. `epoch` 가 다르면 `stale_epoch` |
| `map_id` | 찍은 지도(상태 `goto.map_id`). 지금 지도와 다르면 `map_changed`: 좌표가 그 지도의 것이다 |
| `pallet` | 화면에 보인 그대로의 값. `yaw_deg` 는 명령줄과 같은 도 단위 |
| `until`, `lift_cm` | `pallet_go.py` 의 `--until`(`far` `stand` `near` `in` `lift`), `--lift-cm`(2–22). 없으면 `lift`, 6 |

- **조종권**: `lease_id` 를 싣지 않는다. 화면은 보내기 전에 `lease_release` 를 한다. `pallet_go.py` 가 조종권을 스스로 받기 때문이고, 누가 쥐고 있으면 허브가 `lease_held_by_another` 로 답한다.
- **허브가 할 일**: 원격조종 모드의 지도 이동(`variant.kind == "drive"`)일 때만 받는다. 모드를 바꾸지 않고 콘솔 자식 옆에 `pallet_go.py go --pallet X Y YAW --until U --lift-cm N --port <허브 포트>` 를 띄운다. 인자는 목록으로 넘긴다(셸 없음). 한 번에 하나이고, 도는 동안 모드 바꾸기·굽기·지도 만들기는 거부한다.
- **미리 있어야 하는 것**: `pallet_cam.py` 가 떠 있고 콘솔은 `--camera off` 다. `pallet_go.py` 는 `pallet_cam.py` 의 최근 그림(5 s 안)이 없으면 스스로 끝내지만, 콘솔의 `--camera off` 는 확인하지 않는다.
- **답과 진행**: 답은 `hub_reply{request_id, ok, why}`. 거부 이유는 위의 것과 `not_drive_mode`, `pallet_go_running`, `invalid`. 진행은 `hub_status` 에 `pallet_go: {job_id, state: "running"|"ended", pallet, map_id, until, started, tail, exit}` 로 싣는다. `exit` 0 은 `until` 까지 갔다는 뜻이다.
- **멈추기**: 차를 세우는 것은 지금처럼 STOP 이다(`pallet_go.py` 는 STOP 을 보면 끝난다). `{"t": "pallet_go_cancel", "job_id": …}` 은 SIGINT 를 보낸다. 화면이 닫히거나 허브 연결이 끊겨도 일은 계속되므로, 옆에서 STOP 을 쥔 사람이 있어야 한다.
