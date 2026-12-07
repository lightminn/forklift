# teleop 콘솔 카메라 표시 (b) — D435i 컬러를 camera_rgb 로

총괄 지시(2026-12-07, 사용자 승인). 인터페이스는 콘솔-실차자율이 정한 표시 인터페이스(a = PR #801 기준, 아래 1–6)를 따른다. 화면 전용이며 주행·판정은 이 화면을 읽지 않는다.

## 1. 열기

- `teleop_bridge --camera {auto,off}`, 기본 `auto`(벤치·합성 장치에서는 열지 않음). `auto` 는 장치 링크의 첫 열기(`link.open_first`) 뒤, 콘솔 서버(welcome) 전에 연다.
- 여는 일은 별도 스레드가 한다(`teleop_camera.open_camera`): `hold_d435i` 로 잠그고 owner 를 만든 뒤, 표시의 탭을 owner 에 꽂고 나서 시작한다. 시작 쪽은 `OPEN_DEADLINE_S`(8 s)만 기다린다. 기한을 넘기면 카메라 없이 계속하고, 늦게 끝난 스레드가 자기가 연 것을 스스로 닫는다. 실패(장치 없음, 다른 실행이 잡음, `camera_owner.yaml` 없음, 시작 오류, 기한 초과)하면 운영 메모 "카메라 없음(이유) — 조종은 그대로" 와 기록 `{"t": "camera", "on": false, "why": …}` 를 남긴다.
- owner 는 운영 진입점과 같은 네 파일(`depth.yaml`·`camera_owner.yaml`·`imu.yaml`·`safety_watch.yaml`)로 연다. 컬러는 teleop 에서만 `hold_d435i(..., colour=True)` 로 켠다. `camera_owner.yaml` 의 `color.enabled`(운영 승인 지문에 들어가는 값)는 바꾸지 않는다. IMU 소비자는 붙이지 않는다(teleop 은 IMU 를 쓰지 않음).
- 장치 소실은 owner 의 손실 경로를 그대로 따른다: `loss_probe()` 가 이유를 내면 표시가 꺼진다. 제거 알림 없이 장치가 다시 시작된 경우(RSUSB 등)는 표시가 프레임 번호나 장치 시각이 되돌아가거나 같은 값이 다시 오는 것으로 알아채고 끈다(owner 링과 같은 규칙). 어느 쪽이든 재시도하지 않고 다시 열지 않는다.
  - 시작 창(#45, 2026-12-08): 스트림의 첫 콜백(`tap`) 호스트 시각부터 `START_RESET_S`(2 s) 안의 되돌아감은 장치가 시작하는 것으로 보고 새 번호를 기준으로 삼는다(`start_reset`). 완전히 같은 프레임은 게시하지 않고 신선도도 갱신하지 않는다(`start_dup`). 2 s 가 지나면 재시작으로 보고 끈다. Jetson 조사 텔레옵에서 깊이가 열린 직후 `camera_restart: frame 3 -> 1` 로 꺼진 것이 계기다. 규칙은 `tools/teleop_camera.device_order` 하나를 두 표시가 같이 쓴다.

## 2. 프레임 경로 (20 ms 주기를 막지 않음)

- owner 에 `color_tap` 하나를 둔다. `_on_color`(SDK 스레드)가 링에 넣은 뒤, 손실이 없을 때 `color_tap(t1_ns, pixels, n, ts_ms)` 를 부른다. 탭은 슬롯 하나를 최신값으로 바꾸기만 한다(잠금·대기 없음). 탭이 던져도 owner 는 계속한다.
- 표시 워커(`tools/teleop_camera.CameraDisplay`, daemon 스레드, 0.1 s 주기 ≈ 10 fps)가 슬롯을 읽어 JPEG 을 직접 만들고 `store.put("camera_rgb", seq, {"jpeg", "head", "stamp_ns"})` 한다. JPEG 실패도 이 표시의 실패다. 서버는 `jpeg` 가 있는 항목을 그대로 보내고(Isaac 항목은 지금처럼 서버가 인코딩), `media_head` 로 보낼 때마다 `age_s` 를 다시 계산한다(인터페이스 2).
- 오래된 프레임: 읽을 때 0.5 s 넘은 프레임은 넣지 않는다. 1 s 넘게 새 프레임이 없으면 `store.drop("camera_rgb")`.
- 페이지: `age_s` 가 있는 사진은 도착 시각에서 그 나이를 뺀 시각으로 보고, 1.5 s 넘으면 화면에서 지운다(`console/web/js/camerafresh.js`). `age_s` 가 없는 Isaac 사진은 예전대로 둔다.
- 브리지 주기는 카메라 표시에 아무것도 넘기지 않고, 표시들의 이벤트 큐만 비운다.

## 3. 실패와 정리

- 워커 안 예외, owner 손실, 장치 재시작은 그 표시만 세션 끝까지 끈다: `camera_rgb` drop, 이벤트 `{"t": "display_off", "what": "camera_rgb", "why": …}`.
- 브리지 일반화: 표시 목록 `displays` 와 이름별 꺼짐 사전 `display_off`. 스캔 표시(`Bridge.media`)는 지금처럼 주기마다 Offer 를 받고, 모든 표시의 이벤트를 비우며 콘솔 event `display_off`(reason `<이름>: <이유>`), 메모 "<표시> 표시 꺼짐(…) — 조종은 그대로", 기록 한 줄을 남긴다.
- camera_model 을 만들지 못하면 화면은 보내고 겹쳐 그리기만 뺀다. 메모 "카메라 위치를 읽지 못해 화면 위 겹쳐 그리기 없음(이유)".
- 종료: `run_all(close_scan, release(DISARM), stop_media(모든 표시), close_camera(owner close·잠금 해제), …)`. 표시와 카메라는 DISARM 뒤에 멈춘다.

## 4. welcome

- 카메라가 열렸을 때만 `capabilities.media.camera_rgb = {"max_hz": 10, "max_width": <폭>}` 를 선언한다.
- `camera_model` 은 표시 전용(contract 3)이다. 컬러 내참(열린 프로파일의 fx, fy, ppx→cx, ppy→cy, 폭·높이)과 `depth.yaml` 의 장착(측정값이면 열린 시리얼과 대조, 없으면 공칭; `real_recognition_feed.mount_from_depth`)에 SDK 의 깊이→컬러 외부 변환을 곱해 컬러 카메라 위치를 만든다. 위치는 뒤차축 바닥 기준 camera_link(x 앞, y 왼쪽, z 위), z 는 URDF 의 바닥→base_link 높이를 더하고, 하한 정지에서 잰 장착이면 하한 정지의 STATE 읽음을 뺀다(페이지가 STATE `lift_m` 을 더하므로). `rides_lift` 는 장착 기록 값.

## 5. 시험(영향 받는 것만)

- `tests/unit/tools/test_teleop_camera.py`: 탭 → 워커 put(JPEG), 최신 프레임만, 오래된 프레임 버림·drop, 손실·장치 재시작·워커 예외·JPEG 실패에 꺼짐, 탭이 잠금을 잡지 않음, 스레드 시작·정지, 열기(탭이 시작 전에 꽂힘, 모델 실패는 화면 유지, 시작 실패는 닫고 이유, 기한 초과는 바로 돌아오고 늦은 열기는 그 스레드가 닫음), camera_model(위치·자세, 외부 변환).
- `tests/unit/tools/test_teleop_console_media.py`: welcome 선언 조건, `start_camera` 의 열림·안 열림·모델 없음.
- `tests/integration/test_teleop_bridge.py`: 주행 중 카메라 손실 → 주행 계속, 이벤트·메모·기록.
- `tests/integration/test_d435i_owner_ring.py`: 탭이 링 뒤에 불리고 탭 예외는 owner 를 멈추지 않음.
- `tests/unit/console/test_camerafresh.py`(Node): 페이지의 나이·만료.

## 6. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex 계획 검토 1 | P1 없음 | — |
| 〃 P2-1 | 카메라 시작이 콘솔 시작을 오래 막을 수 있음 | 별도 스레드 + 8 s 기한, 넘기면 카메라 없이 계속, 늦은 열기는 그 스레드가 닫음 |
| 〃 P2-2 | RSUSB 재시작은 `loss_probe` 에 안 보일 수 있음 | 표시가 프레임 번호·장치 시각 되돌아감/반복으로 꺼짐 |
| 〃 P2-3 | 서버에서 JPEG 실패는 재시도될 뿐 이 표시만 끄지 않음 | 표시 워커가 JPEG 을 만들고, 실패는 그 표시의 꺼짐 |
| 〃 P2-4 | 페이지가 마지막 사진을 계속 보여 주고 `age_s` 를 무시 | 페이지가 `age_s` 로 시각을 보정하고 1.5 s 넘으면 지움(teleop 항목만) |
| 〃 P3 | 선언 안 된 카메라가 상태표에서 "꺼짐"으로 보임 | 미룸(표시 전용 문구, 동작·판정 무관) |
| Codex 구현 검토 1 | P1 없음 | — |
| 〃 P2-1 | SDK 열거·생성이 GIL 을 쥔 채 멈추면 8 s 기한에 돌아오지 못해 콘솔 시작이 밀림 | P3 로 봄: 제어 주기 시작 전(무장 불가)이라 차 동작·판정을 바꾸지 않음. 하위 프로세스 열기는 미룸 |
| 〃 P2-2 | 카메라를 연 뒤 표시 워커 시작이 실패하면 콘솔 시작이 중단되고 잠금이 닫히지 않음 | `start_camera` 가 그 경우 카메라를 닫고 카메라 없이 시작, 시험 추가 |
| 〃 P2-3 | `DeviceLock` 이 flock 뒤 pid 쓰기에 실패하면 fd 가 남아 다음 실행을 막음(기존 코드) | 실패 시 잠금을 풀고 닫은 뒤 `camera_lock_dir_unavailable`, 시험 추가 |
| 〃 P2-4 | 주행 지속 시험이 이벤트 처리 전 DRIVE 한 건으로 통과할 수 있음 | 꺼진 뒤 30 주기 중 25 건 이상 움직임·마지막 DRIVE 움직임·무장 유지·정지 없음으로 강화 |
| 〃 P3 | 2 → 1 → 2 가 한 주기 사이에 오면 재시작을 놓침, 같은 장치 시각 반복은 끔 | 미룸(링도 같은 시각은 버리는 쪽, 탭 중복 호출 경로 없음) |
| 〃 P3 | 페이지의 나이 보정이 JPEG 디코딩 시간만큼 늦음 | 미룸(수 ms) |
| Codex 구현 검토 2 | P1 없음, 앞 P2-2·3·4 닫힘 | — |
| 〃 P2 신규 | 열기 스레드의 `Thread.start()` 실패가 콘솔 시작을 중단시킴 | `CameraUnavailable` 로 바꿔 카메라 없이 시작, 시험 추가 |
| 〃 P2 유지 | 기한 넘긴 스레드가 주행 중에 SDK(시작·정지)를 불러 GIL 로 제어 주기를 늦출 수 있음 | 기한 뒤에는 시작하지 않고(시작 전이면 잠금만 풀고), 이미 시작된 카메라는 `LateOpen` 에 맡겨 세션 정리(DISARM 뒤)가 닫음. 남는 것은 기한 순간에 진행 중이던 SDK 호출 하나뿐(하위 프로세스 열기는 미룸) |
| Codex 구현 검토 3 | 새 P1/P2 없음 | — |
| 〃 P2 유지(의견 갈림) | 기한이 `hold.start()` 안에서 진행 중인 SDK 호출(스트림 시작 뒤 컬러 보정값 조회, 실패 시 stop)을 끊지 못함 | 판단: P3 — SDK 가 8 s 넘게 멈춘 뒤, 그 남은 호출이 GIL 을 쥔 채 또 멈추는 겹친 경우만. 없애려면 카메라를 하위 프로세스에서 열어야 하며 이 PR 범위 밖. 총괄에 양쪽 의견 보고 |
| 〃 P3 | 세션 정리가 `LateOpen.keep()` 보다 먼저 오면 그 hold 는 프로세스 종료에 맡겨짐 | 정리 뒤 들어온 hold 는 바로 닫음, 시험 추가 |
