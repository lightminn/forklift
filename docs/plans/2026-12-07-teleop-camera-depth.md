# teleop 콘솔 깊이 표시 (d) — D435i 깊이를 camera_depth 로

총괄 지시(2026-12-07, 사용자 승인). (b) PR #802 위에 쌓는다. 인터페이스는 콘솔 표시 인터페이스 1–6(a = PR #801)을 따른다. 화면 전용이며 주행·판정은 이 화면을 읽지 않는다. (e) 영상 조종(콘솔-실차자율)은 `CameraDisplay` 에 Arbiter 등록 관문과 철회 머리를 넣고, 페이지는 `#cam` 의 가시성과 마지막으로 그린 컬러 프레임으로 "운전자가 영상을 본다"를 판단한다. 그래서 깊이는 `tick` 없는 별도 클래스·별도 파일·별도 창·별도 미디어 연결로 두고, `CameraDisplay`, main.js 의 `camera` 처리, `#cam`/`#p-cam` 은 건드리지 않는다.

## 1. 원천

- owner 에 `depth_tap` 을 하나 둔다(`color_tap` 과 같은 규칙). `_on_depth` 는 기존의 `depth_scale` 갱신·수집기 전달·수신 카운트·링 삽입을 그대로 하고, 그 뒤 손실이 없을 때만 `depth_tap(t1_ns, z16, n, ts_ms, units)` 를 부른다. try 는 탭 호출만 감싸고 예외는 삼킨다.
- `z16` 은 링과 같은 배열이다. 탭과 워커는 읽기만 하고, 색칠은 새 배열을 만든다(`out=z16` 같은 제자리 연산 금지).
- 깊이 표시는 (b) 의 `open_camera(…, depth_of=)` 가 hold 시작 전에 만들어 `depth_tap` 을 꽂는다. `depth_of` 가 실패하면 탭을 비우고 이유만 남긴다. 컬러와 공용 hold 는 그대로 연다. 카메라가 안 열리면 깊이도 없다.

## 2. 표시 (`tools/teleop_depth.py`, `DepthDisplay`)

- daemon 워커, 0.2 s 주기(약 5 fps). 슬롯의 최신 프레임만 읽는다.
- 그림: z16 × depth_scale → m. 0(반사 없음)은 검정. 0.2–4.0 m 를 가까울수록 따뜻한 색의 256 칸 색표(`STOPS` 5 색 보간)로 칠하고, 범위 밖은 끝 색으로 둔다. 그대로 JPEG(`encode_jpeg`).
- store: `put("camera_depth", seq, {"head": {"t": "depth", "session_epoch", "frame_id", "acquired_mono_ns", "capture": {"domain": "host_monotonic", "stamp_ns"}, "format": "jpeg", "width", "height", "range_m": [0.2, 4.0]}, "body": jpeg, "stamp_ns": t1})`. 서버의 일반 경로(`wire.frame(media_head(item), body)`)로 나가고, 보낼 때마다 `age_s` 를 다시 잰다. 깊이 단위(`depth_scale`)가 없으면 넣지 않는다.
- 오래된 프레임과 실패는 (b) 와 같다.
  - 읽을 때 0.5 s 넘은 프레임은 넣지 않는다. 1 s 동안 새 프레임이 없으면 `drop`.
  - owner 손실, 프레임 번호·장치 시각이 되돌아가거나 반복됨, 워커·JPEG 예외는 이 표시만 끈다. drop 하고 `{"t": "display_off", "what": "camera_depth", "why"}` 를 낸다.
    - 시작 창(#45, 2026-12-08): 스트림의 첫 콜백(`tap`) 호스트 시각부터 `START_RESET_S`(2 s) 안의 되돌아감은 장치가 시작하는 것으로 보고 새 번호를 기준으로 삼는다(`start_reset`). 완전히 같은 프레임은 게시하지 않고 신선도도 갱신하지 않는다(`start_dup`). 2 s 가 지나면 재시작으로 보고 끈다. Jetson 조사 텔레옵에서 깊이가 열린 직후 `camera_restart: frame 3 -> 1` 로 꺼진 것이 계기다. 규칙은 `tools/teleop_camera.device_order` 하나를 두 표시가 같이 쓴다.
- 브리지 `start_camera`: 컬러를 붙인 뒤 깊이를 자기 try 안에서 시작한다. 시작이 실패하면 깊이만 멈추고 owner 의 `depth_tap` 을 비우고 이유를 남긴다. 공용 hold 와 컬러는 닫지 않는다. 시작이 성공했을 때만 `attach_display`(tick 없음)로 붙인다. 깊이가 없으면 "깊이 화면 없음(이유) — 조종은 그대로" 메모, 기록 행에 `depth`·`depth_why`. `stop_media` 가 다른 표시와 함께 멈춘다. 꺼짐 메모 이름은 "깊이".

## 3. 서버·welcome

- `CAPS_HZ["camera_depth"] = 5.0`. 연결이 구독한 종류만 보내므로(`media_rates`) 깊이를 구독하지 않은 연결에는 가지 않는다.
- welcome: 깊이 표시가 시작됐을 때만 `media.camera_depth = {"max_hz": 5, "range_m": [0.2, 4.0], "colours": STOPS}`. gateway·mock 은 선언하지 않는다.

## 4. 페이지

- 별도 창 `#p-depth`(지도 오른쪽 아래, 컬러 카메라 창 반대편). `camera_depth` 가 선언됐을 때만 보이고, 기본은 접힘.
- 펼칠 때만 자기 `/api/v1/media` 연결을 열어 `camera_depth: {hz: 5}` 만 구독한다. 접으면 연결을 닫고 그림을 지운다. 컬러 연결(`subscribeMedia`)은 깊이를 구독하지 않는다. 깊이 전송이 늦어 그 연결이 닫혀도 컬러 연결은 영향이 없다. 펼쳐 둔 동안 끊기면 1 s 뒤 다시 연다.
- 프레임: 디코드 전에 수신 시각을 잡고, 디코드 뒤 세션·순서(`depthAccepts`: 같은 세션에서 더 새 `frame_id`)·창 열림을 다시 확인한다. 촬영 시각은 (b) 의 `cameraTakenAt`, `aged: true` 로 두어 `cameraExpired`(1.5 s)가 프레임 루프에서 지운다.
- 그리기는 `#depth` 캔버스에만. 아래 범례는 welcome 의 `colours`·`range_m` 으로 만든 색 막대(가까움 … 멂)와 "검정 = 반사 없음". 컬러용 `camera_model` 겹쳐 그리기는 하지 않는다(깊이 내참이 다름).
- 상태표: `camera_depth` 가 선언되고 창이 열려 있을 때만 "깊이 영상" 행. 촬영 추정 시각과 수신 시각을 따로 넘긴다.

## 5. 시험(영향 받는 것만)

- 새 `tests/unit/tools/test_teleop_depth.py`
  - 탭 → 색칠 JPEG put, head 필드, 보낼 때 나이, 0 은 검정, 범위 끝 색, z16 을 바꾸지 않음.
  - 최신 프레임만 쓰고, 오래된 프레임은 버리고, 조용하면 drop.
  - 손실·재시작·워커 예외에 꺼짐. 탭이 잠금을 잡지 않음. 워커 시작·멈춤.
- `tests/integration/test_d435i_owner_ring.py`: 깊이 탭이 링 뒤에 프레임과 단위를 받고, 탭 예외가 링·수신을 막지 않음.
- `test_teleop_camera.py`: `open_camera` 가 깊이 탭을 hold 시작 전에 꽂고, `depth_of` 실패에도 컬러가 열림.
- `test_teleop_console_media.py`: `start_camera` 가 깊이도 붙임, 깊이 시작 실패에도 컬러·카메라 유지, welcome 은 깊이가 시작됐을 때만 선언.
- `tests/unit/console/test_live_server.py`: `camera_depth` 는 구독한 연결에만, 보낼 때 나이와 함께.
- 페이지: `console/web/test/depthview.test.mjs`(범례·순서·상태 행)와 `tests/unit/console/test_depthview.py`(Node 실행, 컬러 연결이 깊이를 구독하지 않음, 깊이 창이 `#cam` 을 건드리지 않음, 프레임 루프가 오래된 깊이를 지움).
- 화면: 합성 프레임 대역 서버로 1600×900·1920×1080 에서 펼침·접힘을 보고, 컬러 창·지도 범례와 겹치지 않고 콘솔 오류가 없음을 확인했다.

## 6. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| Codex 계획 r1 P1 | 컬러 창 안의 "컬러 ∣ 깊이" 전환은 (e) 가 `#cam` 가시성·마지막 컬러 ID 로 "영상을 본다"고 판단하는 경로를 깨뜨림 | 전환 단추를 없애고 별도 창 `#p-depth` 로. 깊이 코드는 `#cam`/`#p-cam` 을 읽거나 숨기거나 그리지 않음(문자열 시험) |
| Codex 계획 r1 P2 | 깊이 초기화 실패가 공용 hold 까지 닫을 수 있음 | `open_camera` 의 `depth_of`, `start_camera` 의 깊이 시작을 각자 try 로. 실패하면 깊이만 끄고 탭을 비움. 시작 성공 때만 attach·welcome 선언 |
| Codex 계획 r1 P2 | 링과 공유하는 z16 의 읽기 전용 계약이 없음 | 탭은 링 삽입 뒤, 색칠은 새 배열. z16 불변 시험 |
| Codex 계획 r1 P2 | 깊이 전송 시간 초과가 공용 미디어 소켓을 닫아 컬러가 끊김 | 깊이는 펼쳤을 때만 여는 자기 연결로. 컬러 구독에 깊이 없음(시험) |
| Codex 계획 r1 P3 | 색칠·JPEG 의 GIL 영향은 실기에서 재야 함(합성 시험 최대 지각 1.60 ms) | 미룬 지적. 실차 측정 때 제어 주기 지각을 같이 본다 |
| Codex 계획 r1 P3 | 상태표에 촬영 추정 시각과 수신 시각이 따로 필요 | 반영(`depth.at`, `depth.receivedAt`) |
| Codex 계획 r1 P3 | 디코드 뒤 세션·순서 재확인, `aged: true` 필요 | 반영 |
