# 콘솔 화면: 지금 누르는 횟수와 메시지 지도

2026-12-24, main 65dbfdafc 의 코드에서 셌다. 화면을 직접 눌러 본 결과가 아니다. 화면을 새로 짜기 전의 기준표다.

세는 법: 단추, 체크, 탭, 이름 입력, 지도에서 한 번 끌기를 각각 1 로 센다. 터미널은 따로 적는다. 몰거나 기다리는 것은 세지 않는다. 허브 콘솔은 떠 있고 조종 권한은 아무도 쥐지 않은 상태에서 시작한다. "목표" 는 새 화면의 제안이다.

## A. 시나리오마다 누르는 횟수

| 시나리오 | 지금 | 순서 | 목표 |
|---|---|---|---|
| 1. 켜서 바로 몰기 | 5 | [원격조종] → [수동 조종] 탭 → [조종 권한 받기] → [수동 조종 시작] → [조종 준비]. 원격조종이 이미 떠 있으면 4 | 1 [운전하기] |
| 1a. STOP 뒤 다시 몰기 | 3 | [재무장] → [수동 조종 시작] → [조종 준비] | 1 [이어 가기] |
| 1b. 연결이 1 s 넘게 끊긴 뒤 | 3 | [조종 권한 받기] → [수동 조종 시작] → [조종 준비]. 웹소켓이 닫혔다 다시 열리면 권한은 화면이 되찾아 2 | 0, 10 s 넘으면 1 (`fix/lease-back`) |
| 1c. 다른 창을 눌렀다 돌아옴 | 1 | [조종 준비] | 1. 몰던 창이 앞에 없으면 풀리는 규칙은 그대로 둔다 |
| 1d. 보드 고장 뒤 | 4 | [결함 지우기] → [재무장] → [수동 조종 시작] → [조종 준비] | 1. 지울 수 있는 고장일 때 |
| 1e. 그만 몰기 | 2 | [수동 조종 끝내기] → [조종 권한 반납] | 1. 다른 화면으로 가면 저절로 |
| 2. 자동으로 지도 만들어 위치 잡기까지 | 18 | 이름 입력 → [자동 탐사] 체크 → [조사 모드] → 탭 → [조종 권한 받기] → [조사 시작] → [자동 탐사] → [조종 권한 받기] → [조사 끝] → [지도 만들기] → [이 지도로 이동 모드] → [조종 권한 받기] → [수동 조종 시작] → [조종 준비] → W → S → [수동 조종 끝내기] → [조종 권한 반납] | 2 [지도 만들기] → [자동으로] |
| 2a. 손으로 몰아 지도 만들기 | 17 + 표시 수 | 2 에서 체크, [자동 탐사], 다시 권한 받기 셋이 빠지고 조사 때의 [수동 조종 시작], [조종 준비] 둘이 붙는다. 현장 기록에 표시가 있으면 [M1 도착] … | 3 [지도 만들기] → [내가 몰면서] → [다 돌았어요] |
| 2b. 자동 탐사가 STOP 으로 멈춘 뒤 처음부터 | 9 | [조종 권한 받기] → [재무장] → [수동 조종 시작] → [조종 준비] → (출발 자리로 몰기) → 새 이름 → [조사 모드] → [조종 권한 받기] → [조사 시작] → [자동 탐사] | 1–2 [달린 데까지로 만들기] 또는 [다시 하기] |
| 2c. 만들어 둔 지도로 시작 | 1 + 위치 잡기 7 | [이동 모드]. 마지막에 고른 지도 하나뿐이다. 이전 지도를 고르는 길은 화면에도 허브에도 없다 | 목록에서 1 |
| 3. 팔레트 하나 옮기기(이동 모드 + 터미널) | 5 + 터미널 | [팔레트 찍기] → 끌기 → [복사] → 내릴 자리 끌기 → [복사] → `pallet_round.py start` 에 붙이고 둘째 줄의 `--pallet` 을 `--drop` 으로 고침 → 실행. 권한을 쥐고 있으면 [조종 권한 반납] 1 더 | 4 [팔레트 옮기기] → 팔레트 끌기 → 내릴 자리 끌기 → [시작] |
| 3a. 옮기다 멈춘 뒤 | 화면에서는 못 함 | 이유와 `pallet_round.py next` 가 터미널에만 나온다 | 1 [이어 가기] |
| 3b. 팔레트 하나 옮기기(운용 모드) | 12 이상 | [운용] → [조종 권한 받기] → [팔레트 놓기] → 끌기 → [내려놓을 자리 놓기] → 끌기 → [카메라로 확인] → 맞는 팔레트 고르기 → [팔레트 앞까지 가기] → [카메라로 확인] → 고르기 → [시작]. 첫 실행이거나 지난 작업이 중간에 끝났으면 [현장 복구 완료], 멈춘 뒤면 [정지 풀기], 작업 중 [확인했습니다] 가 더 붙는다 | 3 과 같은 화면 |
| 3c. 여러 개 이어서 | 3 을 되풀이 | 대기열은 운용 모드·시뮬레이터 쪽에만 있다. 한 바퀴 도구는 하나만 기억한다 | 개수마다 끌기 2, [시작] 은 한 번 |
| 4. 찍은 곳으로 그냥 가기 | 3 | [조종 권한 받기] → 지도 누르기 → [이동]. 0.5 m 넘게 옮긴 자리면 [옮긴 자리로 이동] 1 더 | 2 지도 누르기 → [여기로 가기] |
| 4a. 가다가 STOP 뒤 | 2 | [재무장] → [이동](찍은 곳은 남아 있다) | 1 [이어 가기] |

## B. 코드에서 보이는 막히는 곳

1. **권한을 다시 받는 일이 되풀이된다.** 허브가 모드를 바꾸면 새 프로그램이라 권한이 사라진다. 화면은 같은 세션으로 다시 붙을 때만 되찾는다. 자동 탐사가 끝나 권한을 돌려줘도 화면이 받지 않는다. [이동] 이 끝나면 반대로 화면이 권한을 도로 받는데, 한 바퀴 도구는 그 권한이 비어야 시작한다.
2. **같은 뜻의 단추가 상태마다 다르다.** 멈춘 뒤 할 일이 [재무장], [결함 지우기], [이어 가기](이동), [이어가기](운용), [정지 풀기], [현장 복구 완료], [재위치 확인], [다시 켜기] 로 갈린다. 위치도 위 띠, 오른쪽 위, 카드 안으로 다르다.
3. **이유가 네 곳에 나온다.** `#hub-why`(허브), `#why-banner`(브리지의 `why`), `#goto-top`(이동 카드), 이벤트 기록(거부). 거부는 기록 화면에만 남아 누른 자리에서 안 보인다.
4. **위치 잡기는 바퀴가 한 번 돌아야 된다.** 이동 프로그램은 두 바퀴 엔코더가 움직인 것을 본 뒤에야 서 있음을 믿는다(`goto.wheels_ok`). 그래서 지도를 만든 직후마다 W, S 를 눌러야 한다. 이 하나 때문에 7 번을 누른다.
5. **팔레트를 하나만 찍을 수 있다.** 이동 모드의 표시는 하나라 내릴 자리를 찍으면 팔레트 표시가 지워진다. 복사한 글은 언제나 `--pallet` 이다.
6. **지금 끌면 무엇이 되는지가 단추에 숨어 있다.** 이동 모드에서 끌기는 목표, 차 자리, 팔레트, 지도 옮기기 넷 중 하나이고 단추 글로만 구분한다. 지도를 옮기는 오른쪽 단추와 Shift 는 터치에 없다(두 손가락은 된다).
7. **지도 이름을 사람이 지어야 하고 영문·숫자만 된다**(48 자, `survey_record.NAME`).
8. **영어 코드가 그대로 보이는 길이 있다.** 모르는 코드는 그대로 찍는다: `hubReplyText`, `explorer.end`, `WARN_KO` 에 없는 경고, 지도 만들기 실패의 `first.what`, `stop_text`, 모드 칩의 `TELEOP`·`PAUSED`.
9. **진행률을 줄 값이 모자란다.** 자동 탐사는 상태(`attached`, `waiting`, `driving`, `ended`)와 스캔 수뿐이고 몇 % 인지 없다. 지도 만들기는 마지막 출력 줄과 시작 시각뿐이다.

## C. 화면이 쓰는 길

| 길 | 상대 | 내용 |
|---|---|---|
| `GET /hub/status`, `WS /hub/api` | 허브(항상 떠 있음) | 바뀔 때마다 `hub_status`. 요청의 답은 `hub_reply {request_id, ok, why}` |
| `WS /api/v1/control` | 지금 켜진 프로그램(원격조종·벤치·운용). 허브가 이어 준다 | `welcome` → `state`(원격조종), `real_status`(운용), `bench_state`(벤치). 요청의 답은 `ack` 또는 `reject {reason, detail}` |
| `WS /api/v1/media` | 위와 같음 | 카메라, 스캔, 둘레 격자. `media_subscribe` 로 받는다 |
| `site_map` 의 URL | 위와 같음 | 조사 지도 그림. `state.site_map`(운용은 `real_status.map.site_map`)이 바뀌면 한 번 받는다 |

모든 요청에 붙는 것: 허브는 `epoch`, `client_id`, `request_id`, 권한을 쥐었으면 `lease_id`. 프로그램은 `session_epoch`, `lease_id`, `control_gen`, `request_id`. 답이 없으면 화면이 0.5 s 마다 같은 요청을 다시 보낸다. 허브의 `epoch` 가 낡았거나 다른 화면이 권한을 쥐면 모드 요청은 거부된다.

## D. 단추와 메시지

### 허브

| 단추 | 보내는 것 | 끝났다고 볼 상태 | 막는 것 |
|---|---|---|---|
| [원격조종] [벤치] [운용] [끔] | `mode {to}` | `mode` 가 그것이고 `child.listening`. 그 뒤 새 `welcome` | 바꾸는 중, 지도 만드는 중, 굽는 중, 다른 화면의 권한 |
| [조사 모드] | `mode {to: teleop, teleop: {kind: survey, name, explore}}` | 위 + `state.survey.state = ready`. 자동이면 `survey.explorer.state = attached` | 조사 설정 없음, 이름 형식 |
| [이동 모드] | `mode {to: teleop, teleop: {kind: drive}}` | 위 + `state.goto` 가 옴 | `survey.drive_map.ready` 가 아님 |
| [지도 만들기] | `survey_build {folder}` | `survey.build.state = done`. 허브가 먼저 프로그램을 끈다 | 조사가 안 끝남, 이미 만드는 중 |
| [이 지도로 이동 모드] | `drive_map {folder, build, report_sha256}` | [이동 모드] 와 같음 | `result.drivable` 이 아님 |
| [이전 모드로 되돌리기] | `revert` | `mode` | 이전 모드 없음 |
| [펌웨어] | `flash`, `flash_retry`, `flash_cancel` | `flash.job.stage` | 정비 화면으로 옮길 것 |

### 원격조종 프로그램: 권한과 운전

| 단추·입력 | 보내는 것 | 끝났다고 볼 상태 | 막는 것 |
|---|---|---|---|
| [조종 권한 받기] | `lease_request` | `ack.lease_id`, `state.lease.holder` 가 나 | 다른 화면이 쥠, 끊긴 화면에 10 s 남겨 둠(`lease_reserved`), 자율에 넘기는 중(`goto_handoff`) |
| [조종 권한 반납] | `lease_release` | `lease` 가 빔. TELEOP 이었으면 PAUSED | |
| [수동 조종 시작] | `mode_request {to: TELEOP}` | `mode = TELEOP` | STOPPED(`stopped_locked`), 서 있음이 확인 안 됨(`stopped_confirmed`, 면제는 `stand_waiver`) |
| [조종 준비] | `arm` | `armed`. 보드가 받을 때까지는 `why` 가 기다리는 이유 | TELEOP 이 아님, 아직 서지 못한 정지 |
| [조종 준비 풀기] / 창이 가려짐 | `disarm` | `armed = false` | |
| [수동 조종 끝내기] | `mode_request {to: PAUSED}` | `mode = PAUSED` | |
| W S A D R F, 스틱, 게임패드 | `teleop` 약 30 Hz | `applied`, `rear_axle_speed_mps` | `last_teleop_reject` |
| 권한을 쥔 동안 | `tick` 마다 `echo` | 1 s 못 가면 권한이 끝남 | |
| STOP, Esc, 게임패드 ○ | `stop {source}` | `mode = STOPPED` | 없음. 권한도 필요 없다 |
| [재무장] | `rearm` | `mode = PAUSED` | 서 있음이 확인 안 됨 |
| [결함 지우기] | `fault_clear` | `why.clear` 가 사라짐. 그 뒤 재무장부터 | 고장이 아님, 무장 중 |
| [벽 앞 탈출] | `escape_approve` | `escape` | `escape_offer` 가 없음 |
| [끄기]·duty 상한 | `parts_set`, `duty_cap_set` | `parts` | 정비 화면으로 옮길 것 |

이어서 보내면 되는 순서: `lease_request` → (STOPPED 면 `rearm`) → `mode_request TELEOP` → `arm`. 저마다 앞의 `ack` 와 `stopped_confirmed` 를 기다린다. 지금도 사람이 이 순서로 누를 뿐이고 서버 쪽 검사는 그대로 거친다.

### 조사

| 단추 | 보내는 것 | 끝났다고 볼 상태 | 막는 것 |
|---|---|---|---|
| [조사 시작] | `survey_start` | `survey.state = started`. 그 뒤 5 s 서 있기. 자동이면 `explorer.state = waiting` | 자동 탐사가 아직 안 붙음(`explorer_attaching`, 60 s 까지) |
| [M1 도착] | `survey_mark {mark}` | `survey.marked` | |
| [자동 탐사] | `lease_release {handoff: explore}` | `explorer.state = driving` → `ended`(`end = complete`, `partial` 또는 이유) | STOPPED, 표시를 일부만 찍음 |
| [조사 끝] | `survey_end`(2 s 서 있다가) | `survey.state = ended`, `survey.record.complete` | 권한 |

### 이동

| 단추·입력 | 보내는 것 | 끝났다고 볼 상태 | 막는 것 |
|---|---|---|---|
| [이동] | `goto_set {goal_id, goal, yaw}` | `goto.snap.pose`(길 있음) 또는 `snap.reason` | `goto.ready` 가 아님: 바퀴, 위치, 구역 |
| [옮긴 자리로 이동] | `goto_set {confirm, snap_pose}` | `goto.handoff_ok` | |
| (화면이 스스로) | `lease_release {handoff: goto}`, `goto_watch` 0.25 s 마다 | `goto.goal.handed`, `goto.status.phase` | |
| [이어 가기] | `goto_watch {resume: true}` | `goto.goal.waiting` 이 사라짐 | |
| [취소] | `stop {source: goto_cancel}` | `goto.ended`. STOPPED 라 재무장이 필요하다 | |
| 차 자리 알려주기, 고르기 | `goto_place {place_id, pose, choose}` | `goto.localize.status = accepted` | |
| [팔레트 찍기] | 없음. 화면 안에서만 | | |

끝난 까닭은 `goto.ended.reason` 이고 화면 글은 `goto.js` 의 `REASON_TEXT` 에 있다.

### 운용

| 단추 | 보내는 것 | 끝났다고 볼 상태 |
|---|---|---|
| [팔레트 놓기] [내려놓을 자리 놓기] | `place` | `placement.pallet`, `placement.drop`, `placement.check` |
| [카메라로 확인], 후보 고르기 | `recognize`, `pallet_register` | `recognition` 의 후보와 등록 |
| [시작] | `operator_start` → `mission_submit` | `mission.phase` |
| [확인했습니다] [아닙니다] | `operator_answer` | `operator_request` 가 사라짐 |
| [이어가기] | `mission_resume {mission_id, wait_id}` | `operator_wait` 가 사라짐 |
| [정지 풀기] [재위치 확인] | `rearm`, `relocalize_confirm` | `mode`, `relocalize_generation` |

## E. 멈춤 화면이 읽을 것

위에 있을수록 먼저 보인다. 새 화면은 이 순서로 이유 하나와 단추 하나를 고른다.

| 무엇 | 어디서 | 그 자리의 단추가 할 일 |
|---|---|---|
| 차 프로그램이 멈춤 | `hub_status.child.stuck` | 없음. 차가 움직이면 전원 스위치 |
| 허브나 차와 끊김 | 소켓이 닫힘, `state` 가 1 s 넘게 안 옴 | 없음. 스스로 다시 붙는다 |
| 프로그램이 안 켜짐, 꺼짐 | `failed`, `last_exit` | 같은 모드 다시 켜기 |
| 보드 고장, 비상정지 | `state.why`(`clear: true`) | `fault_clear` → `rearm` → 하던 일 |
| STOP | `mode = STOPPED`, `state.why` | `rearm` → 하던 일 |
| 감시 신호가 끊겨 기다림 | `goto.goal.waiting.press`, `hand_back.how`(`fix/lease-back`), `real_status.operator_wait` | 저마다의 이어 가기 |
| 이동이 끝남 | `goto.ended.reason` | 같은 곳으로 다시 `goto_set` |
| 위치를 모름 | `goto.localize`, `goto.wheels_ok` | 앞뒤로 조금 굴리기, 차 자리 누르기 |
| 무장을 기다림 | `state.why`(`tone: wait`) | 없음. 기다리면 된다 |

## F. 새 화면에 모자란 것

화면만으로는 안 되고 허브나 다른 PR 이 있어야 하는 것이다.

| 무엇 | 까닭 | 누가 |
|---|---|---|
| 한 바퀴 시작, 진행, 이어 가기, 멈춘 이유 | 지금은 터미널 도구다. 형식은 G | 콘솔-실차자율 PR-1(`feat/round-button`) |
| 만든 지도 목록과 고르기 | 허브는 마지막에 만든 결과 하나와 `drive_map.json` 하나만 안다. 허브를 다시 켜면 결과도 잊는다 | 허브의 작은 PR(이 세션) |
| 지도의 한글 이름 | 폴더 이름이 영문·숫자만 된다. 자동 이름(`map-1224-1810`)으로 만들고 보이는 이름은 따로 둔다 | 위 PR 에 함께 |
| 여러 개 줄 세우기 | `round.json` 은 하나다 | PR-1 뒤. 화면이나 허브가 하나씩 넘긴다 |
| 자동 탐사와 지도 만들기의 진행률 | B 의 9 | 우선 단계와 지난 시간으로 보인다 |
| 바퀴를 한 번 굴리기 | 팔레트 옮기기는 [시작] 이 스스로 한다(G 의 `ready`, `wheels`). 찍은 곳으로 그냥 갈 때만 남는다: [여기로 가기] 를 누르면 화면이 앞뒤로 약 0.3 m 굴린 뒤 보낸다 | 화면 |

## G. 한 바퀴의 메시지 (콘솔-실차자율, `feat/round-button`, 머지 전)

허브의 `/hub/api` 로 보내고 `hub_status.round` 로 받는다. 접속 직후 한 번, 그 뒤 바뀔 때마다 온다.

| 화면이 할 일 | 보내는 것 | 볼 칸 |
|---|---|---|
| [시작] | (권한을 쥐었으면 `disarm` → `lease_release` 먼저) `round_start {pallet, drop, home?, lift_cm?}` | `state = running` |
| 진행 | | `stages`, `stage`, `step`/`steps`, `done`, `carrying` |
| 사람을 기다림 | | `wait`, `wait_code`. 그 일을 하면 스스로 이어 간다 |
| 멈춤 | | `state = stopped`, `why`, `why_code`. `other` 면 `why` 를 그대로 |
| [이어 가기] | `round_next {drop?}` | `can.next` |
| [그만하기] | `round_stop` | `can.stop`. 뒤에 이어 가기가 된다 |

좌표는 앞면 가운데와 포크가 들어가는 방향(m, 도)이고, `home` 은 뒷바퀴 축 자리다.

새 화면이 지킬 것:

- **`round.state` 가 `running` 이면 화면은 조종 권한을 요청하지 않는다.** 단계 사이에 권한이 잠깐 비는데, 그때 가져가면 한 바퀴가 기다린다. 손 운전의 자동 이어 가기도 그동안 멈춘다.
- **한 바퀴 중의 STOP 은 풀면 곧 다시 움직인다**(이동 중 3 분 안). 단추 글을 [이어 가기] 로 하고 "누르면 차가 움직입니다" 를 붙인다. 옆에 [그만하기] 를 둔다.
- **손 운전도 이동 모드 안에서 한다.** 모드를 바꾸면 연결, 권한, 위치, 바퀴 확인이 모두 새로 시작된다. 지도가 있으면 [운전하기] 와 [팔레트 옮기기] 는 같은 이동 모드의 두 화면이고, 허브 모드는 지도를 만들 때만 바뀐다. 지도가 없을 때만 [운전하기] 가 보통 원격조종을 켠다.
- 끊긴 뒤 이어 가기는 `console/web/js/handback.js`(PR #1158)를 그대로 쓴다.
