# 최종 시연 순서표: PC 에서 할 일 (2026-12-23)

켜기 → 자동 지도 → 30 초 멈춤(팔레트 놓기) → 이동 모드 → 위치 잡기 → 집기 → 내리기 → 복귀. PC 조종은 총괄, 촬영과 팔레트는 사용자.
좌표는 모두 **출발 자리(지도 원점, 뒷바퀴 축, 도)** 기준이다. 버튼은 화면의 글자와 id 로 적었다. 시간은 모의(ws1)와 실차 기록이고 어느 쪽인지 적었다.
같은 순서를 모의 하루로 돌린 것: `deploy/slurm/mock_demo.sbatch`, 화면 버튼은 `tests/integration/mock_day/demo_page.mjs`.

## 1. 사람이 차 옆에서 할 일
| 언제 | 할 일 |
|---|---|
| 켜기 전 | 배터리를 다 채운다. 차를 출발 자리 테이프에 맞춰 세우고 포크를 바닥까지 내린다. **팔레트는 치운다**(라이다는 1.05 m 높이라 팔레트를 못 본다). 불을 켠다 |
| 자동 지도 동안 | 차가 가는 곳에서 비켜서 있는다. 낮은 물건과 전선은 라이다가 못 보니 미리 치운다. 전원 스위치는 언제나 손이 닿게 |
| 지도가 끝나고 30 초 | 테이프로 표시한 자리에 팔레트를 놓고 물러난다. 15 cm · 10° 까지는 틀려도 되게 만들었다(5 의 결과를 본다) |
| 바퀴 도는 동안 | 포크 끝을 본다. 닿을 것 같으면 총괄에 말하거나 전원 스위치 |

바퀴를 손으로 굴릴 필요는 없다. W/S 로 PC 에서 굴린다(3 의 8).

## 2. 켜기
| 할 일 | 볼 것 |
|---|---|
| 허브 콘솔과 라이다가 떠 있는지, 쉬는 전압 | 12.0 V 이상 |
| 카메라 `pallet_cam.py` 를 켠다. 지도 만들 때 끌 필요는 없다 | 그림이 나옴 |
| 허브 화면을 1600×900 으로 연다. **키를 쓸 때는 그 탭이 맨 앞이어야 한다** | `#hub-line` |

## 3. 지도와 위치
구역은 `[-3, 10, -4, 3]` 그대로 쓴다. 실차에서 어제 이 구역으로 80 초 달렸고 조사 전체가 약 2 분이었다. 10 분 안에 끝난다.

| # | 누를 것 | 화면에 나와야 할 글 | 시간 | 막히면 |
|---|---|---|---|---|
| 1 | `#hub-survey-name`(조사 이름)에 새 이름, `#hub-survey-explore`(자동 탐사) 체크, `#hub-survey-go` [조사 모드] | `#survey-explorer`: "자동 탐사 준비됨 · 시작 T 에 …" | 실차 1 분 안팎 | 이름이 이미 있으면 다른 이름. 이유는 `#hub-why-text` |
| 2 | `#lease` [조종 권한 받기], `#tab-tele` | 버튼이 [조종 권한 반납] 으로 | 1 초 | 다른 창이 쥐고 있으면 그 창을 닫는다 |
| 3 | `#survey-buttons` 의 [조사 시작] | "[자동 탐사] 를 누르면 여기서 바로 출발합니다" | 5 초 | 그동안 차를 건드리지 않는다 |
| 4 | [자동 탐사] ★ 차가 움직임 | "자동 탐사 중 · 멈추려면 STOP" → "자동 탐사 끝 · 시작 T 로 돌아왔습니다" | 실차 80 초, 모의 4 분 20 초 | "자동 탐사가 멈췄습니다 …" 면 아래 표 |
| 5 | [조종 권한 받기], 3 초 뒤 [조사 끝] | `#survey-result`: "기록 완료 · [지도 만들기] 를 누르면 …" | 5 초 | "기록이 완전하지 않습니다" 면 1 부터 다시 |
| 6 | [지도 만들기] | `#hub-build-line`: "지도 만드는 중 …" → "지도 완성 (…)" | 실차 3 분 17 초 | "지도를 만들지 못함" 이면 거기 적힌 이유를 읽고 한 번 더. 그래도면 hand1 지도로 |
| 7 | `#hub-build-drive` [이 지도로 이동 모드] | `#hub-line`: "… 실행 중", 이동 카드 `#goto` | 10 초 | `#hub-why-text` |
| 8 | [조종 권한 받기], `#t-enter` [수동 조종 시작], `#t-arm` [조종 준비]. **`#notes` 의 "MCU 시계 확인 중 …" 이 사라질 때까지 기다린 뒤** W 1 초, 손을 떼고 선 뒤 S 1 초 ★ (모의에서 W 를 2 초 누르니 1.1 m 나갔다. 0.3 m 쯤이면 된다) | 차가 조금 앞으로 갔다 돌아옴 | 시계 약 17 초 | 글이 떠 있는 동안은 W/S 가 듣지 않는다. 차가 안 움직이면 5 초 뒤 다시 |
| 9 | `#t-exit` [수동 조종 끝내기], [조종 권한 반납] | `#goto-state`: "위치 잡힘" | 30 초 안 | "바퀴 엔코더를 아직 확인하지 못했습니다" 면 8 을 다시. 자리를 고르라고 하면 권한을 받아 지도에서 차 자리를 누르고 반납 |

팔레트를 놓는 30 초는 6 이 도는 3 분 동안 써도 된다. 차가 서 있고 라이다는 팔레트를 못 본다.

탐사가 도중에 멈췄을 때: STOP 상태면 정지를 풀고, 원격조종으로 출발 테이프까지 몰아 와서 1 부터 새 이름으로 다시 한다(5 분). 두 번 멈추면 준비해 둔 hand1 지도로 간다. 그때 숫자는 지도가 달라 그대로 못 쓴다: `#goto-markmode` [팔레트 찍기] 로 팔레트와 내릴 자리를 찍는다.

## 4. 한 바퀴 ★
출발 전에 카메라 그림으로 앞에 사람이 없는지 본다. 조종 권한은 놓아 둔다.
```
cd ~/forklift && .venv/bin/python tools/hwday/pallet_round.py start --pallet 4.19 -1.50 -25 --drop 7.25 -0.80 20 --home 0 0 0
```
차가 돌아온 자리가 출발 자리와 달라도 숫자는 그대로다. 팔레트를 다른 데 놓았으면 [팔레트 찍기] 로 찍어 `#goto-mark-args` 의 줄을 옮긴다.
멈추면 읽고 `pallet_round.py next`. 나온 말마다 할 일은 그날 총괄 순서표(pallet_round_runcard)의 6 절이다.

## 5. 모의 결과

ws1, `deploy/slurm/mock_demo.sbatch`, one run each. The room and the places are the mock's; raw output in `gdrive:forklift-archive/ws1-cleanup-20261224-c/mockdemo.tar.zst` (inside: `test_runs/mock_demo/<commit>_<name>`).

| run | code | survey | build | round | result |
|---|---|---|---|---|---|
| `334d70985_plan3` | feat/demo-day | 903 s | 99 s | stopped after 86 s | second line-up: a wheel did not start when backing off, `both_still`; not carried on |
| `2ff37d78f_fast1` | demo/fast | 405 s | 57 s | stopped at the lift | forks 26 cm in; `board_no_raise`, the mock's board only (a pty has no product string), mended in `logins.py` |
| `b14bf9ccb_mock1` | demo/fast | 265 s | 43 s | stopped at the lift | forks 28 cm in; the same |
| `b14bf9ccb_mockoff` | demo/fast, pallet 15 cm and 10° off its mark | 178 s | 42 s | stopped at the lift | forks 29 cm in; the same |
| `18c2891c1_lift1` | demo/fast (3d751cc56) | 226 s | 44 s | 336 s | whole: put down 7.8 cm, 0.3° off; home 2.9 cm, 1.0° off; forks' least gap 3.9 cm |
| `18c2891c1_off3` | the same, pallet 15 cm and 10° off its mark | 196 s | 49 s | 241 s | whole: put down 9.0 cm, 0.3° off; home 2.8 cm, 0.9° off; forks' least gap 2.2 cm |
| `dd9126101_new4` | demo/fast (b5f953710, the truck's) | 266 s | 51 s | 152 s | whole: put down 6.4 cm, 0.9° off; home 3.1 cm, 0.4° off; forks' least gap 3.7 cm |
| `d617c4f84_day3` | feat/demo-day | 263 s | 51 s | stopped after 694 s | eight line-ups, each short of the 10 mm beside the blades; `both_still` after `next`; the job's time ran out |

The 903 s survey: the explorer looks every metre and then plans to the same goal afresh; a 4.4 m way on and an 8.7 m way back came by turns, and it went to and fro over one metre for 7 minutes. Keeping the rest of the cut leg when the new way is longer is not in: as tried, it broke three tests of `test_standing_match.py`.

On the truck (the lead's report, demo/fast b5f953710, 2026-12-23 21:15-21:19): survey 275 s, then the whole round in 230 s, with one stop at the line-up (the wheel counts did not rise) that it retried by itself.
