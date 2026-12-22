# 정지 확인 도구의 입력: 실차 원격조종 기록에서 잘라 낸 줄

`tests/unit/live/test_attended_stop.py` 가 읽는다. 줄은 그대로 두고 쓰는 항목만 남겼다. 원본은 저장소 밖 `data/jetson_check/` 에 있고, 번호는 원본의 줄 번호다
(첫 줄 `header` 와 `usb_product` 줄은 늘 넣었다). 네 기록 모두 보드 일련번호를 적기 전의 콘솔로 찍어 `usb_product` 에 `serial` 이 없다.

| 파일 | 원본 (sha256 앞 12) | 줄 | 담긴 것 |
|---|---|---|---|
| `2026-12-22-loop1-page-quiet.jsonl.gz` | `2026-12-22/steer_yaw-loop1/teleop.jsonl` (`17c2a4cc132c`) | 22015–22390 | 0.44 m/s 로 가다가 화면의 명령이 0.84 s 끊겨 보드가 `COMMAND_TIMEOUT` 으로 스스로 섰다(370.5 s). 사용자가 STOP 을 시험했다고 한 때이지만 기록에는 콘솔 STOP 이 없다 |
| `2026-12-21-static-console-stop.jsonl.gz` | `2026-12-21/steer_static/teleop_runs/teleop_20261221_151703_6734/teleop.jsonl` (`b6a56fae7531`) | 135520–135590 | 무장한 채 서 있을 때 받은 STOP. 그 주기 줄은 `mode: STOPPED` 이고 `stop` 항목이 없다 |
| `2026-12-22-goto1-console-stop-disarmed.jsonl.gz` | `2026-12-22/goto_run1/teleop.jsonl` (`f1eaf27272f1`) | 9320–9345, 27560–27590 | 보드 무장이 풀려 있을 때 누른 STOP 두 번(2252 s, 2374 s) |
| `2026-12-22-goto3-speed-invalid.jsonl.gz` | `2026-12-22/goto_run3/teleop.jsonl` (`c86380d6b95c`) | 79838–79870 | 브리지가 스스로 건 정지. `stop: speed_invalid` 가 있다 |

굴러가는 중의 콘솔 STOP, USB 뽑기, 주 전원 끄기는 실차 기록이 아직 없다. 시험은 위 줄들을 이어 붙여 만든다(예: loop1 의 굴러가다 서는 상태 줄 사이에 static 의
STOP 줄).
