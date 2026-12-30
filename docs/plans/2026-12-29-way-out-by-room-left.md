# 빼는 중 "옆 틈이 좁아져 섬"을 남은 틈으로만 판단

## 실차 (2026-12-29 22:03, 한 바퀴 도구)

바닥에 내려놓고 포크를 빼다가 섰다. 포크 끝은 앞면 뒤 12 cm 였다. [이어 가기]를 누르자 바로 끝까지 빠졌다.

기록의 바퀴 수를 같은 규칙에 다시 넣어 확인했다.

- 출발하는 첫 1 cm 에서 오른쪽 바퀴가 6 mm 먼저 굴렀다(0.7°). 그 뒤로는 두 바퀴가 같이 굴렀다.
- 10 cm 를 넘으면 그동안 돈 각도를 "계속 도는 것"으로 보고 5 cm 앞을 계산한다. 남을 틈이 20.7 mm 로 나왔다.
- 빼기 시작할 때의 틈은 41.4 mm 였다. "처음보다 20 mm 넘게 줄면 선다"는 규칙의 한도가 21.4 mm 라서 섰다. 그때 옆 틈은 27 mm 남아 있었다.

## 고침

"처음보다 20 mm 줄면"을 뺀다. 남은 틈으로만 판단한다. 5 cm 앞의 틈이 3 mm 보다 작으면(처음 10 cm 는 6 mm) 전처럼 선다.
처음 틈이 23 mm 보다 작을 때는 전에도 이 규칙만 걸렸다. 넓을 때만 더 일찍 서던 것이 없어진다.

| 칸 | 내용 |
|---|---|
| 막는 위험 | 휘며 물러나다 포크 옆이 팔레트 다리를 민다 |
| 이미 있는 기능 | 과전류와 "바퀴가 돌지 않음"이 따로 본다. 살짝 미는 것은 못 본다 |
| 값의 근거 | 3 mm 와 6 mm 는 전 그대로. 기록에서 가장 많이 돈 0.065 /m 로 휘어도 닿기 전에 선다(시험에 처음 틈 30, 40 mm 를 더했다) |
| 잠깐 넘으면 | 선 뒤 사람이 [이어 가기]를 누른다(전 그대로) |
| 계속되면 | 같다 |
| 잃는 것 | 12-29 실차 한 번이 이것이었다. 모의는 아래 |
| 시험 | `test_wheels_that_begin_unevenly_…`(실차 바퀴 수), `test_backing_out_on_a_bend_…` |

운용 모드의 빼기에는 이 규칙이 없다.

처음 틈이 15 mm 안팎으로 좁을 때 바퀴가 이렇게 따로 구르면 여전히 설 수 있다. 바퀴 수만으로는 정말 돈 것과 가를 수 없다.

Codex 검토: 처음 틈을 5 mm 넓게 잘못 알고(실제 20 mm) 끝까지 가장 많이 휘면, 전 규칙은 0.9 mm 를 남기고 서고 새 규칙은 끝에서 살짝 닿는다.
둘이 겹쳐야 하고, 실차에서 거짓으로 선 것보다 흔하다는 근거가 없어 되살리지 않는다(검토도 되살리지 말라고 했다).

## 화면

팔레트를 이미 내려놓은 뒤 멈추면 "팔레트는 이미 내렸습니다. 이어 가면 포크를 마저 뺍니다."라고 한다. 전에는 "팔레트를 들고 있습니다.
이어 가면 마저 내려놓습니다."였다. 차가 내려놓으며 적는 `on_forks.json` 의 `down` 을 허브가 `lowered` 로 전한다.

## 모의

`tools/pallet_align_sim.py` 의 602 가지 경우 14448 판을 전 규칙과 새 규칙으로 돌렸다. 두 결과가 한 판도 다르지 않다(물러난 5729 번 포함).
모의의 바퀴는 실차처럼 첫 1 cm 에서 따로 구르지 않아 전 규칙도 걸리지 않기 때문이다. 접촉이 늘지 않는다는 것만 말해 주고, 고쳤다는 근거는
실차 바퀴 수를 다시 넣은 시험이다. 보드 모의까지 붙인 한 바퀴(HIL) 8 판은 모두 통과했다.

## 2026-12-30: 출발부터 좁은 틈은 "좁아짐"이 아니다

뒷바퀴를 서로 묶지 않은 모의 장면 12 판 가운데 7 판이 "물러날 틈이 좁음"으로 끝나 사람을 불렀다. 일곱 판 모두 1 mm 도 물러나기 전이었다.
들어가다 옆 틈이 4.1–5.9 mm 로 남아 그만두었는데, 빼는 규칙이 처음 10 cm 에 6 mm(그 뒤 3 mm)를 요구했기 때문이다. 포크는 3–23 cm 들어가 있었고 닿은 판은 없었다.

곧게 뺄 때 포크는 자기 선을 따라 움직여 틈이 줄지 않는다. 그래서 한도 아래이면서 **출발 때보다 1 mm 넘게 줄 때만** 선다.
화면의 글은 마지막으로 본 때의 값이 아니라 지금 포크 끝의 자리와 옆 틈을 말한다.

| 칸 | 내용 |
|---|---|
| 막는 위험 | 휘며 물러나다 포크 옆이 팔레트 다리를 민다 |
| 이미 있는 기능 | 과전류와 "바퀴가 돌지 않음" |
| 값의 근거 | 6 과 3 mm 는 전 그대로. 1 mm 는 근거 없음, 임시(바퀴 수의 한 걸음보다 크게) |
| 잠깐 넘으면 | 선 뒤 사람이 [이어 가기]를 누른다(전 그대로). 그 자리의 틈에서 다시 센다 |
| 계속되면 | 같다 |
| 잃는 것 | 넓게 들어갔을 때는 전과 같다. 좁을 때는 7 판이 서던 것이 없어진다. 실차에서 이 글로 선 것은 #1349 의 한 번뿐이다 |
| 시험 | `test_a_way_in_left_with_little_room_…`(이어짐), `test_little_room_that_goes_on_the_way_out_still_stands_it`(섬), `test_blades_come_back_out_on_their_own_line_…` |

잠깐 줄었다가 선 자리에서 틈이 돌아와 있으면(한쪽 바퀴가 유격을 먼저 먹은 때) 스스로 이어 뺀다. 두 번까지다. 조향이 세 번 벗어나 끝난 것은
"조향이 자꾸 벗어나 섬"이라고 말한다. 둘 다 Codex 검토(P2)에서 나왔다.

Codex P1: 틈 4.1 mm, 깊이 20 cm 에서 블록 쪽으로 기록에서 가장 많이 돈 0.065 /m 로 휘면, 서라고 한 뒤 5.5 cm 를 더 가며 1.6 mm 를 민다. 전에는 출발하지
않았다. 셈은 맞다. 전에는 그 자리에서 사람이 같은 틈으로 직접 빼야 했다. 모의에서 닿은 판이 느는지로 정한다.

뒷바퀴를 묶지 않은 여섯 판(`5e5ff96cf`, 모의): 닿은 판 0, 이 규칙으로 선 판 0, 완주 5. 빼기 18 번이 모두 끝까지 갔고 남은 틈은 5.7–11.6 mm 였다.
못 끝낸 한 판은 다른 까닭이다: 바퀴 의심으로 중단된 뒤 옆으로 42 cm, 13° 비켜 선 자리에서 팔레트를 다섯 번 못 읽었다. 실차 기록 23 개에 이렇게 끝난 것은 없다.

시험도 바꾼다. `test_one_wheel_that_turns_before_the_other` 는 완주해야 통과이고, `test_backs_out_before_it_touches_and_tries_again` 는
빼다가 서면 건너뛰지 않고 실패다.

**모의 견주기(16656 판, `5e5ff96cf`).** 사람을 부른 판 459 → 119. 바뀐 340 판은 넣기 212, 횟수를 다 씀 108, **닿음 20** 이다(닿은 판 합 458 → 478).
닿은 20 판은 모두 카메라로 조향하며 넣는 방식(`insert_steer`, 실차에서는 꺼 둠)에서 카메라 값이 세 번이나 네 번 잇달아 틀리는 조건이다.
휘며 들어간 길을 휘며 나오면 포크가 자기 선 위에 있지 않아 "틈이 줄지 않는다"가 성립하지 않는다. 그래서 새 규칙은 **곧게 뺄 때만** 쓰고,
휘며 뺄 때는 전의 규칙 그대로 둔다.

다시 견준 결과(`09b74eb07`, 같은 16656 판): 닿은 판 458 → 458, 새로 닿은 판 0.

| 넣는 방식 | 판 | 사람을 부름 | 닿음 | 넣음 |
|---|---|---|---|---|
| 조향을 잡고 곧게(실차) | 10704 | 88 → 44 | 343 → 343 | 9482 → 9515 |
| 카메라로 조향(실차에서 꺼 둠) | 5952 | 371 → 364 | 115 → 115 | 5390 → 5394 |

곧게 넣고도 남은 44 판은 빼는 동안 틈이 정말로 줄어서 선 것으로 본다(하나씩 보지는 않았다). 닿은 343 판은 이 고침 전부터 닿던 조건(바퀴나 카메라가 크게 틀린 것)이다.

## 2026-12-30 21:54 실차: 유격을 회전으로 센 것

판에서 바닥으로 옮겨 내려놓고 빼다가 4 cm 만에 섰다(포크 끝은 앞면 뒤 22 cm). [이어 가기]를 누르자 바로 끝까지 빠졌다.
기록의 `least_mm` 25.6 은 그때의 틈이 아니라 집으러 들어갈 때 남았던 틈이다. 바퀴 수로 센 그때의 틈은 5.1 mm 였다.

- 두 바퀴가 35 와 44 mm 굴렀다. 오른쪽이 처음 2 cm 안에서 9 mm 앞섰고 그 뒤로는 같이 굴렀다. 바퀴 수는 이것을 1.0° 돈 것으로 셌고, 포크 끝에서는 22 mm 다.
- 조향은 곧은 자리에서 1.7° 벗어나 있었다. 이 조향으로 4 cm 를 가면 차는 약 0.1° 돈다. 앞뒤의 라이다 자리는 내려놓기 전과 다 뺀 뒤가 0.2° 달랐다.
- 엔코더는 감속기 앞(모터 쪽)에 있어, 거꾸로 출발하면 두 바퀴의 유격이 따로 풀린다.

12-28 부터 12-30 까지 빼기 14 번에서 2 cm 를 갔을 때 두 바퀴의 차이는 −8.9–+3.8 mm 였고, 셋이 −7 mm 보다 컸다. 그 뒤 20 cm 를 가는 동안에는 4 mm 넘게 더 벌어지지 않았다.

**고침** (`WayOut.held`). 곧게 뺄 때, 바퀴 수가 말하는 회전이 조향이 곧은 차가 돌 수 있는 만큼(`PLAY_BEND` 0.04 /m) 안이면 그대로 받는다.
넘으면 넘는 만큼은 유격으로 본다. 유격으로 보는 것은 9 mm(`PLAY_RAD`)까지다. 유격이 지난 3 cm 부터 바퀴 수가 더 빠른 회전을 말하면 그것을 따르고,
넘은 채로 9 cm 를 지나면 그 뒤의 바퀴 수가 말하는 회전율을 처음부터 돈 것으로 센다. 서는 틈(3, 6 mm)은 그대로다. 기록에는 그 자리의 틈 `room_mm` 도 남긴다.

0.04 /m 은 12-28 부터 12-30 까지 기록에서 포켓에서 곧게 뺀 18 번의 회전이다(처음 4 cm 를 뺀 바퀴 수로, 가장 큰 것이 0.037 /m).

| 칸 | 내용 |
|---|---|
| 막는 위험 | 새로 서는 규칙이 아니다. 잘못 서던 것을 없앤다 |
| 잃는 것 | 차가 0.05 /m 을 넘게 정말로 돌고 틈도 좁을 때. 0.065 /m 의 가상 회전 96 판에서 닿은 판이 12 → 18 이다. 0.02–0.05 /m 384 판에서는 8 → 8 로 같다 |
| 시험 | `test_a_wheel_that_takes_up_its_play_first_…`(실차 바퀴 수), `test_a_truck_that_truly_turns_…`(차의 자세와 센 자세를 따로 적분), `test_a_way_out_gone_on_with_…` |

휘며 뺄 때(`insert_steer`, 실차에서 꺼 둠)는 바꾸지 않았다.

The same evening it stood twice more in one unloading on the platform (22:59, 15 mm and 16 mm out, the fork tips 25 and 23 cm behind the
face), and came out once `BACK_LOST_M` was put to 0.02 on the truck. The counts of all nine ways out of that day through the watch, from the
poses on record:

| | before | now |
|---|---|---|
| come out without standing | 5 of 9 | 8 of 9 |
| stood after | 20, 5, 5 and 6 mm | 33 mm |

In the four the wheels' difference within 3 cm was 8.9, 3.6, 1.6 and 1.4 mm with 26, 10, 6 and 4.3 mm of room at the start. The last of them (23:01, 4.3 mm) still
stands for a person: there is less room than a truck may turn by. Letting it go on once more from where it stood gets it out too, but touched in 68 more
of the 384 made-up turns up to 0.05 /m, so it was left. `BACK_LOST_M` stays 0.001.

## Review (Codex q105, 2026-12-30)

The first form took no turn at all over the first 3 cm. Codex showed, with the truck's own pose apart from the reckoned one, that a true turn then calls the
stop 30 mm later and touches (200 mm in, 10 mm of room, 0.065 /m, 55 mm to stand: 0.9 mm left before, 1.4 mm over with it), that each go-on forgot the
turn anew, and that a play that comes back a little was then a turn the other way. All three are taken by the bound above: at that input the stop
comes where it came before the change, a go-on loses nothing, and there is no fixed zero at 3 cm. The tests now carry the two poses apart.

Codex q106 on that form: where the play comes back within 4 cm while the truck truly turns by 0.037 /m, the turn was reckoned the other way at 8 cm, and a truck
that went straight was stood there. Taken: a turn the steering explains is taken as counted. Its other point, that such a truck touches by 1.2 mm where
main stood after 1 cm, is not the change's: main touches by the same 1.2 mm with the play the other way round, it stood for the play and not for the turn.
