# Operating mode: fewer presses (2026-12-25)

Before a job the operating mode asked for up to seven presses, and three more on the way. Now one [시작] does what needs no person, and the
three questions are answered by the vehicle where it can tell.

## Before the start

| press | does it need a person | now |
|---|---|---|
| take the lease | no | in [시작] |
| confirm the place on the map | no, unless it is refused | in [시작] |
| release a finished job's own stop | no | in [시작] |
| the bypass a start without the camera needs | no | in [시작] |
| pallet registration, start check | no | in [시작] |
| "field recovery done" | yes: the forks may hold something. Open on a truck without a record and after a job that broke off | the button's own words: [포크 비었음, 시작] |
| release STOP, emergency stop, overcurrent, driver fault | yes | [정지 풀고 시작]; a fault the board holds is released on the driving screen |

`console/web/js/operate.js` holds this for the new page: the order of the requests (`nextOfOperate`, driven by `task.js`), each request
(`operateRequest`), the card (`operateView`), what cannot be done, told as the places are marked (`limitsOf`). No code of the vehicle's
reaches the card. The old page keeps its own buttons.

A STOP pressed after [시작] ends the press; nothing more is asked. A start without the camera happens only when the person chooses it.

## On the way

| question | how it is answered | when a person is asked |
|---|---|---|
| lifted | with a lift encoder: its height. By drive time: the time ran out, and the record and the page say it was **not checked** | the lift's drive was cut short twice, or the pallet is carried too low over its support |
| settled | with a lift encoder: its height. By drive time: the lift's current rose and stopped it. Felt early, or not at all with the whole way driven: down all the same, and the page and the record say so (docs/plans/2026-12-17-raised-drop.md section 4) | the current's record never came or broke off, after lowering once more |
| withdrawn | the way driven since the put-down: the fork tips are 5 cm or more in front of the pallet | the distance is not known, or less |

Each answer is a `self_check` row in the record (`how`: `measured`, `not_checked`, `current`, `distance`, `again`, `person`) and
`real_status.self_checks`. Only operating runs answer themselves (`RealLoop.self_checks`).

## Checks

- `tests/unit/live/test_real_loop_timed_lift.py`, `test_timed_lift.py`, `test_real_loop_console.py`, `console/web/test/operate.test.mjs`.
- The operating benches expect no question at all.
