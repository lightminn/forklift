# The steering motor stops short of its command (truck day 2026-12-21)

- `standing_moves.py` → `standing_moves.csv`: the 29 standing moves in the hardware-day clients' logs
  (`data/jetson_check/2026-12-21/**/logs/*.jsonl`). One stood within 1° of its command, 28 stood 1.1–5.4° off it, four of
  them past it. All 8 commands of 0° ended more than 1° off: +1.1…+2.2° coming back from the left (5), −5.2…−5.4° from the
  right (3). Twelve were held for 2 s only; three of those still moved 0.3–0.7° in the last second.
- The goto client drove only within 1° (three gates: `leg_state`, the tour driver's 0.05 1/m, `SteerSettle`), so it would
  not have started. `forklift_core/plant/steer_push.py` asks past the angle by what is missing (at most 6°), takes that
  back once the wheels roll, and after 3 s without movement lets the leg drive as the motor stands, up to 6° off.
- `rolling.py`, the same logs with the wheels rolling (55 stretches of a steady command): 0° ended within 1.2° each time,
  also from 3.3° short; ±9° mostly within 0.7°; the worst after 5 s and more were 2.4–2.8° off, after 1–2 s 3.7°.
- `past_known.py`: how far the motor goes outside the angles a stopping bound knows (read, and applied since), weighed by the
  way driven to the stop, a disarm's coasting included; the bridge's 100 Hz records, 58,948 readings of 2026-12-21 and
  177,231 of 2026-12-22. Armed: at most 0.82° to either side, 0.29° away from the middle. With a disarm in the way (951
  readings, 11 records): 2.51° to either side, 0 away from the middle — the axis let go turns back towards it (36 → 20° at
  0.17 m/s, after a push against its end; 16 → 11° nearly standing). The stopping bounds add 0.02 rad (1.15°).
- Not known: whether the truck's motor follows a push while standing. The hardware-day tools pushed while rolling.

`as_is_straight.py`, how far beside its line a straight ends that starts with the motor short of the angle straight on
needs (goto's tracker and push, 0.20 m/s, the table 15 % and 1° off either way and ±0.028 1/m of encoder bias for "worst";
a simulation, one leg without a look between):

| straight | short at the start | motor never moves while rolling: table right / worst | motor follows the push while rolling: table right / worst |
|---|---|---|---|
| 1 m | 2° | 1.3 / 2.5 cm | 0.1 / 1.3 cm |
| 1 m | 4° | 2.6 / 3.9 cm | 0.1 / 1.3 cm |
| 1 m | 6° | 4.4 / 5.3 cm | 0.1 / 1.3 cm |
| 2 m | 2° | 5.4 / 11.4 cm | 0.1 / 5.3 cm |
| 2 m | 4° | 11.9 / 17.6 cm | 0.0 / 5.4 cm |
| 2 m | 6° | 20.1 / 23.9 cm | 0.1 / 5.4 cm |
