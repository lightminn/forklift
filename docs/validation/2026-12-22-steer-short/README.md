# The steering motor stops short of its command (truck day 2026-12-21)

- `standing_moves.py` → `standing_moves.csv`: the 29 standing moves in the hardware-day clients' logs
  (`data/jetson_check/2026-12-21/**/logs/*.jsonl`). One stood within 1° of its command, 28 stood 1.1–5.4° off it, four of
  them past it. All 8 commands of 0° ended more than 1° off: +1.1…+2.2° coming back from the left (5), −5.2…−5.4° from the
  right (3). Twelve were held for 2 s only; three of those still moved 0.3–0.7° in the last second.
- The goto client drove only within 1° (three gates: `leg_state`, the tour driver's 0.05 1/m, `SteerSettle`), so it would
  not have started. `forklift_core/plant/steer_push.py` asks past the angle by what is missing (at most 6°), takes that
  back once the wheels roll, and after 3 s without movement lets the leg drive as the motor stands, up to 6° off.
- Not known: the motor's friction on rolling wheels, and whether the truck's motor follows a standing push. The
  hardware-day tools pushed while rolling.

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
