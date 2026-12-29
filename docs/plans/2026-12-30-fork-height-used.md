# The forks' height by the camera on them, used everywhere (2026-12-30)

User, 2026-12-29: the forks' present height by the RGB-D camera matters. The lift has no encoder that reads. #1351 let one frame
tell it and #1350 had the round tool stop over a platform by it. Here the operating run, the round tool and the console use the
same reading: `perception/fork_height.py`, 0.3373 m of lens over the floor with the forks at the rail's lower end.

## What changes

- **Operating run.** A raise by drive time is looked at once it stands, and made good by at most three short drives. What a short
  press loses before the forks move is learnt from the last one. Onto a platform the forks come down to a little over it by time,
  look (its top and the floor beside it both seen), and stop 1 to 11.5 mm over it: the pallet stands there, the 25 mm blades hang
  free in its 37.5 mm hole. The motor is not driven against the platform. The way out begins from there.
- A pallet on a platform is entered 6 mm over the platform's height, not right at it. There the blades lie on its lower boards, and
  a few mm less push into them. This is for every lift by drive time, the camera on or off.
- **Round tool.** Its looks read the same height. The one they had needs the floor right before the truck.
- **Console.** The new page shows the height between the fork buttons: `약 10 cm` by the camera, `약 10 cm (시간으로 셈)` by the
  drive time since. The old page's line says 카메라 or 구동 시간. While the round's camera program has the camera it leaves its
  reading in `~/hwday_looks/fork_height.json`, one a second.

## Where the camera does not tell

The height goes on by the drive time, as before, and says so. Nothing is refused or stopped by it. The lift waits 3 s at most for a
frame that tells, then goes on by the time. Onto a platform that is not seen in four frames of a stand it comes nearer in 1 cm
pieces, then down until the motor's current rises, as before. A reading that has the forks lower by a platform's height than the
count can be is that platform's top, and is left out.

## Switches

- On by default. `touch ~/hwday_looks/fork_camera_off` puts it off in all three, looked for again at every read.
- `config/real/fork_camera.yaml`: `reads_per_s` 1 with the truck standing, `driving_reads_per_s` 0.2 while it drives. In the
  operating run the reading is in the child process that reads the pallet's deck, not in the loop.
- How long a reading takes on the Jetson, no camera and no board needed:
  `cd <repo> && PYTHONPATH=src python3 tools/fork_height_time.py`
  A laptop takes 3 ms for the floor, 42 ms with a platform. Not measured on the Jetson. Each `fork_look` row of a run has its
  `took_ms`.

## The truck's frames of 2026-12-29

377 frames of eight recordings, the forks down in 153 of those the round tool had read before.

| | read before (round tool) | now |
|---|---|---|
| forks down | 4.7 mm, spread 4.0 | 0.6 mm, spread 3.5 |
| frames told, of 377 | 172 | 377 |
| forks up | none | all |

With the forks at 25 cm and no platform ahead, eleven frames were taken for 2 cm over a 10 cm one: two layers that do not agree with
the floor's own height now say nothing.

## The same scene with the camera and without

`tests/integration/test_real_run_operating_fork_camera.py`: the operating run on the model board, a pallet from the floor onto a 10 cm
stand and back. Only the picture is made up. Heights are the model's own, in mm.

| lift against its table | camera | carried at (200 asked) | on the stand (100) | into the pallet on the stand (106 asked, 100 to 112.5 free) |
|---|---|---|---|---|
| as measured | on | 199 | stops 2.3 over it | 107.6 |
| as measured | off | 198 | driven onto it, then up | 107.7 |
| 12 % faster | on | 200 | stops 7.4 over it | 104.5 |
| 12 % faster | off | 222 | driven onto it, then up | 120.6 |
| 12 % slower | on | 199 | stops 5.1 over it | 108.1 |
| 12 % slower | off | 174 | driven onto it, then up | 95.0 |

With the camera the lift stage took 0.5 to 1.6 s longer where it had something to make good, and the way down 0.3 s less.

## Review

Codex, once: four P1 and four P2. Taken: a raise is over only when its look is (the forks went in while the look was still to come);
a platform's top alone in sight was taken for the floor on the first reading; one frame without the platform sent the forks 1 cm
nearer; a short way up taken up again went on half a second too long; giving the camera up shortened the stage's time; the
console's files were read on the bridge's own thread; the scene's test let a touch of the stand pass. Left: a run whose lift
encoder turns out to read keeps the 6 mm, which is the middle of the pallet's hole for it too. The fixes were not reviewed again.
It also names `pallet_go.py`: two looks off the platform's height in a row still end the round tool's run. As before here.

## Not done

- Not on the truck yet. What to look at first: the `fork_look` rows' `took_ms`, and the height told against a tape at 10 cm.
- From place to place the floor alone changes the reading by up to 1 cm. While the forks move and the truck stands it is good to 1 to
  2 mm.
- In a narrow aisle the tips stand 8 cm from the pallet while the forks rise, and the platform's lip may be 7 cm out.
