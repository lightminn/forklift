# The SLAM's answers weighed against the truck's own match

2026-12-27. Operating mode localizes with slam_toolbox (`real_slam_bridge`); driving to a spot uses the truck's own
match to the survey's walls (`survey/standing_match.py`). This change puts the second beside the first.

## What went wrong

Third pallet of the row in the operating mock (`k1_t_row`): lifted, standing at 1370 s, the estimated heading went 20
degrees off within a few seconds with the wheels still, later the place by up to 1.07 m, and the mission ended with
`cusp_off_tolerance`. On the survey's map the scan had 0.92 at the true place and 0.11 at the one said, with no other
peak within 40 degrees: the matcher's fault, not the room's.

The operating mode has not run on the truck yet, so no record of the truck shows it. The 126 standing pairs of driving
to a spot (own match) have no jump: 0.33 degrees at most.

## It comes again in a replay

The run's true track, wheel odometry and synthetic scans through the real bridge, 1225 to 1420 s, 2075 scans. Bad: more
than 0.06 rad or 0.15 m off the truth.

| settings | noise seed | bad answers | worst heading, rad | worst place, m |
|---|---|---|---|---|
| as they are | 0 / 1 / 2 | 674 / 0 / 705 | 0.030 / 0.058 / 0.373 | 0.24 / 0.13 / 0.43 |
| `link_match_minimum_response_fine` 0.1 -> 0.4 | 0 / 1 / 2 | 690 / 619 / 748 | 0.040 / 0.040 / 0.112 | 0.35 / 0.19 / 0.15 |
| `do_loop_closing` false | 0 / 1 | 674 / 0 | 0.030 / 0.058 | 0.24 / 0.13 |

It drifts while driving too, not only from standing, and neither setting mends it.

## What is done

Each answer that goes to the loop is weighed first (`live/slam_check.py`): the share of the scan's points on the map's
walls with the truck where the SLAM says, and where the own match puts it, started from where the wheels carry the last
answer taken. Below 0.75 of the own share (the matcher's existing `rival_share`) the own correction goes on in its
stead. In every other case the SLAM's does, unchanged. An own match that settles nowhere, or farther than a look's own
bound (0.15 m, 2 degrees) from the carried place, is replaced by the carried place: a cover 0.2 m before two walls
matched them 0.27 m off with 0.96 of the scan (Codex). Things that hide the walls otherwise lower both shares.

- It never stops the truck and refuses nothing.
- It runs in a process of its own. An answer waits for it 0.1 s at most and then goes on: as the SLAM gave it, or with
  the last own correction where the SLAM was heard to be lost within the last second. A relocalization's forced request
  never takes an own correction that was not measured on its own scan, and a new epoch forgets the one before.
- Where the own match takes over and gives back is a warning row of the run (`slam_own_match`, `slam_own_match_over`)
  with both corrections and both shares.
- `slam_scans.bin` in the run's folder holds every scan weighed, with its odometry and corrections (about 15 kB/s), so
  that a run's SLAM can be run again (`slam_check.read_scans`).
- `RunPaths.slam_own_match`: `off` takes the answers as they are.

It does not mend slam_toolbox's own state: while that stays lost, the own match goes on.

## Results

| replay | noise seed | bad: SLAM | bad: taken | worst taken, rad / m | own match, ms median / max |
|---|---|---|---|---|---|
| the failed run, last 195 s (2075 scans) | 0 | 674 | 0 | 0.017 / 0.063 | 3.3 / 29 |
| same | 1 | 0 | 0 | 0.015 / 0.071 | 3.5 / 48 |
| same | 2 | 705 | 0 | 0.024 / 0.040 | 3.3 / 67 |

The scans are the run's own truth cast again with fresh noise, played to the real SLAM bridge in its container; the milliseconds
are an UBAI node's beside other work, not the Jetson's. With seed 1 the SLAM never lost the place, and nothing was made worse.

The whole mock, three pallets in a row, carried one after the other:

| own match | third pallet's transport | worst place / heading off the truth |
|---|---|---|
| off (`k1_t_row`) | lost, `cusp_off_tolerance` | 1.07 m / 20 deg |
| off (`p1_t_row`, other code beside) | lost again from 1450 s on, `cusp_off_tolerance` | 1.11 m / 22 deg |
| on (`k3_t_row`) | the SLAM went off from 1514 s, the own match stood in, all three put down and home | 0.06 m / 1.1 deg |

In `k3_t_row` the two took turns for some seconds: the SLAM's answer, 0.18 m of correction off, had just over 0.75 of the
own share and was taken again now and then. That is the 0.06 m. Left as it is; giving back later is for when a run needs it.
