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
stead. In every other case the SLAM's does, unchanged. A match that settles nowhere is replaced by the carried place.
Things that hide the walls lower both shares, so they decide nothing.

- It never stops the truck and refuses nothing.
- It runs in a process of its own. An answer waits for it 0.1 s at most and then goes on: as the SLAM gave it, or with
  the last own correction where the SLAM was last heard to be lost.
- Where the own match takes over and gives back is a warning row of the run (`slam_own_match`, `slam_own_match_over`)
  with both corrections and both shares.
- `slam_scans.bin` in the run's folder holds every scan weighed, with its odometry and corrections (about 15 kB/s), so
  that a run's SLAM can be run again (`slam_check.read_scans`).
- `RunPaths.slam_own_match`: `off` takes the answers as they are.

It does not mend slam_toolbox's own state: while that stays lost, the own match goes on.

## Results

| replay | noise seed | bad: SLAM | bad: taken | worst taken, rad / m | own match, ms median / max |
|---|---|---|---|---|---|
RESULTS
