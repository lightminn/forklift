# Host link clock on CLOCK_MONOTONIC_RAW (plan only, after the hardware day)

Status: **plan, not started** (lead decision 2026-12-08: B on the hardware day, A afterwards). The B part (the console
advice and the lead morning's clock wait) is in the same PR as this file.

## What happened (2026-12-08)

- Record `~/teleop_runs/teleop_20261208_214213_2138/teleop.jsonl` on the Jetson (boot 1260066154, reset POWER), started
  172 s after the Jetson booted. RateGuard (D5 3.11) went `out_of_range` at 9.5 s and held it for the 714 s session.
- The branch that fired is "the whole range outside 1 ± 0.001" (cumulative range [0.997442, 0.998844]), not the empty
  intersection.
- The anchors' bounds are sound by construction (DelayBound: the anchor STATE is measured in the cycle after the
  acknowledging one; b = receipt − write, write stamped before the first byte). With b ≈ 18 ms alone the true offset
  rose ≥ 221 ms over 10→36 s and fell ≥ 161 ms over 36→73 s: a real host/MCU rate difference of ≥ 0.86 % one way and
  ≥ 0.43 % the other. The 20 s lower envelope of (receipt − MCU time) is a saw-tooth of a few hundred ms for about
  300 s, then a few hundred ppm.
- The two 12-07 records (same board, started 3.5–4.7 h after the Jetson booted) show the envelope at −0.1 ms per 20 s
  and `verified`.
- The MCU time is TIM2 (`firmware/boards/weact_h743/src/timebase.c`). The bridge hands `time.monotonic_ns`
  (CLOCK_MONOTONIC) to the link and the Bridge (`tools/teleop_bridge.py` `main`). CLOCK_MONOTONIC takes the kernel
  PLL's phase correction; CLOCK_MONOTONIC_RAW does not.
- Reproduced on the Jetson the same night: after `systemctl restart systemd-timesyncd`, MONOTONIC/RAW ran about
  −1000 ppm and decayed over tens of seconds, reversing to +246 ppm at the next poll (a 22 ms correction). timesyncd
  passes `constant = log2(poll_s) − 4`; with ADJ_NANO the kernel applies offset/2^(2+constant) per second, so at a
  32 s poll a 150 ms correction is about 1.9 % in its first second (Codex review 2026-12-08, systemd v255/v257
  `timesyncd-manager.c`, Linux `kernel/time/ntp.c`). The ±500 ppm limit covers the frequency term and `adjtime`, not
  this phase term. The Jetson's RTC does not keep time without power, so every power-up starts with a large first
  correction over the network.

## A: the change to make later

Use CLOCK_MONOTONIC_RAW for the link and the control loop, keep CLOCK_MONOTONIC at the sensor and survey boundaries,
and convert at those boundaries. Codex's list of the places that must move together (2026-12-08):

| Where | Why |
|---|---|
| Link send/receive stamps, `run()`'s `cycle(now_ns)`, `open_first()`, the closing DISARM pump and `Bridge.close()` (`tools/teleop_bridge.py`), the MCU host's STATE freshness and DRIVE expiry (`src/forklift_core/plant/mcu_host.py`) | one clock for every comparison against a STATE's receipt; RateGuard alone on RAW would vouch for a DelayBound still on MONOTONIC |
| LiDAR drive permit (`tools/bridge_scan.py`: STATE history `host_ns − delay` interpolated against scans' `stamp_mono_ns`; scan age) and `src/forklift_core/sensors/scan_feed.py` | scans stamped on MONOTONIC by the adapter |
| Video teleop and profiles (`tools/d435i_owner.py`, `tools/teleop_camera.py`, `src/forklift_core/safety/arbiter.py` video expiry, `--profile` Enter in `src/forklift_core/plant/markers.py`) | camera and key stamps on MONOTONIC |
| Survey and map build (`src/forklift_core/live/survey_record.py`, `survey_build.py`), `tools/teleop_slam.py` LiveSlam, `real_slam_source.py`, the ROS `/clock` of `real_slam_bridge.py` | button, STATE and scan times meet in the survey windows and pose interpolation |

At a boundary convert **both ends of a STATE's measurable interval** conservatively; one offset taken at boot brings
the slew back as conversion error.

Tests first: a host clock slewed 1 % for 60 s against a steady MCU stays `verified` on RAW; a 0.9 % fast MCU is still
`out_of_range`; the LiDAR permit and the survey windows see the same poses as today with no slew.

## Not chosen

- RateGuard restarting on an empty intersection (the lead's first direction): it does not touch this case, and turning
  "outside" into a restart cannot tell a slewed host from a 0.9 % fast MCU.
- A re-verification window inside a boot (drop the latch, prove ±1000 ppm again on a fresh baseline before the next
  arm): Codex holds it would not disarm the guard, but it changes D5 3.11's latch and needs its own decision.
- `timedatectl set-ntp false`: the Jetson's clock falls back to 1970 without power and the records' wall times break
  (lead 2026-12-08).
