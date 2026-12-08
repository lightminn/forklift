# Teleop console (c) survey map background and (f) live SLAM pose

Lead assignment 2026-12-07 (user approved): put the survey map under the real teleop console and the truck on it (c),
then the live SLAM pose while driving by hand (f). Built on console (a), PR #801 (`feat/teleop-console-scan-grid`),
whose display interface is fixed by the console session (threads, `MediaStore`, expiry, `display_off`, welcome, stop
order, frame agreement). Order: (a) merges, then (c), then (f); each is its own PR, main merged just before each merge
(the recognition session stacks (b)/(d) on the same `tools/teleop_bridge.py`).

Conditions from the lead, for both:

- The 20 ms control cycle never waits on a map or SLAM display (it only offers a slot or appends to a queue).
- A failure turns off only that display (`display_off`, note "… 꺼짐 — 조종은 그대로"); driving continues.
- A display is declared in the welcome only when its source is really attached.
- SLAM not finding the map, or losing it, never blocks teleop: a warning only; the console falls back to (c)'s start
  placement or the odometry view (warn-and-continue).
- Affected tests only; Codex 1–3 rounds per PR. P1/P2 only for truck behaviour, test verdicts or a user/lead decision.

## Facts (code read on #801 22953ebe)

- A survey bundle (`slam_map_bundle/1`: `map.posegraph`, `map.data`, `grid.npz`, `manifest.json`) carries its
  occupancy grid in `grid.npz` (`data` int8 -1/0/100, `origin` x, y, yaw, `resolution_m`) in the SLAM `map` frame.
  Sim bundles (`config/slam_map_bundles.yaml`) and real ones (`$SLAM_BUNDLE_ROOT/site_registry.yaml`, pointer
  `current_site.json`) have the same format. Registry rows carry `start_pose` (map <- base_link).
- The console draws one `grid` and the scan/pose only when their `frame` strings agree (`profile.frameAgreement`); the
  gateway and the page refuse a rotated grid origin (axis-aligned images only). (a) sends scan, grid and
  `state.pose` in `"odom"` (`ScanPermit.shown_pose`, rear axle, None while DEGRADE holds or after a break).
- The teleop permit's odometry restarts its history at every continuity break, coast, DEGRADE `moved` release or
  invalid step; only a break or coast starts a new layer (`generation`).
- The permit takes the raw `scan.sock` and refuses SDK stamps. The observe run drives the real SLAM path with no loop
  (`observe_slam.ObserveSlam`: its own odometry history from STATEs, `RealSlamSource` in diagnostic mode, started at
  the registered start, never seeded); `real_slam_launch.start(prep, …)` starts the bridge container (Jetson runtime
  #782) and waits for its socket.
- `config/real/lidar.yaml`: `mount.measured: false`, `timing.first_beam_err_s: null` -- every real scan is diagnostic
  for SLAM until S7 and 7a-3 are measured.
- No survey bundle is on the Jetson yet.

## (c) Survey map background — design

1. **Source, loaded in a thread after the server and the cycle are up.** The operating site: `current_site.json` under
   `--bundle-root`/`$SLAM_BUNDLE_ROOT`, checked as the operating run does (`site_pointer.current_site_refusal`: pending,
   registration id, hashes, paths; the registry lock taken with `LOCK_NB` -- a registration in progress is a warning,
   never a wait), the bundle read once and parsed from the same bytes (`real_site.read_site_map`). A format/display
   check names a bundle directly: `--map-bundle FOLDER --map-start x,y,yaw` (`slam_map.load_bundle`, shown "표시 확인용
   지도 — 현장 지도 아님"). The read, the hash, the cell cap (4 M) and the PNG encoding all run in a daemon loader
   thread started after the server; teleop never waits on them. Any refusal (no pointer, refused row, hashes, rotated
   origin, the cap) is one warning line and no map. The cap is applied **before** anything is allocated: the bundle
   files' sizes (stat, 64 MB in all) and the `grid.npz` member's array header (shape and dtype read from the zip entry
   with `np.lib.format`) are checked before the bytes are read or the array is expanded. The result is **one verified site object for the session**
   (`map_id`, `registration_id`, `start_pose`, grid, PNG): (f) uses this object and never resolves the site again.
2. **Static map over HTTP, announced in the state message.** The PNG (8-bit grey+alpha; unknown transparent, free
   light, occupied dark; rows top = highest y, the `gridimage.js` orientation; zlib only, no new dependency) is served
   by a separate GET on the console server (`/api/v1/site_map/<map_id>.png`, with its head as JSON alongside) -- never
   on the shared media WebSocket, so a large map cannot stall or close the scan/grid stream. Once loaded, the state
   message carries `site_map = {map_id, frame: "map", origin_m, resolution_m, width, height, label}` (the declaration:
   present only when attached; a page connected before the load learns it from the next state message). The page
   fetches once per `map_id` and decodes with `createImageBitmap` (asynchronous, off the send path); a failed fetch
   turns only the site map off on that page. It never uses the `grid` kind.
3. **Placing the truck (start-referenced odometry).** The operator places the truck on the registered start before
   teleop. `map_from_odom = rear_from_base(start_pose, rear_offset) ∘ inverse(anchor)` where `anchor` is the permit's
   first history pose of the session (`odom <- rear`; the row's `start_pose` is map <- base_link). The permit gains a
   counter `restarts`, raised at every history clear (break, coast, DEGRADE `moved` release, invalid step); the
   cycle's `Offer` carries `(anchor, anchor_restarts, restarts, hold)` -- the permit fixes `anchor_restarts`, the
   counter's value when the anchor was taken, so a break during the map's loading is still seen: a placement is
   refused from the start unless `restarts == anchor_restarts`. The worker adopts the anchor once; a later `restarts` or a hold
   ends the placement for the session (a short hold the 50 ms worker misses still raised the counter on its release).
   Labelled `pose.source = "start_odometry"`; the console says "출발점 기준 위치 끊김 — 국소 지도로 표시" once when it
   ends.
4. **One view at a time, named in the state message.**
   - The state message carries `view = {"frame": "map" | "odom", "source": "start_odometry" | "slam" | "odom", "gen":
     n}` together with the pose it describes, both chosen by the media worker; `gen` is raised at every change of frame
     **or source** (a fallback from SLAM to the start placement stays in `"map"` but changes the transform). *Map
     view*: site map loaded and a placement valid; pose and scan in `"map"`, the local `grid` withdrawn with reason
     `map_view` (it is in `odom`, rotated against the map). *Odometry view*: exactly (a).
   - Every scan and grid head carries the `view_gen` it was placed under. The page draws a scan or grid only when its
     `view_gen` equals the state's `view.gen`, and `site_map` only in map view -- a leftover `odom` grid or a scan
     placed under the previous source is never drawn with the new pose (`frameAgreement` sees only the selected
     layers). On a change the worker re-places the last scan under the new `gen`, and the page refits the view once.
5. **Browser.** `main.js` keeps `m.siteMap` (bitmap + head) fetched per `map_id`; `map.js` draws it first under its
   own guard (`m.siteMapOff`, not `m.mapOff`: a site-map failure leaves the scan, grid and truck drawn); `health.js`
   gets a row while the state declares it; the pose label shows the source ("출발점 기준 추정" / "SLAM").
6. **Failure.** A loading, packing or placement error turns only the site map off: the state stops declaring it, event
   `display_off` `site_map` (the page clears `m.siteMap`), view back to odometry; (a) is not affected.

## (f) Live SLAM pose — design

(f) is two PRs (2026-12-07, told to the lead):

- **f-1** sends the status alone, as `state.slam_pose = {state, why}`. It is its own field because `state.slam` is the
  Isaac console's (mode, map_id, reloc). It goes only to a session with a scan permit. At the start it is off for the
  first reason that holds: `surveying`, `no_site_map`, `check_map` (`--map-bundle` is no registered site), `no_site`,
  `lidar_unreadable`, `lidar_timing_unmeasured` (not `LidarConfig.bound_usable`), else `live_path_pending`. The page
  shows one health row ("SLAM 위치") and the detail panel's SLAM line, and the record gets one row. It is never a
  stop.
- **f-2** is the live path below. It also runs `tools/real_slam_bridge.py`'s preparation and launch in a child
  process, so `prepare_run`'s parsing never holds the bridge's GIL against the 20 ms cycle, the same reason as (c).
  `state.slam` below reads `state.slam_pose`.

1. **Inputs.** The permit keeps the raw `scan.sock`. SLAM takes the existing SDK socket (`scan_sdk.sock`, the second
   adapter the survey uses) in its own thread and runs `RealSlamSource` in **operating** mode, adopting only the replies
   `replies()` hands over (never the record's `map_from_odom`, which includes start checks, diagnostic and
   earlier-generation replies). The cycle appends to a bounded deque only immutable inputs -- `(seq, Sample, delay
   bound, connection generation)` -- and break markers sent at once on their edge (disconnect, DEGRADE hold **entry**,
   DEGRADE restart, the permit's `restarts`); a gap in `seq` (a dropped item) is a break in the thread. The thread owns
   the history, the socket and the source.
2. **Start without waiting, on (c)'s site.** `real_slam_launch.start` on the session's one verified site object from
   (c) (its `map_id` / `registration_id`; no second resolution), the docker start and the connection run in the SLAM
   thread after the server is up; until then and on any failure the console shows `state.slam = {"state": "starting" |
   "localizing" | "localized" | "lost" | "off", "why"}` and teleop runs as in (c). A source that attaches later is
   reported through `state.slam`, not a new welcome.
3. **Pose and fallback.** While the newest handed-over reply is fresh (≤ 1 s), map view uses SLAM's `map_from_odom`
   with SLAM's own history for pose and scan, `view.source = "slam"`. Any break (a marker above, a `seq` gap) **ends
   SLAM pose adoption for the session**: `input_break` keeps the instance ready, so a later reply of the same instance
   could otherwise pass as fresh; relocalization is out of scope in this step. Not localized, stale or ended: one
   warning ("SLAM 위치 없음(…) — 조종은 그대로"), then (c)'s start placement if still valid, else the odometry view. The
   fallback to the start placement is this plan's choice under the lead's rule (SLAM loss is a warning only; the
   interface names no fallback); the lead confirmed it on 2026-12-07.
4. **Never blocks teleop.** `SlamSourceFatal`, a launch refusal or the container dying: `state.slam = off(why)`,
   `display_off` `slam_pose`, the container closed in `stop_media` after the DISARM.
5. **Measurement dependency.** With `lidar.yaml` as it is, operating mode sends no scan, so no SLAM pose can come out
   until the S7 mount and the 7a-3 first-beam bound are measured (the same gate the operating autonomy's SLAM waits
   on). Until then (f) says `state.slam = off("lidar_timing_unmeasured")` and the map view stays on (c)'s placement.
   (f) is built and tested on the fake bridge, and shown live only after those measurements.
   - Mount: (f)'s operating scan path takes the teleop's `--lidar-mount` override as the mount (lead 2026-12-07: the
     Jetson desk test runs `--lidar-mount 0.22,0,1.05,0`, `lidar.yaml`'s nominal, for display), so the mount half of
     the gate lifts on the desk; the record and `state.slam` name the mount as the override, not a measurement.
   - What 7a-3's bench measures to fill `first_beam_err_s` (plan 2026-11-26-7a3 4, 9): (가) the residual range
     (p0.5–p99.5) of the capsule-completion arrival times fitted on the capsule index from the adapter's diagnostic
     record, with zero overflowed lines and the `latency_timer` value; (나) the time shift that best aligns the wall
     direction from the scans with the integrated IMU yaw while the truck is turned slowly by hand in place (one wall
     in view, about 2 min). From those the lead's engineering-bound decision writes `first_beam_err_s`, `basis:
     engineering`, `decision_id`, `basis_doc` and `applies_to` in `lidar.yaml`.

## f-2 implementation (2026-12-08, lead order after the hardware-day review; not a hardware-day feature)

The design above stands. f-2 adds what it left open, read against main 670e348a:

1. **The bridge in a child.** The SLAM thread runs `tools/real_slam_bridge.py --bundle-root <root> --out <record
   stem>.slam_bridge --timeout-s 60 --plan-check off --expect-map-id <c's map_id> --expect-registration-id <c's
   registration_id>` as a child process (its own interpreter does `prepare_run`, the parameters and the docker start;
   BLAS 1 there already). The child's stdout is read without blocking (`select`) in the thread's own loop, which keeps
   draining the cycle's queue and building the odometry the whole time (plan review r1 P2-1: a 60 s start would
   otherwise fill the 512-item queue in about 10 s). `ok: false` is `off("launch:<reason>")`. A session without a
   record folder (the launcher's free-space floor) is `off("no_record")`: the child's `--out` lives in it.
   - **The site (a decision change, plan review r1 P2-3).** The child resolves the current site again
     (`prepare_run` on the pointer); (c).1 / (f).2 said one verified site per session. The two expected ids make the
     child refuse **before** the docker start when the pointer has moved since (c) loaded (`site_changed`, exit 2);
     right before the docker start it also runs `site_pointer.current_site_refusal` on the prepared row (A read, B
     registered, A's row still in the registry passes the ids but not this -- plan review r2 P2-2), and once more
     after the start, before its ready line (impl review r1 P2-3): a registration that completes during the docker
     start itself (image check, create; seconds) brings up A's container, which is closed before any client attaches
     -- refusing that one strictly before the start would need the registry lock held across the docker start, which
     this display does not justify (impl review r2 P2-3: accepted, no truck behaviour, no client, closed); the
     console then says `off("site_changed")` and keeps (c)'s map. A
     re-registration during a teleop session is the only way there, and it now ends SLAM for that session instead
     of handing the child (c)'s frozen inputs (which `prepare_run` does not take apart from the pointer).
   - `--plan-check off` passes `check_plan_refuses=False` (#829): a site registered with `check_plan_failed` still
     localizes for the display. The tool's default stays on, and `real_autonomy` never passes it.
2. **Scans.** In a session that is not a survey, `--sdk-socket` (default: `scan_service.py --print-scan-dir` +
   `scan_sdk.sock`, as the survey's) is bound by the SLAM thread with `scan_feed.bind_socket`; `ScanFeed.poll` ->
   `slam_real_scan.from_feed(scan, lidar)` -> `slam.generation` / `slam.offer`. A bind failure is
   `off("no_sdk_socket")`.
3. **Mount.** The bridge's laser and the hello's `base_from_laser` are `lidar.yaml`'s (U2b: a different value is a
   bridge fault). So f-2 needs a measured mount (`off("mount_unmeasured")`), and a `--lidar-mount` override that
   differs from `lidar.yaml` is `off("mount_override")` (the display keeps the override). This replaces f.5's note
   that the override lifts the mount gate: that holds for the display only.
4. **Odometry of its own.** The cycle appends to a bounded deque (512) `(seq, Sample, delay bound, conn, permit rear
   pose after this STATE, permit restarts)`; break markers (disconnect, DEGRADE hold entry, DEGRADE restart) go at
   their edge. The thread builds the loop-format history from it as `survey_build.read_track` does for a record
   (`RealOdometry` with `ODOM_MAX_GAP_S`, `odometry_step`, `odom_entry` with `RUN_STATE_DELAY_S`, `v_scan_mps=inf`,
   `kappa_max=1.0`, a new connection or boot not continuous). That per-STATE step moves out of `read_track` into one
   small incremental class both use (one copy). `odom_gen` rises on any non-continuous entry; `boot` is the newest
   STATE's.
5. **The start check.** `RealSlamSource(mode="operating")` is made only when the bridge is up, (c)'s start placement is
   valid (`view.source == "start_odometry"`) and the truck has been still for 1 s on its own odometry
   (`SEED_STILL_M` / `SEED_STILL_RAD`, every entry continuous, the newest STATE at most 0.2 s old). Its `start_pose`
   (map <- base_link) is (c)'s placement of the newest permit pose: `base_from_rear(compose(place, permit_rear),
   offset)`. Until then `state.slam_pose = {"state": "starting" | "localizing"}`, and the page asks to keep the truck
   still while it is `localizing`.
   - **f-2 judges the start itself (plan review r1 P2-2).** `RealSlamSource` checks motion, boot and `odom_gen` for a
     seed only; a hello's `ready` is taken without them. So the thread fixes, with the hello, the snapshot STATE's
     boot, its own odometry generation and pose, and from then on latches any STATE that is not continuous, has
     another boot, or lies past the limits from the snapshot -- a move that comes back to the start is still a move.
     The stillness that starts the check also needs every STATE within 0.2 s of the one before (a receipt gap is
     unmeasured time). When `ready` comes, the queue is drained once more, and the newest STATE must be at most 0.2 s
     old (`off("no_state_at_ready")` -- STATEs that stopped arriving latch nothing; plan review r2 P2-1).
     The latch is read before the `ready` is adopted: set, it is `off("moved_during_start")`; `not_localized` is
     `off("start_not_localized")`. No retry in this step (a seed from the console stays out of scope); the operator
     restarts the console to try again.
6. **The view.** For each processed reply handed over, the thread publishes `(place, received_ns)` whole, `place =
   map_from_odom_slam o slam_rear_k o inverse(permit_rear_k)` for the newest STATE `k` it has both poses for: the two
   odometries integrate the same STATEs, so this carries the SLAM correction into the permit's frame and the page path
   of (c) is used as it is (pose, scan, `view.gen`). The worker takes it while fresh (<= 1 s): `("map", "slam")`;
   the place is replaced whole and `view.gen` rises only when the source changes; a new place re-places the last
   scan (as a source change does), so no scan stays drawn under the previous correction (r1 P3). Stale, ended or
   never localized:
   one warning and (c)'s rule (start placement if valid, else odometry).
7. **Breaks end it** (f.3): a marker, a `seq` gap or a permit `restarts` change ends SLAM adoption for the session
   (`off("input_break")`); the permit frame changed, so the place cannot carry over.
8. **Close.** `stop_media` (after the DISARM) sets the thread's stop: the bridge socket and the SDK socket close in a
   `finally` (the bridge ends on its one client's close), then the child gets SIGTERM and up to 45 s to close the
   container once it is up, 75 s while it is still starting (a docker create / start in progress and the failed
   start's cleanup, up to 30 s each -- plan review r2 P2-3); its close line (`container_left`) goes to the record before the footer. A child still alive then is
   killed and the record says `slam_close: timeout`.
   - **The service (plan review r1 P2-4).** `forklift-teleop-console.service` sends SIGTERM to the whole cgroup
     (`KillMode=control-group`) and gives 15 s: the child would close at the same moment as the DISARM, and be
     killed before its container is removed. The unit gets `KillMode=mixed` (SIGTERM to the console alone, which
     disarms first and then closes the child; SIGKILL to what is left only at the timeout) and `TimeoutStopSec=90`.
     The unit is installed by hand (`deploy/jetson/README.md`), so the change takes effect only after that
     reinstall; the note goes with it.
9. **The 20 ms cycle (plan review r1 P2-5).** The cycle's share is one append per STATE; the thread (SDK
   receive, `from_feed`, odometry, the source) runs at `nice 10` on its own native thread id
   (`os.setpriority(PRIO_PROCESS, threading.get_native_id(), 10)`), and the docker start is in the child. The
   integration test runs the armed truck with SLAM on (fake launcher and fake bridge) and off on the same inputs and
   holds the cycle's own share -- `_on_state`'s append included, not only `_media_step` -- under 5 ms as (c) did. On the Jetson, the live check records `cycle_gap` p99, maximum
   and the count of 1 s windows with three gaps over 40 ms (`loop_slow`'s rule) separately for the child's start and
   for steady SLAM, against SLAM off on the same drive: p99 ≤ 25 ms in each, and at most two gaps over 40 ms in any
   moving 1 s window (the teleop scan-worker plan's Jetson criterion).
10. **What the session sends.** `state.slam_pose` keeps `{state, why}`; the record gets a row at each state change, the
   child's ready and close lines, and the reply count at the end. Nothing here can stop the truck or the console.

Files: `tools/teleop_slam.py`, `tools/teleop_bridge.py` (queue appends in `_on_state`, `--sdk-socket`, the thread's
start after the server, `stop_media`), `tools/teleop_media.py` (the `slam` source), `tools/real_slam_bridge.py`
(`--plan-check`, `--expect-*`), `deploy/jetson/forklift-teleop-console.service` (`KillMode`, `TimeoutStopSec`),
`tests/integration/fake_slam_bridge.py` (a hello's end state chosen by the test), `src/forklift_core/live/survey_build.py` (the step class), `console/web/js/sitemap.js` (new codes'
words). Tests: `tests/unit/tools/test_teleop_slam.py` on the integration `FakeBridge` and a stand-in launcher,
`tests/unit/tools/test_teleop_console_media.py` (the `slam` source), `tests/unit/tools/test_real_survey_build.py` (the step
class keeps its output), `tests/unit/live/test_real_slam_launch.py` (the tool's `--plan-check off`), `console/web/test`.

The live check waits for the hardware day's S7 mount and 7a-3 bound and a registered office survey (f.5).

## Demo bundle

- (c) is checked on the Jetson with an existing **sim survey bundle** (`random_m` row, copied from
  `$SLAM_BUNDLE_ROOT` on ws1) through `--map-bundle/--map-start`: format, drawing and the start-referenced placement
  only — its walls are not the office's.
- A real demo of (c) on the office floor, and any live test of (f), need a **new office survey** with the truck
  (`teleop_bridge --survey`, `real_survey_build`, `real_survey_register`) and, for (f), the S7 / 7a-3 measurements:
  hardware-day work the user schedules.

## Tests

| PR | File | Covers |
|---|---|---|
| c | `tests/unit/tools/test_teleop_site_map.py` (new) | site resolution from the pointer (a busy lock is a warning, no wait) and from `--map-bundle`; every refusal is a warning and no map; rotated origin and the cell cap refused; the loader runs after the server and the cycle start; the PNG decodes back to the cells (rows top = highest y); the state declares it only when loaded; `rear_from_base` placement at the anchor; ended by `restarts` (incl. a hold released by `moved` between two worker steps) or a hold; map view sends pose and scan in `map`, withdraws the grid `map_view`, raises `view.gen` and re-places the last scan; odometry view unchanged from (a); a packing error turns only `site_map` off. |
| c | `tests/unit/console/test_gridimage.py` (+ `.mjs`), the live server test | layer selection by `view_gen` (a leftover `odom` grid or a scan of the previous source is never drawn with the new pose); `site_map` drawn first under its own guard, a throw or a failed fetch there leaves the rest drawn; the HTTP route serves only the current `map_id`. |
| c | `tests/integration/test_teleop_bridge.py` | the armed truck drives with a site map loaded: `state.site_map` declared and the HTTP route answering the PNG, pose/scan in `map`, grid withdrawn `map_view`, the cycle's own share still under 5 ms on every armed cycle. |
| f | `tests/unit/tools/test_teleop_slam.py` (new), the fake SLAM bridge | only handed-over operating replies become the map pose; stale / not localized / a `seq` gap warns and falls back; unmeasured timing reports `lidar_timing_unmeasured`; launch in the thread (server and cycle start first); fatal turns only `slam_pose` off; container closed after the DISARM. |

## Self-review

Criterion: P1/P2 only for truck behaviour, test verdicts or a user/lead decision.

| Review | Point | Handling |
|---|---|---|
| Codex plan r1 P2-1 | Loading the site (registry lock) and starting the SLAM container before the server delay teleop. | (c) loads once with a non-blocking lock, bounded; (f) launches in its thread after the server, status through `state.slam`. |
| r1 P2-2 | The permit's raw scans carry no SDK first beam; the observe run's diagnostic replies are not poses; `lidar.yaml` has no measured mount / bound. | (f) takes the SDK socket, operating mode, handed-over replies only; the measurement dependency written (f.5). |
| r1 P2-3 | `base_from_rear` is the wrong direction; `generation` misses a DEGRADE `moved` restart. | `rear_from_base`; the permit's `restarts` counter and the hold in the offer. |
| r1 P2-4 | `(Sample, host_ns)` alone cannot reproduce SLAM's continuity; a dropped queue item hides a break. | Delay bound, connection generation, break markers and `seq` in the queue. |
| r1 P2-5 | A worker-only switch leaves the page hiding layers; `site_map` lacked `session_epoch` and the server kind. | `state.view`, page selection by view, re-placed scan, refit; `CAPS_HZ` and `session_epoch`. |
| r1 P2-6 | `safeCall` would turn the whole map off; the first image build walks every cell on the send thread. | PNG decoded by `createImageBitmap`, its own guard `m.siteMapOff`, a cell cap. |
| r1 P2-7 | (f)'s fallback contradicted the plan's own "odometry view". | Conditions now say (c)'s placement if valid, else odometry -- the lead's rule is warning only. |
| r1 P3 | Operating site checks; refit on a switch. | Written into c.1 and c.4. |
| r2 P2-1 | The bundle read, hash and PNG encoding before the server still delay teleop. | All in a loader thread after the server (c.1). |
| r2 P2-2 | A large PNG on the shared media WebSocket can skip or close the scan/grid stream. | A separate HTTP GET, announced in the state message (c.2). |
| r2 P2-3 | (c) and (f) could resolve different registrations. | One verified site object per session; (f) never resolves again (c.1, f.2). |
| r2 P2-4 | After `input_break` the same instance stays ready; a hold entry was not passed at once. | Any break ends SLAM pose adoption for the session; hold entry is an edge marker (f.1, f.3). |
| r2 P2-5 | A source change inside `"map"` leaves a scan of the previous source drawn. | `view.gen` raised on source changes; scan and grid heads carry `view_gen`, compared by the page (c.4). |
| r2 P3 | PNG row orientation; the source of the start-placement fallback. | Rows top = highest y (c.2); the fallback stated as this plan's choice under the lead's rule (f.3). |
| r3 P2-1 | The cell cap came after the bundle was read and the array expanded. | File sizes and the npz array header checked before any read or allocation (c.1). |
| r3 P2-2 | A break during the map's loading could be taken as the placement's baseline. | `anchor_restarts` fixed with the anchor; placement refused unless equal (c.3). |
| r3 P3 | Integration row still named the store. | Now the state declaration and the HTTP route. |
| f-2 plan r1 P2-1 | The thread waiting for the child's ready line lets the 512-item queue overflow. | The child read without blocking; the queue drained and the odometry built throughout; a test with more than 512 STATEs before ready (f-2 1). |
| f-2 r1 P2-2 | A hello's `ready` is adopted without the seed's motion / boot / generation checks. | f-2 fixes the snapshot and latches every later STATE; the latch is read before `ready` (f-2 5). |
| f-2 r1 P2-3 | The child resolves the site again; (c)/(f) said one site per session. | Stated as a decision change; the expected ids refuse before the docker start (f-2 1). |
| f-2 r1 P2-4 | The service's cgroup SIGTERM and 15 s cut the child's close. | `KillMode=mixed`, `TimeoutStopSec=60` (f-2 8). |
| f-2 r1 P2-5 | No check of the 20 ms cycle with SLAM on. | Thread at nice 10; the integration share test on/off; the Jetson `cycle_gap` record (f-2 9). |
| f-2 r1 P3 | Re-place the scan on a new correction; close the SDK socket; a session without a record. | f-2 6, 8, 1. |
| f-2 r2 P2-1 | STATEs that stop arriving after the seventh start scan latch nothing, so a late `ready` passes. | A 0.2 s gap bound in the stillness; the queue drained again at `ready` and the newest STATE at most 0.2 s old (f-2 5). |
| f-2 r2 P2-2 | A pointer moved while the child prepared A can pass both ids. | `current_site_refusal` on the prepared row right before the docker start (f-2 1). |
| f-2 r2 P2-3 | A child stopped while it starts needs up to 60 s. | 75 s while starting, 45 s once up; `TimeoutStopSec=90` (f-2 8). |
| f-2 impl r1 P2-1 | A disconnect put no break in the SLAM queue until the next connection's STATE. | `LateFreshness.on_lost` -> `put_break("disconnect")` at the host's disconnect. |
| f-2 impl r1 P2-2 | With the display worker off the state kept composing a stale SLAM place. | `placed_pose` leaves a `slam` view once the worker is off (r2: onto (c)'s valid placement first). |
| f-2 impl r1 P2-3 | A registration between the last check and the docker start. | The site checked again after the start, before the ready line (f-2 1). |
| f-2 impl r1 P2-4 | The integration test read the slam view outside the drive. | Read from the drive's own states. |
| f-2 impl r1 P2-5 | A second record in the same folder reused `slam_bridge/`. | `<record stem>.slam_bridge` beside the record. |
| f-2 impl r1 P3 | The (c) placement-end note on a SLAM fallback; a test leftover. | No note for `slam_fallback`; removed. |
| f-2 impl r2 P2-1 | A disconnect while the replies were read still published that pass's place. | The queue drained again before a place goes out. |
| f-2 impl r2 P2-2 | With the worker off, a valid (c) placement was dropped for the odom view. | (c)'s placement first, odom only when it is over (latched). |
| f-2 impl r2 P2-3 | A registration completing during the docker start still starts A's container. | Accepted and written in f-2 1: closed before any client, `site_changed`; holding the registry lock across the docker start is not taken. |
| f-2 impl r2 P2-4 | The drive check passed on a stand place kept fresh for a second. | Replies during the drive, the end place from one of them, the drive's second half all `slam`. |
| f-2 impl r2 P2-5 | The 5 ms check took the largest single append, not a cycle's sum. | Each cycle's appends and media step summed. |
| f-2 impl r3 P2-1 | On a disconnect's cycle the state still composed the SLAM place until the worker saw it. | `put_break` raises `SlamInputs.broken` in the cycle's thread; `placed_pose` leaves a `slam` view on it or on SLAM's end (cleared when the start is judged). Not re-reviewed: round cap. |
| f-2 impl r3 P2-2 | The drive check passed with no pose in the states. | Every second-half state must carry its `slam` pose. Not re-reviewed: round cap. |

Plan reviews ended at round 3 (the 1–3 target).

## Out of scope

Seeding / relocalization from the console, a survey from the console, any change to the drive path, the permit's
decision, the arbiter or MCU frames.
