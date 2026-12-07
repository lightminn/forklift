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

### f-2 design (2026-12-07, before code)

**Codex design review r1 (2026-12-07): no P1, seven P2s. The first draft below is superseded by "f-2 design r2" after
it.** It is kept for the record.

The concrete choices for f.1–f.4 above (first draft).

1. **The bridge in a child process.**
   - The SLAM thread starts `tools/real_slam_bridge.py --bundle-root R --out <session dir>/slam_bridge --lidar-mount x,y,z,yaw` once the server is up.
     - `real_slam_bridge.py` gets a new flag, `--lidar-mount`: it replaces `prep.lidar.mount`, the only lidar value `real_slam_launch.start` reads, through `bridge_laser_xyz_yaw`. Its ready line then carries `laser_override: true`.
     - `prepare_run`'s parsing and the docker start never run in the bridge process.
   - It is started only when all of these hold:
     - (c)'s site is attached from the operating pointer (not `--map-bundle`);
     - `start_status` reached `live_path_pending` (the bound is usable);
     - the session has `--slam-socket` (the second SDK adapter's socket, as `--survey-socket` is for the survey drive).
   - The ready line is read bounded, as in (c): at most 4 KiB and at most 60 s, which covers `prepare_run` and the launch. Its `map_id` and `registration_id` must equal (c)'s site, else `off("site_changed")`. A refusal line is `off("launch:<reason>")`.
   - The child is closed by SIGTERM after the DISARM at the session's end (`stop_media`). It closes the container itself; it is killed if it has not exited 10 s later.
2. **Inputs from the cycle**, O(1) per STATE.
   - `_on_state` (after the permit's `on_state`) appends `(seq, Sample, delay bound, the permit's rear pose and restarts after this STATE)` to a deque (maxlen 512).
   - A break marker goes in at once on its edge: the device's openings changing, a DEGRADE hold's entry, a permit `restarts` change.
   - A full deque drops the oldest. The thread sees the gap in `seq` and takes it as a break.
3. **The thread** steps every 20 ms on its own clock.
   - Odometry: it drains the inputs into its own `RealOdometry`, with the vehicle's parameters, as the permit's. `odom_history.odom_entry` uses `state_delay_s` from the bridge's parameters and `v_scan` / `kappa_max` from the vehicle. The result is a history deque(256). `odom_gen` is raised at every break, and `slam.odom_step(entry)` is called.
   - Scans: `RealScanSource` reads the SDK socket with the lidar config carrying the override mount. Each scan goes through the operating layer file's intake checks (`survey_l4._deliver`'s three rules), so only scans the operating layer would take reach SLAM, then into `RealSlamSource(mode="operating", base_from_laser=<the override mount's>, start_pose=<(c)'s site>)`.
   - Replies: `slam.replies(now)` gives the newest handed-over reply's `map_from_odom` and its receipt time.
4. **One frame.**
   - With each STATE the thread keeps its own rear pose `P_s` and the permit's `P_p` of the same STATE.
   - It publishes `map_from_permit = map_from_odom ∘ P_s ∘ P_p⁻¹` at the newest such pair, as one immutable tuple `(map_from_permit, permit_restarts, reply_ns, gen)`.
   - The media worker then places pose and scan exactly as (c) does: the scans stay the permit's.
5. **The view.**
   - The media worker prefers SLAM while it is fresh: `now − reply_ns ≤ 1 s`, the tuple's `permit_restarts` equals the Offer's, and adoption has not ended. The view is then `("map", "slam")`, with the tuple's transform.
   - Otherwise it uses (c)'s start placement if that is still valid, else odometry. Every switch raises `view.gen`.
   - `placed_pose` also checks the permit's restarts on the control thread, as (c) does.
   - Leaving SLAM gives one warning event: "SLAM 위치 없음(<why>) — 조종은 그대로".
6. **The end of adoption**, for the session: a break, a `seq` gap, `SlamSourceFatal`, the child's exit, or the replies stale while the start check had passed. `state.slam_pose` goes `lost` / `off` with the reason. The source is kept until `stop_media` (plan f.3: no relocalization in this step).
7. **`state.slam_pose.state`**:
   - `starting` (child not ready);
   - `localizing` (the start check is running);
   - `localized` (a ready instance with a fresh reply);
   - `lost(why)` (stale or ended after `localized`);
   - `off(why)` (never got there).
8. **Tests** (fake bridge, a fake child):
   - only handed-over replies become the map pose;
   - the frame relation holds over a permit/thread odometry offset;
   - a `seq` gap and a break end adoption;
   - staleness falls back to (c), then to odometry;
   - a site mismatch is `off`;
   - the child is started after the server and closed after the DISARM;
   - the cycle's own share stays under 5 ms while the thread runs.

### f-2 design r2 (after Codex design r1; not reviewed yet)

| r1 | Finding | Change |
|---|---|---|
| P2-1 | `from_feed` makes every frame diagnostic while `mount_measured` is false, so the desk override would never send a scan. | The teleop display path takes `--lidar-mount` as a mount used for display (lead 2026-12-07). One effective mount, converted from CLI degrees to radians, goes to the SDK conversion, the container and the hello. `lidar.yaml`'s `measured` stays as it is, and the record and `slam_pose` name the mount as the override. The timing gate is unchanged. |
| P2-2 | The start check needs the truck standing at the registered start for its 7 scans. The start's motion watch covers only seeds, so driving off does not cancel the check. | The worker watches for departure from start from the first STATE. Moving before or during the check gives up SLAM for the session: `off("moved_before_localized")`, one warning, (c) or odometry. The 7 scans must fall inside a verified standstill, as L4 requires. |
| P2-3 | The break markers miss `odom_gen` edges: `host.disconnects`, a boot change, `continuity_broken`, the SDK producer generation. A 512-item queue overflows during a 60 s start. | The bridge keeps one break generation counter (raised at each of these edges and at every permit `restarts`) and sends it with each input. It is state, not a queued marker, so an overflow cannot lose it. `placed_pose` checks it too. The worker tracks its expected first `seq` from the session start. `generation()` on the source after `ready` ends adoption. |
| P2-4 | Two odometries do not stay comparable in DEGRADE (NaN steering, skipped steps), and the media code does not handle a new correction within the same `("map", "slam")` view. | There is no separate odometry. The SLAM history is the permit's adopted steps: the parent computes `odom_entry` on the permit's pose for each STATE it accepts, which is O(1) arithmetic. SLAM's `map_from_odom` is then directly the permit frame's. Each new correction raises `view.gen`, so pose and scan are redrawn under the same correction. |
| P2-5 | `state_delay_s` 30 ms makes `pick_odom` refuse normal STATEs. | Use the operating loop's 50 ms, as L4 does; the permit's own bound is unchanged. The intake uses the lidar and layer configs as `prepare_run` assembles them, including the no-return policy, built in the worker. |
| P2-6 | A thread in the bridge process still contends for the GIL: frame decoding, intake and SLAM framing. `loop_slow` stops on three cycles over 40 ms in a second. | The whole chain runs in **one worker process**: `prepare_run` bound to (c)'s registration, the launch, the SDK socket, intake, `RealSlamSource`. The bridge only writes fixed-size records to a non-blocking pipe (dropped, and counted as a break, when full) and reads short status lines in the media worker. The test measures the whole cycle's start intervals, not only `_media_step`. |
| P2-7 | The child re-resolves the site; `starting` / `not_localized` / "ready but no reply" are not specified. | The worker gets (c)'s `registration_id`, `map_id` and bundle folder and refuses a pointer that differs from them. `slam_pose` is `starting` / `localizing` until a handed-over reply arrives. An initial `not_localized` gives one warning, as does a ready with no handed-over reply within 3 s. Every failure turns only the SLAM display off and falls back to (c), then to odometry. |
| P3 | Shutdown order. | After the DISARM, close the SLAM link (EOF), then wait up to 45 s for the worker's own launch close before killing it. |

Size: a new worker process with a bounded pipe protocol, a parent-side history encoder, the departure watch, the
view-generation handling for corrections, and fakes for the child, bridge and SDK. Several hundred lines of code and
tests. On the truck it shows nothing until 7a-3 fills `first_beam_err_s` and an office survey is registered.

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

Plan reviews ended at round 3 (the 1–3 target).

## Out of scope

Seeding / relocalization from the console, a survey from the console, any change to the drive path, the permit's
decision, the arbiter or MCU frames.
