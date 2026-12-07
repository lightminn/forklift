# Teleop console (a): A2M12 scan points and the local grid on the console

Lead assignment 2026-12-07, from the user's question about driving the real truck from the console while watching the
LiDAR map and the camera. The order is (a) scan and local grid, (b) D435i colour view-only at about 10 fps, (c) the
survey map as background. The user then approved (d) the depth view, (e) video-mode teleop and (f) the live SLAM pose.
This plan covers (a) only.

Conditions from the lead:

- A display failure turns off only that display, and driving continues.
- Display work never delays the 20 ms tick or the obstacle judgement.
- Verification runs only the affected tests, with 1–3 Codex reviews.

## Facts (code read on main d6d13069)

- `tools/teleop_bridge.py` gave `LiveServer` an empty `MediaStore()`, and its welcome sent `"media": {}`.
- The console page already subscribes to `scan`, `grid` and `camera_rgb` and draws them (`main.js`, `media.js`,
  `map.js`).
- `health.js` shows a scan row or a grid row only when the welcome's `capabilities.media` declares it.
- The page draws the scan, the grid and the pose only when their `frame` strings agree (`profile.frameAgreement`). The
  pose comes from `state.pose`, which the teleop state message did not carry.
- Each cycle, `ScanPermit.poll` places every new scan at its interpolated odometry pose (the rear axle in the
  permit's odometry frame) into `layer.grid`. `layer.refresh` then makes `layer.snapshot`, a local window: `.state` is
  a uint8 array indexed x by y, with 0 unknown, 1 free and 2 occupied.
- A break in odometry continuity starts a new layer and increments `generation`. A DEGRADE hold puts no new position
  into the history.

## Design

1. **`ScanPermit` keeps what it last placed, for display.**
   - `shown_scan = (t_scan_s, rear_pose, angles, ranges, generation)`, set where the scan goes into the layer. It holds
     references only, with no new computation.
   - `_new_layer` clears it.
   - `shown_pose(now_s)` returns the latest history pose in frame `"odom"` with its age, or None during a hold or with
     an empty history.
2. **`tools/teleop_media.ConsoleMedia` publishes off the control thread.**
   - The cycle calls `offer(Offer(...))`, which replaces one slot: no lock, no `Event.set()`, no copy.
   - A daemon worker (`teleop-console-media`, every 50 ms) reads the slot and packs:
     - **The scan**, once per new `t_scan` and only if its generation is current. The laser pose is the rear pose
       composed with the mount. Angles that are not uniform within 1e-6 rad are counted and skipped.
     - **The grid**, at most once a second, with cells transposed to rows of y and `correction_version = generation`.
   - Everything is in frame `"odom"`.
   - The scan item carries `stamp_ns`. The server computes `age_s` at each send (`media_head`), so a cached item
     re-sent to a new subscriber keeps its real age.
3. **Nothing stale stays on the page.**
   - A new layer drops the scan and withdraws the grid (the existing `withdrawn` head).
   - A scan older than 1 s is dropped.
   - A grid with no scan placed for 3 s is withdrawn. This covers a silent LiDAR and a DEGRADE hold.
4. **A display failure turns off only the display.**
   - Any exception in packing turns the display off for the session: the scan is dropped and the grid withdrawn.
   - The bridge then shows a console event `display_off` and the note "스캔·격자 표시 꺼짐(…) — 조종은 그대로", and
     writes one record row `{"t": "display_off", "what": "scan_grid", "why"}`.
   - There is no retry, and the drive path never sees the failure.
5. **The bridge exposes the display only when a real scan permit exists.**
   - `welcome(epoch, scan=True)` declares `media = {"scan": {"max_hz": 10}, "grid": {"max_hz": 1}}` plus
     `chassis = DLS08_MEASURED_CHASSIS`.
   - The state message carries `pose`.
   - Without a permit (no lidar, unmeasured mount, `--synthetic-permit`), the welcome and the state message stay as
     before.
   - The worker starts with the server and stops after the release (DISARM).
6. **Browser changes.**
   - `frame()` schedules the next frame before anything else.
   - The map draw runs inside `safeCall`. A throw sets `m.mapOff`, logs one line and skips only the map; the teleop
     command of that frame has already gone out.
   - The grid is drawn from one image per grid object (`gridimage.js`: one pixel per cell, rows flipped,
     nearest-neighbour scaling), so a frame no longer walks the cells.
7. **Unchanged.** The permit's decision, the arbiter, the MCU frames, and the record schema apart from the one
   `display_off` row.

## Tests

| File | Covers |
|---|---|
| `tests/unit/tools/test_teleop_console_media.py` | Laser pose and stamp; non-uniform angles; 1 Hz transposed grid with its generation; layer restart; silent-LiDAR expiry; an exception turns the display off once; `offer` never waits on the store lock; worker start and stop; `media_head`; `MediaStore.drop`; the welcome with and without a scan permit. |
| `tests/unit/console/test_gridimage.py` | Node runs `console/web/test/gridimage.test.mjs`: pixel per cell, flipped rows, cache per grid and colours, `safeCall`. Source check: `frame()` schedules itself first and guards the map. |
| `tests/integration/test_teleop_bridge.py` | MCU model plus `CastFeed` with the worker running. The armed truck drives. Scan and grid reach the store in `"odom"`, the grid version is the permit generation, and the state pose is `"odom"`. The cycle's own share (offer plus event drain) stays under 5 ms on every armed cycle (at least 50 of them). |
| After merge, on the Jetson | `--device pty` with the real A2M12 socket; screenshot of the console map (lead). |

## Self-review (Codex plan reviews r1 and r2)

The criterion is: P1 or P2 only for points that change the truck's behaviour or a test verdict.

| Review | Point | Handling |
|---|---|---|
| r1 P2-1 | Packing on the control thread could delay the next cycle. | Moved to the worker from the start (design 2). |
| r1 P2-2 | A throwing or slow map draw ends the browser's send loop. | Design 6: the frame schedules first, the map is guarded, and the grid is drawn from a cached image. |
| r1 P2-3 | A stale grid or scan stays shown. A re-sent scan revives with its packing-time age. | Design 3, plus send-time age (`media_head`). |
| r2 P2-1 | `Event.set()` on the control thread can wait on the worker's lock. | The cycle only replaces the slot. The worker polls on its own period. |
| r2 P2-2 | A slow draw still delays the next send on the same browser thread. | The per-frame grid walk is replaced by one `drawImage` of the cached image. The scan stays at no more than 1 800 points a frame, as on Isaac. |
| r2 P2-3 | Drop does not clear the browser's copy; DEGRADE hold; `shown_scan` across layers. | Withdrawn grid, send-time age, a 3 s grid expiry, `shown_scan` carrying its generation and cleared on a new layer, and no pose during a hold. |
| r2 P2-4 | The harness writes `frame_written` at the cycle's `now_ns` and has `loop_slow` off, so it cannot see a delayed send. | The cycle's added work is now a slot assignment and a queue drain. The integration test bounds that share directly (now its maximum, see r3). The real-time send interval is left to the Jetson `--device pty` check. Under the 2026-12-07 criterion the harness change is a test addition (P3). |
| impl r3 P2-1 | A p99 hides the few long cycles that `loop_slow` stops the truck on. | The integration test times the armed drive only and bounds the maximum of every cycle's share (under 5 ms). |
| impl r3 P2-2 | The `offer` test held the store's lock on the same thread, so it could not show a wait. | The cycle runs in its own thread while another thread holds the lock, with the inputs built beforehand. |
| impl r3 P3 | Stopping the worker before the DISARM lets a stuck worker's join delay the stop. | The worker now stops after the release (DISARM). Not handled: grid pixels can be skipped when zoomed far out, and a failing store write leaves the last grid shown. |

## Out of scope

Camera (b), survey map (c), depth (d), video-mode teleop (e), live SLAM pose (f).
