# Teleop console (e): driving while watching the D435i picture (video mode)

Lead assignment 2026-12-07, relaying the user's approval:

- video mode lets the operator drive from the camera picture;
- the vehicle judges the picture's age and disarms when it is late — a stopping protection, which stays;
- re-arming asks for no confirmation (the no-deadman, no-confirmation rule).

The lead split the console work on 2026-12-07. This session owns (a) and (e). 실차-인식 owns (b) colour and (d) depth, because `d435i_owner` and `depth_device` are its code. 실차-지도 owns (c) and (f). Merge order: (a) first (#801, merged as da69c339), the rest stacked on it.

Conditions, unchanged from (a):

- a display failure turns off only that display;
- nothing delays the 20 ms tick or the obstacle judgement;
- only the affected tests run;
- 1–3 Codex reviews.

## Facts (code read on main 329e9c56)

- **The vehicle-side judgement already exists.**
  - `Arbiter._on_teleop` with `mode == "video"` looks up `frame_echo.frame_id` in `self.frames` (`FrameLedger`, 5 s window).
  - The command is refused and the arbiter preempts `stale_video` (disarmed, latched until standing) when the frame:
    - is unknown or not finite;
    - is from the future;
    - fails `now - acquired + camera_latency_bound_s (0.15) > video_max_age_s (0.5)`.
  - An accepted command's deadline is cut to `acquired + 0.5 - 0.15`, and its expiry reason is then `stale_video`.
  - `register_frame(frame_id, acquired_mono, pixel_mono=None)` fills the ledger.
- **The latch releases by itself.** It goes on a confirmed stand (`stop_confirmed`) or on a stand waiver (`arbiter.py` around line 964). There is no operator step.
- **The real teleop bridge registers no frames.**
  - `welcome()` declares `teleop_video: False`.
  - `real_teleop_limits(base, cap)` already caps the video speeds with the direct ones (`video_forward_mps`, `video_reverse_mps` are in its list), so video drives no faster than direct.
- **The console page.**
  - It echoes `frame_echo = {frame_id}` of the frame it last drew (`protocol.js` line 226, `frames.displayedFrameId`).
  - It asks the vehicle to disarm when the tab hides in video mode (`main.js` 162).
  - Its `createTeleopGate` (`gate.js`) blocks direct sending and arming after any disarm in an arm period where video was used, until the operator presses the direct-view confirmation (`direct-confirm`, `confirmDirect()`). The flag survives a reload in sessionStorage. This is the confirmation the user ruled out.
  - The `영상` button (`m-video`) is never disabled: a console without `teleop_video` can still select video, and every command is then refused `stale_video`.
- **Camera items.** `camera_item(frame_id, rgb, acquired_mono, ...)` already carries `frame_id` and the acquisition time (the Isaac path). The real camera worker that will put them is (b)'s.

## Design

1. **The frame goes to the arbiter before anyone can see it (r1 P2-1).** This lives in (b)'s `tools/teleop_camera.CameraDisplay`. (b) merges first with its own put, and (e) adds the gate on top.
   - (b)'s `tap` (the SDK thread) still only replaces one slot.
   - New: the control cycle calls `display.tick(arbiter)` once, at its start. It takes at most one new frame from the slot and gives it the next frame id: the display's own sequence, increasing within the session. It calls `arbiter.register_frame(frame_id, t1_ns / 1e9)`, and only then assigns the frame to a `released` slot.
   - (b)'s worker JPEG-encodes and puts only frames from `released`, keeping their id and `stamp_ns`. A frame is put once, and the server re-sends that same head to a new subscriber.
   - The cycle's added work is two slot reads, one ledger insert and one assignment. A frame waits at most one tick plus the worker period before it is published.
   - **Clock.** `acquired_mono` is the callback entry time on the bridge's monotonic clock (`depth_device` `t1_ns`), never the device timestamp. The device frame number is used only for (b)'s restart detection.
2. **One video switch, read by both the page and the vehicle (r2 P1-1).**
   - The bridge computes `video_on` once at start. It is true only when all of these hold:
     - a camera display is attached;
     - `config/real/camera_owner.yaml` `color.timing.delay_bound_s` is set with its `basis` (measured, or an engineering decision with its document, as `depth.yaml`);
     - its `applies_to` matches the opened profile's `profile_sha256`;
     - the bound leaves room to drive (design 2a).
   - The same value goes to `ArbiterConfig.video_enabled` and to the welcome's `teleop_video`. The new field defaults to True, which keeps the Isaac live and early consoles unchanged; the real bridge always passes its `video_on` explicitly (r3 P2-1). With `video_enabled` False, the arbiter refuses every `mode == "video"` command with `video_off`. That refusal is not a preempt, because nothing was driving on video. The previous command's own deadline still stops the truck.
   - With video on, `camera_latency_bound_s` is that bound.
   - Without video, the colour view of (b) still works. The console shows "영상 조종 꺼짐(카메라 지연 미측정) — 컬러 보기만", and the launch log gives the reason.
   - **2a. Enough room to drive (r2 P2-2).** `video_max_age_s − bound` must cover, with margin:
     - one frame interval at the published rate (100 ms at 10 Hz);
     - the publish wait (one tick plus the worker period);
     - the display and the command's return trip.

     The bridge turns video on only when `bound ≤ video_max_age_s − 0.25 s`, which is a bound of 0.25 s or less with today's 0.5 s. That 0.25 s is an engineering value, recorded as such.
3. **A camera that stops.** No new path is needed for that. The next video command, or the deadline of the last accepted one (`acquired + 0.5 − bound` of the frame that command echoed), finds the frame too old, and the arbiter preempts `stale_video`: disarmed, latched until standing.
4. **The MCU's own expiry at a video deadline is the same stale_video, not STOPPED (r1 P2-2, r2 P2-1).**
   - The MCU expires a DRIVE at its own time: the echoed STATE's MCU time plus the validity in milliseconds. So it can end before the host's video deadline, and the host's clock alone cannot attribute the stop.
   - The bridge keeps, for each DRIVE it sends, its sequence, its `(boot_id, arm_gen)`, and whether its validity was cut by the video deadline (the teleop's `expiry == "stale_video"` and the deadline was the smallest end).
   - An MCU STOPPING is attributed to that video deadline only when all of these hold:
     - its STATE's `last_rx_seq` is such a DRIVE;
     - it is in the same `(boot_id, arm_gen)`;
     - its `fault_flags` carry `FaultFlag.COMMAND_TIMEOUT` and no other new flag;
     - the link is fresh and there is no other fault or STOP.
   - When it is, the bridge disarms the arbiter in that tick with the `stale_video` preempt (disarm and latch, released on a stand), or keeps the arbiter's own `stale_video` if it already took one in the same tick.
   - The bridge then waits for the braking (a video-brake wait, r3 P2-2). On every tick it checks:
     - the link's freshness;
     - the generation;
     - the fault flags;
     - the wait's own time limit.
   - Any fault, ESTOP, stale link, new generation or timeout goes to today's `_stop` and STOPPED path. The wait ends normally only on a fresh `DISARMED` state of the same generation, and ARM is refused until then. This also covers a latch released early by the DEGRADE stand waiver.
   - Anything else, or anything unclear, keeps today's `_stop` and STOPPED handling.
5. **No confirmation on re-arm, on every console (lead decision 2026-12-07).**
   - The direct-view confirmation is removed from `createTeleopGate` (`gate.js`): no `needConfirm`, no `confirmDirect`, no `direct-confirm` element. main.js stops reading and writing `console.need_direct_confirm` and `console.video_used`, and clears both keys once.
   - This applies to the real, Isaac live and mock consoles alike. The user's rule (no deadman, no confirmation in teleop) does not differ per console.
   - ARM stays the one click it already is. The vehicle's latch still waits for a stand, which the arbiter releases by itself (`stop_confirmed` from fresh encoder speed, or the DEGRADE `speed_unmeasured` waiver).
6. **The page (r1 P2-3, r2 P1-2).**
   - `m-video` is enabled, and video is selectable and sendable, only when all of these hold:
     - the welcome has control and `capabilities.teleop_video === true`;
     - the camera view is visible;
     - a frame was drawn while it was visible.
   - When the camera view becomes hidden in video mode (tab hidden, panel collapsed, display turned off or the camera item withdrawn), the page at once:
     - drops `displayedFrameId` and any pending draw;
     - blocks every teleop command, video and direct;
     - asks for the existing disarm.
   - The block lifts only when the operator presses ARM (lead 2026-12-07: no re-arm confirmation; this replaces r3 P1-2's wait for the DISARM's reply). Until then the page asks for the disarm again whenever a state shows the truck armed, and a refused DISARM (`busy`) goes through the page's existing disarm retry.
   - After that ARM, drive and lift inputs held through the loss count only once they have all been let go (impl r2 P2-1). Driving on is one ARM in direct, or in video again once a frame has been drawn while visible.
   - The vehicle's `display_off` for the colour picture is final for the session: a picture arriving later is not drawn (impl r2 P2-4).
   - **The camera's withdrawal reaches the page (r3 P2-3).** (b)'s display drops its item when frames stop or when it turns off, and the server then sends nothing for it. Two signals already reach the page, so (e) uses them instead of a new withdrawn head (implementation 2026-12-07, after (b) merged):
     - a display turned off is a `display_off` event on the control channel (`reason` starting `camera_rgb`);
     - frames that stop leave the last picture to expire on the page (`cameraExpired`, 1.5 s from capture by its `age_s`).

     Either one clears the picture and the frame id and loses video (`cameraWithdrawn` → `frames.hidden()` → `videoLostNow`), the same path as hiding. The vehicle does not wait for the page: the arbiter already disarms on the frame's age (design 3).
   - `frame_echo` carries only a frame drawn while visible.
7. **Record (r1 P3).**
   - The bridge keeps its own index into `arbiter.events`, which the real path only appends to; Isaac clears it, but not here.
   - After the MCU transmit, it queues one `RecordWriter` row per `disarm` with reason `stale_video`, per `latch_released` with that reason, per design-4 attribution and per `video_off` refusal (rate-limited to one per second): `{"t": "video", "event": ..., "t_mono": ...}`.
   - The session summary counts `frames_registered` and `video_disarms`. These rows only record.
8. **Hardware day: measuring the colour delay bound (lead 2026-12-07, r2 P2-2).**
   - A new row 12a in `docs/plans/2026-11-17-hw-day.md`, run with `bash tools/hwday/jetson_colour_delay.sh` on the Jetson with the D435i and the operating colour profile, unchanged (`global_time_enabled` stays as configured, so `profile_sha256` is the operating one).
   - The truck stands still. The camera looks at the Jetson's own screen, where `colour_delay.py` shows an 8-bit Gray-code number as eight large black or white blocks. The number changes every 0.5 s, so it repeats only every 128 s (impl r2 P1-2). The tool logs the monotonic time just before each change is requested (r3 P1-1).
   - First sight: for each number, the first of two consecutive callbacks (`t1`) whose frames decode to that number gives `t1 − change` (an unreadable frame breaks the run; impl r1 P1-2, r2 P1-1). A frame showing an older number is never paired with a newer change. A number never seen counts as missed and is reported, not filled in.
   - Every frame (impl r2 P1-3: the vehicle applies the bound to each frame): each frame's device timestamp (`hardware_clock` only; librealsense's host-time fallback measures nothing, impl r3 P1-1) is its capture plus an unknown offset; a first-sight frame was captured no earlier than its change less one exposure, so each correctly paired one bounds the offset. The median of those within 10 s (at least five; a minimum would follow one misread pair, impl r3 P1-2) plus 500 ppm of clock drift over the window (impl r3 P2-1) bounds it there, so every frame's delay is at most `t1 − ts +` that bound. A first-sight offset 0.1 s below its window's median is a mis-paired frame and voids the run.
   - The screen's own latency is included, which only makes both values larger, so they stay safe upper bounds.
   - About 3 minutes, roughly 360 flips. The tool writes p50, p99 and max of both, and a proposed `delay_bound_s` = the larger max rounded up to 10 ms, with the profile fingerprint and whether it is approvable, to `data/hwday/<date>/colour_delay.json`.
   - The operator copies the value into `camera_owner.yaml` with `basis: measured` and `basis_doc` set to that day's record. That is a user decision, as for every measured value.
   - Pass: both maxima ≤ 0.25 s (design 2a), at least 95 % of changes seen, every frame covered, no mis-paired first sight, an approvable fingerprint. Otherwise video stays off. The tool exits 0 on a pass, 4 when measured but not passed, anything else when not measured.
9. **Unchanged.** The arbiter's judgement and `video_max_age_s`, the speed caps (`real_teleop_limits` already caps video by direct), the obstacle permit, and the MCU protocol.

## Dependency on (b)

(b) by 실차-인식 merges first (agreed 2026-12-07). (e) then adds design 1's registration gate to `CameraDisplay`. A risk carried from (b)'s review: an SDK call still running at the 8 s open deadline cannot be interrupted, and if it holds the GIL long it could delay control cycles. Video turns on only for a camera already open with a bound, so this does not widen in (e). The risk stays as (b) recorded it.

## Tests

| File | Covers |
|---|---|
| `tests/unit/tools/test_teleop_camera_gate.py` (new) | `tap` from another thread never waits. `tick` registers at most one frame per call and releases it only after registering. Ids increase within the session. The worker publishes only released frames, keeping the id and `stamp_ns`. Every published id is in the ledger. |
| `tests/unit/tools/test_teleop_video_mode.py` (new) | `video_on` is true only with a display, a bound with basis, matching `applies_to` and a bound of 0.25 s or less. The welcome and `ArbiterConfig.video_enabled` agree. With video off, a video command with a registered frame is refused `video_off` and does not drive. A video command on a fresh frame drives. An unknown frame, or one older than `0.5 − bound`, gives `stale_video` with the latch. The latch releases on a stand, then ARM is accepted with no other message. Design 4: a STOPPING whose `last_rx_seq` is a video-cut DRIVE in the same generation, with `COMMAND_TIMEOUT`, ends in the latch and not STOPPED, including when the arbiter took `stale_video` in the same tick. Another seq, reason or fault still ends in STOPPED. During the video-brake wait, a fault, ESTOP, stale link or timeout ends in STOPPED, and ARM is refused until a fresh DISARMED of the same generation. `ArbiterConfig()` keeps `video_enabled` True by default. |
| `console/web/test/gate_confirm.test.mjs` (new), run by `tests/unit/console/test_gate_video.py`; `console/web/test/final_review.test.mjs` updated | The gate has no confirmation state: a disarm after video use leaves sending allowed, and old stored keys are ignored and cleared. The existing final-review assertions on the old confirmation are rewritten to this. Video is selectable only with the capability and a frame drawn while visible. Hiding in video mode clears the frame id and blocks both modes. The block outlasts a state with `armed: false` that predates the hiding, and a DISARM refused `busy`. It lifts on the operator's ARM (lead 2026-12-07); inputs held through the loss stay out until each is let go (`inputs.test.mjs`, impl r3 P2-2). The vehicle's `display_off` ends the picture for that session only (impl r3 P2-3). A camera `display_off` event or an expired picture clears the frame id the same way. A source check: no `direct-confirm` in the page. |
| `tests/integration/test_teleop_bridge.py` (extended, r1 P2-4, r2 P2-3) | MCU model plus a fake 15 Hz source through the display, with an engineering test bound of 0.10 s. Armed in video mode, it drives. The source stops, and the times are set so the deadline of the frame the last accepted command echoed comes before that command's age (tick + 0.30 s). Commands stop and only lease echoes continue. By that frame's `acquired + 0.5 − bound` plus one tick, the truck is commanded to stop and disarmed `stale_video`. It stands, then ARM is accepted again. A second case with video off: video commands are refused and the truck does not move. |
| `tests/unit/tools/test_hwday_colour_delay.py` (new) | `colour_delay.py`'s analysis on synthetic changes and frames: 8-bit Gray encoding and decoding; the first of a run showing each number, a misread and unreadable frames never starting one; every frame's bound covering a frame late after the first sight, two misread frames before a change and 100 ppm of clock drift either way; a frame stamped outside `hardware_clock` having no device timestamp; a mis-paired first sight voiding the run; a frame 1.05 s late showing an older number never paired with a newer change; missed and unreadable numbers reported; p50, p99 and max; rounding; the profile fingerprint written. |
| After the hardware day and (b) | Jetson `--device pty` with the D435i and a measured bound: video mode drives. Stopping the stream or unplugging the camera disarms; covering the lens does not, because new black frames keep arriving. The page's hiding is checked by hiding the tab and collapsing the panel (lead). |

## Self-review

The criterion is: P1 or P2 only for points that change the truck's behaviour or a test verdict.

| Review | Point | Handling |
|---|---|---|
| Codex plan r1 P1 | The 0.15 s camera bound is unproven (`delay_bound_s` null), so a late frame could keep the truck moving up to 0.6 s after capture. | Design 2: video only with a bound that has a basis and matches the profile, used as the arbiter's bound. The bound is measured on the hardware day (design 8). |
| r1 P2-1 | A cycle-start drain does not order registration before a same-tick echo, and an unbounded drain could delay the tick. | Design 1: one slot, at most one registration per tick, published only after registration. |
| r1 P2-2 | An MCU STOPPING at the video deadline goes STOPPED, so one ARM cannot bring the truck back. | Design 4, refined by r2 P2-1. |
| r1 P2-3 | Video can be chosen and the last frame echoed while the camera view is hidden. | Design 6. |
| r1 P2-4 | The no-packet test's stop reason depends on which deadline comes first. | The integration test sets the times so the frame deadline comes first. |
| r1 P3 | Event index, record placement, count name. | Design 7. |
| r2 P1-1 | The arbiter ignores the welcome flag, so video commands pass in a session whose bound is not approved. | Design 2: one `video_on` sets both the welcome and `ArbiterConfig.video_enabled`; with it off, video commands are refused `video_off`. |
| r2 P1-2 | Switching to direct on hiding lets a direct command, which has no video deadline, drive before the disarm lands. | Design 6: hiding blocks both modes until a state shows the truck disarmed. |
| r2 P2-1 | The MCU expires on its own clock, so host time and the last DRIVE cannot attribute the stop. | Design 4: attributed by `last_rx_seq`, generation and `COMMAND_TIMEOUT`, in that tick. |
| r2 P2-2 | Measuring with global time on changes the operating fingerprint, and a bound just under 0.5 s leaves no time to drive. | Design 8: measured on the operating profile against screen flips. Design 2a: video only with a bound of 0.25 s or less. |
| r2 P2-3 | Covering the lens is no expiry test; the deadline should come from the echoed frame. | Tests: stream stop or unplug on hardware; the integration test uses the last accepted command's frame. |
| r3 P1-1 | A black and white flip lets a late frame pair with a newer flip of the same colour, making the bound too small. | Design 8: a 4-bit number per change, paired only with the same number, misses reported. |
| r3 P1-2 | A disarmed state made before the hiding, or a refused DISARM, can lift the block while an earlier ARM lands late. | Design 6: the block lifts only after a DISARM success and a later disarmed state not older than the page's ARMs. |
| r3 P2-1 | A False default in the shared `ArbiterConfig` makes Isaac advertise video and refuse it; old test assertions on the confirmation. | `video_enabled` defaults to True, set explicitly by the real bridge. `final_review.test.mjs` is updated. |
| r3 P2-2 | A fault during the braking wait of the new video path ends in a plain disarm instead of STOPPED. | Design 4: the video-brake wait checks link, generation, fault and time every tick, sends anything abnormal to STOPPED, and holds ARM until a fresh DISARMED. |
| r3 P2-3 | (b)'s camera drop never reaches the page, so the last picture and its frame id stay. | Design 6: the `display_off` event and the page's own picture expiry, handled like hiding (a withdrawn head was planned; both signals already existed once (b) merged). |
| Lead 2026-12-07 | The re-arm confirmation goes on every console; hardware-day row; console wording. | Design 5, design 8, and design 2's console note. |

The plan had three Codex rounds, within the 1–3 a PR gets. The r3 points above are handled in the plan without a fourth plan round. The implementation review (1–2 rounds) checks them in the code.

## Out of scope

The camera source and the colour or depth display themselves ((b), (d)), the survey map ((c)), the live SLAM pose ((f)), and changing `video_max_age_s`.
