# One console with mode selection: the console hub (2026-12-10)

User request 2026-12-07 (relayed by the lead 2026-12-10). It has three parts:
1. Merge the three consoles into one, chosen by mode.
2. Run bench duty with protections on in the normal firmware.
3. Enter DFU by software so the STM is not pulled out on truck days, and flash remotely from the Jetson.

The lead asked for ① first, with its scale, a screen sketch and the PR split. ② and ③ touch firmware, so here they get an order only. Rules that stay:
- no new confirmation steps on the bench path;
- the console top shows the stop reason first.

## What exists (read from main, 2026-12-10)

**Web page.** There is already one page, `console/web` (`main.js`). It adapts from the backend's `welcome`:
- `bench.js` / `bench_dom.js` draw the bench screen only on a bench welcome;
- `realpanel*.js` draw the real autonomy panel;
- teleop is the normal page.

**Backends.** Three separate processes. Each opens `/dev/forklift-mcu` exclusively (executor lock), serves `console/web` on one port (default 8765), and closes with a DISARM on SIGTERM:
- `tools/teleop_bridge.py` (2129 lines) — the teleop console; systemd user unit `forklift-teleop-console.service`.
- `tools/bench_console.py` (2597 lines) — the bench console; unit `forklift-bench-console.service`.
- `tools/real_autonomy.py --run --client real` (1843 lines) — the operating autonomy console. No unit: started by hand with its config paths.

**Switching today.** `deploy/jetson/console_mode.sh teleop|bench` runs on the Jetson over ssh. It disables one unit and enables the other; the browser then reconnects.

## Proposal (①)

**A "console hub" process** (`tools/console_hub.py`) owns port 8765 and the mode. It is the only systemd unit, `forklift-console.service`.
- It serves `console/web` and reverse-proxies the page's WebSocket (control and media, binary frames, any path) to the active backend child on a loopback port (8770+). The Origin header passes through unchanged; the children keep their own origin checks.
- Mode change:
  - the hub sends SIGTERM to the active child (its own close DISARMs and releases the board) and waits for it to exit, up to 10 s, then SIGKILL;
  - it then waits until the device's executor lock is free;
  - it starts the new child.
  - The page sees a disconnect and the new backend's welcome, which it already handles.
- Mode values: `teleop` | `bench` | `operating` | `off`.
  - The default at boot comes from `~/.config/forklift-console/env` (`CONSOLE_MODE`), so a power-up keeps today's behaviour. `console_mode.sh` becomes a one-line setter of that default.
  - Each mode's arguments come from that env file. The current per-unit env files are merged into it: `forklift-teleop/env` and `forklift-bench/env`.
- A child that exits on its own is not restarted in a loop. The hub keeps its last stderr lines and exit code, and the page shows them as the stop reason at the top.
  - Exceptions: `teleop` and `bench` restart after 5 s as the units do today. `operating` never restarts by itself (an operating run's end is a result).
  - An `operating` start refused at assembly (its precondition list) is shown in that list's words.
- The hub's own small status is served at `/hub/status` (JSON: mode, child pid/state, last exit, switching) and set by `POST /hub/mode`. It is local and same-origin only, with the same origin-host rule as the children.

**Screen** (top of the page; the stop reason stays above everything):

```
┌───────────────────────────────────────────────────────────────────────┐
│ [정지 이유 / 고장 이유 줄 — 지금처럼 맨 위]                             │
├───────────────────────────────────────────────────────────────────────┤
│ 모드  ( 운용 )  [원격조종]  ( 벤치 )   · 원격조종 실행 중 12:03 부터    │
│        바꾸면 지금 모드는 차를 세우고(DISARM) 닫힌 뒤 새 모드가 켜집니다 │
├───────────────────────────────────────────────────────────────────────┤
│ … the existing page for the active backend (teleop / bench / real) …  │
└───────────────────────────────────────────────────────────────────────┘
while switching:  모드 바꾸는 중 · 원격조종 닫는 중(DISARM 확인) → 벤치 켜는 중
child ended:      벤치 콘솔이 종료됨 (exit 2): <last stderr line> · [다시 켜기]
```

- One press switches; there is no dialog (bench rule). The switch is itself a stop: the closing child DISARMs.
- **A failed switch (lead 2026-12-10).** If the old child does not release the board (its exit or the lock wait times out) or the new child fails to start (exits before it serves a welcome, or does not listen within its start limit):
  - the reason goes straight into the stop-reason row: the step that failed, the child's last stderr line and its exit code;
  - one button, "이전 모드로 되돌리기", starts the previous mode's child again through the same hand-over;
  - nobody has to ssh into the Jetson. If the board lock is still held by a process the hub did not start, the row names that pid and command.
- The mode bar is drawn only when `/hub/status` answers, so the page without a hub (mock vehicle, Isaac live, gateway) is unchanged.

**PR split:**
- PR-1, hub core + unit:
  - `console_hub.py`: proxy, child lifecycle, lock wait, status/mode API;
  - `deploy/jetson/forklift-console.service` + `console_run.sh`;
  - `console_mode.sh` turns into a default setter;
  - tests: proxy round trip with a fake child; a switch waits for exit and the lock; SIGKILL after the timeout; no restart loop for operating; origin refusal. ~600–800 lines with tests.
- PR-2, web mode bar:
  - `hub.js` + `hub_dom.js`, the `#hub-bar` under the stop-reason row;
  - switching / ended rows;
  - node tests. ~250 lines.
- PR-3, `operating` mode profile:
  - the env keys for `real_autonomy --run --client real` (config paths, device, imu, slam bridge);
  - the precondition refusal shown through the hub row;
  - an HIL-model check that the hub starts the operating child against the pty model and a switch DISARMs.
- Each PR passes HIL (`test_teleop_bridge`, `test_bench_console`, `test_real_run_operating*`) through the hub as well as directly.

## Codex round 1 (2 P1, 5 P2) — taken as follows

- **P1-1. An empty lock is no proof the truck stopped.** The hand-over waits for the closing child's own stop verdict, not just its exit:
  - teleop: the DISARM it asked was answered by a STATE;
  - bench: the brake/stop confirmation of `bench_session`;
  - operating: `real_final` closing `confirmed`.
  - Each child writes that verdict as one JSON line on a pipe the hub passes in (`--hub-fd N`); there is no extra tty open, because a probe open would toggle DTR.
  - Without a confirmed verdict, the top row says so ("이전 모드의 정지 확인 없음: <reason>"). The next child still starts, but only through its own start-from-stopped gate: DISARM first, then STATE `DISARMED`, before any motion is possible. That gate is the evidence.
  - Auto-restart and "이전 모드로 되돌리기" go through the same gate.
  - This follows the 12-05 rule (warn and go on, keep the stopping protections). The alternative, refusing to start until someone power-cycles, is noted for the lead.
- **Codex round 2 P1: one handover gate, the same in all three backends.** The backends' own start sequences differ:
  - teleop's DEGRADE arms from a non-stopping FAULT, and may skip the stop observation when the speed is unknown;
  - bench sends no start DISARM;
  - operating's immediate start DISARM would cut a firmware `STOPPING` brake short.
  - So their own starts are not the evidence. After a hand-over whose stop was not confirmed, the hub starts the next child with `--handover-unconfirmed`, and a shared helper (`forklift_core.live.handover_gate`) holds every motion permission until that connection has seen its own stop evidence:
    - STATE `DISARMED` (not `STOPPING`; while `STOPPING` no start DISARM is sent, so the brake runs to its end);
    - and wheel rates under the stand threshold for 0.5 s.
  - Until then teleop's DEGRADE exception, bench's `BENCH_ARM` and operating's ARM are all held. The screen opens at once; the stop-reason row says "이전 모드 정지 확인 대기 중 · n s".
  - This holds motion and never refuses the start (lead decision 2026-12-10 (1)). Auto-restart and "이전 모드로 되돌리기" use the same flag.
  - Teleop's closing JSON line is new: today `close()` reports the device release, not the closing DISARM's answer. PR-1 adds the answer check before the line is written.
- **Codex round 3 (1 P1, 2 P2): the gate's evidence and hooks.**
  - The gate runs on **every hub-started child**, confirmed hand-over or not: a `DISARMED` answer is not a stand, and teleop's closing evidence is only that answer. Its evidence is a continuous stand window of 0.5 s on the new connection:
    - the same MCU boot;
    - fresh `DISARMED` samples;
    - both wheel measurements valid: no encoder fault, re-baseline or stale-read flag; the firmware writes 0 on a re-baseline and the bench image can hold the last rate on a read failure, so the rate fields alone cannot be read as a stand;
    - wheel rates under the stand threshold.
  - A link loss, reboot, sample gap, sensor fault or motion restarts the window.
  - **No automatic start DISARM (or its retry) is sent until the new connection has a fresh `DISARMED` STATE.** The firmware rejects DRIVE in `STOPPING`/`DISARMED` and checks expiry before frames, so the old child's last DRIVE cannot act once `STOPPING` began; a DISARM sent off a stale `ARMED` reading could cut that brake. The operator's STOP keeps its existing path.
  - Hooks:
    - teleop: `TeleopBridge._arm_blocker()` before the DEGRADE exception; `_ping()` holds the automatic DISARM until the first `DISARMED`, then the existing DISARM exchange runs (its clock check needs it).
    - bench: `BenchConsole._on_state()` gathers samples while idle; checks before `_recover()`'s `BENCH_SET` and at `frame_allowed()`'s `BENCH_ARM`; the wait is not the 3 s start failure.
    - operating: `RealLoop.start_session()` and `AutoPermit`'s start/retry hold the automatic DISARM; the ARM waits in the `arm_due` branch (like the clock-rate hold, not in `_pre_arm_refusal()`, which `adopted()` would latch) and is re-checked right before it is sent.
- **P2-1. Origin.** The hub checks the browser's Origin against its own host/port list, and sends the loopback backend's own origin upstream (backends allow only their bound port). Proxied paths: `/api/v1/control`, `/api/v1/media` (the depth view opens a second media socket), `/api/v1/site_map/<id>.png`, and static files.
- **P2-2. Media under load.** Every client connection gets its own upstream connection. A media relay to a slow browser keeps a bounded buffer and drops older frames (the `wire.py` latest-only rule continued past the hop). A PR-1 HIL check compares the command arrival age and expiry, proxied against direct, with media flowing.
- **P2-3. Cleanup budgets.**
  - Per-mode stop limits, not 10 s: teleop 90 s (SLAM child + container, as its unit), operating 40 s+ (its SLAM budget), bench 15 s.
  - The hub waits for the child's whole process group and its containers to end, not only for the MCU lock (which can free first).
  - The scan service stays up. The SDK socket and the D435i belong to one child at a time.
- **P2-4. Who may switch.**
  - Only the session holding the lease may switch, or anyone when no lease is held.
  - Switches are serialized; a request carrying an older session epoch is refused.
  - Entering bench from the mode bar takes the free lease the way the bench panel does today; another tab's lease is shown, not taken.
  - None of this adds a dialog.
- **P2-5. Deployment and the operating profile.**
  - PR-1's install stops and disables both old units. The restart policy copies the units: 3 s, at most 10 per 120 s.
  - Before ②, a firmware image that does not suit the chosen mode (bench needs the bench image) is a switch failure with that reason.
  - PR-3 adds the operating profile: S10-A, site record, registry, bundle root, SDK socket, and a new `--out-dir` per run. Refusals and the final verdict are read from its stdout JSON / `real_final`, not stderr. The real CLI refuses a pty, so the hand-over is tested with the HIL injection children, and the real CLI's arguments are checked separately. The three-mode acceptance test belongs in PR-3.
- **P1-2. Order of ② and ③.** See the next section.

## Order for ② and ③ (firmware; not designed here)

- ② **Bench duty in the normal firmware with protections on.** Today bench duty needs the bench (diag) image. This needs a firmware mode or flag and the matching bench_console path. It comes after ①: it removes the reflash between bench and truck use, and the hub's bench mode then talks to the same image.
- ③ **Software DFU entry + Jetson remote flash.**
  - Conflict with an existing decision: the firmware design (`docs/design/2026-11-12-weact-h743-board-firmware.md` §8, lead 2026-12-08) says "소프트웨어 DFU 진입 명령은 만들지 않는다". The user's 12-08 decision is to flash assembled with `dfu-util` from the Jetson, entering ROM DFU by holding BOOT0 at power-on.
  - The residual risk is recorded as unproven: the ROM reconfigures PB10 against the AM26LV32 output and PA6 against IPROPI. A software entry adds the warm-reset path that did not enumerate on 12-08, cause unknown.
  - So ③ is split:
    - ③a: remote flash from the hub with BOOT0-at-power-on, which needs no firmware change and is already decided. Codex round 2 adds:
      - A maintenance state:
        - entered before the power-on: the child is stopped;
        - switch, auto-restart and revert are blocked until write → readback compare → `:leave` → the app's tty re-enumerating;
        - it is kept in a state file across a hub restart or a failed flash, shown in the stop-reason row with its reason.
      - Flash authority apart from the console lease. The write is bound to:
        - the one identified DFU device: exactly one `0483:df11`, and on the USB path set for this site (`dfu-util -p`). Two boards reported the same ROM serial on 11-24, so the serial is not identity;
        - and the approved image (its sha256 against the synced build-info).
      - Before maintenance ends, the app that comes back must show the board UID the site expects (its `/dev/forklift-mcu` name) and the flashed image's build identity.
      - Without the rule the hub and mode switching work as usual; only the flash button is disabled with the reason "DFU udev 규칙 미설치" (lead 2026-12-10).
      - The rule's install (`deploy/udev/` script + a check command) becomes one truck-day order-sheet row in the ③a PR, when the script exists. That day the lead runs it under the remote-sudo rule, or the user types it.
      - Device access by a udev rule for `0483:df11` instead of `sudo`. Installing that rule needs sudo once on the Jetson, as a deploy step.
    - ③b: software entry. It needs the lead/user to lift the 12-08 rule, after the warm-reset non-enumeration is reproduced and explained and the assembled pin conflict is checked.
  - Order: ① → ② → ③a → (decision) ③b.

## Open points for the reviewer

- Proxy vs a single in-process console with mode objects. My view: the proxy keeps three tested 2000-line programs as they are, while a rewrite into one process is weeks of work.
- Whether a mode switch while the truck moves should need the truck stopped first, or whether "the switch is a stop" is enough. The bench rule forbids confirmations; the lead's stop-reason rule asks the top line to say why it stopped.
- Media sockets: the children open more than one WebSocket. The proxy must forward every path and binary frames with the "latest only" media rule intact, and must not add buffering that breaks the teleop send-gap watch.

## Review record

- Plan review closed after Codex rounds 1–3 (lead 2026-12-10). Round 1: 2 P1, 5 P2. Round 2: 2 P1, 1 P2. Round 3: 1 P1, 2 P2. All taken.
- PR-1's code review is separate, 1–3 rounds.
- Lead decisions 2026-12-10:
  - an unconfirmed stop warns and starts the next mode, behind the handover gate, never refused;
  - ③b is not done now and is re-decided after order-sheet ②a (#894);
  - the order is ① → ② → ③a.

## 3. PR-1a: the hand-over gate and the closing verdict (implemented)

PR-1 is split. PR-1a puts the parts every backend needs into the three backends, behind flags the hub will pass. Without the flags nothing changes. PR-1b adds `tools/console_hub.py`, the unit and the migration.

**`forklift_core.live.handover_gate.HandoverGate`**
- `on_state(host_ns, state)` takes every STATE.
- `disarm_hold(now)` holds an automatic DISARM; `motion_hold(now)` holds any ARM. Each returns None or the reason.
- `view(now)` is the console's progress.
- Once open, the gate stays open.

**The stand window.** The window is a run of STATEs of one boot, each with the outputs off (DISARMED, FAULT or ESTOP), at most `SAMPLE_GAP_S` = 0.1 s apart in MCU time.
- FAULT counts because a part fault latches FAULT, a DISARM does not clear it, and a DEGRADE teleop may arm from it (Codex PR-1a r1 P2-1).
- With wheel readings: every readable wheel's count stays within `COUNT_TOL` = 2 of the window's first STATE for `STAND_S` = 0.5 s.
- One wheel with its own fault bit (stuck / polarity / jump) is left out from then on; the other wheel is still checked (r1 P1-1). The evidence `kind` is `one_wheel_still`.
- Without any readable wheel (both wheels' bits, or the shared `ENCODER_GAP`), the window needs `NO_WHEEL_STAND_S` = 3.0 s of outputs off instead (`outputs_off_only`).
- Any of these restarts the window: a reboot, a gap, another mode, wheel motion, or a disconnect (`lost()`).

**Change against Codex plan round 3 ("both wheel measurements valid").** A broken encoder must not lock teleop DEGRADE out after a hub switch (user 2026-12-04: a missing part only cuts that part). So a STATE without both wheel readings does not block the window; it lengthens it.
- The firmware's STOPPING turns itself DISARMED once the brake ends.
- 3 s with the outputs off shows that the previous console's command no longer acts. It does not show that the truck is still: with no wheel readable, a roll (a slope) is not seen. No path checks that today either, and the gate never lets a child arm where it could not without the hub (Codex r3 dropped this to P3).
- The stop-reason row shows the fallback, and the evidence's `kind` (`wheels_still` / `one_wheel_still` / `outputs_off_only`) goes into the record.

**Rate fields are not read; counts are.** A re-baseline writes a zero rate and the bench image can hold the last rate on a read failure. A read failure that holds the counts is a latched `ENCODER_GAP` (the fault flags are latched | live), which takes the longer window.

**The DISARM hold.** No automatic DISARM goes while the newest fresh STATE (0.2 s) is ARMED or STOPPING, or when there is no fresh STATE. FAULT / ESTOP / BOOT have their outputs off, so the DISARM that clears the latch may go. The operator's STOP keeps its own path in every backend.

Until the gate opens (the new child never armed), the hold covers every DISARM the new child would send by itself (Codex PR-1a r1 P1-2):
- **operating:** every `AutoPermit` DISARM (session, latch, retry, `link_reset`, anchor) goes through `_host_disarm`. A held one is noted `disarm_held_handover`, and the episode's retry sends it once the board left STOPPING. So a closing or a `loop_slow` emergency before the first ARM does not cut the closed console's brake.
  - A DISARM already queued is judged again at its write: `RealLoop`'s send gate keeps it at the queue head while the hold lasts (r2 P1-2).
  - The operator's own DISARM (`OPERATOR_DISARMS` = `console_disarm`) is never held, nor its episode's retries, nor its frame at the send gate (r2 P1).
- **teleop:** `Bridge.close` sends no DISARM then, and reports the hold as its `close_stop`.
- **bench:** sends no DISARM of its own outside a run.

**Hooks**

| Backend | Gate fed in | DISARM held | Motion held | Shown |
|---|---|---|---|---|
| teleop (`real_teleop.TeleopBridge`) | `add_sample` | `_ping` | `_arm_blocker`, before the DEGRADE part-fault exception | stop-reason row via `stop_why` (`handover:*` texts + `n/need s`) |
| bench (`tools/bench_console.py`) | `_on_state`; `lost` on a reopening | no automatic DISARM exists | `_recover` waits; its `phase_ns` is reset only while STATEs stay fresh, so the wait is not the 3 s start failure but a quiet link still fails after it (r1 P2-2); the wait is bounded at `NO_WHEEL_STAND_S` + `READY_WAIT_S` from its own start, refused `board_not_ready:<hold>` (r2 P2-2); `frame_allowed` refuses `BENCH_ARM` as a backstop | `handover_wait` / `handover_open` rows; `bench_state.handover` (drawn in PR-2) |
| operating (`RealLoop.set_handover`) | `_on_state` (record row `handover_open`) | `AutoPermit.start_session` waits; `tick` starts it when the hold ends; `cancel_session` drops a held start | the clock-rate ARM hold (`_arm_hold_reason`: the rate first, then `handover_unconfirmed`), same 90 s limit and work-clock rules | `real_status.handover` |

The gate never closes again, so the ARM needs no second check right before it is sent.

**Closing verdict (`--hub-fd N`).** `write_close_verdict` writes one JSON line on N: `{"t":"hub_close","mode","stop":"confirmed"|"unconfirmed","reason","detail"}`.
- **teleop:** `Bridge.close` keeps its five DISARM cycles. When hub-started it waits up to 1 s more for `disarm_answered`: the DISARM's seq acknowledged in `last_rx_seq`, the STATE fresh, and the mode DISARMED / FAULT / ESTOP (not STOPPING). A session with no control cycle reports `no_cycle`.
- **bench:** `hub_close_stop()` reports unconfirmed if the exit closed a run or clear unconfirmed, including a clear that timed out inside the shutdown loop (r1 P3-2). Otherwise it reads the newest fresh STATE, which must be DISARMED / FAULT / ESTOP.
- **operating:** confirmed only when `run.close` returns `confirmed`, on both the operating and the HIL path.

**Tests**
- `tests/unit/live/test_handover_gate.py`
- `tests/unit/tools/test_teleop_bridge_handover.py`
- the permit and loop hold cases in `test_real_autonomy_permit.py` and `test_real_loop_rate.py`
- HIL: `test_bench_console_hil.py::test_a_hub_started_console_starts_a_run_only_after_the_handover_stand`
- HIL: `test_real_run_hil.py::test_a_hub_started_run_arms_only_after_the_handover_stand_and_reports_its_closing_on_the_hub_fd`

**Code review, Codex round 1.** 2 P1 and 2 P2, all taken as written above (P1-1, P1-2, P2-1, P2-2). Of the two P3s, P3-2 is taken. P3-1 (teleop's verdict pairs the DISARM's seq without checking that the frame was written) is left: the next child gates anyway, so only the hub's warning is affected.

**Code review, Codex round 2.** Round 1's P2-1 and P3-2 judged fixed. Taken:
- P1 (new): the operator's console DISARM was held like an automatic one. It now bypasses the hold.
- P1-2 rest: a DISARM queued before the STOPPING arrived went out at its write. The send gate now judges it again.
- P2-2 rest: a link that keeps STATE but loses BENCH_STATE (or spaces STATEs past the gate's 0.1 s) held the bench wait open. The wait now has an upper bound.
- P2 (new): `Bridge.close` read `self.core` before the never-connected check; a close-only bridge has no core. Fixed with `getattr`.

Disputed: P1-1 for the both-wheels-unreadable case (3 s outputs off opens the gate while the wheels might roll on a slope). See round 3.

**Code review, Codex round 3** (the last). The both-wheels case was dropped to P3; the wording above is fixed. Two P1 remained and both are taken:
- The operator's DISARM after an automatic latch (`loop_slow`) was still held. `_emergency` in a latched permit now re-latches with an operator reason, which retries the DISARM as explicit.
- A half-written DISARM was let through the send gate. It is now refused too; the transport abandons it (poison), and the episode's retry asks again once the hold clears. Teleop dropped nothing it had queued: `Bridge.cycle` now drops queued DISARMs while the hold lasts and the gate is shut.

These last fixes are unit-tested (each test fails with its fix disabled) but not reviewed again; the round budget is spent.

## 4. PR-1b: the hub, its unit and the move off the per-console units (implemented)

**`tools/console_hub.py`.** One asyncio process on websockets (the backends' own library).
- **Children.** Each mode's backend is started by its existing start script (`teleop_console_run.sh`, `bench_console_run.sh`), in its own process group. The hub adds two settings, which win over the script's settings file:
  - `CONSOLE_HUB_PORT`: the loopback port the child serves on (8770);
  - `CONSOLE_HUB_ARGS`: `--handover-gate --hub-fd N`, the write end of a pipe for the PR-1a closing verdict.
  - The child's output goes to the hub's journal prefixed `[mode]`; the last 30 lines are kept for the stop-reason row.
- **Switch** (serialized, one at a time): SIGTERM to the child alone; wait for it and its process group up to the mode's stop limit (teleop 90 s, bench 15 s, operating 90 s since PR-3), then SIGKILL to the group; read the verdict; wait up to 10 s for the board's executor lock to be free; start the new child; wait until it answers an HTTP GET (60 s).
  - The lock is read from `/proc/locks` against the device node's `stat` (`executor_lock.path_holder`). The device is never opened, so DTR is not touched.
  - An unconfirmed stop (no verdict, a verdict saying unconfirmed, or a SIGKILL) is kept as `last_stop.warning` ("이전 모드의 정지 확인 없음: …"), and the next child starts; its hand-over gate holds motion.
  - A failed switch is kept as `failed` (step `lock` | `start` | `restart_limit`, reason, last lines, exit code, and the board's holder pid and command). `revert` starts the previous mode through the same steps.
  - A child that does not listen within 60 s is reported failed but left running: the start scripts wait for the board's port, and the reason row then shows that wait.
- **Restarts.** A child that ends by itself: teleop and bench start again after 3 s, at most 10 in 120 s (as the units); operating never.
- **Proxy.** Every HTTP GET goes to the child; the hub's own `console/web` is served while no child listens. Every WebSocket path is relayed, text and binary.
  - The browser's Origin must be `http://127.0.0.1:<port>` or `http://localhost:<port>` (plus `--origin-host`). Upstream it becomes the child's own loopback origin; a request without Origin (a tool) goes on to the child's rule.
  - The media relay keeps at most 4 frames for a slow browser and drops the oldest (each media message is a whole frame).
- **API.** `GET /hub/status` (JSON). The WebSocket `/hub/api` pushes the status on every change and takes `mode` / `revert` with `epoch` and `client_id`.
  - Change against the plan's `POST /hub/mode`: the websockets HTTP side takes GET only, and a WebSocket handshake always carries the Origin the check needs.
  - A request with an older epoch is refused (`stale_epoch`), and so is one while a switch runs (`switching`).
  - Lease rule (plan r1 P2-4): the hub reads the lease holder from the child's control messages to the page (`lease.holder` for teleop and operating, `lease.client_id` for bench). A switch needs that client id, or no lease held (`lease_held_by_another`).
- **Operating mode** has no start profile until PR-3. A switch to it is refused as `mode_not_configured:operating`.

**Change against the plan: settings files.** The plan merged the per-console settings files into the hub's. They stay apart instead: each start script keeps its own file and the hub replaces only the port and adds the gate arguments. That keeps the scripts' tested behaviour (record folders, rotation, the free-space floor, the device wait) and needs no migration of the files.

**Deployment.**
- `deploy/jetson/forklift-console.service`: `KillMode=mixed`, `TimeoutStopSec=100`, restart 3 s, 10 per 120 s.
- `deploy/jetson/console_run.sh`: `CONSOLE_MODE` / `CONSOLE_*` from `~/.config/forklift-console/env`; a `--child` for each installed start script.
- `console_mode.sh teleop|bench|off|status`:
  - installs the hub and both start scripts from the checkout;
  - stops and disables the two old units, and starts nothing if one does not stop;
  - writes `CONSOLE_MODE`, keeping the file's other lines;
  - enables the hub and restarts it.
  - The old unit files stay in the repository for a bench machine without the hub; they are no longer installed on the Jetson.
- The truck-day tools follow the unit:
  - `jetson_lead_morning.sh` (unit, the manual-console check, the console row waiting for the hub's port and its backend's);
  - `jetson_gpu_count.sh` (unit);
  - `jetson_morning.sh` (the hub's unit; a hub in bench mode is `bench_mode_holds_the_board`);
  - `a2m12_7a3.sh` (stops the hub too).
  - The three current field sheets now say `forklift-console`.
- The bench tools folder must be synced from a commit with the PR-1a arguments. An older one fails the bench start with its argument error in the reason row.

**Tests.**
- `tests/unit/tools/test_console_hub.py`, 10 tests against `fake_hub_child.py`:
  - proxy round trip (text, binary, page, status);
  - origin refusal and the rewrite;
  - verdict confirmed / unconfirmed;
  - SIGKILL at the stop limit;
  - a board held by another process, then revert;
  - an exit before listening;
  - not listening within the limit;
  - teleop restart and no operating restart;
  - epoch, lease and unconfigured mode;
  - the gate arguments.
- The deploy tests (`test_teleop_deploy_files.py`, `test_hwday_lead_morning.py`) are rewritten for the hub unit.

**Codex PR-1b round 1** (no P1; P2 below, all taken; P3 close code browser→backend left: the backends do not act on it):

| # | Finding | Change |
|---|---|---|
| P2-1 | A service stop during a switch let the switch start the next child after the stop | A switch ends with `closing` once the hub closes. `shutdown` takes the switch lock and stops whatever child is left, once. Lock wait and listen wait end early when closing |
| P2-2 | A child that ended by itself left its group (the SLAM bridge holding its lock) | Its group gets SIGTERM, the mode's stop limit, then SIGKILL, before any restart. Found with it: asyncio's `proc.wait()` returns only after every pipe closed, so a grandchild holding stdout hid the exit. Exits are now read from `returncode` |
| P2-3 | A child that listens after its start limit stayed refused (1013) | It is probed each second while it runs; once it answers it is the console and the failure is cleared |
| P2-4 | Another process on 8770 passed both the probe and the morning row 7 | The switch fails with step `port` if 8770 is not free. Row 7 needs the 8770 listener's parent to be the hub's main pid |
| P2-5 | A bench `lease: null` was ignored, leaving a stale holder | `state` / `bench_state` / `real_status` with `lease` null clear the holder. A stopped or exited child clears it too |
| P2-6 | The mode API trusted a client id anyone can read off `/hub/status` | A held lease needs its lease id: the hub reads it from the backend's ack, which goes only to the holder's connection, and never shows it in the status |
| P2-7 | An HTTP answer arriving in pieces was cut | The hub reads to the backend's close (Connection: close) |
| P2-8 | `proxy=None` breaks websockets 13–14 (allowed by pyproject) | Passed only from websockets 15 on |
| P2-9 | A console started by hand beside an active hub was not `manual` | Any `teleop_bridge.py` whose parent is not the hub's main pid is `manual` (lead morning, GPU count) |

The HIL through the hub (`tests/integration/test_console_hub_hil.py`): the real teleop bridge CLI on the model MCU as the hub's child.
- A page sends hello, takes the lease, enters TELEOP and arms, all through the proxy.
- A switch is refused from another page, and from the holder's client id without its lease id.
- The holder's switch stops the armed bridge with a confirmed verdict, and the record ends with its footer.

**Codex PR-1b round 2** (no P1; all P2 taken):

| # | Finding | Change |
|---|---|---|
| P2-1 | A stop during the port wait, or during the boot switch (the signal only set an event), still started a child | The signal handler calls `request_close()` at once. The port wait is followed by the same closing check |
| P2-2 | A manual switch could start a console while an exited child's group was still being ended | The self-exit handling runs under the switch lock. While the group ends, the status shows step `reaping`, a switch is `switching`, and `shutdown` waits |
| P2-3 | The holder stayed cached after the last page left (the backend takes the lease back; the hub hears nothing more) | When the last control relay closes, the holder is cleared |
| P2-4 | The holder and the lease id were updated apart (a window, and a late ack overwriting the holder's id) | Lease ids are kept per page, keyed by the client id of the hello on that relay. An ack makes its page the holder only while nobody holds the lease |
| P2-5 | Morning row 7 read the first listener of any address. Another HTTP server on 8770 could pass the hub's start probe | Row 7 reads the 127.0.0.1 listener. The hub accepts a listener only when its socket belongs to the child's process group (`/proc/net/tcp` inodes against the group's fds) |
| P2-6 | `close_code` / `close_reason` on the connection exist only from websockets 14.1 | The close code and reason are read from `up.protocol` |

**Codex PR-1b round 3** (no P1; four P2, all taken; the third round is the last per the 2026-12-07 rule, so these are checked by tests, not a fourth review):

| # | Finding | Change |
|---|---|---|
| P2-1 | A state made before a grant, arriving late on another page's relay, cleared the fresh holder | While the holder's page is connected, only states on its own relay change the holder (that relay is in order after its ack) |
| P2-2 | Stopping a child already dead sent SIGTERM only to it, so its group (the SLAM bridge) got no SIGTERM before the SIGKILL | A child already exited gets SIGTERM to its group |
| P2-3 | Without `/proc/net/tcp6` the ownership check gave up and passed any listener | Each table is read on its own; the check gives up only when neither can be read |
| P2-4 | Morning row 7 refused a backend bound to every address (`--host 0.0.0.0`) | Row 7 takes the same addresses as the console port check (127.0.0.1 or a wildcard) |

Also: the hub closes the pipes of every child it started when it stops (an exited child's transport no longer leaks into `-W error` runs).

## 5. PR-2: the web mode bar (implemented)

- `console/web/js/hub.js` (pure) and `hub_dom.js`. The page asks `GET /hub/status` once. Only if that is the hub's status does it draw the bar and open `/hub/api`, reopening it every 2 s when closed. A page without a hub is unchanged.
- **Mode bar** `#hub-bar`, under the stop-reason row:
  - the configured modes plus off, the current one pressed, one press each with no dialog;
  - the running line ("원격조종 실행 중 · 12:03 부터"), the switching line ("원격조종 닫는 중(정지 확인) → 벤치 켜는 중"), and the cleanup after an exit;
  - every button is disabled while a switch runs or another page holds the lease.
- **Top row** `#hub-why`, above `#why-banner`:
  - a failed switch: its step, reason, exit code, the board's holder and the last line;
  - a console that ended by itself: its exit and last line, with "다시 켜기";
  - an unconfirmed stop, as a waiting row;
  - its one button is "이전 모드로 되돌리기 (<mode>)" after a failed switch (`revert`), or "다시 켜기" after an exit or the restart limit (`mode` to the same mode).
- **Requests** carry the hub's `epoch`, the page's `client_id` and `request_id`, and the lease id only while this page holds it (`session.generations.lease_id`). A refusal is shown beside the bar in words. A failed step adds nothing there, because the top row already says it.
- **Tests:** `console/web/test/hub.test.mjs` (9), with `tests/unit/console/test_hub_bar.py` for Node and the wiring. A local run of the hub with the fake children showed the bar in off mode and the failure row after pressing 벤치.

**Codex PR-2 round 1** (no P1; six P2, all taken):

| # | Finding | Change |
|---|---|---|
| P2-1 | Pressing the running mode's button restarted its console (the hub stops the child even for the same mode) | The running mode's button is disabled while its console listens without a failure; the top row's "다시 켜기" restarts after an exit or a failure |
| P2-2 | A failed switch hid the unconfirmed stop of the same switch; a console that ended after its late-listen failure hid its exit | The failure row carries the stop warning and the later exit, offering "다시 켜기" when there is no previous mode |
| P2-3 | A reopened `/hub/api` could send the old screen's epoch before its first status (a restarted hub counts from 0) | Every control is held from the close until the new socket's first status |
| P2-4 | A bench entered from the bar did not take the free lease (the take runs only with the bench screen shown) | A bench switch this page asked opens the bench screen once mounted, the operator's own path to it |
| P2-5 | The page comes from the child while it listens; a bench tools copy from an older commit has no bar | The hub passes its own `--web-root` in `CONSOLE_HUB_ARGS` (both backends take it) |
| P2-6 | The operator could not tell a measured stand from outputs merely off | `bench_state.handover` is drawn beside the bar: what the gate waits for, or what it opened on (`outputs_off_only` in the waiting colour) |

**Codex PR-2 round 2** (no P1; four P2, all taken):

| # | Finding | Change |
|---|---|---|
| P2-1 | An earlier switch's open timer could open (and take the lease of) a bench another tab started | The open is tied to the epoch the switch left; any later switch cancels it |
| P2-2 | A bench that listened after its start limit lost the open | A start-limit failure whose console still runs keeps this page's intent until that console listens in the same epoch |
| P2-3 | A web root with a blank or a relative one could not reach the bench backend | The hub sends it resolved, in its own `CONSOLE_HUB_WEB_ROOT`; both start scripts pass it as one `--web-root` argument |
| P2-4 | A start failure showed an older run's exit | The exit record and the late-listen failure carry the child's pid; only the same pid is shown as "이후 종료" |

**Codex PR-2 round 3** (no P1; three P2, all taken; the last round per the 2026-12-07 rule, so these are checked by tests, not a fourth review):

| # | Finding | Change |
|---|---|---|
| P2-1 | A bench restarted by the hub in the same epoch inherited an earlier tab's late-start open | The late-start intent also carries the child's pid; another pid cancels it |
| P2-2 | A reopened `/hub/api` dropped the late-start intent | Kept across the reopen; the first status of the new socket checks epoch and pid |
| P2-3 | `console_run.sh` built the web root from `CONSOLE_REPO` before its `cd`, so a relative repo pointed twice into it | It passes `console/web` under the `cd`; the hub resolves it |


## 6. PR-3: the operating profile (implemented)

- `deploy/jetson/operating_console_run.sh` (installed by `console_mode.sh` to `~/.config/forklift-operating/`,
  registered by `console_run.sh` as `--child operating=...` when present): `real_autonomy.py --run --client real` on the
  current-site pointer's four paths (`site_pointer.read_pointer`, so the run's own step-3c check compares the same
  registered copies), a new `--out-dir` per start (named, not made: the run refuses one that exists), the scan
  service's `scan_sdk.sock`, `--imu-device d435i`, `--record-recognition` with the field sheet's 10 GiB floor, BLAS on
  one thread, the hub's port, flags and web root. No `--slam-bridge`: the run launches its own.
  `SLAM_BUNDLE_ROOT` falls back to the teleop console's env file (one site for both).
- Not a start mode: `console_mode.sh` and `console_run.sh` keep `teleop | bench | off`, so a power-up never begins a run.
  The hub already never restarts `operating`.
- **Refusals in the list's words.** The run prints its result as indented JSON, so the hub's last output line was `}`.
  Every printed result under `--hub-fd` now also writes a `hub_end` line on that fd (`handover_gate.write_end_reason`):
  the refusal list, else the end row's refusals, else its end reason. The start script writes the same line for its
  own refusals (no pointer, no bundle root). The hub keeps it as `failed.why` (a start that ended before listening:
  "operating 시작 거부: a · b") and `last_exit.why`; the page shows those words in place of the last line, and an
  operating run that ended with exit 0 in the wait tone ("운용 콘솔이 끝남").
- Tests: the script's argument list (stand-in Python) and its refusals on the hub's fd; the same list through the real
  CLI's own check (`main`, `run_real` stubbed); the hub's refusal and end rows (fake child `refuse_now`, `end_why`);
  page rows (node); and `tests/integration/test_console_hub_three_modes_hil.py`: one page through the hub, teleop armed
  → operating (lease through the hub, mission submitted, ARM after `handover_open`) → bench → off, the holder alone
  switching and each closing verdict read before the next start (teleop and operating confirmed). The operating child
  there is the HIL path (`hub_env_child.py`), since the real CLI refuses a pty.

**Codex PR-3 round 1** (no P1; six P2, all taken):

| # | Finding | Change |
|---|---|---|
| P2-1 | A pointer copied from another root sent the run to that root's registry and maps | The script refuses `pointer_paths` unless the pointer's `bundle_root` and `registry` resolve to the configured root and its `site_registry.yaml` (the teleop site map's rule) |
| P2-2 | The hub waited on `CONSOLE_DEVICE` while the run opened `OPERATING_DEVICE` | The hub passes `CONSOLE_HUB_DEVICE`; the operating script opens that board |
| P2-3 | A `--hub-fd` number that was not an inherited pipe could be a later open's (the board's) | `real_autonomy` keeps it only when it is a FIFO at start (`_hub_pipe`) |
| P2-4 | A long refusal list could fill the pipe the hub reads only after the exit | A `hub_end` line keeps 24 reasons of 200 characters (+ "n more"), under 6 KB |
| P2-5 | 45 s could cut the run's closing before its SLAM bridge's 40 s | Operating's stop limit is 90 s, as teleop's |
| P2-6 | A finished mission whose closing DISARM was unconfirmed showed only `mission_done` | The ended row adds the same run's `hub_close` "정지 확인 없음: reason" and drops the finished tone |

**Codex PR-3 round 2** (no P1; three r1 items not closed and one new P2, all taken; round 3 is the last):

| # | Finding | Change |
|---|---|---|
| r1 P2-1/2 | `OPERATING_EXTRA` came after the fixed arguments, so its `--device` / `--bundle-root` / `--registry` won | The extra arguments go first; argparse keeps the last, so the hub's board, the pointer's paths, the run folder and the hub's flags are final |
| r1 P2-3 | The closing verdict still wrote to the unchecked `args.hub_fd` | `main` replaces `args.hub_fd` with the checked fd: both hub writes use it |
| r1 P2-4 | The cap counted characters (Korean is three bytes each) | The line is bounded in bytes (3500, under one page); the last reasons give way to "+n more" |
| new | An operating end with no closing verdict (killed, fd lost) could read as finished | Without a verdict the ended row says "종료 판정 없음" and is never in the finished tone (exit 2 excepted: the run's refusals end before a motion session, though some after the board opened) |


**Codex PR-3 round 3** (no P1; three P2, all taken; the last round, so checked by tests, not a fourth review):

| # | Finding | Change |
|---|---|---|
| P2-1 | `OPERATING_EXTRA` could give the run its own LAN console, taking the lease past the hub's switch rule | The script refuses `--console-lan`, `--console-origin-host`, `--host`, `--port`, `--hub-fd`, `--handover-gate` and `--web-root` in it |
| P2-2 | `hub_close` was unbounded on the same pipe | Its reason keeps 300 characters and its detail 1000 bytes (else `{"truncated": true}`) |
| P2-3 | A console that ran and ended by itself left `last_stop` at an older mode's verdict, so a later switch lost the warning | A child that listened and then ended by itself sets `last_stop` from its own verdict (the switch's record shape) |

- ws1 27721 (b91997f1d): `test_launch_lines_mode` caught the script's launch line without a mode. The script now names it:
  `OPERATING_MODE=full` (default, `--full-transport`, the operating default) or `s10` (`--stop-at-lift`); a mode flag in
  `OPERATING_EXTRA` is refused.

## 7. ③a: flashing from the hub (BOOT0 at power-on)

Lead 2026-12-12: ③a before ② (`docs/plans/2026-12-12-normal-image-bench-duty.md`, paused; the order in "Order for ②
and ③" above is superseded). The user's 12-07 wish was not having to pull the STM to flash during a truck day. With ③a
the console flashes the bench image and back without removing it. No firmware change. The five-stop rule is untouched:
flashing happens only with no child running.

### 7.1 What exists and what is assumed

- The truck-day row ② flashes by hand on the Jetson: BOOT0 held at power-on → `dfu-util -D` → `-U` the same length,
  `cmp` → `:leave`. Assembled flashing is the user's 12-08 decision; the ROM's hold on PB10 / PA6 stays the recorded
  residual risk of that decision (agy 1), not something ③a changes.
- On the truck a power cycle also reboots the Jetson (DFU warm-reset record, 12-08), so the flow spans a hub restart.
- `deploy/udev/99-forklift-mcu.rules` names the app port `/dev/forklift-mcu` (the last one plugged when there are
  several). The ROM DFU device `0483:df11` gets no rule; today root runs `dfu-util`.
- Two boards reported the same ROM DFU serial on 11-24, so nothing identifies the board while it is in ROM DFU. The
  app's USB serial is the MCU UID. **Site rule (residual, Codex r1 P1-1):** during maintenance nobody swaps the board,
  the cable or the Jetson's USB port; the hub checks the UID before (app) and after (app), never during.
- The children already refuse a board whose image does not fit them (`build_policy.drive_refusal` refuses a
  commissioning build for teleop / operating; `mcu_host.bench_refusal` refuses a non-bench image), so pairing the mode
  with the flashed image stays the operator's choice without a new check (agy 2).

### 7.2 Images on the Jetson

`tools/hwday/firmware_push.sh <board build dir> <label>` (laptop):
- reads `.build_info` from `fw.elf` (`FW_IDENTITY link=<kind> cc=<toolchain>`, main.c) and refuses:
  - a dirty or unparseable describe;
  - `link` other than `usb`;
  - any identity other than `forklift-mcu normal OPEN … waiver=…` or `forklift-mcu commission OPEN … lim=lr1 bench16`;
  - an ELF whose LOAD segments are not one flash range starting at `0x08000000` inside 2 MB (`readelf -l`; agy 4);
- makes `fw.bin` with `objcopy -O binary` and checks its size against that range;
- writes `image.json` (`label`, `identity`, `sha256`, `size`, `elf_sha256`, `built_from`) and uploads both to a temporary
  folder, then renames it to `~/hwday/firmware/<label>/` (replacing a previous one whole). Nothing half-uploaded is
  listed.

The hub lists `~/hwday/firmware/*/image.json` where `fw.bin` has that size and sha256 and the identity passes the same
allow rule (re-checked on the Jetson: a hand-placed `image.json` gets no exception). Others show as "이미지 손상" or
"허용 안 되는 이미지". The list is read when the page asks for it, never on the hub's boot or status path.

### 7.3 Flash module (`src/forklift_core/live/firmware_flash.py`, ③a-1)

Pure functions plus one async runner, no hub types:
- `images(root)`, `allowed(identity)`;
- `udev_ready(rules_dir, groups)`: `None` when the rule file holds the repo's rule and the process's groups contain
  `dialout`; else the reason. A missing `dfu-util` gives `dfu-util 없음`;
- `usb_location(sysfs_dev)`: the device's controller (the `/sys/devices/…` path up to the root hub, e.g.
  `platform/3610000.usb`) and its port chain (`2.3`). The bus number is not part of it (it can change across a reboot;
  Codex r1 P1-2). `dfu_path(dev)`: the current `-p` value (`<bus>-<chain>`), taken when the flash starts;
- `app_boards()`: every forklift-mcu app tty (`0483:5740`, product `forklift-mcu *`) with its location, serial,
  product and whether the hub can read and write it;
- `dfu_devices()`: every `0483:df11` usb device with its location and `/dev/bus/usb` node;
- `flash(pinned, dev, attempt_dir)` (asyncio subprocesses, each step 120 s, killed on hub stop), all argv / exit /
  output recorded:
  1. `dfu-util -d 0483:df11,0483:df11 -p <path> -a 0 -s 0x08000000 -D fw.bin`;
  2. `-s 0x08000000:<size> -U readback.bin` → compare with the pinned bytes;
  3. `-s 0x08000000:4:leave -U leave.bin`, where exit 0 or 74 is accepted only because the next check decides.

  Before each step the DFU device is re-read: exactly one `0483:df11` in the system, at the same location and the same
  `/dev/bus/usb` node; else stop. Each attempt writes into a new `attempt_dir` (`dfu-util -U` does not overwrite).
- `app_back(location, serial, identity, wait_s=30)`: exactly one forklift-mcu app, at that location, with that serial,
  `product == identity`, readable and writable; else the reason.

### 7.4 Maintenance state in the hub (③a-2)

The state lives in `<state-dir>/maintenance/` (`--state-dir`, default `~/.local/state/forklift-hub`):
- `state.json`, written temp → `fsync` → rename → `fsync` of the folder;
- `fw.bin` (the pinned copy);
- the attempt folders.

The board's identity is `board.json` in the state dir:
- the site serial and USB location;
- set from the environment (`CONSOLE_HUB_BOARD_SERIAL`, `CONSOLE_HUB_BOARD_LOCATION`) when given, else from the last
  `done`;
- a mismatch with an app seen at entry refuses the entry.

| stage | entered by | hub does | leaves to |
|---|---|---|---|
| `waiting_dfu` | page "펌웨어 굽기" with an image (job id issued) | under the switch lock: checks the entry rules, pins `fw.bin` (sha256 again), stops the child as a switch does (same stop record and warning), waits for the board's lock to free | `writing` when exactly one `0483:df11` exists at the board's location; `cancelled` by the page while `write_started` is false |
| `writing` | the watcher, under the lock, after re-reading the stage (a cancel that won stops it) | sets `write_started = true` before step 1; runs steps 1-2 | `verified` (readback equal); `failed` |
| `verified` | readback equal | step 3, then `app_back` | `done`; `failed` |
| `failed` | any step | shows the reason and the step | `waiting_dfu` (page "다시 시도", any listed image, new pin and job id); `cancelled` only while `write_started` is false |
| `done` | `app_back` OK | writes `board.json`, keeps `state.json` as `done` | removed by the next mode switch (the hub stays `off` until the operator picks a mode, across restarts too) |

- **While `state.json` exists and is not `done`:**
  - refused with `maintenance`: switch, revert, the auto-restart (its own check, not only `switch()`) and the boot
    `--mode` (the state is read before it);
  - the stop-reason row shows the stage, the reason and what to do;
  - the watcher polls sysfs every 0.5 s (an async task, never blocking status or requests).
- **Hub restarted:**
  - `waiting_dfu` → `waiting_dfu`;
  - `writing` → `waiting_dfu` with `write_started` kept (no cancel; the flash is redone);
  - `verified` → `app_back` first, then `waiting_dfu` if the app does not come;
  - `failed` → `failed`;
  - an unreadable or empty `state.json` → `failed` (`state 파일 손상`), never a normal boot.
- **Entry needs all of:**
  - an allowed, listed image;
  - `udev_ready()`;
  - exactly one forklift-mcu app, whose serial and location match `board.json` when it exists, or, with no app,
    `board.json`;
  - the lease rule of a switch (the holder, or anybody when nobody holds it).

  Cancel and retry take a job id: a page holding an older job is refused (`stale_job`).
- **Escape:** `tools/console_hub.py --end-maintenance --why <text>` on the Jetson. It is for a board replaced on purpose
  or a deliberate stop: the record keeps why and the state, and `board.json` is dropped when the why says
  `replaced`. The page never ends a maintenance whose write started without a verified flash.
- **The page:**
  - the mode bar gets a "펌웨어" control: the image list from `GET /hub/firmware`, and 굽기. Disabled with the
    `udev_ready` reason, or with "보드 없음" when there is no app and no `board.json`;
  - in `waiting_dfu` the top row says "BOOT0 를 누른 채 전원을 껐다 켜세요 (Jetson 도 다시 켜집니다). 켜진 뒤 BOOT0
    를 떼세요" and offers 취소 (only while nothing is written);
  - in `failed`, the reason and 다시 시도.

### 7.5 udev rule and the order sheet

- `deploy/udev/99-forklift-dfu.rules`: `SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="0483",
  ATTR{idProduct}=="df11", MODE="0660", GROUP="dialout"`.
- `deploy/udev/install_dfu_rule.sh` installs, reloads and triggers it. It needs sudo: the lead runs it under the
  remote-sudo rule, or the user types it.
- `deploy/udev/check_dfu_rule.sh` prints:
  - the rule state;
  - the console service's groups (`/proc/<pid>/status`);
  - `dfu-util -V`;
  - with a board in DFU: the device node's mode and group, `dfu-util -l` (an empty list fails the check), and that
    list's path next to the sysfs name.
- The order sheet gets one row: install and check once, with a board in DFU, **before** the first hub flash. Row ②
  keeps its calibration-ID check (`0xbb39fbea`) after a hub flash.

### 7.6 Tests

- Module:
  - images: good, wrong size, wrong hash, disallowed identity, hand-placed json;
  - udev: rule present / absent, group present / absent;
  - a fake sysfs for `usb_location` across a bus renumbering, `app_boards`, `dfu_devices`;
  - `flash` with a fake runner: each step failing; two DFU devices; a device on another location; the device node
    changing between steps; a compare mismatch with no leave; a reused attempt folder never written;
  - `app_back`: wrong product, wrong serial, two apps, no access, timeout.
- Hub:
  - no maintenance: boot `--mode`, switch, revert and auto-restart unchanged; no rule, no `dfu-util` or an unreadable
    image folder only disable the control;
  - entry refusals;
  - every restart row of 7.4, with a corrupt state file;
  - cancel racing the write;
  - stale job;
  - the full flow with a fake sysfs and a fake `dfu-util` that creates the app after leave;
  - failed → retry, and the escape CLI.
- Page tests for the control and the top row.

### 7.7 PRs

- ③a-1: module, push tool, udev rule with its install and check scripts, the order-sheet row, tests.
- ③a-2: hub, page, escape CLI, tests.

### 7.8 Review of the design (round 1)

Reviewers: Codex (r1: 3 P1, 6 P2), agy Gemini 4 Neon (unwritten premises, 12).

| Finding | Change |
|---|---|
| Codex P1-1, agy 3: the recorded UID could be a wrong board's; a board swapped while powered off is flashed before the mismatch shows | Entry needs exactly one app matching `board.json` / the site env; the residual no-swap rule is written in 7.1 (the ROM shows no UID) |
| Codex P1-2, agy 6: bus number can change across a reboot; `-d` alone does not bind DFU mode; re-check before the write | Location = controller + port chain, `-p` computed at flash time; `-d 0483:df11,0483:df11`; exactly one device, same location and node before each step; path check on the Jetson before the first hub flash |
| Codex P1-3, agy 5: the bytes flashed are not bound to the bytes chosen | `fw.bin` pinned into the maintenance folder at entry with its sha256; push renames a finished folder; the hub re-checks the allow rule |
| Codex P2-1, agy 7, 10: restart erased write history; cancel after a failed write; durability | `write_started`, `verified` stage, restart table, fsync of file and folder, corrupt file → `failed` |
| Codex P2-2, agy 12: serialisation, every start path, authority, `off` after `done` across restart | switch lock, job id, auto-restart and boot checks, `done` kept until the next switch |
| Codex P2-3, agy 10: `-U` does not overwrite; 74 alone is no success; blocking subprocess | attempt folders, success only after readback and `app_back`, asyncio subprocess killed on stop |
| Codex P2-4, agy 4, 8: uart7 normal passes; flash range | `link=usb` from `.build_info`; one LOAD range at `0x08000000`; identity compared without `link=`/`cc=` |
| Codex P2-5, agy 11: rule file vs real access | group check of the process, check script with the device node, `ENV{DEVTYPE}` rule |
| Codex P2-6: no-flash regressions | first block of hub tests; image list off the boot / status path |
| agy 1: the board's outputs while in ROM DFU | the user's 12-08 decision with its recorded residual risk; unchanged by ③a |
| agy 9: BOOT0 release timing | the prompt says to release after power-on |
| agy 2: operator pairs mode and image | the children's existing image refusals (7.1) |
| Codex P3: order text | 7 says ③a supersedes the older order |

### 7.9 Review of the design (round 2) — these rules replace the ones above where they differ

Codex r2: 3 P1, 7 P2, and no new P1/P2 on the no-flash path.

- **Board registration (P1-1).** `board.json` is written only by `tools/console_hub.py --register-board`, a CLI on
  the Jetson run with the hub service stopped. It records the one forklift-mcu app present (serial + location).
  `--replace-board` overwrites it and keeps the old one in the record.
  - The site env pair (`CONSOLE_HUB_BOARD_SERIAL` + `CONSOLE_HUB_BOARD_LOCATION`) is an alternative to `board.json`.
    Only one of the two set, or a pair that disagrees with `board.json`, disables the flash control.
  - A new flash from the page needs `board.json` and exactly one running app matching it.
  - With no app, the only flash is a retry of an existing job. A bricked board with no job is flashed by hand (row ②).
  - A job's target (serial, location) is fixed when it is created.
  - No learning from a `done`.
- **Image bytes (P1-2, P2-5).** `.build_info` is merged into `.text` in the final ELF, so `fw.bin` itself contains
  `<identity> link=usb cc=…` (`g_build_info`). The push tool and the hub both take the identity from the bytes (the one
  `forklift-mcu …` string followed by ` link=`), not from the json alone. The hub, on the Jetson, also checks:
  - the json's identity equals the bytes' identity;
  - `link=usb`;
  - `allowed()`;
  - the size is at most 2 MB;
  - the vector table: the first word is a stack pointer in RAM, the second a Thumb reset address inside the image.

  The page's request carries the sha256 it showed; a different current sha256 is refused (`image_changed`). The
  pinned copy's sha256 is checked again before every `-D`. The push tool checks the ELF's LOAD rows with file bytes by
  their physical address (`.data` loads in flash, `.bss` has none), and must pass on both a real normal ELF and a real
  bench ELF.
- **Escape CLI (P1-3).** The hub holds an `flock` on `<state-dir>/hub.lock` while it runs. `--end-maintenance` (and
  `--register-board` / `--replace-board`) take that lock or refuse with "콘솔 서비스를 먼저 멈추세요". Ending a job
  whose flash was not verified leaves `state.json` as `ended` (with the why). Like `done`, this keeps the hub `off` and
  blocks the boot mode until the operator picks a mode on the page.
- **Persistence (P2-1).** `write_started` belongs to the job and is never reset by a retry. The job record, the pin
  and the new folder are fsynced (the parent folder too) before the BOOT0 prompt is shown. The prompt shows only after
  the child has stopped and the board's lock is free. The write task and a cancel both re-check the same job id and
  stage under the lock. In `verified`, an app that comes back with the wrong UID or product is `failed` with that
  reason, not a wait for DFU.
- **Boot after `done` / `ended` (P2-2).** The boot `--mode` is blocked in every stage, `done` and `ended` included.
  Only an explicit mode request from the page clears them.
- **dfu-util binding (P2-4).** `-d ,0483:df11` (ROM mode only), `-p <bus>-<chain>` and `-n <devnum>` from the same
  sysfs read as the step's check. `write_started` is set only after the hub has opened the device node read-write
  (cold boot: sysfs can show before udev sets the mode).
- **Re-push of a label (P2-6).** The upload goes to `.upload-<pid>`. The old label folder is moved to `.old-<pid>`,
  the new one renamed into place, then the old one removed. Dot folders are never listed. A request that names the
  label during the swap finds no image, or a different sha256, and is refused.
- **Not taken (P2-3):** binding the next console start to the verified UID's device path. The site rule is one board
  per truck: entry refuses two apps, and the teleop and bench scripts keep their device settings. A second board
  plugged in after `done` is outside that rule.
- **Not taken (P2-7):** a flash credential separate from the console's. Flash, retry and cancel follow the mode
  switch's rule: the lease holder, or any page when nobody holds it. Pages are limited by the hub's origin check (the
  Jetson itself and the configured LAN hosts). This is school-level: the console is the team's. The lead may overturn
  it.
- **P3:** the first-flash check records the root hub too (USB 2 vs USB 3 under one controller).

### 7.10 ③a-1 (implemented)

- `src/forklift_core/live/firmware_flash.py`: images, `check_bytes`, `pin`, `udev_ready`, the sysfs readers and
  `flash` / `app_back`.
- `tools/firmware_image.py` and `tools/hwday/firmware_push.sh`.
- `deploy/udev/99-forklift-dfu.rules` with its install and check scripts.
- Order-sheet row ②b.
- Tests: `tests/unit/live/test_firmware_flash.py`, `tests/unit/tools/test_firmware_image.py`.
- Checked on real ELFs: the waived normal image (bc0f97f8a0fe) and the bench image (bench16) make folders the hub lists
  as good; a locked diag image is refused.

### 7.11 ③a-2 (implemented)

What was built:
- `src/forklift_core/live/flash_state.py`: the job record, its store, `site_board`, `on_restart`.
- `tools/console_hub.py`:
  - `FlashConfig`, `--state-dir`, `--firmware-root`;
  - `GET /hub/firmware`;
  - the `flash` / `flash_retry` / `flash_cancel` requests;
  - the watcher;
  - `resume_flash` before the boot mode;
  - `hub.lock`;
  - `--register-board` / `--replace-board` / `--end-maintenance`.
- Page (`hub.js`, `hub_dom.js`): the 펌웨어 control and the job's top row.
- `console_run.sh` passes `--state-dir ~/.local/state/forklift-hub` unless `CONSOLE_STATE_DIR` is empty.
- Tests: `tests/unit/live/test_flash_state.py`, `tests/unit/tools/test_console_hub_flash.py`, the hub JS tests, and the
  deploy test.

Choices made while building it, beyond 7.4 and 7.9:
- **No `--state-dir`.** The hub has no flashing at all: `status.flash` is null, `/hub/firmware` answers
  `configured: false`, and switches behave as before.
- **A verified flash whose app has not come back** stays `verified`. The hub keeps waiting and shows "전원을 껐다
  켜세요 (BOOT0 없이)". A failed leave after an equal readback is the same case. The image is in flash; a plain power
  cycle starts it, and the hub then reaches `done`. Another UID or product coming back is `failed`.
- **Retry from the page** goes through the image list, so the shown sha256 is what the request carries. A cancel goes
  straight to the hub. The job's actions are held only by another page's lease or a closed socket.
- **A service stop during a dfu-util step** cancels the step; the process is killed. The stage on disk (`writing`)
  resumes as `waiting_dfu` with `write_started` kept.
- **`state.json` that does not read** becomes a `failed` job with `write_started`. No cancel is possible: a retry takes
  the site board as its target, or the escape CLI ends it.
