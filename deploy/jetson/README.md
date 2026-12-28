# deploy/jetson — the vehicle Jetson's boot services

The A2M12 scan service (`forklift-scan.service`, ④a Task 3 of `docs/plans/2026-12-03-real-full-pipeline.md`). The
field station (`forklift-station.service`) follows in ④b.

## What runs

`forklift-scan.service` (systemd `--user`) → `scan_service_run.sh` → `tools/scan_service.py` → `tools/ros2_dev.sh
scan-a2m12 <LiDAR> <scan_dir>` in the container `forklift-scan`, with one driver and two adapters:

| socket in `<scan_dir>` | adapter | used by |
|---|---|---|
| `scan.sock` | raw (call-start stamps) | the teleop bridge's floor permission (`--scan-socket`) |
| `scan_sdk.sock` | SDK (arrival stamps and this run's source facts) | survey records (`--survey-socket`), the operating run (`--scan-socket`) and the teleop console's live SLAM pose (`--sdk-socket`, default beside its `--scan-socket`) |

Host arguments are absolute paths (`<scan_dir>/scan.sock`, `<scan_dir>/scan_sdk.sock`). Only one receiver is bound
on each name at a time; its lock is `<socket>.lock` beside it (`forklift_core.sensors.scan_receiver`: taken before
the bind, held for the receiver's life, never removed). A receiver that is not running is not a fault: the adapter
drops and counts.

The wrapper waits for docker, the scan image and the LiDAR link (state `waiting:docker|image|device`), removes a
container and status files an earlier start left (again once docker answers), then watches the adapters' status files
`status_scan.sock.json` / `status_scan_sdk.sock.json` and exits — systemd starts it again 3 s later — when a file never
comes (30 s), names another run, is not rewritten for 5 s, or the raw driver stops sending for 5 s (a USB loss; the
next start maps the node the stable link names then). After the first file, a missed read is no progress, not a new
30 s. An SDK-only stop (or an SDK driver that never starts) is a `sdk_quality` warning, and frames failing their checks
(`filtering`) or drops still rising with nothing sent (`no_receiver` when nobody is bound — `ENOENT`/`ECONNREFUSED` — `send_stalled` for any other send error, a full queue among them) are shown, never restarted; each warning turning
on or off is a journal line. `<scan_dir>/service_status.json` holds the state, the run id, the warnings, why it last
exited and whether the container was left (`container_left`). The device goes into the container as the node the link
names (`readlink -f`, once: a by-path name holds colons docker's `--device` cannot take); udev is asked about that same node, and by-path is judged from the link's name.

## Install (once per Jetson)

Facts to check first, on the Jetson:

- The service account is in the `docker` and `dialout` groups (`id`; the arrival-day preparation once missed
  `dialout`).
- The repository is checked out at **one commit for every deployed file** (`~/forklift` by default): a receiver
  without the lock (an older checkout) beside one with it is not supported.
- The Python environment (`~/forklift/.venv` by default), made by `tools/hwday/jetson_setup.sh` from the extras
  `.[real,console,perf]`: numpy, PyYAML, websockets, Pillow and numba. **There is no scipy, OpenCV or matplotlib**;
  pyrealsense2 and CuPy come by scripts of their own. `PYTHONPATH=src .venv/bin/python
  tools/hwday/runtime_env_check.py` says whether the searches the truck waits for run on their fast form there, and
  compiles the kernels (again only for a source file whose time or size a sync changed). On a development computer
  `tests/unit/test_jetson_runtime_env.py` runs the truck's programs without the packages the Jetson lacks: a new
  import, or a slow form without it, fails there.
- The ARM64 scan image is loaded locally (`docker image inspect "$(python3 tools/scan_image.py configured --arch
  arm64)"`); the wrapper never pulls.
- The LiDAR's stable name: `udevadm info --query=property --name=/dev/ttyUSB0 | grep -E
  'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_PATH'`. With a serial, use its `/dev/serial/by-id/...` link; without
  one, or when two adapters share a serial, use `/dev/serial/by-path/...` (the run's `usb` fact then names the port:
  `vendor:product:path=<ID_PATH>`).

Then:

```bash
mkdir -p ~/.config/forklift-station ~/.config/systemd/user
cd ~/forklift/deploy/jetson
install -m 755 scan_service_run.sh ~/.config/forklift-station/
install -m 644 forklift-scan.service ~/.config/systemd/user/
cat > ~/.config/forklift-station/station.yaml <<'YAML'
lidar_device: /dev/serial/by-id/usb-Silicon_Labs_CP2102N_..._0001-if00-port0   # the link chosen above
# scan_dir: /run/user/1000/forklift   # default $XDG_RUNTIME_DIR/forklift
YAML
sudo loginctl enable-linger "$USER"          # once: start at boot without a login (as the bench console)
systemctl --user disable --now forklift-bench-console 2>/dev/null || true   # the bench service holds the board
systemctl --user daemon-reload
systemctl --user enable --now forklift-scan
```

Check: `cat $XDG_RUNTIME_DIR/forklift/service_status.json` says `running` with `seen: ["raw", "sdk"]`;
`journalctl --user -u forklift-scan -n 30` shows the launcher's `scan run <id>` line.

The service makes the socket folder with mode 0700, whatever the service's umask (0002 on the Jetson): the operating
run's SLAM launcher puts its socket there too and refuses a folder the group or others can write to
(`slam_launch:runtime_dir`). A folder that is there already loses only that write.

Settings for the start script go in `~/.config/forklift-station/env` (`KEY=value`, read by bash): `SCAN_REPO`,
`SCAN_PY`. Machine facts stay in `station.yaml`; neither file is tracked.

## Console hub

`forklift-console.service` (systemd `--user`) → `console_run.sh` → `tools/console_hub.py` from the checkout
(docs/plans/2026-12-10-console-hub.md). The hub owns 127.0.0.1:8765 (the bench tunnel reaches it the same way) and runs
one console at a time as its child on the loopback port 8770: the teleop console (`teleop_console_run.sh`, below), the
bench console (`deploy/bench/bench_console_run.sh`) or the operating run (`operating_console_run.sh`, below). The page's
mode bar (운용 · 원격조종 · 벤치 · 끔) switches between them; `console_mode.sh` below sets the mode a power-up starts in.
A switch stops the running console the way its own end does (DISARM, record footer), waits until the board is free and
starts the other; a console that does not let go or does not start is shown at the top of the page with its last lines,
with one button back to the previous mode. Every console the hub starts holds any motion until it has seen the truck
stand still on its own connection (the hand-over gate). `GET /hub/status` answers the hub's state as JSON.

The hub's address opens on the page of 2026-12-24 (`console/web/page.html`): 운전하기 in one press, STOP and the connection
always in the same place, everything for repair behind [정비]. The page before it, with the mode bar and every card named in
this file, is `/old` on the same address ([정비] → 예전 화면 열기). A console
served without the hub (Isaac live, the mock vehicle, a bridge by itself) opens on the old page; the new one is `/new`.

On the drive map (이동 모드) the hub also runs a pallet round (`tools/hub_round.py`): `round_start` with the pallet's and the
drop place's marks starts `tools/hwday/pallet_round.py start --ready` as its child -- forks to the floor, one roll of the wheels
back by some 5 to 12 cm if they have not counted since the console began (ahead 10 cm, then back 20 cm, while they still do
not), then the round -- and `pallet_cam.py` if no camera process
runs (ended with the round; 10 min later if the round stopped on the way). `status()["round"]` tells the stage, what is waited
for, why it stopped and which of start / next / stop apply; `round_next` goes on, `round_stop` ends it. The operator's STOP is
the bridge's as always. Output: `~/hwday_logs/*_round_*.out`.

One line sets the mode a power-up starts in (`CONSOLE_MODE` in `~/.config/forklift-console/env`) and restarts the hub;
it also installs the hub, its start script and the three consoles' start scripts from this checkout, and stops and disables
the two old per-console units (`forklift-teleop-console`, `forklift-bench-console`), which are no longer installed:

```bash
~/forklift/deploy/jetson/console_mode.sh teleop    # or: bench, off, install (the scripts and the unit files, nothing started), status
```

The hub's own settings (`~/.config/forklift-console/env`): `CONSOLE_MODE`, `CONSOLE_REPO`, `CONSOLE_PY`,
`CONSOLE_DEVICE`, `CONSOLE_PORT`, `CONSOLE_CHILD_PORT`, `CONSOLE_STATE_DIR`, `CONSOLE_FIRMWARE_ROOT`.

**Flashing from the page** (plan 7, ③a). The mode bar's 펌웨어 control flashes an image from `~/hwday/firmware`
(`tools/hwday/firmware_push.sh` puts it there) without taking the STM32 out: the hub closes the console, the page asks
for BOOT0 held at power-on (the Jetson restarts too), and the restarted hub writes, reads back, compares and waits for
the app with the registered board's UID and the image's identity. Once per site, before the first flash: the ROM DFU
rule (`deploy/udev/install_dfu_rule.sh`, checked with `check_dfu_rule.sh --dfu`) and the board record, with the service
stopped and the one board plugged in:

```bash
~/forklift/deploy/jetson/console_mode.sh teleop   # reinstalls console_run.sh (it passes --state-dir) and restarts
systemctl --user stop forklift-console
~/forklift/.venv/bin/python ~/forklift/tools/console_hub.py --state-dir ~/.local/state/forklift-hub --register-board
systemctl --user start forklift-console
```

While a flash job is open no console runs and a power-up does not start `CONSOLE_MODE`; after `done` a mode press on the
page goes back to normal. `--end-maintenance --why <text>` (service stopped) ends a job that cannot finish, and
`--replace-board` records a new board. `CONSOLE_STATE_DIR=` (empty) turns flashing off. Each console keeps its own settings file below; the hub only
replaces its port and adds `--handover-gate --hub-fd N`. The bench tools folder (`~/forklift-bench-console`) must be
synced from a commit that has those arguments (#898 or later), or the bench mode fails to start with the console's
argument error shown. `journalctl --user -u forklift-console -n 50` shows the hub and its console's lines (prefixed
`[teleop]` / `[bench]`); `systemctl --user stop forklift-console` stops the console the way a switch does. The field
sheets' `systemctl --user stop|start forklift-console` around a by-hand tool frees and retakes the board.

**Survey → map → drive** (docs/plans/2026-12-22-drive-to-spot.md D7): with `CONSOLE_BUNDLE_ROOT` (default
`$SLAM_BUNDLE_ROOT`) plus `CONSOLE_SURVEY_SITE_RECORD`, `CONSOLE_SURVEY_SOCKET` and `CONSOLE_SITE_LAYOUT` in
`~/.config/forklift-console/env`, the mode bar gets [조사 모드] (a survey name; the teleop console with `--survey`), the
survey card's [지도 만들기] after a clean [조사 끝] (the hub stops the console and runs `tools/real_survey_build.py all`
in the background, judged by its report), [이 지도로 이동 모드] (the hub writes `drive_map.json` under the root, bound to
that report, and starts the teleop console with `--drive-map`) and [이동 모드] on the drive map already there.
[조사 모드] with **자동 탐사** ticked starts the same survey bridge with `--survey-explore --start-explorer`: the bridge
starts the explorer (`tools/live_console_probe.py --scenario explore --explore-handoff`, the field sheet's arguments) as
its own child and ends it with the mode, so no second terminal is needed. [조사 시작] waits until the explorer is
attached (a minute at most, then the survey goes on by hand); M1–M3 are driven by hand as before, then [자동 탐사]. The
survey card says how far it is and why it ended; its report is `teleop_explore.json` beside the session's record. The
teleop start script takes the variant's arguments from `CONSOLE_HUB_TELEOP_ARGS` (one JSON list). The operating
registry and `current_site.json` are not touched. The real truck's goto final approach still waits on the obstacle
layer's 4b check (`inside_free_observed`), as the operating loop does.

A survey asked for with `finish` (`{"kind": "survey", "name", "explore": true, "finish": true, "title"}`) needs no page to its
end: the bridge (`--survey-finish`) ends the record 2 s after the explorer came back and gave the lease up, and the hub builds
the map of the record that ended, a hand-driven one too, once nobody holds the lease. A survey that was stopped waits for a
person. The hub's state lists every map there is to drive on (`survey.maps`: folder, build, report hash, title, picture), each
picture is `GET /hub/map/<map id>.png`, `drive_map` takes any of them, and `{"t": "map_title", "folder", "title"}` names one
(kept in `map_titles.json` under the bundle root, `tools/hub_maps.py`).

### Operating run (the hub's 운용 mode)

`operating_console_run.sh` → `tools/real_autonomy.py --run --client real --full-transport` (`OPERATING_MODE=s10`:
`--stop-at-lift`): one operating run per start, on the site the
survey registration made current (`$SLAM_BUNDLE_ROOT/current_site.json`: its S10-A, site record, registry and bundle
root), into a new `~/hwday/operating/run_<date>_<pid>/`, with the run's own SLAM bridge, the scan service's
`scan_sdk.sock`, the D435i and `--record-recognition` (left out below 10 GiB free). It is chosen on the mode bar only,
never as a start mode, and the hub does not start it again when it ends: the run's end is its result, and the top row
shows it (or the run's refusal list, in its own words) with "다시 켜기" for the next run.

Settings go in `~/.config/forklift-operating/env`: `OPERATING_REPO`, `OPERATING_PY`, `OPERATING_DEVICE`,
`OPERATING_RUNS`, `SLAM_BUNDLE_ROOT` (else the teleop console's, from `~/.config/forklift-teleop/env`),
`OPERATING_SCAN_SOCKET`, `OPERATING_MODE` (`full` | `s10`), `OPERATING_IMU` (`d435i` | `none`), `OPERATING_RECORD_RECOGNITION` (`auto` | `on` | `off`) and
`OPERATING_EXTRA`. BLAS runs on one thread unless `OPENBLAS_NUM_THREADS` / `OMP_NUM_THREADS` say otherwise.

### Teleop console (the hub's teleop mode)

`teleop_console_run.sh` → `tools/teleop_bridge.py`. It waits for the board's port, records each start into its own
`~/teleop_runs/teleop_<date>_<pid>/teleop.jsonl`, binds `$XDG_RUNTIME_DIR/forklift/scan.sock` for the scan service's
raw scans, and serves the console to the hub. No start statement is passed or needed: the console shows what to look at
before driving, and an open recovery record is warned about and shown, not refused (docs/design/2026-11-12-teleop-bridge.md 7).

Settings go in `~/.config/forklift-teleop/env` (`KEY=value`, read by bash): `TELEOP_REPO`, `TELEOP_PY`,
`TELEOP_DEVICE`, `TELEOP_RUNS`, `TELEOP_PORT`, `TELEOP_SCAN_SOCKET` (`none`: no lidar), `TELEOP_EXTRA` (more bridge
arguments, e.g. `--no-degrade`), `TELEOP_ROTATE_S` (default 8 h) and `TELEOP_MIN_FREE_GB` (default 20). A record
grows about 70 KB/s even idle: after `TELEOP_ROTATE_S` a recording session closes at the first moment the truck is not
armed (never mid-drive; DISARM, footer) and the next one starts with a new record, and below the free-space floor a session starts without a record, or a running one pauses its record (checked once a
second; a `record_paused` row, a journal warning and a console note; the session goes on). Nothing is deleted;
old `teleop_*` folders are cleared by hand. Lingering (`sudo loginctl enable-linger "$USER"`, above) is what starts the
hub at boot.

On the registered operating site (`$SLAM_BUNDLE_ROOT`, a measured LiDAR mount and timing, a record) the console also
shows the truck's live SLAM pose on the survey map (docs/plans/2026-12-07-teleop-console-site-map.md, f-2): it binds
`scan_sdk.sock` and runs `tools/real_slam_bridge.py` as a child (the bridge container; its output in the session's
`teleop.slam_bridge/`, its stderr in `teleop.slam_bridge.stderr`). Keep the truck still for a second after the map appears, while
the SLAM row says it is finding its position. The stop disarms first, then closes the bridge container, so the hub
gives the teleop console up to 90 s before SIGKILL (and its unit 100 s).

## Power mode and clocks

No unit here. The clock-pinning boot unit `forklift-jetson-clocks.service` installed on 2026-11-22 is described in
`docs/validation/2026-11-24-arrival-day.md` (S1 section); the start check (④b) shows the current mode only.
