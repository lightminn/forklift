# deploy/jetson — the vehicle Jetson's boot services

The A2M12 scan service (`forklift-scan.service`, ④a Task 3 of `docs/plans/2026-12-03-real-full-pipeline.md`). The
field station (`forklift-station.service`) follows in ④b.

## What runs

`forklift-scan.service` (systemd `--user`) → `scan_service_run.sh` → `tools/scan_service.py` → `tools/ros2_dev.sh
scan-a2m12 <LiDAR> <scan_dir>` in the container `forklift-scan`, with one driver and two adapters:

| socket in `<scan_dir>` | adapter | used by |
|---|---|---|
| `scan.sock` | raw (call-start stamps) | the teleop bridge's floor permission (`--scan-socket`) |
| `scan_sdk.sock` | SDK (arrival stamps and this run's source facts) | survey records (`--survey-socket`) and the operating run (`--scan-socket`) |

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
- The Python environment with PyYAML (`~/forklift/.venv` by default).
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

Settings for the start script go in `~/.config/forklift-station/env` (`KEY=value`, read by bash): `SCAN_REPO`,
`SCAN_PY`. Machine facts stay in `station.yaml`; neither file is tracked.

## Power mode and clocks

No unit here. The clock-pinning boot unit `forklift-jetson-clocks.service` installed on 2026-11-22 is described in
`docs/validation/2026-11-24-arrival-day.md` (S1 section); the start check (④b) shows the current mode only.
