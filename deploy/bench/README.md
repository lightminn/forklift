# Bench console as a service (Jetson)

> On the vehicle Jetson the bench console runs as the console hub's bench mode (`deploy/jetson/README.md`, "Console
> hub"; `console_mode.sh bench`, the page's mode bar following in plan PR-2); `forklift-bench-console.service` below is the standalone
> unit for a bench machine without the hub, and the hub's `console_mode.sh` disables it.

The bench console (`tools/bench_console.py`) is started by hand after every boot today. These two files make it
start by itself on the Jetson, on the real board, and come back after it exits:

- `bench_console_run.sh` waits for `/dev/forklift-mcu` (the board may come up after the Jetson, or be in DFU while it
  is flashed). It then runs the console from the tools folder in the foreground, writing to a fresh
  `~/bench_runs/gui_auto_YYYYMMDD_HHMMSS`.
- `forklift-bench-console.service` is a systemd `--user` unit. It runs the script with `Restart=always` (3 s apart),
  and SIGTERM is the console's own stop and cleanup.

The console listens on `127.0.0.1:8765` as before. Reach it from the laptop through the SSH tunnel kept up by
`bench_tunnel.sh` (below).

## Install (once, on the Jetson)

Prerequisites, already in place on the bench Jetson: the udev rule (`deploy/udev/README.md`), the account in the
serial group (`dialout`), and the console's Python environment (`~/forklift/.venv` by default, `BENCH_PY` otherwise).

The two files come from any checkout that has `deploy/bench/`. They need not match the tools folder: older tools
archives do not carry them. Copy them to the Jetson, and on the Jetson:

```bash
mkdir -p ~/.config/forklift-bench ~/.config/systemd/user
install -m 755 bench_console_run.sh ~/.config/forklift-bench/
install -m 644 forklift-bench-console.service ~/.config/systemd/user/
```

Then, in this order:

1. Stop a console started by hand: two on the same port or the same board refuse each other.
2. Enable lingering, so it starts at boot without anyone logging in. This is the one step that takes sudo, and it is
   done once:

   ```bash
   sudo loginctl enable-linger "$USER"
   ```

3. Enable the service and start it now:

   ```bash
   systemctl --user daemon-reload
   systemctl --user enable --now forklift-bench-console
   ```

4. Check it: `journalctl --user -u forklift-bench-console -n 20` shows the console's `{"t": "started", ...}` line.

## Settings

The defaults are the ones used on the bench so far. To change them, put `KEY=value` lines in
`~/.config/forklift-bench/env`. The file is read by bash, so keep it to plain assignments, and give paths in full
(`BENCH_RUNS` must be absolute):

| key | default |
|---|---|
| `BENCH_TOOLS` | `~/forklift-bench-console` |
| `BENCH_PY` | `~/forklift/.venv/bin/python` |
| `BENCH_DEVICE` | `/dev/forklift-mcu` |
| `BENCH_RUNS` | `~/bench_runs` |
| `BENCH_PORT` | `8765` |

## Day to day

| task | command |
|---|---|
| state and the last lines | `systemctl --user status forklift-bench-console` |
| the log | `journalctl --user -u forklift-bench-console -n 50` |
| after swapping the tools folder | `systemctl --user restart forklift-bench-console` |
| a run by `bringup.py` on the same board | `systemctl --user stop forklift-bench-console` first, `start` after |
| back to starting it by hand | `systemctl --user disable --now forklift-bench-console` |

The CLI and the console both take an exclusive lock on the board, so the CLI refuses while the service holds it.

**Flashing.** Stop the service before flashing, swap the tools folder after, then start it:

```bash
systemctl --user stop forklift-bench-console
# flash, then swap ~/forklift-bench-console for the new commit's tools
systemctl --user start forklift-bench-console
```

A running console does reopen the board after a DFU flash. But when the new image is another bench generation, it
holds the board's lock without being able to command it, and keeps other tools out until it is stopped.

A start that keeps failing (no tools folder, the port taken, an image the tools refuse) gives up after 10 tries in
2 minutes. `systemctl --user reset-failed forklift-bench-console` then `start` tries again.

## The laptop's tunnel (`bench_tunnel.sh`)

The script keeps `127.0.0.1:8765` on the laptop forwarded to the console on the Jetson. When the Jetson reboots or the
Wi-Fi drops, ssh exits and the loop opens it again every 3 s, so the page comes back with a reload.

```bash
BENCH_HOST=<the Jetson's ssh host> setsid deploy/bench/bench_tunnel.sh &   # detached, survives the terminal
deploy/bench/bench_tunnel.sh --stop                                       # stop the loop and its ssh
```

- **Login.** With a password login, export `SSHPASS` in the environment. The script then runs `sshpass -e`, so the
  password is never on a command line. Without `SSHPASS` it uses plain ssh (keys or an agent).
- **One loop at a time.** A lock under `~/.cache/forklift-bench/` refuses a second loop. A tunnel opened by hand on
  port 8765 makes every attempt fail with a forward failure, which shows in the log; close it first.
- **Log.** `~/.cache/forklift-bench/tunnel.log` gets a line when each ssh starts and ends, plus ssh's own errors.
- **Settings.** `BENCH_LOCAL_PORT`, `BENCH_REMOTE_PORT` (8765), `BENCH_RETRY_S` (3), `BENCH_TUNNEL_LOG`.
