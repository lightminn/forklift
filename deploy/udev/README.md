# udev rule for the MCU link (USB CDC)

`99-forklift-mcu.rules` matches the firmware's USB identity (ST VCP `0483:5740`, product string starting with
`forklift-mcu `). It does three things:

- tells ModemManager to leave the port alone (`ID_MM_DEVICE_IGNORE=1`) — its AT probes would otherwise reach the
  MCU's frame decoder (they are thrown away by the CRC, but they cost the link);
- names the port `/dev/forklift-mcu` (and `/dev/forklift-mcu-<serial>`, the MCU's UID, when several are plugged in);
- keeps USB autosuspend off for the board (`power/control=on`): a suspend makes the firmware drop its transmit ring,
  which the teleop bridge's link check reads as an MCU silence (`docs/design/2026-11-15-d5-link-gap-mcu-time.md`
  4.10);
- keeps it group-readable and writable (`MODE=0660`) without naming a group, so the distribution's own serial
  group stays: `dialout` on Ubuntu and Jetson (JetPack), `uucp` on Arch (a `GROUP` the system lacks is ignored with
  an error, 2026-11-12 on the Arch laptop).

The rule is a host-side premise of the firmware's link design (`docs/design/2026-11-12-weact-h743-board-firmware.md`
section 5). The other two live in `tools/real_mcu_link.py`: DTR is never lowered after the open, and every opening
writes the poison `0x01 x 96 + 0x00` right before its first frame (a listener that sends no frame writes nothing;
`docs/design/2026-11-19-real-safety-wiring.md` 8.1). Every tool that opens the device also takes an exclusive `flock`
on it: one executor per board.

## Install (laptop and Jetson; needs sudo — run it yourself)

From the repository root:

```bash
sudo install -m 644 deploy/udev/99-forklift-mcu.rules /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger --subsystem-match=tty --subsystem-match=usb
```

Your user must be in the serial group: `dialout` on Ubuntu/Jetson, `uucp` on Arch (`groups`; else
`sudo usermod -aG <group> $USER` and log in again). `stat -c %G /dev/ttyACM0` shows the port's group.

## Check (with the MCU plugged in)

```bash
ls -l /dev/forklift-mcu                       # a link to /dev/ttyACM<n>
udevadm info -q property /dev/forklift-mcu | grep -E 'ID_MM_DEVICE_IGNORE|ID_MODEL|ID_SERIAL_SHORT'
# ID_MM_DEVICE_IGNORE=1 must be listed
cat "/sys$(udevadm info -q path /dev/forklift-mcu | sed 's,/[^/]*:[^/]*/tty/.*,,')/power/control"   # on
```

## Undo

```bash
sudo rm /etc/udev/rules.d/99-forklift-mcu.rules
sudo udevadm control --reload
sudo udevadm trigger --subsystem-match=tty --subsystem-match=usb
# the port keeps power/control=on until it is unplugged; to give it back to the kernel's default now:
echo auto | sudo tee "/sys$(udevadm info -q path /dev/forklift-mcu | sed 's,/[^/]*:[^/]*/tty/.*,,')/power/control"
```

ModemManager then probes the port again on the next plug-in (it sends AT strings the MCU's decoder throws away).

Then the tools take `--device /dev/forklift-mcu` (USB CDC ignores `--baud`; the UART7 alternative uses its adapter's
path with `--baud 460800`). With more than one board plugged in, `/dev/forklift-mcu` points at whichever came last: use
`/dev/forklift-mcu-<serial>`. On a USB-UART adapter the adapter's own DTR/RTS pins really move when the port opens
(the link raises them); the UART7 wiring is TX/RX/GND only, so they must stay unconnected.

## When the link goes silent

There is no automatic USB reset (lead decision 2026-11-12): if the MCU's USB stack stops, the truck stops by command
expiry and the teleop bridge's console says so (session row: no STATE — cycle the main power). After the power cycle,
check `reset_cause` in the first STATE (`tools/bringup.py record`).

## ROM DFU rule (console hub flashing)

`99-forklift-dfu.rules` gives the service account (in `dialout`) the STM32H743's ROM DFU device (`0483:df11`, entered by
holding BOOT0 at power-on), so the console hub flashes with `dfu-util` without root
(`docs/plans/2026-12-10-console-hub.md` 7). Only the USB device node is matched; the ROM has no tty.

```bash
sudo bash deploy/udev/install_dfu_rule.sh   # install, reload, trigger (root)
bash deploy/udev/check_dfu_rule.sh --dfu    # as the service account, a board held in DFU (without --dfu: no device checks)
```

The check exits 0 only when the rule is installed as in the repository, `forklift-console` runs in `dialout`,
`dfu-util` is installed and, with a board in DFU, its node is readable and writable and `dfu-util` sees exactly one
device. It prints the sysfs name next to `dfu-util`'s `path=`: the hub builds `-p` from sysfs, so they must agree.
Undo: `sudo rm /etc/udev/rules.d/99-forklift-dfu.rules && sudo udevadm control --reload`.
