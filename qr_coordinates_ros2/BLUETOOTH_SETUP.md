# Bluetooth link: ESP32 laser cross → Raspberry Pi 4B

The fine-alignment stage reads a 5-element laser cross on the **stationary
charging station** (an ESP32 streaming over **Bluetooth Classic / SPP**) and
closes the loop on the AGV's X/Y slides. This doc sets up that link on the Pi.

The ESP32 firmware is in `esp32/laser_cross/laser_cross.ino`. It advertises the
Bluetooth name **`LaserCross`** and sends NMEA-style frames (see the node's
docstring) at ~20 Hz.

> **Offline network note.** The AGV net / `rachub2` has no internet, so install
> all packages below on a machine WITH internet first (or when the Pi is on a
> networked connection), then move/dock. Nothing here needs internet at run time.

## 1. One-time: install packages (needs internet)

```bash
sudo apt update
sudo apt install -y python3-lgpio python3-serial bluez
```

- `python3-lgpio` — GPIO stepping (same as the camera stage).
- `python3-serial` — reads the Bluetooth serial port.
- `bluez` — the Linux Bluetooth stack + `bluetoothctl` / `rfcomm`.

The Pi 4B's Bluetooth is on the UART/SDIO bus, **not** USB, so `run.sh`'s
camera USB resets do not disturb it.

## 2. One-time: pair the ESP32

Power the ESP32 (it prints `Bluetooth up. Pair the Pi with: LaserCross` on its
USB serial). Then on the Pi:

```bash
bluetoothctl
# at the [bluetooth]# prompt:
power on
agent on
default-agent
scan on
# wait until a line shows "LaserCross" with its MAC, e.g.
#   [NEW] Device 38:18:2B:A7:8B:D8 LaserCross
scan off
pair 38:18:2B:A7:8B:D8
trust 38:18:2B:A7:8B:D8          # so it reconnects automatically on re-dock
quit
```

Replace `38:18:2B:A7:8B:D8` with YOUR board's MAC (the firmware prints its MAC
on the Arduino upload log; `scan on` also shows it).

If pairing asks for a PIN, the default for ESP32 SPP is usually `1234` or
`0000`; the classic `SerialBT.begin()` without `setPin` typically pairs with no
PIN ("Just Works").

## 3. Bind to a serial device (each boot)

SPP has to be bound to a `/dev/rfcomm*` node before it looks like a serial port:

```bash
sudo rfcomm bind 0 38:18:2B:A7:8B:D8 1
#            ^dev  ^MAC                ^SPP channel (1 is typical for ESP32)
ls -l /dev/rfcomm0     # should now exist
```

- `rfcomm bind` does NOT survive reboot. Options:
  - re-run it after each boot, or
  - make it automatic with the systemd unit in step 5.

Give your user access without sudo (once):

```bash
sudo usermod -aG dialout "$USER"   # then log out/in (or reboot)
```

## 4. Run the fine-alignment stage

Centre the slides first (power-on = origin, no end-stops), then:

```bash
ros2 launch qr_coordinates_ros2 laser_fine_align.launch.py
# or point at a different bound port / flip an axis:
ros2 launch qr_coordinates_ros2 laser_fine_align.launch.py \
    serial_port:=/dev/rfcomm0 invert_x:=true invert_y:=false
```

Expected stdout:

```
Laser fine-align: waiting for the cross on /dev/rfcomm0 ...
[link] opened /dev/rfcomm0 @ 115200
Cross acquired — closing the loop.
... (slides nudge toward centre) ...
fine alignment complete
Idle. Press Enter to return X and Y to origin (0,0) and end the program.
```

Press **Enter** (in the `run.sh` terminal) or:

```bash
ros2 topic pub --once /laser_fine_align_node/home std_msgs/msg/Empty "{}"
```

to send both slides home and exit. **Ctrl+C** is a hard stop (slides stay put).

Watch the live correction/lock over ROS 2:

```bash
ros2 topic echo /laser_fine_align_node/correction   # x,y step intent; z=1 locked
ros2 topic echo /laser_fine_align_node/locked
ros2 topic echo /laser_fine_align_node/status
```

## 5. Optional: auto-bind on boot (systemd)

So `/dev/rfcomm0` appears without manual steps after a reboot:

```bash
sudo tee /etc/systemd/system/rfcomm-lasercross.service >/dev/null <<'EOF'
[Unit]
Description=Bind ESP32 LaserCross (SPP) to /dev/rfcomm0
After=bluetooth.service
Requires=bluetooth.service

[Service]
Type=simple
# Replace the MAC with your board's.
ExecStart=/usr/bin/rfcomm bind 0 38:18:2B:A7:8B:D8 1
ExecStop=/usr/bin/rfcomm release 0
RemainAfterExit=yes
Restart=on-failure

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now rfcomm-lasercross.service
```

## 6. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `[link] waiting for /dev/rfcomm0 ...` forever | `rfcomm bind` not done, or ESP32 not powered/paired. Re-run step 3; check `bluetoothctl` shows it paired+trusted. |
| Opens then `dropped — reopening` repeatedly | ESP32 reset / out of range. The node auto-reopens; check power and distance (SPP range ~10 m line of sight). |
| `SIGNAL LOST — halting axes` | No valid frame within `signal_timeout_s` (0.3 s). This is the fail-safe: motors stop rather than step blind. Resumes when frames return. |
| Permission denied on `/dev/rfcomm0` | Not in `dialout` group — see step 3, then log out/in. |
| Axis moves AWAY from centre | Flip that axis: `invert_x:=...` / `invert_y:=...` (same as the camera stage). |
| Pairs but no data | Wrong SPP channel in `rfcomm bind` — try channel `1` (ESP32 default). Confirm the ESP32's USB monitor is printing `$LA,...` frames. |

## Notes

- The node reuses the **same** BCM stepper pins as `gpio_stepper_node`
  (X STEP 17 / DIR 27, Y STEP 22 / DIR 23) and the same 1600 steps/mm and
  ±70 mm travel clamp. Only ONE of the two stepper nodes should drive the pins
  at a time — run the camera coarse stage, let it finish, then run this.
- Each sensor frame triggers at most one small step burst per axis, then the
  node waits for the next frame: the loop is genuinely closed on the sensor,
  so it converges without open-loop overshoot.
