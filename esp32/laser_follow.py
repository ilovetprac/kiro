#!/usr/bin/env python3
"""
laser_follow.py
---------------
STANDALONE center-seeking fine alignment for the AGV charger (no ROS).

Reads the 5-element laser cross on the stationary charging station (the ESP32
"LaserCross", over Bluetooth SPP on /dev/rfcomm0) and drives the AGV's X/Y
stepper slides so the laser spot ends up CENTERED on the cross's centre diode.

Behaviour
=========
  * CENTER-SEEKING: the beam is the target. Shine the laser on the cross and the
    slides move so the spot is driven toward the centre element (C):
        beam on LEFT   -> move so the spot goes RIGHT toward centre
        beam on RIGHT  -> move so the spot goes LEFT  toward centre
        beam on UP/DOWN-> move so the spot goes DOWN/UP toward centre
  * STOPS AT CENTER: when C is lit and no outer element is (the lock), the
    slides STOP and HOLD. It does not jog past centre or hunt.
  * ENTER returns both axes to the power-on origin (0,0) and exits the program.
  * Ctrl+C is a hard stop (slides stay where they are).
  * SIGNAL-LOSS SAFETY: if Bluetooth frames stop arriving (link drop / ESP32
    off), the motors HALT rather than step blind; they resume when frames
    return.

This is a bench/standalone tool. It drives the SAME stepper pins and settings
as the ROS nodes (gpio_stepper_node / laser_fine_align_node): X STEP 17/DIR 27,
Y STEP 22/DIR 23, 1600 steps/mm, +/-70 mm travel from the power-on centre.
Run ONLY one of these at a time (they share the GPIO pins).

Safety
======
  * Centre the slides before starting (power-on = origin; no end-stops).
  * For the FIRST test, keep the 24 V motor supply OFF so you can watch the
    printed directions without motion. Power it once the directions look right.

Usage
=====
    python3 laser_follow.py
    python3 laser_follow.py --invert-x false           # flip X if it runs away
    python3 laser_follow.py --step-mm 1                 # finer 1 mm nudges
    python3 laser_follow.py --port /dev/rfcomm0 --lit 1500

Defaults: 2 mm per nudge; invert_y=True so hitting the TOP sensor drives DOWN.

Install:  sudo apt install -y python3-lgpio python3-serial
"""

import argparse
import select
import sys
import termios
import time
import tty

try:
    import lgpio
except ImportError:
    lgpio = None

try:
    import serial  # pyserial
except ImportError:
    serial = None


# ---------- frame parsing (matches the ESP32 firmware) ----------
def xor_checksum(body: str) -> int:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs & 0xFF


def parse_frame(line: str):
    """Parse '$LA,seq,ms,mx,my,lock,U,D,L,R,C*hh'. Return dict or None."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, cs_hex = line[1:].partition("*")
    if len(cs_hex) < 2:
        return None
    try:
        if xor_checksum(body) != int(cs_hex[:2], 16):
            return None
    except ValueError:
        return None
    p = body.split(",")
    if len(p) != 11 or p[0] != "LA":
        return None
    try:
        return {
            "seq": int(p[1]), "mx": p[3], "my": p[4],
            "lock": int(p[5]) == 1,
            "U": int(p[6]), "D": int(p[7]), "L": int(p[8]),
            "R": int(p[9]), "C": int(p[10]),
        }
    except ValueError:
        return None


class Stepper:
    """Two STEP/DIR axes via lgpio, with a +/- travel clamp from origin."""

    def __init__(self, xs, xd, ys, yd, steps_per_mm, max_travel_mm,
                 step_sps, invert_x, invert_y):
        self.xs, self.xd, self.ys, self.yd = xs, xd, ys, yd
        self.step_sps = step_sps
        self.invert_x, self.invert_y = invert_x, invert_y
        self.limit = int(max_travel_mm * steps_per_mm)
        self.pos_x = 0
        self.pos_y = 0
        self.h = None
        if lgpio is None:
            print("lgpio not installed: sudo apt install python3-lgpio",
                  flush=True)
            return
        self.h = lgpio.gpiochip_open(0)
        for p in (xs, xd, ys, yd):
            lgpio.gpio_claim_output(self.h, p, 0)

    def _pulse(self, step_pin, n):
        if self.h is None or n <= 0:
            return
        half = max(0.00005, 1.0 / (2.0 * self.step_sps))
        for _ in range(n):
            lgpio.gpio_write(self.h, step_pin, 1)
            time.sleep(half)
            lgpio.gpio_write(self.h, step_pin, 0)
            time.sleep(half)

    def nudge(self, axis, beam_dir, n):
        """Move the BEAM a burst of n steps in beam_dir toward centre.
        beam_dir: x 'L'/'R', y 'U'/'D'. Returns +1/-1 applied, 0 if clamped."""
        if self.h is None:
            return 0
        if axis == "x":
            step_pin, dir_pin, invert, pos = self.xs, self.xd, self.invert_x, self.pos_x
            positive = (beam_dir == "R")
        else:
            step_pin, dir_pin, invert, pos = self.ys, self.yd, self.invert_y, self.pos_y
            positive = (beam_dir == "U")
        if invert:
            positive = not positive
        if positive and pos + n > self.limit:
            n = max(0, self.limit - pos)
        if (not positive) and pos - n < -self.limit:
            n = max(0, pos + self.limit)
        if n == 0:
            return 0
        lgpio.gpio_write(self.h, dir_pin, 1 if positive else 0)
        self._pulse(step_pin, n)
        if axis == "x":
            self.pos_x += n if positive else -n
        else:
            self.pos_y += n if positive else -n
        return 1 if positive else -1

    def toward_origin(self, axis, n):
        """Step one axis a burst toward 0. Return True if still off origin."""
        if self.h is None:
            return False
        if axis == "x":
            step_pin, dir_pin, pos = self.xs, self.xd, self.pos_x
        else:
            step_pin, dir_pin, pos = self.ys, self.yd, self.pos_y
        if pos == 0:
            return False
        n = min(n, abs(pos))
        positive = pos < 0
        lgpio.gpio_write(self.h, dir_pin, 1 if positive else 0)
        self._pulse(step_pin, n)
        if axis == "x":
            self.pos_x += n if positive else -n
        else:
            self.pos_y += n if positive else -n
        return True

    def close(self):
        if self.h is not None:
            for p in (self.xs, self.xd, self.ys, self.yd):
                try:
                    lgpio.gpio_write(self.h, p, 0)
                except Exception:  # noqa: BLE001
                    pass
            try:
                lgpio.gpiochip_close(self.h)
            except Exception:  # noqa: BLE001
                pass


def enter_pressed():
    """Non-blocking: True if Enter is waiting on stdin (raw mode set in main)."""
    if not sys.stdin.isatty():
        return False
    r, _, _ = select.select([sys.stdin], [], [], 0)
    if r:
        ch = sys.stdin.read(1)
        return ch in ("\r", "\n")
    return False


def _str2bool(v):
    return str(v).lower() in ("1", "true", "yes", "y", "on")


def main():
    ap = argparse.ArgumentParser(description="Standalone center-seeking laser "
                                             "fine alignment (no ROS).")
    ap.add_argument("--port", default="/dev/rfcomm0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--lit", type=int, default=1500,
                    help="per-element 'is lit' threshold (match firmware)")
    ap.add_argument("--steps-per-mm", type=float, default=1600.0)
    ap.add_argument("--step-mm", type=float, default=2.0,
                    help="mm moved per nudge (default 2 mm)")
    ap.add_argument("--step-sps", type=int, default=1600)
    ap.add_argument("--max-travel-mm", type=float, default=70.0)
    ap.add_argument("--invert-x", type=_str2bool, default=True)
    # invert_y=True: when the beam hits the TOP sensor (U), drive DOWN.
    ap.add_argument("--invert-y", type=_str2bool, default=True)
    ap.add_argument("--signal-timeout", type=float, default=0.3)
    ap.add_argument("--lock-frames", type=int, default=5,
                    help="consecutive lock frames before declaring centered")
    args = ap.parse_args()

    if serial is None:
        print("pyserial not installed: sudo apt install python3-serial",
              flush=True)
        return

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        print(f"Cannot open {args.port}: {exc}", flush=True)
        print("Is 'rfcomm bind' done and the ESP32 paired? See "
              "BLUETOOTH_SETUP.md.", flush=True)
        return

    step = Stepper(17, 27, 22, 23, args.steps_per_mm, args.max_travel_mm,
                   args.step_sps, args.invert_x, args.invert_y)

    # Steps per nudge = step-mm * steps-per-mm (2 mm * 1600 = 3200 by default).
    burst = max(1, int(round(args.step_mm * args.steps_per_mm)))

    print(f"Laser follow (center-seeking, {args.step_mm:g} mm/step). "
          "Shine the laser on the cross.", flush=True)
    print("  Slides stop + hold when CENTERED.", flush=True)
    print("  Press ENTER to return to origin (0,0) and exit. Ctrl+C = hard stop.",
          flush=True)

    # Put the terminal in cbreak so Enter is read without blocking the loop.
    old_term = None
    if sys.stdin.isatty():
        old_term = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    state = "FOLLOW"          # FOLLOW -> (centered hold) ; HOMING on Enter
    last_frame_mono = 0.0
    last_seq = None
    lock_run = 0
    lost = False
    centered_announced = False
    buf = b""

    try:
        while True:
            # ----- Enter -> home then exit -----
            if enter_pressed():
                state = "HOMING"
                print("Returning to origin (0,0)...", flush=True)

            if state == "HOMING":
                mx = step.toward_origin("x", burst)
                my = step.toward_origin("y", burst)
                if not mx and not my:
                    print("Back at origin (0,0). Exiting.", flush=True)
                    break
                continue

            # ----- read whatever Bluetooth bytes are available -----
            try:
                chunk = ser.read(128)
            except Exception:  # noqa: BLE001
                chunk = b""
            if chunk:
                buf += chunk
            frame = None
            while b"\n" in buf:
                raw, _, buf = buf.partition(b"\n")
                fr = parse_frame(raw.decode("ascii", errors="ignore"))
                if fr is not None:
                    frame = fr          # keep only the newest valid frame
            if frame is not None:
                last_frame_mono = time.monotonic()

            # ----- signal-loss watchdog -----
            age = time.monotonic() - last_frame_mono
            if last_frame_mono == 0.0 or age > args.signal_timeout:
                if not lost:
                    lost = True
                    print("SIGNAL LOST - halting (no fresh cross data).",
                          flush=True)
                time.sleep(0.02)
                continue
            if lost:
                lost = False
                print("Signal restored - following.", flush=True)

            if frame is None:
                time.sleep(0.005)
                continue

            # ----- centered? stop and hold -----
            if frame["lock"]:
                lock_run += 1
                if lock_run >= args.lock_frames and not centered_announced:
                    print("CENTERED - holding. Press ENTER to home + exit.",
                          flush=True)
                    centered_announced = True
                # Hold: no motion while centered.
                continue
            else:
                lock_run = 0
                centered_announced = False

            # ----- center-seek: one nudge per NEW frame -----
            is_new = (last_seq is None or frame["seq"] != last_seq)
            last_seq = frame["seq"]
            if not is_new:
                continue

            # Only move on a real beam; ignore when nothing is lit.
            lit = max(frame["U"], frame["D"], frame["L"], frame["R"],
                      frame["C"])
            if lit < args.lit:
                continue

            moved = ""
            if frame["mx"] in ("L", "R"):
                if step.nudge("x", frame["mx"], burst):
                    moved += f" X->{frame['mx']}"
            if frame["my"] in ("U", "D"):
                if step.nudge("y", frame["my"], burst):
                    moved += f" Y->{frame['my']}"
            if moved:
                print("move" + moved, flush=True)

    except KeyboardInterrupt:
        print("\nCtrl+C - hard stop (slides stay put).", flush=True)
    finally:
        if old_term is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_term)
        step.close()
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
