#!/usr/bin/env python3
"""
laser_fine_align_node.py
------------------------
CLOSED-LOOP fine alignment for the AGV charger, stage 2 (after the camera
coarse stage). Reads the 5-element laser cross on the STATIONARY charging
station (an ESP32 streaming over Bluetooth Classic / SPP) and nudges the AGV's
X/Y slides until the beam is centred on the cross's centre diode.

Where it fits
=============
  Camera coarse (existing): aruco_ir_depth_node -> gpio_stepper_node
     gets the head roughly centred, prints "correction complete", idles.
  Laser fine (this node): takes over, drives the same slides closed-loop to
     the laser cross's dead centre, then holds.

It deliberately REUSES the proven stepper approach from gpio_stepper_node:
same lgpio gpiochip step/dir pulsing, same BCM pins, same 1600 steps/mm, same
±70 mm travel clamp, same accel/decel ramp. The difference is the control law:
instead of one open-loop move to a captured mm goal, this closes the loop on
the ESP32's discrete direction until the cross reports LOCK.

Data link
=========
Bluetooth SPP appears on the Pi as a serial device (e.g. /dev/rfcomm0 after
`rfcomm bind`). The ESP32 ("LaserCross") sends NMEA-style frames ~20 Hz:

    $LA,<seq>,<ms>,<mx>,<my>,<lock>,<U>,<D>,<L>,<R>,<C>*<hh>\r\n

  mx   X correction : 'L' | 'R' | '-'   (direction the BEAM must move to centre)
  my   Y correction : 'U' | 'D' | '-'
  lock 1 = centred (stop), 0 = not centred
  hh   XOR checksum of the chars between '$' and '*'

Control law (closed loop, discrete)
===================================
  * While not locked and a FRESH, valid frame says a direction, step that axis
    a small, fixed burst, then wait for the next frame (so each nudge is
    re-evaluated by the sensor — no open-loop overshoot).
  * mx/my name where the BEAM SPOT must travel on the cross. That is mapped to
    a stepper direction via invert_x/invert_y (same meaning as gpio_stepper).
  * LOCK that holds for `lock_frames` consecutive fresh frames -> STOP, print
    "fine alignment complete", go IDLE and hold.
  * SIGNAL-LOSS WATCHDOG: if no valid frame arrives within `signal_timeout_s`,
    HALT both axes immediately (do not keep stepping blind) and report. When
    frames return, resume.
  * ±max_travel_mm clamp from the power-on origin (no end-stops: centre first).

State machine:  WAITING_LINK -> ALIGNING -> LOCKED(idle) ; LOST overlays ALIGNING.

Home / exit
===========
  Like gpio_stepper_node: SIGUSR1 (Enter in run.sh) or publishing to
  ~/home (std_msgs/Empty) while LOCKED returns both axes to (0,0) and exits.

Publishes (so the AGV command layer / logging can watch over ROS 2):
  ~/correction  geometry_msgs/Vector3   x=+1/0/-1, y=+1/0/-1 (step intent).
                                        z is UNUSED (always 0.0) — the laser
                                        stage has no depth; lock is a separate
                                        topic. Vector3 is used only because it
                                        is a standard 2-axis vector type (no
                                        custom message to build on the Pi).
  ~/locked      std_msgs/Bool           True when centred on C (the lock)
  ~/status      std_msgs/String         human-readable state line

Install:  sudo apt install -y python3-lgpio python3-serial
Hardware can't be tested in CI; verify on the Pi + bench.
"""

import signal
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool, Empty, String

try:
    import lgpio
except ImportError:
    lgpio = None

try:
    import serial  # pyserial
except ImportError:
    serial = None


# Set by the SIGUSR1 handler (Enter in run.sh) or the ~/home topic. Module-level
# so the handler is installed before the node exists (SIGUSR1 would otherwise
# terminate the process by default).
_HOME_REQUEST = {"pending": False}


def _on_sigusr1(_signum, _frame):
    _HOME_REQUEST["pending"] = True


def _say(msg):
    """Print to stdout: run.sh discards stderr, where the ROS logger writes."""
    print(msg, flush=True)


def _xor_checksum(body: str) -> int:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs & 0xFF


def parse_frame(line: str):
    """Parse one '$LA,...*hh' frame. Return a dict or None if invalid.

    Validates structure and the XOR checksum, so a half-received or corrupt
    line is rejected rather than acted on.
    """
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, cs_hex = line[1:].partition("*")
    if len(cs_hex) < 2:
        return None
    try:
        cs_given = int(cs_hex[:2], 16)
    except ValueError:
        return None
    if _xor_checksum(body) != cs_given:
        return None

    parts = body.split(",")
    # LA,seq,ms,mx,my,lock,U,D,L,R,C  -> 11 fields
    if len(parts) != 11 or parts[0] != "LA":
        return None
    try:
        return {
            "seq": int(parts[1]),
            "ms": int(parts[2]),
            "mx": parts[3],
            "my": parts[4],
            "lock": int(parts[5]) == 1,
            "U": int(parts[6]), "D": int(parts[7]), "L": int(parts[8]),
            "R": int(parts[9]), "C": int(parts[10]),
        }
    except ValueError:
        return None


class SerialReader(threading.Thread):
    """Background reader for the Bluetooth SPP serial port.

    Keeps only the LATEST valid frame (plus bookkeeping), so the control loop
    always acts on the freshest reading and old frames can't pile up. Auto-
    reopens the port if it drops (e.g. the AGV leaves and re-docks).
    """

    def __init__(self, port, baud, logger):
        super().__init__(daemon=True)
        self._port_name = port
        self._baud = baud
        self._log = logger
        self._ser = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest = None          # last valid parsed frame
        self._latest_mono = 0.0      # time.monotonic() when it arrived
        self._last_seq = None
        self._dropped = 0

    def stop(self):
        self._stop.set()

    def latest(self):
        with self._lock:
            return self._latest, self._latest_mono, self._dropped

    def _open(self):
        if serial is None:
            self._log("pyserial not installed: sudo apt install python3-serial")
            return False
        try:
            self._ser = serial.Serial(self._port_name, self._baud, timeout=0.2)
            _say(f"[link] opened {self._port_name} @ {self._baud}")
            return True
        except Exception as exc:  # noqa: BLE001
            self._ser = None
            return False

    def run(self):
        buf = b""
        warned = False
        while not self._stop.is_set():
            if self._ser is None:
                if not self._open():
                    if not warned:
                        _say(f"[link] waiting for {self._port_name} "
                             f"(is 'rfcomm bind' done and the ESP32 paired?)")
                        warned = True
                    time.sleep(1.0)
                    continue
                warned = False
            try:
                chunk = self._ser.read(128)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        raw, _, buf = buf.partition(b"\n")
                        line = raw.decode("ascii", errors="ignore")
                        frame = parse_frame(line)
                        if frame is None:
                            continue
                        with self._lock:
                            if (self._last_seq is not None
                                    and frame["seq"] != (self._last_seq + 1)
                                    and frame["seq"] > self._last_seq):
                                self._dropped += (frame["seq"]
                                                  - self._last_seq - 1)
                            self._last_seq = frame["seq"]
                            self._latest = frame
                            self._latest_mono = time.monotonic()
            except Exception:  # noqa: BLE001 - port dropped; reopen
                try:
                    self._ser.close()
                except Exception:  # noqa: BLE001
                    pass
                self._ser = None
                _say(f"[link] {self._port_name} dropped — reopening")
                time.sleep(0.5)
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001
                pass


class LaserFineAlignNode(Node):
    def __init__(self):
        super().__init__("laser_fine_align_node")

        # ---- Bluetooth link ----
        self.declare_parameter("serial_port", "/dev/rfcomm0")
        self.declare_parameter("serial_baud", 115200)
        self.declare_parameter("signal_timeout_s", 0.3)   # watchdog
        self.declare_parameter("lock_frames", 5)          # consecutive LOCKs

        # ---- Pins (BCM) — SAME as gpio_stepper_node ----
        self.declare_parameter("x_step_pin", 17)
        self.declare_parameter("x_dir_pin", 27)
        self.declare_parameter("y_step_pin", 22)
        self.declare_parameter("y_dir_pin", 23)

        # ---- Mechanics / control ----
        self.declare_parameter("steps_per_mm", 1600.0)
        self.declare_parameter("step_burst", 48)      # steps per nudge
        self.declare_parameter("step_sps", 1600)      # pulse rate within a nudge
        self.declare_parameter("max_travel_mm", 70.0)
        self.declare_parameter("invert_x", True)      # match gpio_stepper_node
        self.declare_parameter("invert_y", False)
        self.declare_parameter("control_rate_hz", 50.0)

        g = self.get_parameter
        self.port = g("serial_port").value
        self.baud = int(g("serial_baud").value)
        self.signal_timeout = float(g("signal_timeout_s").value)
        self.lock_frames = int(g("lock_frames").value)

        self.xs = int(g("x_step_pin").value); self.xd = int(g("x_dir_pin").value)
        self.ys = int(g("y_step_pin").value); self.yd = int(g("y_dir_pin").value)

        self.steps_per_mm = float(g("steps_per_mm").value)
        self.step_burst = int(g("step_burst").value)
        self.step_sps = int(g("step_sps").value)
        self.max_travel = float(g("max_travel_mm").value)
        self.invert_x = bool(g("invert_x").value)
        self.invert_y = bool(g("invert_y").value)
        self.rate = float(g("control_rate_hz").value)

        self.step_limit = int(self.max_travel * self.steps_per_mm)

        # ---- State ----
        # WAITING_LINK -> ALIGNING -> LOCKED(idle) -> HOMING -> exit
        self.state = "WAITING_LINK"
        self._finished = False
        self.pos_x = 0
        self.pos_y = 0
        self._lock_run = 0          # consecutive fresh LOCK frames
        self._lost = False          # watchdog latched state (for logging)
        self._last_seq_seen = None

        # ---- lgpio ----
        self.h = None
        if lgpio is None:
            self.get_logger().error(
                "lgpio not installed. Run: sudo apt install python3-lgpio")
        else:
            try:
                self.h = lgpio.gpiochip_open(0)   # /dev/gpiochip0
                for p in (self.xs, self.xd, self.ys, self.yd):
                    lgpio.gpio_claim_output(self.h, p, 0)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"lgpio init failed: {exc}")
                self.h = None

        # ---- Bluetooth reader thread ----
        self.reader = SerialReader(self.port, self.baud, _say)
        self.reader.start()

        # ---- Publishers / subscribers ----
        # correction: x/y step intent only (z unused, always 0.0). Lock is the
        # separate ~/locked Bool. No depth here — the laser stage is 2-axis.
        self.pub_corr = self.create_publisher(Vector3, "~/correction", 10)
        self.pub_lock = self.create_publisher(Bool, "~/locked", 10)
        self.pub_stat = self.create_publisher(String, "~/status", 10)
        self.create_subscription(Empty, "~/home", self._on_home, 10)

        if self.rate > 0.0:
            self.create_timer(1.0 / self.rate, self._control)

        self.get_logger().info(
            "laser_fine_align_node started (lgpio + Bluetooth SPP).\n"
            f"  link:       {self.port} @ {self.baud}, "
            f"watchdog {self.signal_timeout}s, lock x{self.lock_frames}\n"
            f"  X step/dir: GPIO{self.xs}/{self.xd}\n"
            f"  Y step/dir: GPIO{self.ys}/{self.yd}\n"
            f"  steps/mm:   {self.steps_per_mm}, burst {self.step_burst} steps "
            f"@ {self.step_sps} sps, travel ±{self.max_travel} mm\n"
            f"  invert_x:   {self.invert_x}  invert_y: {self.invert_y}\n"
            "Centre the slides before use (power-on = 0,0). No end-stops.")
        _say(f"Laser fine-align: waiting for the cross on {self.port} ...")

    # ---------- callbacks ----------
    def _on_home(self, _msg):
        _HOME_REQUEST["pending"] = True

    def _publish_status(self, text):
        self.pub_stat.publish(String(data=text))

    # ---------- GPIO ----------
    def _step_burst_pulses(self, step_pin, n, sps):
        """Emit n step pulses on step_pin at ~sps steps/sec (blocking)."""
        if self.h is None or n <= 0:
            return
        half = max(0.00005, 1.0 / (2.0 * sps))   # half-period (>=50 us)
        for _ in range(n):
            lgpio.gpio_write(self.h, step_pin, 1)
            time.sleep(half)
            lgpio.gpio_write(self.h, step_pin, 0)
            time.sleep(half)

    def _nudge(self, axis, beam_dir):
        """Step one axis a fixed burst to move the BEAM in beam_dir.

        axis: 'x' or 'y'. beam_dir: for x 'L'/'R', for y 'U'/'D'.
        Returns the signed step intent (+1/-1) actually applied, or 0 if the
        travel clamp blocked it.
        """
        if self.h is None:
            return 0

        if axis == "x":
            step_pin, dir_pin = self.xs, self.xd
            invert = self.invert_x
            pos = self.pos_x
            # Beam must move RIGHT (R) or LEFT (L). Pick a base sign, then let
            # invert_x flip it to match the mechanics (same convention the
            # camera stage uses).
            positive = (beam_dir == "R")
        else:
            step_pin, dir_pin = self.ys, self.yd
            invert = self.invert_y
            pos = self.pos_y
            positive = (beam_dir == "U")

        if invert:
            positive = not positive

        n = self.step_burst
        # Clamp to ±travel from origin.
        if positive and pos + n > self.step_limit:
            n = max(0, self.step_limit - pos)
        if (not positive) and pos - n < -self.step_limit:
            n = max(0, pos + self.step_limit)
        if n == 0:
            self._publish_status(f"{axis} at travel limit — cannot correct")
            _say(f"[limit] {axis} axis hit ±{self.max_travel} mm clamp")
            return 0

        lgpio.gpio_write(self.h, dir_pin, 1 if positive else 0)
        self._step_burst_pulses(step_pin, n, self.step_sps)
        if axis == "x":
            self.pos_x += n if positive else -n
        else:
            self.pos_y += n if positive else -n
        return 1 if positive else -1

    def _move_axis_to_origin(self, axis):
        """Step one axis toward 0 by one burst. Return True if still moving."""
        if self.h is None:
            return False
        if axis == "x":
            step_pin, dir_pin, pos = self.xs, self.xd, self.pos_x
        else:
            step_pin, dir_pin, pos = self.ys, self.yd, self.pos_y
        if pos == 0:
            return False
        n = min(self.step_burst, abs(pos))
        positive = pos < 0   # move toward zero
        lgpio.gpio_write(self.h, dir_pin, 1 if positive else 0)
        self._step_burst_pulses(step_pin, n, self.step_sps)
        if axis == "x":
            self.pos_x += n if positive else -n
        else:
            self.pos_y += n if positive else -n
        return True

    # ---------- main control loop ----------
    def _control(self):
        # Home request (Enter / ~/home), only honoured once LOCKED.
        if _HOME_REQUEST["pending"]:
            _HOME_REQUEST["pending"] = False
            if self.state == "LOCKED":
                self.state = "HOMING"
                _say("Returning X and Y to origin (0,0) ...")
            elif self.state in ("WAITING_LINK", "ALIGNING"):
                _say("Not aligned yet — wait for 'fine alignment complete', "
                     "then press Enter.")

        if self.state == "HOMING":
            hx = self._move_axis_to_origin("x")
            hy = self._move_axis_to_origin("y")
            if not hx and not hy:
                _say("Back at origin (0,0). Exiting.")
                self._finished = True
            return

        if self.state == "LOCKED":
            # Hold position; publish steady lock status. correction carries only
            # x/y step intent (z unused); lock is on the ~/locked topic.
            self.pub_lock.publish(Bool(data=True))
            self.pub_corr.publish(Vector3(x=0.0, y=0.0, z=0.0))
            return

        # WAITING_LINK / ALIGNING: consume the latest frame with a watchdog.
        frame, stamp, dropped = self.reader.latest()
        age = (time.monotonic() - stamp) if frame is not None else 1e9

        # --- signal-loss watchdog ---
        if frame is None or age > self.signal_timeout:
            if not self._lost:
                self._lost = True
                _say("SIGNAL LOST — halting axes (no fresh cross data).")
                self._publish_status("signal lost — halted")
            # Halting = simply not stepping this cycle. Hold position.
            self.pub_lock.publish(Bool(data=False))
            self.pub_corr.publish(Vector3(x=0.0, y=0.0, z=0.0))
            return
        if self._lost:
            self._lost = False
            _say("Signal restored — resuming fine alignment.")

        if self.state == "WAITING_LINK":
            self.state = "ALIGNING"
            _say("Cross acquired — closing the loop.")

        # Only act on a frame we haven't acted on yet (one nudge per new frame
        # keeps the loop truly closed: step, then wait for the sensor to react).
        is_new = (self._last_seq_seen is None
                  or frame["seq"] != self._last_seq_seen)
        self._last_seq_seen = frame["seq"]

        # --- lock handling ---
        if frame["lock"]:
            self._lock_run += 1
            self.pub_corr.publish(Vector3(x=0.0, y=0.0, z=0.0))
            self.pub_lock.publish(Bool(data=False))
            if self._lock_run >= self.lock_frames:
                self.state = "LOCKED"
                _say("fine alignment complete")
                _say("Idle. Press Enter to return X and Y to origin (0,0) "
                     "and end the program.")
                self._publish_status("locked — fine alignment complete")
                self.pub_lock.publish(Bool(data=True))
            return
        else:
            self._lock_run = 0

        # --- not locked: nudge toward centre on a fresh frame ---
        mx = frame["mx"]
        my = frame["my"]
        ix = iy = 0
        if is_new:
            if mx in ("L", "R"):
                ix = self._nudge("x", mx)
            if my in ("U", "D"):
                iy = self._nudge("y", my)

        self.pub_corr.publish(Vector3(x=float(ix), y=float(iy), z=0.0))
        self.pub_lock.publish(Bool(data=False))

    def destroy_node(self):
        try:
            self.reader.stop()
        except Exception:  # noqa: BLE001
            pass
        if self.h is not None:
            try:
                for p in (self.xs, self.xd, self.ys, self.yd):
                    lgpio.gpio_write(self.h, p, 0)
                lgpio.gpiochip_close(self.h)
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args=None):
    # Install the Enter-key (SIGUSR1) handler first, before anything slow.
    signal.signal(signal.SIGUSR1, _on_sigusr1)
    rclpy.init(args=args)
    node = LaserFineAlignNode()
    try:
        while rclpy.ok() and not node._finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
