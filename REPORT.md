# AGV Charger Connector Alignment System: Project Summary

**Period:** 15 October to 30 November 2026
**Repository:** github.com/ilovetprac/kiro (136 commits, 80 pull requests)

## 1. Objective

The system lines up an AGV's charging head with a fixed charger so the connectors can mate. After the AGV parks, a depth camera measures the charger's offset. Two motorised slides then move the charging head in X and Y to cancel that offset, and the AGV reverses to mate the connectors. Distance (Z) is used only to decide whether the AGV is close enough to start.

## 2. System overview

### Hardware

| Component | Specification |
|---|---|
| Controller | Raspberry Pi 4B (4 GB), Ubuntu 24.04, ROS 2 Jazzy |
| Camera | Intel RealSense D435 (firmware 5.17.3.10), infrared + depth at 640 × 480 and 30 fps, colour off |
| Target | 50 mm ArUco marker (dictionary DICT_4X4_250, ID 1), mounted above the charger |
| Actuators | 2 × NEMA 11 stepper motors on 1 mm-lead screw slides (X and Y) |
| Motor drivers | TB6600-style step/direction drivers, 1/8 microstep, 0.5 A, 24 V supply |
| Resolution | 1600 steps per mm |
| GPIO (BCM) | X: STEP 17, DIR 27. Y: STEP 22, DIR 23 |
| Monitoring PC | Mini PC, Ubuntu 24.04, ROS 2 Jazzy, on the same WiFi network |

### Software

Both nodes are in the ROS 2 Python package `qr_coordinates_ros2`.

- **Vision node (`aruco_ir_depth_node`):** finds the marker in the infrared image and reads the depth at the marker centre, using the median of a 41 × 41 pixel window. It converts the pixel position to millimetres using the camera's calibration: X = (u − cx)·Z / fx and Y = −(v − cy)·Z / fy. The origin is the camera's optical axis, with +X to the right and +Y up. A 5-frame moving average smooths the readings.
- **Motor node (`gpio_stepper_node`):** generates step pulses directly from the Pi's GPIO pins using the lgpio library. It ramps the speed up at the start of each move and down at the end.
- **Scripts:** `run.sh` starts the system, `build.sh` builds it, `build_librealsense_rsusb.sh` builds the camera driver, and `install_nopasswd.sh` does a one-time permission setup.

### ROS 2 interface (selected topics)

| Topic | Content |
|---|---|
| `/aruco_ir_depth_node/marker/xy_mm_live` | Live X, Y, Z in mm at any distance |
| `/aruco_ir_depth_node/marker/xy_mm` | Confirmed target sent to the motor node |
| `/aruco_ir_depth_node/marker/info` | Readable line, e.g. `id=1 x=12.3 y=-4.8 z=210.0 (mm)` |
| `/aruco_ir_depth_node/marker/status` | Operator guidance, e.g. how far to move closer |
| `/gpio_stepper_node/home` | Return-to-origin command (same as pressing Enter) |
| `/camera/camera/infra1/image_rect_raw/compressed` | JPEG camera feed for the mini PC |

## 3. Operating sequence

1. The AGV parks and the operator runs `./run.sh` on the Pi.
2. The script frees the camera by stopping old processes, unloading the kernel video driver and resetting the camera's USB port. It then starts the camera, vision and motor nodes and switches on the infrared projector.
3. The vision node streams live X/Y/Z readings.
4. If the marker is farther than 25 cm, nothing moves. The system reports how many centimetres closer the AGV must come.
5. If either offset exceeds ±70 mm, the system rejects the reading and waits for a valid one.
6. When the marker is within 25 cm and two consecutive readings agree within 0.1 mm, that reading becomes the target.
7. Both slides move to cancel the offset. They travel at 1 mm/s with a 1 s ramp at each end, and never more than ±70 mm.
8. The system prints `correction complete` and the slides hold position.
9. When the operator presses Enter, both slides return to their power-on position (0, 0) and all nodes shut down. Ctrl+C instead stops everything immediately and leaves the slides where they are.

## 4. Key design decisions

| Decision | Reason |
|---|---|
| Infrared + depth instead of colour + depth | Colour + depth caused camera disconnects because the Pi's USB couldn't supply enough power. Infrared draws less, and depth is natively aligned to the left infrared imager. |
| ArUco marker detection | The target is an ArUco marker, which gives a fast, stable centre point. |
| Motors driven from Pi GPIO, not an Arduino | Removes a second controller and its serial link. The pigpio library had no Ubuntu package, so lgpio was used instead. |
| 1/8 microstepping (1600 steps/mm) | Smoother than full steps. 1/32 (6400 steps/mm) would need more pulses than the Pi generates reliably. |
| Capture one reading, then move | Moving to a single confirmed reading stops the slides from hunting back and forth on camera noise. |
| Distance check on the current frame's depth | The moving average lags behind the true distance, so it let a too-distant marker trigger motion. |
| ±70 mm offset limit | Matches the 150 mm slide travel, with a safety margin. |
| 50 mm marker | A 100 mm marker didn't fit in the camera's view at close range. A 25 mm marker was too small at the far end of the range. |
| Same ROS 2 version on both machines | ROS 2 Humble and Jazzy don't communicate reliably with each other, so the Pi was moved to Ubuntu 24.04 + Jazzy to match the mini PC. |
| JPEG-compressed video | Raw infrared video (about 9 MB/s) is too heavy for WiFi. |

## 5. Development stages

1. **Prototype:** a standalone Python script (pyrealsense2 + OpenCV) that printed the marker's X/Y/Z.
2. **Camera bring-up on the Pi:** rebuilt the camera driver from source with its libusb (RSUSB) backend, updated the camera firmware to 5.17.3.10 and switched to infrared + depth.
3. **ROS 2 vision node:** ArUco detection, output in millimetres, filtering, and a restriction to marker ID 1.
4. **Motor control:** first an Arduino with an L293D motor shield over serial. This was later replaced by microstep drivers driven from the Pi's GPIO.
5. **Control logic:** continuous real-time correction was tried first. It was replaced by the one-shot capture-and-move, with the distance check, agreement check, offset limit and moving average.
6. **Operator interface:** guidance on how far to move closer, a completion message, Enter to return to origin and exit, and start-up without password prompts.
7. **Networking:** the Pi publishes the camera feed and marker data over WiFi. The mini PC received both.
8. **Migration:** reinstalled the Pi with Ubuntu 24.04 and ROS 2 Jazzy, and rebuilt the camera driver and its ROS wrapper from source.

## 6. Problems encountered and solutions

| Problem | Cause | Solution |
|---|---|---|
| Camera control timeouts (`UVCIOC_CTRL_QUERY`) | The Pi's kernel video driver was newer than the camera library supports | Rebuilt librealsense with the libusb (RSUSB) backend |
| Camera disconnected with colour + depth on | Not enough USB power on the Pi | Turned the colour stream off; infrared + depth only |
| Errors in the image conversion library (cv_bridge) after a NumPy update | cv_bridge was built against NumPy 1.x | Kept NumPy below version 2 |
| Vision node received no frames | The camera publishes on "best effort" delivery; the node subscribed on "reliable" | Subscribed with best-effort delivery |
| Camera node looped on `control_transfer ... errno 11` and sent no images | The kernel video driver or a stale process still held the camera's USB interface | `run.sh` unloads the driver and resets the camera's USB port before launch |
| Camera access denied without sudo on Ubuntu 24.04 | The setup script didn't install the device permission rule | Installed the RealSense udev rule manually |
| Pi shut down while compiling | Ran out of memory | Added swap space; built one package at a time on one core |
| Motors moved when the marker was beyond 25 cm | The distance check used the lagging moving average | Distance check now uses the current frame's depth |
| Guidance messages didn't appear in the terminal | ROS log output goes to the error stream, which `run.sh` hides | Messages are printed to normal output |
| Endless lines of `---` before the marker was seen | A status flag was published every frame before the camera was ready | Removed that publish |
| Pressing Enter did nothing | `ros2 launch` doesn't pass keyboard input to nodes | `run.sh` reads Enter itself and signals the motor node |
| Password prompt on every start | Freeing the camera needs admin commands | A one-time rule lets only those commands run without a password |
| Scripts failed after the Pi upgrade | The ROS version path was hard-coded | Scripts now detect the installed ROS version |
| Y axis moved the wrong way | Direction setting | Corrected the Y direction so the slide follows the marker down |

## 7. Test results: maximum detectable X offset vs distance

| Distance (cm) | Max X offset (cm) |
|---|---|
| 25 | 17.5 |
| 24 | 16.5 |
| 23 | 15.5 |
| 22 | 14.5 |
| 21 | 11.5 |
| 20 | 10.5 |
| 19 | 9.0 |
| 18 | 6.5 |
| 17 | 3.5 |
| 16 | Unstable detection |

- The usable offset grows roughly linearly with distance. A least-squares fit gives X_max ≈ 1.72·Z − 24.4 (both in cm), with every point within about ±1.3 cm of the line.
- Detection became unstable below 17 cm, which sets the minimum working distance.
- From 19 to 25 cm, the camera can see offsets beyond 70 mm. In that range, the ±70 mm software limit, not the camera, sets how far off the AGV can be.
- The marker size used for this test wasn't recorded. Repeat the test with the 50 mm marker for final figures.

## 8. Final configuration

| Parameter | Value |
|---|---|
| Marker | ArUco DICT_4X4_250, ID 1, 50 mm |
| Distance gate (`max_z`) | 25 cm |
| Offset limit (`max_offset_mm`) | ±70 mm |
| Agreement tolerance (`agree_tol_mm`) | 0.1 mm between consecutive frames |
| Moving average (`ma_window`) | 5 frames |
| Depth sampling | Median of a 41 × 41 pixel window |
| Camera settings | "High Accuracy" depth mode, infrared projector on |
| Steps per mm | 1600 |
| Speed | 1600 steps/s (1 mm/s) |
| Ramp time | 1 s |
| Travel limit | ±70 mm from the power-on position |
| Direction | X inverted, Y not inverted |
| Network | WiFi `rachub2` (no internet), ROS_DOMAIN_ID 7 |

## 9. Limitations

- **No position feedback.** There are no limit switches or encoders, so the power-on position is the origin. The slides must be centred before power-on, and any skipped steps shift the return-to-origin position.
- **End-to-end accuracy not yet measured.** The camera stage's repeatability hasn't been tested over repeated runs.
- **Strict agreement check.** Requiring 0.1 mm between consecutive frames can delay capture when readings are noisy.
- **Offline network.** `rachub2` has no internet, so software must be installed on another network first.

## 10. Next steps

- Run repeated alignments (for example, 20 runs) at fixed distances to measure repeatability.
- Add the laser-based fine-alignment stage, which is being designed separately.
- Consider adding limit switches so the slides can find an absolute home position.
- Repeat the offset-vs-distance test with the 50 mm marker.

## Appendix: repository contents

- `camera display/`: the original prototype script.
- `qr_coordinates_ros2/`: the ROS 2 package, with its nodes, launch files and scripts.
- Documentation: `README.md`, `WIRING_GPIO.md`, `TROUBLESHOOTING_PI.md`, `NETWORK_STREAM.md`, `MIGRATE_PI_TO_JAZZY.md`.
