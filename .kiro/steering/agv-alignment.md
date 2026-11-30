# AGV connector alignment (ilovetprac/kiro)

## What this project does
An Intel RealSense D435 on a Raspberry Pi 4B detects ArUco marker ID 1
(`DICT_4X4_250`). The Pi computes the marker's X/Y offset from the camera's
optical axis in mm (+X right, +Y up) and drives two NEMA 11 steppers on 1 mm
lead screw slides so the AGV's female connector lines up with the fixed male
connector. Z is used only as a gate; the AGV reverses to mate.

Package: `qr_coordinates_ros2/` (ament_python, rclpy).
- `aruco_ir_depth_node.py`: IR (infra1) detection + depth deprojection.
- `gpio_stepper_node.py`: drives the step/dir microstep drivers from Pi GPIO
  with `lgpio`. No Arduino, no pigpio.
- `launch/agv_align.launch.py`: camera + vision + stepper (what `run.sh` uses).
- `launch/camera_stream.launch.py`: JPEG-compressed feed for the mini PC.
- `scripts/`: `build.sh`, `run.sh`, `build_librealsense_rsusb.sh`,
  `install_nopasswd.sh` + `99-realsense-nopasswd.sudoers`.
- Docs: `MIGRATE_PI_TO_JAZZY.md`, `NETWORK_STREAM.md`, `TROUBLESHOOTING_PI.md`,
  `WIRING_GPIO.md`, `PROJECT_SUMMARY.md` (older; may be out of date).

## Environment
- Pi 4B 4GB, Ubuntu 24.04, ROS 2 Jazzy. Mini PC: Ubuntu 24.04, ROS 2 Jazzy.
- librealsense from source with RSUSB; realsense-ros from source in
  `~/ros2_ws`. The udev rule must be in `/etc/udev/rules.d/`.
- Network `rachub2` (no internet), `ROS_DOMAIN_ID=7` on both machines.
- `build.sh` and `run.sh` auto-detect the ROS distro. Never hardcode
  `/opt/ros/humble`.

## Hardware
- BCM pins: X STEP=17, X DIR=27, Y STEP=22, Y DIR=23. Common-cathode wiring.
- Drivers: 1/8 microstep (1600 steps/mm), 0.5 A, 24 V supply (never to the Pi).
- No end-stops or encoders. Power-on position = origin (0,0). Homing counts
  steps, so skipped steps make it land short.

## Current behaviour (keep unless the user asks to change it)
Vision node:
- Live X/Y/Z is printed and published at any distance
  (`~/marker/xy_mm_live`, `~/marker/info`, `~/marker/id`).
- The motor snapshot (`~/marker/xy_mm`) is published only when the current
  frame's raw depth is <= `max_z` (0.25 m), |X| and |Y| <= `max_offset_mm`
  (70), and two consecutive frames agree within `agree_tol_mm` (0.1).
- The gate must use the raw current-frame depth (`z_raw`), not the moving
  average (`ma_window`=5), which lags. This was a real bug.
- Beyond 25 cm it publishes `~/marker/status` and prints to stdout:
  "Marker is N cm away ... move the robot M cm CLOSER".
- High Accuracy depth preset, IR emitter on, `initial_reset:=false`.

Stepper node (one-shot): ARMED -> MOVING -> IDLE -> HOMING -> exit.
- Captures the first snapshot, moves to it, prints `correction complete`,
  then idles holding position.
- Enter in the `run.sh` terminal sends SIGUSR1, or publish to
  `/gpio_stepper_node/home` (std_msgs/Empty). Both axes then return to (0,0),
  it prints `Back at origin (0,0). Exiting.`, and the node exits. The launch's
  OnProcessExit handler shuts down the camera and vision nodes.
- Enter before `correction complete` is ignored. Ctrl+C is a hard stop.
- `fast_sps`=`fine_sps`=1600, `accel_time_s`=1.0, `max_travel_mm`=70,
  `invert_x`=true, `invert_y`=false (Y moves down when the marker is below).
  These are set in the node, `agv_align.launch.py`, AND `run.sh`; change all
  three together.

## Conventions
- User-facing status lines go to stdout (`print(..., flush=True)`) because
  `run.sh` sends the launch's stderr to `/dev/null`.
- `run.sh` runs the launch in the background with stdin from `/dev/null` and
  reads Enter itself; `ros2 launch` does not forward stdin to nodes.
- Use `python3`/`pip3` in commands.
- Workflow the user expects: commit each change on a branch, open a PR, merge
  it into `main`, then give the Pi commands:
  `cd ~/kiro && git checkout main && git pull origin main`, then
  `cd ~/kiro/qr_coordinates_ros2/scripts && ./build.sh && ./run.sh`.
- `gh api` PR creation is often rate-limited (HTTP 429). Pushing still works;
  if a merge is blocked, tell the user the branch name so they can check it
  out, and merge once the limit resets.
- Hardware can't be tested in the sandbox. Test logic with stubbed
  `rclpy`/`lgpio` and say clearly that it hasn't run on the Pi.

## Resolved
- X motor not turning: fixed, both axes drive correctly.
- Marker size: the user now uses a 50 mm ArUco marker (ID 1), which detects
  well in the working range. Don't suggest changing marker size.

## Open items
- None currently.
