#!/usr/bin/env python3
"""
aruco_two_markers_node.py
-------------------------
ROS 2 (Jazzy) node that detects TWO ArUco markers in the Intel RealSense
D435's **color (RGB) stream** and uses the **depth aligned to color** to
deproject each marker's center into real-world coordinates relative to the
camera.

Why color and not IR: the D435 IR imager sees the depth projector's dot
pattern and does not render flat printed black/white markers reliably, so
ArUco detection fails on IR. The color camera sees the markers normally.
Depth is aligned to the color frame so the marker's color pixel maps to a
valid depth value for metric X/Y/Z.

It prints and publishes LIVE (X, Y, Z) in millimeters for each marker, and
compares the measured 3D distance between the two markers against the REAL
(known) distance you provide. The error between measured and real distance is
a built-in accuracy / calibration check — if it is small and steady, the X/Y/Z
you read for each marker can be trusted.

RANGE-MAPPING MODE (what this is built for)
===========================================
Goal: find the camera's usable DETECTION ENVELOPE. Mount the D435 on one box
and the two markers on another, facing each other. At a given distance, slide
the camera left/right until the markers drop out of view; that gives the
horizontal limit at that distance. Then pull the camera further back and
repeat, until the markers can no longer be detected at all.

To make that easy, the node reports, LIVE for each marker:
  * whether it is DETECTED right now (seen vs. lost), the key signal at the
    edge of range where the marker flickers in and out;
  * its horizontal offset X (mm) and horizontal angle (deg) off the optical
    axis — how far left/right you have swept;
  * its distance Z (mm) — how far the camera is pulled back;
  * the farthest Z (max range) at which BOTH markers were detected this run,
    and the widest |angle| at which both were still detected — printed so you
    can read the envelope off the terminal without extra tooling.

Coordinate frame (Cartesian, origin = camera optical axis):
    +X : right
    +Y : up            (image row v is flipped, like a Cartesian plane)
    +Z : forward (away from the camera, into the scene)
  When a marker is centered in the image, its X and Y read ~ (0, 0).

Deprojection (pinhole model from camera_info):
    Z = depth(u, v)                      # forward distance, meters
    X = (u - cx) * Z / fx                # right = +X
    Y = -(v - cy) * Z / fy               # UP = +Y  (Cartesian, Y flipped)

This reuses the exact, field-proven detection + deprojection approach of
aruco_ir_depth_node.py, extended to track two IDs at once.

Subscribes (independent, sensor-data QoS; latest depth paired with each image):
  <image_topic>        sensor_msgs/Image       color (RGB) image, bgr8
  <depth_topic>        sensor_msgs/Image       depth aligned to color (16UC1 mm)
  <camera_info_topic>  sensor_msgs/CameraInfo  color intrinsics

Publishes:
  ~/marker_a/point     geometry_msgs/PointStamped  marker A (x,y,z) METERS
  ~/marker_b/point     geometry_msgs/PointStamped  marker B (x,y,z) METERS
  ~/marker_a/xy_mm     geometry_msgs/Point         marker A (x,y,z) MILLIMETERS
  ~/marker_b/xy_mm     geometry_msgs/Point         marker B (x,y,z) MILLIMETERS
  ~/distance_mm        std_msgs/Float32            measured A-B distance (mm)
  ~/distance_error_mm  std_msgs/Float32            measured - real_distance (mm)
  ~/both_detected      std_msgs/Bool               True when BOTH markers seen
  ~/max_range_mm       std_msgs/Float32            farthest Z both were seen (mm)
  ~/info               std_msgs/String             one readable line (both + dist)

Parameters:
  aruco_dictionary   ArUco dictionary name (default DICT_4X4_50)
  id_a / id_b        the two marker IDs to track (default 1 and 2)
  real_distance_mm   REAL distance between the two markers in mm (you measure
                     this once and pass it in; used only for the error readout)
"""

from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, Point
from std_msgs.msg import String, Float32, Bool

# realsense2_camera publishes images with sensor-data QoS (BEST_EFFORT). A
# default (RELIABLE) subscriber silently receives nothing. Match it.
SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


def _get_aruco_dictionary(name):
    name = name.upper()
    const = getattr(cv2.aruco, name, None)
    if const is None:
        raise ValueError(f"Unknown ArUco dictionary: {name}")
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(const)
    return cv2.aruco.Dictionary_get(const)


class _MarkerFilter:
    """Temporal moving average of one marker's (x, y, z) in meters."""

    def __init__(self, window):
        self._x = deque(maxlen=window)
        self._y = deque(maxlen=window)
        self._z = deque(maxlen=window)

    def push(self, x, y, z):
        self._x.append(x)
        self._y.append(y)
        self._z.append(z)
        return (float(np.mean(self._x)),
                float(np.mean(self._y)),
                float(np.mean(self._z)))

    def clear(self):
        self._x.clear()
        self._y.clear()
        self._z.clear()


class ArucoTwoMarkersNode(Node):
    def __init__(self):
        super().__init__("aruco_two_markers_node")

        # ---- Parameters ----
        self.declare_parameter("aruco_dictionary", "DICT_4X4_50")
        self.declare_parameter("id_a", 1)
        self.declare_parameter("id_b", 2)
        # REAL (known) distance between the two markers' centers, millimeters.
        # You measure this once with a ruler/tape and pass it in. It does NOT
        # affect X/Y/Z (those come from depth); it only feeds the error readout
        # so you can check how accurate the camera's measurement is.
        self.declare_parameter("real_distance_mm", 0.0)
        # Detection runs on the COLOR (RGB) stream. The IR imager sees the
        # depth projector's dot pattern and does not render flat printed
        # black/white markers reliably, so ArUco fails on IR. The color camera
        # sees the markers normally. Depth is aligned to color so the SAME
        # pixel maps to a depth value -> metric X/Y/Z.
        #   image_topic:       color image (bgr8)
        #   depth_topic:       depth aligned to color (16UC1, mm)
        #   camera_info_topic: COLOR intrinsics (match the aligned depth frame)
        self.declare_parameter(
            "image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter(
            "depth_topic",
            "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter(
            "camera_info_topic", "/camera/camera/color/camera_info")
        # How many times per second to PRINT the latest readings.
        self.declare_parameter("print_rate_hz", 10.0)
        # Half-size of the depth sampling window (pixels); depth = median of
        # valid pixels in a (2*w+1)^2 patch around the marker center.
        self.declare_parameter("depth_window", 20)
        # Temporal Moving Average window (frames) on each marker's X/Y/Z.
        # 10 smooths depth jitter on static boxes with little lag; raise for
        # steadier numbers, lower for faster response.
        self.declare_parameter("ma_window", 10)

        dict_name = str(self.get_parameter("aruco_dictionary").value)
        self._id_a = int(self.get_parameter("id_a").value)
        self._id_b = int(self.get_parameter("id_b").value)
        self._real_mm = float(self.get_parameter("real_distance_mm").value)
        image_topic = self.get_parameter("image_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        info_topic = self.get_parameter("camera_info_topic").value
        self._depth_window = int(self.get_parameter("depth_window").value)
        ma_window = max(1, int(self.get_parameter("ma_window").value))

        self.bridge = CvBridge()

        # ArUco detector (new OpenCV 4.7+ and old APIs).
        self._aruco_dict = _get_aruco_dictionary(dict_name)
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
            self._detector = cv2.aruco.ArucoDetector(self._aruco_dict, params)
            self._new_api = True
        else:
            self._params = cv2.aruco.DetectorParameters_create()
            self._new_api = False

        self._intrinsics = None       # (fx, fy, cx, cy)
        self._latest_depth = None     # most recent depth cv image
        self._frames_seen = 0
        self._depth_rx = 0

        self._filt_a = _MarkerFilter(ma_window)
        self._filt_b = _MarkerFilter(ma_window)
        # Latest per-marker state, or None if the marker was NOT detected in
        # this frame. Each is a dict:
        #   {"detected": True,
        #    "xyz": (x, y, z) meters or None if no valid depth,
        #    "angle_deg": horizontal angle off optical axis (always available,
        #                 from pixel geometry even when depth is missing)}
        self._res_a = None
        self._res_b = None
        # Range-mapping records: farthest Z (m) at which BOTH markers were seen
        # with valid depth, and the widest |horizontal angle| (deg) at which
        # both were still detected. These only grow over a run.
        self._max_range_m = 0.0
        self._max_abs_angle_deg = 0.0

        # ---- Publishers ----
        self.point_a_pub = self.create_publisher(
            PointStamped, "~/marker_a/point", 10)
        self.point_b_pub = self.create_publisher(
            PointStamped, "~/marker_b/point", 10)
        self.xy_a_pub = self.create_publisher(Point, "~/marker_a/xy_mm", 10)
        self.xy_b_pub = self.create_publisher(Point, "~/marker_b/xy_mm", 10)
        self.dist_pub = self.create_publisher(Float32, "~/distance_mm", 10)
        self.err_pub = self.create_publisher(
            Float32, "~/distance_error_mm", 10)
        self.both_pub = self.create_publisher(Bool, "~/both_detected", 10)
        self.max_range_pub = self.create_publisher(
            Float32, "~/max_range_mm", 10)
        self.info_pub = self.create_publisher(String, "~/info", 10)

        # camera_info uses default (RELIABLE) QoS in realsense2_camera.
        self.create_subscription(CameraInfo, info_topic, self._on_info, 10)
        self.create_subscription(
            Image, depth_topic, self._on_depth, SENSOR_QOS)
        self.create_subscription(Image, image_topic, self._on_image, SENSOR_QOS)

        self.create_timer(3.0, self._heartbeat)
        print_hz = float(self.get_parameter("print_rate_hz").value)
        if print_hz > 0.0:
            self.create_timer(1.0 / print_hz, self._print_latest)

        real_note = (f"{self._real_mm:.1f} mm" if self._real_mm > 0.0
                     else "not set (error readout disabled)")
        self.get_logger().info(
            "aruco_two_markers_node started.\n"
            f"  dictionary:    {dict_name}\n"
            f"  marker A id:   {self._id_a}\n"
            f"  marker B id:   {self._id_b}\n"
            f"  real distance: {real_note}\n"
            f"  image (color): {image_topic}\n"
            f"  depth:         {depth_topic}\n"
            f"  camera_info:   {info_topic}\n"
            "Origin = camera optical axis; marker centered => (0, 0).\n"
            "Convention: +X right, +Y up, +Z forward. Units: millimeters."
        )

    def _on_info(self, msg: CameraInfo):
        k = msg.k
        if k[0] != 0.0 and k[4] != 0.0:
            self._intrinsics = (k[0], k[4], k[2], k[5])  # fx, fy, cx, cy

    def _on_depth(self, depth_msg):
        try:
            self._latest_depth = self.bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding="passthrough")
            self._depth_rx += 1
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge (depth) failed: {exc}")

    def _heartbeat(self):
        if self._frames_seen == 0 and self._depth_rx == 0:
            self.get_logger().warn(
                "No color or depth frames yet — is the camera streaming color "
                "and aligned depth? (needs enable_color + align_depth)")

    def _detect(self, ir_gray):
        """Detect ArUco markers; return dict {id: (u, v)} of centers."""
        if self._new_api:
            corners, ids, _ = self._detector.detectMarkers(ir_gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                ir_gray, self._aruco_dict, parameters=self._params)
        out = {}
        if ids is None:
            return out
        h, w = ir_gray.shape[:2]
        for marker_id, quad in zip(ids.flatten(), corners):
            pts = quad.reshape(-1, 2)
            u = int(np.clip(int(pts[:, 0].mean()), 0, w - 1))
            v = int(np.clip(int(pts[:, 1].mean()), 0, h - 1))
            out[int(marker_id)] = (u, v)
        return out

    def _sample_depth(self, u, v, depth):
        """Median valid depth (meters) in a window around (u, v), or None if
        no valid depth pixels there (common at the far edge of range)."""
        dh, dw = depth.shape[:2]
        du = min(u, dw - 1)
        dv = min(v, dh - 1)
        r = self._depth_window
        y0, y1 = max(0, dv - r), min(dh, dv + r + 1)
        x0, x1 = max(0, du - r), min(dw, du + r + 1)
        patch = depth[y0:y1, x0:x1].astype(np.float32)
        valid = patch[patch > 0]
        if valid.size == 0:
            return None
        raw = float(np.median(valid))
        z = raw / 1000.0 if depth.dtype == np.uint16 else raw
        return z if z > 0.0 else None

    def _on_image(self, img_msg):
        try:
            # Color stream is bgr8. Convert to grayscale for ArUco. (Still
            # handles mono input, in case image_topic is pointed at IR.)
            img = self.bridge.imgmsg_to_cv2(
                img_msg, desired_encoding="passthrough")
            if img.dtype != np.uint8:
                img = cv2.convertScaleAbs(img)
            if img.ndim == 3:
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            else:
                gray = img
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge (image) failed: {exc}")
            return

        self._frames_seen += 1
        if self._intrinsics is None:
            return
        depth = self._latest_depth  # may be None; detection still works

        centers = self._detect(gray)

        # --- Each marker: detection drives everything (that is the range
        # signal). Depth adds metric X/Y/Z when available; the horizontal
        # angle is computed from pixels alone so it survives depth dropout.
        self._res_a = self._process_marker(
            self._id_a, centers, depth, self._filt_a,
            self.point_a_pub, self.xy_a_pub, img_msg.header)
        self._res_b = self._process_marker(
            self._id_b, centers, depth, self._filt_b,
            self.point_b_pub, self.xy_b_pub, img_msg.header)

        both = self._res_a is not None and self._res_b is not None
        self.both_pub.publish(Bool(data=both))

        if not both:
            return

        # Both markers detected this frame. Update the range-envelope records.
        # Widest off-axis angle at which both were still seen (always valid).
        worst_angle = max(abs(self._res_a["angle_deg"]),
                          abs(self._res_b["angle_deg"]))
        if worst_angle > self._max_abs_angle_deg:
            self._max_abs_angle_deg = worst_angle

        xyz_a = self._res_a["xyz"]
        xyz_b = self._res_b["xyz"]
        if xyz_a is not None and xyz_b is not None:
            # Farthest Z (use the nearer marker's Z as the camera-to-box range).
            z_range = min(xyz_a[2], xyz_b[2])
            if z_range > self._max_range_m:
                self._max_range_m = z_range
            self.max_range_pub.publish(
                Float32(data=self._max_range_m * 1000.0))

            dist_mm = float(np.sqrt(
                (xyz_a[0] - xyz_b[0]) ** 2 +
                (xyz_a[1] - xyz_b[1]) ** 2 +
                (xyz_a[2] - xyz_b[2]) ** 2)) * 1000.0
            self.dist_pub.publish(Float32(data=dist_mm))
            if self._real_mm > 0.0:
                self.err_pub.publish(
                    Float32(data=float(dist_mm - self._real_mm)))

    def _process_marker(self, marker_id, centers, depth, filt,
                         point_pub, xy_pub, header):
        """Process one marker. Returns None if NOT detected this frame, else a
        dict {"detected", "xyz" (meters or None), "angle_deg"}.

        Detection is driven by ArUco (the range signal). Depth gives metric
        X/Y/Z when valid; when depth is missing (common near the far limit) the
        marker is still reported as detected, with xyz=None but a valid
        horizontal angle from pixel geometry."""
        uv = centers.get(marker_id)
        if uv is None:
            filt.clear()
            return None

        u, v = uv
        fx, fy, cx, cy = self._intrinsics
        # Horizontal angle off the optical axis, pixels only (no depth needed).
        # +angle = marker is to the RIGHT of center.
        angle_deg = float(np.degrees(np.arctan2(u - cx, fx)))

        xyz = None
        z = self._sample_depth(u, v, depth) if depth is not None else None
        if z is not None:
            x = (u - cx) * z / fx        # meters, right = +
            y = -(v - cy) * z / fy       # meters, up = +  (negated)
            x, y, z = filt.push(x, y, z)
            xyz = (x, y, z)

            pt = PointStamped()
            pt.header = header
            pt.point.x, pt.point.y, pt.point.z = float(x), float(y), float(z)
            point_pub.publish(pt)
            xy = Point()
            xy.x, xy.y, xy.z = x * 1000.0, y * 1000.0, z * 1000.0
            xy_pub.publish(xy)
        else:
            filt.clear()

        return {"detected": True, "xyz": xyz, "angle_deg": angle_deg}

    def _print_latest(self):
        """Print each marker's detection status, X/Y/Z, horizontal angle, and
        the running range-envelope records (max Z and widest angle where BOTH
        were seen)."""
        a = self._res_a
        b = self._res_b

        def fmt(mid, r):
            if r is None:
                return f"ID {mid}: LOST          (not detected)"
            ang = r["angle_deg"]
            if r["xyz"] is None:
                # Detected but no depth (typical at the far edge of range).
                return (f"ID {mid}: SEEN  X:   -    Y:   -    "
                        f"Z:   - (no depth)  ang:{ang:+5.1f}deg")
            x, y, z = r["xyz"]
            return (f"ID {mid}: SEEN  X:{x * 1000:+7.1f} Y:{y * 1000:+7.1f} "
                    f"Z:{z * 1000:7.1f} mm  ang:{ang:+5.1f}deg")

        line_a = fmt(self._id_a, a)
        line_b = fmt(self._id_b, b)

        both = a is not None and b is not None
        if both and a["xyz"] is not None and b["xyz"] is not None:
            ax, ay, az = a["xyz"]
            bx, by, bz = b["xyz"]
            dist_mm = float(np.sqrt((ax - bx) ** 2 +
                                    (ay - by) ** 2 +
                                    (az - bz) ** 2)) * 1000.0
            if self._real_mm > 0.0:
                err = dist_mm - self._real_mm
                dist_part = (f"dist:{dist_mm:7.1f} (real:{self._real_mm:.0f} "
                             f"err:{err:+.1f}) mm")
            else:
                dist_part = f"dist:{dist_mm:7.1f} mm"
        elif both:
            dist_part = "dist: --- (both seen, no depth) ---"
        else:
            dist_part = "dist: --- (need BOTH markers) ---"

        envelope = (f"MAX both-seen -> Z:{self._max_range_m * 1000:7.1f} mm  "
                    f"|ang|:{self._max_abs_angle_deg:4.1f}deg")

        line = (f"{line_a}  |  {line_b}  |  {dist_part}\n"
                f"    BOTH:{'YES' if both else 'no ':>3}  {envelope}")
        # Print to stdout (survives run.sh's stderr redirect) and the logger.
        print(line, flush=True)
        self.get_logger().info(line)
        self.info_pub.publish(String(data=line))


def main(args=None):
    rclpy.init(args=args)
    node = ArucoTwoMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
