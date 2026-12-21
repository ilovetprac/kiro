#!/usr/bin/env python3
"""
Launch the D435 (color RGB + depth aligned to color) and the two-marker ArUco
node, which prints live X/Y/Z (mm) for TWO markers and the measured 3D distance
between them vs the real distance you provide.

Detection is on the COLOR stream: the IR imager sees the depth projector's dot
pattern and does not render flat printed black/white markers reliably, so ArUco
fails on IR. The color camera sees them normally; depth is aligned to color.

Usage:
    ros2 launch qr_coordinates_ros2 aruco_two_markers.launch.py \
        real_distance_mm:=200.0

Options:
    aruco_dictionary:=DICT_4X4_50      # match your markers (4x4 inner grid)
    id_a:=1 id_b:=2                    # the two marker IDs you are using
    real_distance_mm:=200.0            # REAL distance between markers, mm
    emitter_enabled:=1                 # depth projector ON (1) / OFF (0);
                                       #   affects depth only, not color
    start_camera:=false                # if the camera is already running

NOTE: color + depth draws more USB bandwidth/power than IR-only. On a Pi 4B
give the D435 adequate power (powered USB 3.0 hub) or it may brown out — see
TROUBLESHOOTING_PI.md.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    start_camera = LaunchConfiguration("start_camera")
    aruco_dictionary = LaunchConfiguration("aruco_dictionary")
    emitter_enabled = LaunchConfiguration("emitter_enabled")

    declare_start_camera = DeclareLaunchArgument(
        "start_camera", default_value="true",
        description="Also start the realsense2_camera driver.")
    declare_aruco_dict = DeclareLaunchArgument(
        "aruco_dictionary", default_value="DICT_4X4_50",
        description="ArUco dictionary of your markers (4x4 inner grid).")
    declare_ma_window = DeclareLaunchArgument(
        "ma_window", default_value="10",
        description="Temporal moving-average window (frames) on X/Y/Z. "
                    "Higher = steadier numbers, more lag; lower = faster.")
    declare_id_a = DeclareLaunchArgument(
        "id_a", default_value="1",
        description="First marker ID to track (marker A).")
    declare_id_b = DeclareLaunchArgument(
        "id_b", default_value="2",
        description="Second marker ID to track (marker B).")
    declare_real_distance = DeclareLaunchArgument(
        "real_distance_mm", default_value="0.0",
        description="REAL distance between the two markers' centers, in mm "
                    "(you measure this once). 0 = disable the error readout.")
    declare_emitter = DeclareLaunchArgument(
        "emitter_enabled", default_value="1",
        description="IR projector: 0 = OFF (cleaner ArUco), 1 = ON.")
    declare_preset = DeclareLaunchArgument(
        "depth_preset", default_value="High Accuracy",
        description="D400 depth visual preset. 'High Accuracy' gives fewer but "
                    "more trustworthy depth pixels.")

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("realsense2_camera"),
                "launch", "rs_launch.py",
            ])
        ),
        condition=IfCondition(start_camera),
        launch_arguments={
            # Detect on COLOR, with depth aligned to the color frame so each
            # marker's color pixel maps to a valid depth for metric X/Y/Z.
            "align_depth.enable": "true",
            "enable_depth": "true",
            "enable_color": "true",
            "enable_infra1": "false",
            "enable_infra2": "false",
            # Emitter can stay ON: it only affects depth, not the color image.
            "depth_module.emitter_enabled": emitter_enabled,
            "depth_module.preset": LaunchConfiguration("depth_preset"),
            # Do NOT pin a color profile: the RSUSB (libusb) backend on this Pi
            # rejects rgb_camera.color_profile:=640,480,30 and then skips the
            # color stream entirely. Letting it default brings color up fine
            # (verified streaming at ~27 Hz). The node reads camera_info for
            # intrinsics, so it adapts to whatever color resolution is chosen.
            # depth profile also left at default to avoid a similar rejection.
            "enable_gyro": "false",
            "enable_accel": "false",
            "enable_sync": "false",
            "initial_reset": "false",
            "log_level": "error",
        }.items(),
    )

    node = Node(
        package="qr_coordinates_ros2",
        executable="aruco_two_markers_node",
        name="aruco_two_markers_node",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "aruco_dictionary": aruco_dictionary,
            "id_a": LaunchConfiguration("id_a"),
            "id_b": LaunchConfiguration("id_b"),
            "real_distance_mm": LaunchConfiguration("real_distance_mm"),
            "ma_window": LaunchConfiguration("ma_window"),
            "image_topic": "/camera/camera/color/image_raw",
            "depth_topic":
                "/camera/camera/aligned_depth_to_color/image_raw",
            "camera_info_topic": "/camera/camera/color/camera_info",
        }],
    )

    return LaunchDescription([
        declare_start_camera,
        declare_aruco_dict,
        declare_ma_window,
        declare_id_a,
        declare_id_b,
        declare_real_distance,
        declare_emitter,
        declare_preset,
        realsense_launch,
        node,
    ])
