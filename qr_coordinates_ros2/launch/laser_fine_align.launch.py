#!/usr/bin/env python3
"""
Laser fine-alignment launch (stage 2 — closed loop over Bluetooth).

Starts ONLY the laser_fine_align_node. This is the fine stage that runs AFTER
the camera coarse stage (agv_align.launch.py) has roughly centred the head.
The 5-element laser cross lives on the stationary charging station (an ESP32
named "LaserCross"); this node reads it over Bluetooth SPP and closes the loop
on the same X/Y slides the camera stage uses.

Prerequisites on the Pi (see BLUETOOTH_SETUP.md):
    sudo apt install -y python3-lgpio python3-serial bluez
    # pair + bind the ESP32 to /dev/rfcomm0 (one time per boot, or via service)

Usage:
    ros2 launch qr_coordinates_ros2 laser_fine_align.launch.py

Override, e.g. a different bound port or axis direction:
    ros2 launch qr_coordinates_ros2 laser_fine_align.launch.py \
        serial_port:=/dev/rfcomm0 invert_x:=true invert_y:=false
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    node = Node(
        package="qr_coordinates_ros2",
        executable="laser_fine_align_node",
        name="laser_fine_align_node",
        output="screen",
        # Line-buffered stdout so status lines show immediately (run.sh sends
        # the launch's stderr, where the ROS logger writes, to /dev/null).
        emulate_tty=True,
        parameters=[{
            "serial_port": LaunchConfiguration("serial_port"),
            "serial_baud": LaunchConfiguration("serial_baud"),
            "signal_timeout_s": LaunchConfiguration("signal_timeout_s"),
            "lock_frames": LaunchConfiguration("lock_frames"),
            # Same BCM pins as gpio_stepper_node — one set of slides/drivers.
            "x_step_pin": 17, "x_dir_pin": 27,
            "y_step_pin": 22, "y_dir_pin": 23,
            "steps_per_mm": LaunchConfiguration("steps_per_mm"),
            "step_burst": LaunchConfiguration("step_burst"),
            "step_sps": LaunchConfiguration("step_sps"),
            "max_travel_mm": LaunchConfiguration("max_travel_mm"),
            "invert_x": LaunchConfiguration("invert_x"),
            "invert_y": LaunchConfiguration("invert_y"),
            "control_rate_hz": 50.0,
        }],
    )

    # When the node exits (slides back at origin after Enter), shut the launch
    # down cleanly — mirrors agv_align.launch.py's behaviour.
    shutdown_on_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason="fine-align node exited — shutting down"))],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/rfcomm0"),
        DeclareLaunchArgument("serial_baud", default_value="115200"),
        DeclareLaunchArgument("signal_timeout_s", default_value="0.3"),
        DeclareLaunchArgument("lock_frames", default_value="5"),
        DeclareLaunchArgument("steps_per_mm", default_value="1600.0"),
        DeclareLaunchArgument("step_burst", default_value="48"),
        DeclareLaunchArgument("step_sps", default_value="1600"),
        DeclareLaunchArgument("max_travel_mm", default_value="70.0"),
        # Match the camera stage's axis directions by default.
        DeclareLaunchArgument("invert_x", default_value="true"),
        DeclareLaunchArgument("invert_y", default_value="false"),
        node,
        shutdown_on_exit,
    ])
