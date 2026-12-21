from setuptools import setup
import os
from glob import glob

package_name = "qr_coordinates_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Install launch files
        (os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ilovetprac",
    maintainer_email="you@example.com",
    description=(
        "ROS 2 Humble node that detects QR codes from an Intel RealSense D435 "
        "and publishes each code's X, Y, Z position (meters) and QR ID."
    ),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "aruco_ir_depth_node = qr_coordinates_ros2.aruco_ir_depth_node:main",
            "aruco_two_markers_node = qr_coordinates_ros2.aruco_two_markers_node:main",
            "gpio_stepper_node = qr_coordinates_ros2.gpio_stepper_node:main",
            "laser_fine_align_node = qr_coordinates_ros2.laser_fine_align_node:main",
        ],
    },
)
