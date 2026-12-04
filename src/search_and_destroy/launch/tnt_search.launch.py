"""Launch the TNT search nodes and UCSD VESC driver."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model_path = LaunchConfiguration("model_path")
    serial_port = LaunchConfiguration("serial_port")
    target_class_id = LaunchConfiguration("target_class_id")
    minimum_confidence = LaunchConfiguration("minimum_confidence")
    camera_fov_deg = LaunchConfiguration("camera_fov_deg")
    vesc_package_share = get_package_share_directory(
        "ucsd_robocar_actuator2_pkg"
    )
    vesc_launch = os.path.join(
        vesc_package_share,
        "launch",
        "vesc_twist.launch.py",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_path",
                default_value="",
                description="Path to the OAK-D compatible YOLO .tar.xz archive",
            ),
            DeclareLaunchArgument(
                "serial_port",
                default_value=(
                    "/dev/serial/by-id/"
                    "usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00"
                ),
                description="Serial port for the camera pan Arduino",
            ),
            DeclareLaunchArgument(
                "target_class_id",
                default_value="0",
                description="YOLO class index to track; use -1 to accept any class",
            ),
            DeclareLaunchArgument(
                "minimum_confidence",
                default_value="0.5",
                description="Minimum YOLO confidence for a TNT box",
            ),
            DeclareLaunchArgument(
                "camera_fov_deg",
                default_value="70.0",
                description="Horizontal camera field of view in degrees",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(vesc_launch)
            ),
            Node(
                package="search_and_destroy",
                executable="tnt_detector",
                name="tnt_detection",
                output="screen",
                parameters=[
                    {
                        "model_path": model_path,
                        "target_class_id": target_class_id,
                        "minimum_confidence": minimum_confidence,
                    }
                ],
            ),
            Node(
                package="search_and_destroy",
                executable="servo_turn",
                name="servo_turn_node",
                output="screen",
                parameters=[{"serial_port": serial_port}],
            ),
            Node(
                package="search_and_destroy",
                executable="movement",
                name="movement",
                output="screen",
                parameters=[{"cmd_vel_topic": "/cmd_vel"}],
            ),
            Node(
                package="search_and_destroy",
                executable="tnt_search_action",
                name="tnt_search_action_server",
                output="screen",
                parameters=[{"camera_fov_deg": camera_fov_deg}],
            ),
        ]
    )
