"""Launch the TNT search nodes and UCSD VESC driver."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    udp_port = LaunchConfiguration("udp_port")
    camera_fov_deg = LaunchConfiguration("camera_fov_deg")
    minimum_confidence = LaunchConfiguration("minimum_confidence")
    detection_source = LaunchConfiguration("detection_source")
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
                "detection_source",
                default_value="udp",
                choices=["udp", "direct"],
                description="Detection input; start the selected camera process separately",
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
                "udp_port",
                default_value="5005",
                description="UDP port used by the Pi-side YOLO detector",
            ),
            DeclareLaunchArgument(
                "camera_fov_deg",
                default_value="70.0",
                description="Horizontal camera field of view in degrees",
            ),
            DeclareLaunchArgument(
                "minimum_confidence",
                default_value="0.5",
                description="Minimum confidence for using a received TNT detection",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(vesc_launch)
            ),
            Node(
                package="search_and_destroy",
                executable="udp_detection_receiver",
                condition=LaunchConfigurationEquals("detection_source", "udp"),
                name="udp_detection_receiver",
                output="screen",
                parameters=[{"udp_port": udp_port}],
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
                parameters=[
                    {
                        "camera_fov_deg": camera_fov_deg,
                        "minimum_confidence": minimum_confidence,
                        "detection_source": detection_source,
                    }
                ],
            ),
        ]
    )
