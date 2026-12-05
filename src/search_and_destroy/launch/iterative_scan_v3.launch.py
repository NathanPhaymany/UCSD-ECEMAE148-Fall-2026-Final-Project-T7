"""Launch the v3 iterative camera scan without VESC or car control."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    source = LaunchConfiguration("detection_source")
    floating = (
        "camera_fov_deg", "minimum_confidence", "trigger_confidence",
        "scan_rate_deg_s", "centroid_move_rate_deg_s", "scan_step_deg", "settle_sec",
        "verification_tolerance_deg", "max_correction_deg",
        "detection_timeout_sec", "camera_feedback_timeout_sec",
        "initial_scan_angle_deg",
    )
    arguments = [
        DeclareLaunchArgument("detection_source", default_value="direct",
                              choices=["direct", "udp"]),
        DeclareLaunchArgument("camera_serial_port", default_value=(
            "/dev/serial/by-id/usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00")),
        DeclareLaunchArgument("udp_port", default_value="5005"),
        DeclareLaunchArgument("camera_fov_deg", default_value="70.0"),
        DeclareLaunchArgument("minimum_confidence", default_value="0.5"),
        DeclareLaunchArgument("trigger_confidence", default_value="0.7"),
        DeclareLaunchArgument("scan_rate_deg_s", default_value="90.0"),
        DeclareLaunchArgument("centroid_move_rate_deg_s", default_value="180.0"),
        DeclareLaunchArgument("scan_step_deg", default_value="6.0"),
        DeclareLaunchArgument("settle_sec", default_value="0.4"),
        DeclareLaunchArgument("verification_tolerance_deg", default_value="5.0"),
        DeclareLaunchArgument("max_correction_deg", default_value="45.0"),
        DeclareLaunchArgument("detection_timeout_sec", default_value="1.0"),
        DeclareLaunchArgument("camera_feedback_timeout_sec", default_value="2.0"),
        DeclareLaunchArgument("initial_scan_angle_deg", default_value="180.0"),
    ]
    return LaunchDescription(arguments + [
        Node(package="search_and_destroy", executable="udp_detection_receiver",
             condition=LaunchConfigurationEquals("detection_source", "udp"),
             name="udp_detection_receiver", output="screen",
             parameters=[{"udp_port": LaunchConfiguration("udp_port")}]),
        Node(package="search_and_destroy", executable="servo_turn",
             name="servo_turn_node", output="screen",
             parameters=[{"serial_port": LaunchConfiguration("camera_serial_port")}]),
        Node(package="search_and_destroy", executable="iterative_scan",
             name="iterative_scan_v3", output="screen",
             parameters=[{
                 "detection_source": source,
                 **{key: ParameterValue(LaunchConfiguration(key), value_type=float)
                    for key in floating},
             }]),
    ])
