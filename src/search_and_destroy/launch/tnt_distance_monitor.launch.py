"""Launch a read-only TNT area and distance monitor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    detection_source = LaunchConfiguration("detection_source")
    minimum_confidence = LaunchConfiguration("minimum_confidence")
    reference_bbox_area = LaunchConfiguration("reference_bbox_area")
    reference_distance_m = LaunchConfiguration("reference_distance_m")
    observation_timeout_sec = LaunchConfiguration("observation_timeout_sec")
    print_period_sec = LaunchConfiguration("print_period_sec")
    bbox_area_window_size = LaunchConfiguration("bbox_area_window_size")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "detection_source",
                default_value="udp",
                choices=["udp", "direct"],
                description="Detection input to monitor",
            ),
            DeclareLaunchArgument(
                "minimum_confidence",
                default_value="0.5",
                description="Minimum confidence for reporting a target",
            ),
            DeclareLaunchArgument(
                "reference_bbox_area",
                default_value="0.0",
                description="Normalized box area at the calibration distance",
            ),
            DeclareLaunchArgument(
                "reference_distance_m",
                default_value="0.0",
                description="Measured calibration distance in meters",
            ),
            DeclareLaunchArgument(
                "observation_timeout_sec",
                default_value="0.5",
                description="Time before the current detection is considered stale",
            ),
            DeclareLaunchArgument(
                "print_period_sec",
                default_value="0.25",
                description="Command-line report interval while TNT is visible",
            ),
            DeclareLaunchArgument(
                "bbox_area_window_size",
                default_value="5",
                description="Number of consecutive box areas to average",
            ),
            Node(
                package="search_and_destroy",
                executable="tnt_distance_monitor",
                name="tnt_distance_monitor",
                output="screen",
                parameters=[
                    {
                        "detection_source": detection_source,
                        "minimum_confidence": ParameterValue(
                            minimum_confidence,
                            value_type=float,
                        ),
                        "reference_bbox_area": ParameterValue(
                            reference_bbox_area,
                            value_type=float,
                        ),
                        "reference_distance_m": ParameterValue(
                            reference_distance_m,
                            value_type=float,
                        ),
                        "observation_timeout_sec": ParameterValue(
                            observation_timeout_sec,
                            value_type=float,
                        ),
                        "print_period_sec": ParameterValue(
                            print_period_sec,
                            value_type=float,
                        ),
                        "bbox_area_window_size": ParameterValue(
                            bbox_area_window_size,
                            value_type=int,
                        ),
                    }
                ],
            ),
        ]
    )
