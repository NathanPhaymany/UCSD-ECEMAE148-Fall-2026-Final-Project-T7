"""Launch only the camera scan stage and its sensor-side dependencies."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    detection_source = LaunchConfiguration("detection_source")
    camera_serial_port = LaunchConfiguration("camera_serial_port")
    udp_port = LaunchConfiguration("udp_port")
    camera_fov_deg = LaunchConfiguration("camera_fov_deg")
    minimum_confidence = LaunchConfiguration("minimum_confidence")
    scan_rate_deg_s = LaunchConfiguration("scan_rate_deg_s")
    scan_step_deg = LaunchConfiguration("scan_step_deg")
    acquire_frames = LaunchConfiguration("acquire_frames")
    align_tolerance_deg = LaunchConfiguration("align_tolerance_deg")
    track_while_locked = LaunchConfiguration("track_while_locked")
    confirmation_center_tolerance = LaunchConfiguration(
        "confirmation_center_tolerance"
    )
    confirmation_area_ratio = LaunchConfiguration("confirmation_area_ratio")
    bbox_area_window_size = LaunchConfiguration("bbox_area_window_size")
    model_path = LaunchConfiguration("model_path")
    depthai_python = LaunchConfiguration("depthai_python")
    target_class_id = LaunchConfiguration("target_class_id")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "detection_source",
                default_value="udp",
                choices=["udp", "direct"],
                description="Use Pi-side UDP detections or start the OAK-D detector",
            ),
            DeclareLaunchArgument(
                "model_path",
                default_value="/home/projects/ros2_ws/model/V5",
                description="Extracted DepthAI model folder used for direct detection",
            ),
            DeclareLaunchArgument(
                "depthai_python",
                default_value="/home/projects/tnt_depthai_env/bin/python",
                description="Python interpreter with DepthAI installed",
            ),
            DeclareLaunchArgument(
                "target_class_id",
                default_value="0",
                description="Model class index for TNT detections",
            ),
            DeclareLaunchArgument(
                "camera_serial_port",
                default_value="/dev/serial/by-id/usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00",
                description="Serial port for the camera pan Arduino",
            ),
            DeclareLaunchArgument(
                "udp_port",
                default_value="5005",
                description="UDP port receiving Pi-side YOLO detections",
            ),
            DeclareLaunchArgument(
                "camera_fov_deg",
                default_value="70.0",
                description="Horizontal camera field of view in degrees",
            ),
            DeclareLaunchArgument(
                "minimum_confidence",
                default_value="0.5",
                description="Minimum confidence accepted for TNT detections",
            ),
            DeclareLaunchArgument(
                "scan_rate_deg_s",
                default_value="25.0",
                description="Camera sweep rate in degrees per second",
            ),
            DeclareLaunchArgument(
                "scan_step_deg",
                default_value="2.5",
                description="Camera movement per scan command in degrees",
            ),
            DeclareLaunchArgument(
                "acquire_frames",
                default_value="3",
                description="Consecutive TNT detections required to lock",
            ),
            DeclareLaunchArgument(
                "confirmation_center_tolerance",
                default_value="0.12",
                description="Maximum normalized center shift during confirmation",
            ),
            DeclareLaunchArgument(
                "confirmation_area_ratio",
                default_value="2.0",
                description="Maximum box-area ratio between confirmation frames",
            ),
            DeclareLaunchArgument(
                "bbox_area_window_size",
                default_value="5",
                description="Number of consecutive box areas to average",
            ),
            DeclareLaunchArgument(
                "align_tolerance_deg",
                default_value="3.0",
                description="Image centering tolerance in degrees",
            ),
            DeclareLaunchArgument(
                "track_while_locked",
                default_value="true",
                description="Keep TNT centered while detections continue",
            ),
            *[
                DeclareLaunchArgument(name, default_value=value)
                for name, value in (
                    ("pause_confidence", "0.7"),
                    ("settle_sec", "0.3"),
                    ("confirmation_timeout_sec", "1.5"),
                    ("retry_delay_sec", "0.5"),
                    ("align_gain", "0.25"),
                    ("max_align_step_deg", "2.0"),
                    ("align_resume_tolerance_deg", "5.0"),
                    ("tracking_settle_sec", "0.6"),
                )
            ],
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
                executable="tnt_detector",
                prefix=depthai_python,
                condition=LaunchConfigurationEquals("detection_source", "direct"),
                name="tnt_detection",
                output="screen",
                parameters=[
                    {
                        "model_path": model_path,
                        "target_class_id": ParameterValue(
                            target_class_id,
                            value_type=int,
                        ),
                        "minimum_confidence": ParameterValue(
                            minimum_confidence,
                            value_type=float,
                        ),
                    }
                ],
            ),
            Node(
                package="search_and_destroy",
                executable="servo_turn",
                name="servo_turn_node",
                output="screen",
                parameters=[{"serial_port": camera_serial_port}],
            ),
            Node(
                package="search_and_destroy",
                executable="tnt_scan_stage_v2",
                name="tnt_scan_stage_v2",
                output="screen",
                parameters=[
                    {
                        **{
                            name: ParameterValue(LaunchConfiguration(name), value_type=float)
                            for name in ("pause_confidence", "settle_sec",
                                         "confirmation_timeout_sec", "retry_delay_sec",
                                         "align_gain", "max_align_step_deg",
                                         "align_resume_tolerance_deg", "tracking_settle_sec")
                        },
                        "camera_fov_deg": camera_fov_deg,
                        "detection_source": detection_source,
                        "minimum_confidence": minimum_confidence,
                        "scan_rate_deg_s": ParameterValue(
                            scan_rate_deg_s,
                            value_type=float,
                        ),
                        "scan_step_deg": ParameterValue(
                            scan_step_deg,
                            value_type=float,
                        ),
                        "acquire_frames": ParameterValue(
                            acquire_frames,
                            value_type=int,
                        ),
                        "align_tolerance_deg": ParameterValue(
                            align_tolerance_deg,
                            value_type=float,
                        ),
                        "track_while_locked": ParameterValue(
                            track_while_locked,
                            value_type=bool,
                        ),
                        "confirmation_center_tolerance": ParameterValue(
                            confirmation_center_tolerance,
                            value_type=float,
                        ),
                        "confirmation_area_ratio": ParameterValue(
                            confirmation_area_ratio,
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
