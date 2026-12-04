"""Preview approach-controller outputs, with optional low-speed actuation."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String

from .detection_utils import parse_tnt_observation
from .tnt_approach import approach_command, bearing_from_detection


class ApproachDebug(Node):
    def __init__(self):
        super().__init__("approach_debug")
        self.declare_parameter("detection_topic", "/tnt_detection")
        self.declare_parameter("camera_angle_topic", "/camera/relative_angle")
        self.declare_parameter("debug_topic", "/tnt_debug/approach")
        self.declare_parameter("movement_request_topic", "/movement/request")
        self.declare_parameter("camera_fov_deg", 70.0)
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("approach_speed", 0.03)
        self.declare_parameter("stop_bbox_area", 0.12)
        self.declare_parameter("observation_timeout_sec", 0.5)
        self.declare_parameter("actuate", False)

        self.camera_fov = float(self.get_parameter("camera_fov_deg").value)
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.approach_speed = float(self.get_parameter("approach_speed").value)
        self.stop_bbox_area = float(self.get_parameter("stop_bbox_area").value)
        self.observation_timeout = float(
            self.get_parameter("observation_timeout_sec").value
        )
        self.actuate = bool(self.get_parameter("actuate").value)
        if not 0.0 < self.camera_fov < 180.0:
            raise ValueError("camera_fov_deg must be between 0 and 180")
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be between 0 and 1")
        if not 0.0 < self.approach_speed <= 0.03:
            raise ValueError("approach_speed must be in (0, 0.03]")
        if not 0.0 < self.stop_bbox_area <= 0.95:
            raise ValueError("stop_bbox_area must be in (0, 0.95]")
        if self.observation_timeout <= 0.0:
            raise ValueError("observation_timeout_sec must be positive")

        self.observation = None
        self.observation_stamp = 0.0
        self.camera_angle = None

        angle_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.detection_subscription = self.create_subscription(
            String,
            str(self.get_parameter("detection_topic").value),
            self.detection_callback,
            10,
        )
        self.angle_subscription = self.create_subscription(
            Float32,
            str(self.get_parameter("camera_angle_topic").value),
            self.camera_angle_callback,
            angle_qos,
        )
        self.debug_publisher = self.create_publisher(
            String,
            str(self.get_parameter("debug_topic").value),
            10,
        )
        self.drive_publisher = self.create_publisher(
            Twist,
            str(self.get_parameter("movement_request_topic").value),
            10,
        )
        self.timer = self.create_timer(0.1, self.update)
        mode = "LOW-SPEED ACTUATION ENABLED" if self.actuate else "PREVIEW ONLY"
        self.get_logger().info(
            f"Approach debug started ({mode}); results publish on "
            f"{self.get_parameter('debug_topic').value}"
        )

    def detection_callback(self, msg):
        self.observation = parse_tnt_observation(
            msg.data,
            self.minimum_confidence,
        )
        self.observation_stamp = time.monotonic()

    def camera_angle_callback(self, msg):
        if math.isfinite(msg.data):
            self.camera_angle = float(msg.data)

    def update(self):
        now = time.monotonic()
        observation = self.observation
        fresh = (
            observation is not None
            and now - self.observation_stamp <= self.observation_timeout
        )

        throttle = 0.0
        steering = 0.0
        bearing = None
        confidence = None
        bbox_area = None
        arrived = False
        if fresh and self.camera_angle is not None:
            center_x, confidence, width, height = observation
            bbox_area = width * height
            bearing = bearing_from_detection(
                self.camera_angle,
                center_x,
                self.camera_fov,
            )
            throttle, steering, arrived = approach_command(
                bearing,
                bbox_area,
                self.approach_speed,
                self.stop_bbox_area,
            )

        if self.actuate:
            command = Twist()
            command.linear.x = float(throttle)
            command.angular.z = float(steering)
            self.drive_publisher.publish(command)

        if not fresh:
            status = "waiting_for_detection"
        elif self.camera_angle is None:
            status = "waiting_for_camera_angle"
        elif arrived:
            status = "stop_threshold_reached"
        else:
            status = "approach_command_ready"

        message = String()
        message.data = json.dumps(
            {
                "status": status,
                "actuating": self.actuate,
                "camera_yaw_deg": self.camera_angle,
                "target_bearing_deg": bearing,
                "confidence": confidence,
                "bbox_area": bbox_area,
                "linear_x": throttle,
                "angular_z": steering,
                "arrived": arrived,
            },
            allow_nan=False,
        )
        self.debug_publisher.publish(message)

    def destroy_node(self):
        if self.actuate:
            command = Twist()
            self.drive_publisher.publish(command)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ApproachDebug()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
