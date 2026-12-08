"""Publish normalized TNT box area without controlling the camera or vehicle."""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String

from .detection_utils import parse_direct_detection, parse_tnt_detection


class BboxAreaMonitor(Node):
    """Report box width * height for tuning the action's stop_bbox_area."""

    def __init__(self):
        super().__init__("bbox_area_monitor")
        self.declare_parameter("detection_source", "direct")
        source = str(self.get_parameter("detection_source").value)
        if source not in ("direct", "udp"):
            raise ValueError("detection_source must be 'direct' or 'udp'")
        self.declare_parameter(
            "detection_topic", "/tnt/detection" if source == "direct" else "/tnt_detection",
        )
        self.declare_parameter("area_topic", "/tnt/bbox_area")
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("observation_timeout_sec", 0.5)
        self.minimum_confidence = float(self.get_parameter("minimum_confidence").value)
        self.timeout = float(self.get_parameter("observation_timeout_sec").value)
        if not math.isfinite(self.minimum_confidence) or not 0 <= self.minimum_confidence <= 1:
            raise ValueError("minimum_confidence must be in [0, 1]")
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("observation_timeout_sec must be positive and finite")
        self.parser = parse_direct_detection if source == "direct" else parse_tnt_detection
        self.publisher = self.create_publisher(
            Float32, str(self.get_parameter("area_topic").value), 10,
        )
        self.subscription = self.create_subscription(
            Float32MultiArray if source == "direct" else String,
            str(self.get_parameter("detection_topic").value), self.detection_callback, 10,
        )
        self.last_received = None
        self.last_log = float("-inf")
        self.width = self.height = 0.0
        self.has_target = False
        self.timer = self.create_timer(0.1, self.report)
        self.get_logger().info(
            f"Monitoring {self.get_parameter('detection_topic').value}; publishing "
            f"normalized width * height on {self.get_parameter('area_topic').value}"
        )

    def publish_area(self):
        """Publish area as a fraction of the whole image, between zero and one."""
        msg = Float32()
        msg.data = float(self.width * self.height)
        self.publisher.publish(msg)

    def detection_callback(self, msg):
        """Publish each received box, or zero for an invalid/absent target."""
        detection = self.parser(msg.data, self.minimum_confidence)
        self.last_received = time.monotonic()
        self.has_target = detection is not None
        self.width, self.height = detection[2:4] if detection else (0.0, 0.0)
        self.publish_area()

    def report(self):
        """Clear stale measurements and print a readable summary once a second."""
        now = time.monotonic()
        if self.last_received is None or now - self.last_received > self.timeout:
            self.has_target = False
            self.width = self.height = 0.0
            self.publish_area()
        if now - self.last_log >= 1.0:
            self.last_log = now
            area = self.width * self.height
            self.get_logger().info(
                f"width={self.width:.4f} height={self.height:.4f} "
                f"area={area:.4f} ({100 * area:.2f}% of image)"
                if self.has_target else "No fresh TNT detection; area=0.0000"
            )


def main(args=None):
    """Run the read-only box monitor alongside the existing detection stack."""
    rclpy.init(args=args)
    node = None
    try:
        node = BboxAreaMonitor()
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
