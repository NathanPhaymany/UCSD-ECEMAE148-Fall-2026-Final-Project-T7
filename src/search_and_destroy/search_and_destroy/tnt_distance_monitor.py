"""Print TNT bounding-box area and a calibrated distance estimate."""

import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from .detection_utils import (
    parse_direct_observation,
    parse_tnt_observation,
)


def estimate_distance_m(bbox_area, reference_bbox_area, reference_distance_m):
    """Estimate range using the inverse-square relationship of image area."""
    values = (bbox_area, reference_bbox_area, reference_distance_m)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("distance estimate inputs must be finite")
    if bbox_area <= 0.0 or reference_bbox_area <= 0.0:
        raise ValueError("bounding-box areas must be positive")
    if reference_distance_m <= 0.0:
        raise ValueError("reference_distance_m must be positive")
    return reference_distance_m * math.sqrt(reference_bbox_area / bbox_area)


class TntDistanceMonitor(Node):
    """Observe either supported detection topic and report area and range."""

    def __init__(self):
        super().__init__("tnt_distance_monitor")
        self.declare_parameter("detection_source", "udp")
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("reference_bbox_area", 0.0)
        self.declare_parameter("reference_distance_m", 0.0)
        self.declare_parameter("observation_timeout_sec", 0.5)
        self.declare_parameter("print_period_sec", 0.25)
        self.declare_parameter("bbox_area_window_size", 5)

        self.detection_source = str(
            self.get_parameter("detection_source").value
        )
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.reference_bbox_area = float(
            self.get_parameter("reference_bbox_area").value
        )
        self.reference_distance_m = float(
            self.get_parameter("reference_distance_m").value
        )
        self.observation_timeout = float(
            self.get_parameter("observation_timeout_sec").value
        )
        self.print_period = float(
            self.get_parameter("print_period_sec").value
        )
        self.bbox_area_window_size = int(
            self.get_parameter("bbox_area_window_size").value
        )

        if self.detection_source not in ("udp", "direct"):
            raise ValueError("detection_source must be 'udp' or 'direct'")
        if (
            not math.isfinite(self.minimum_confidence)
            or not 0.0 <= self.minimum_confidence <= 1.0
        ):
            raise ValueError("minimum_confidence must be between 0 and 1")
        calibration_values = (
            self.reference_bbox_area,
            self.reference_distance_m,
        )
        if not all(
            math.isfinite(value) and value >= 0.0
            for value in calibration_values
        ):
            raise ValueError("distance calibration values must be finite and nonnegative")
        if self.reference_bbox_area > 1.0:
            raise ValueError("reference_bbox_area must not exceed 1.0")
        if (self.reference_bbox_area == 0.0) != (
            self.reference_distance_m == 0.0
        ):
            raise ValueError(
                "Set both reference_bbox_area and reference_distance_m, or neither"
            )
        if (
            not math.isfinite(self.observation_timeout)
            or self.observation_timeout <= 0.0
        ):
            raise ValueError("observation_timeout_sec must be positive")
        if (
            not math.isfinite(self.print_period)
            or self.print_period <= 0.0
        ):
            raise ValueError("print_period_sec must be positive")
        if self.bbox_area_window_size < 1:
            raise ValueError("bbox_area_window_size must be at least 1")

        topic, message_type = (
            ("/tnt_detection", String)
            if self.detection_source == "udp"
            else ("/tnt/detection", Float32MultiArray)
        )
        self._observation = None
        self._last_message_time = None
        self._reported_state = None
        self._area_samples = deque(maxlen=self.bbox_area_window_size)
        self._raw_bbox_area = None
        self._average_bbox_area = None
        self.subscription = self.create_subscription(
            message_type,
            topic,
            self.detection_callback,
            10,
        )
        self.timer = self.create_timer(self.print_period, self.report)
        self.get_logger().info(
            f"Monitoring {self.detection_source} detections on {topic}"
        )

    def detection_callback(self, msg):
        if self.detection_source == "udp":
            observation = parse_tnt_observation(
                msg.data,
                self.minimum_confidence,
            )
        else:
            observation = parse_direct_observation(
                msg.data,
                self.minimum_confidence,
            )
        now = time.monotonic()
        if (
            observation is None
            or self._last_message_time is None
            or now - self._last_message_time > self.observation_timeout
        ):
            self._area_samples.clear()
        if observation is None:
            self._raw_bbox_area = None
            self._average_bbox_area = None
        else:
            _center_x, _confidence, width, height = observation
            self._raw_bbox_area = width * height
            self._area_samples.append(self._raw_bbox_area)
            self._average_bbox_area = sum(self._area_samples) / len(
                self._area_samples
            )
        self._observation = observation
        self._last_message_time = now

    def report(self):
        now = time.monotonic()
        if self._last_message_time is None:
            self.report_state(
                "waiting",
                "Waiting for TNT detection messages.",
            )
            return

        age = now - self._last_message_time
        if age > self.observation_timeout:
            self.report_state(
                "stale",
                f"Detection input is stale ({age:.2f} s); no current estimate.",
            )
            return

        if self._observation is None:
            self.report_state(
                "no_target",
                "No valid TNT detection in the latest message.",
            )
            return

        center_x, confidence, width, height, *_optional = self._observation
        raw_bbox_area = width * height
        bbox_area = self._average_bbox_area or raw_bbox_area
        if self.reference_bbox_area > 0.0:
            distance_m = estimate_distance_m(
                bbox_area,
                self.reference_bbox_area,
                self.reference_distance_m,
            )
            distance_text = f"{distance_m:.2f} m"
        else:
            distance_text = "uncalibrated"

        self._reported_state = "target"
        self.get_logger().info(
            f"bbox_area_raw={raw_bbox_area:.5f}, "
            f"bbox_area_average={bbox_area:.5f} "
            f"({100.0 * bbox_area:.2f}% of frame), "
            f"estimated_distance={distance_text}, confidence={confidence:.2f}, "
            f"center_x={center_x:.3f}"
        )

    def report_state(self, state, message):
        if state != self._reported_state:
            self.get_logger().info(message)
            self._reported_state = state


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TntDistanceMonitor()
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
