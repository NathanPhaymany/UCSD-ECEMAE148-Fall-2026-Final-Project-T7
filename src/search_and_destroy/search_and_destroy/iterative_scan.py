"""Fast sweep and repeated centroid-angle verification, without driving."""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, Float32MultiArray, String

from .detection_utils import parse_direct_observation, parse_tnt_observation
from .tnt_approach import bearing_from_detection, wrap_degrees


class IterativeScan(Node):
    """Sweep quickly, then iteratively move to the latest TNT centroid angle."""

    def __init__(self):
        super().__init__("iterative_scan_v3")
        self.declare_parameter("detection_source", "direct")
        self.source = str(self.get_parameter("detection_source").value)
        if self.source not in ("direct", "udp"):
            raise ValueError("detection_source must be direct or udp")
        self.declare_parameter("detection_topic", "/tnt/detection")
        self.declare_parameter("camera_angle_topic", "/camera/relative_angle")
        self.declare_parameter("camera_command_topic", "/camera/manual_servo_angle")
        self.declare_parameter("debug_topic", "/tnt_debug/iterative_scan")
        self.declare_parameter("camera_fov_deg", 70.0)
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("trigger_confidence", 0.7)
        self.declare_parameter("scan_rate_deg_s", 90.0)
        self.declare_parameter("centroid_move_rate_deg_s", 180.0)
        self.declare_parameter("scan_step_deg", 6.0)
        self.declare_parameter("settle_sec", 0.4)
        self.declare_parameter("verification_tolerance_deg", 5.0)
        self.declare_parameter("max_correction_deg", 45.0)
        self.declare_parameter("detection_timeout_sec", 1.0)
        self.declare_parameter("camera_feedback_timeout_sec", 2.0)
        self.declare_parameter("initial_scan_angle_deg", 0.0)

        self.fov = float(self.get_parameter("camera_fov_deg").value)
        self.minimum_confidence = float(self.get_parameter("minimum_confidence").value)
        self.trigger_confidence = float(self.get_parameter("trigger_confidence").value)
        self.scan_rate = float(self.get_parameter("scan_rate_deg_s").value)
        self.centroid_move_rate = float(
            self.get_parameter("centroid_move_rate_deg_s").value)
        self.scan_step = float(self.get_parameter("scan_step_deg").value)
        self.settle_sec = float(self.get_parameter("settle_sec").value)
        self.tolerance = float(self.get_parameter("verification_tolerance_deg").value)
        self.max_correction = float(self.get_parameter("max_correction_deg").value)
        self.detection_timeout = float(self.get_parameter("detection_timeout_sec").value)
        self.feedback_timeout = float(self.get_parameter("camera_feedback_timeout_sec").value)
        self.initial_scan_angle = float(self.get_parameter("initial_scan_angle_deg").value)
        self._validate()

        self.camera_angle = None
        self.camera_sequence = 0
        self.observation = None
        self.observation_stamp = 0.0
        self.last_valid_observation_stamp = 0.0
        self.detection_sequence = 0
        self.state = "waiting_for_camera"
        self.status = "waiting_for_camera_angle"
        self.direction = -1.0
        self.command_sequence = 0
        self.awaiting_feedback = False
        self.command_stamp = 0.0
        self.next_move_at = 0.0
        self.move_remaining = 0.0
        self.previous_estimate = None
        self.current_estimate = None
        self.verification_count = 0
        self.last_verification_sequence = -1
        self.last_command = 0.0

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.angle_sub = self.create_subscription(
            Float32, str(self.get_parameter("camera_angle_topic").value),
            self.angle_callback, qos)
        message_type = String if self.source == "udp" else Float32MultiArray
        callback = self.udp_detection_callback if self.source == "udp" else self.direct_detection_callback
        self.detection_sub = self.create_subscription(
            message_type, str(self.get_parameter("detection_topic").value), callback, 1)
        self.camera_pub = self.create_publisher(
            Float32, str(self.get_parameter("camera_command_topic").value), 10)
        self.debug_pub = self.create_publisher(
            String, str(self.get_parameter("debug_topic").value), 10)
        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info(
            f"Iterative scan v3 ready: {self.source} detections; "
            "camera only, no car commands")

    def _validate(self):
        values = (self.fov, self.minimum_confidence, self.trigger_confidence,
                  self.scan_rate, self.centroid_move_rate, self.scan_step,
                  self.settle_sec, self.tolerance,
                  self.max_correction, self.detection_timeout, self.feedback_timeout,
                  self.initial_scan_angle)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("iterative scan parameters must be finite")
        if not 0 < self.fov < 180:
            raise ValueError("camera_fov_deg must be in (0, 180)")
        if not 0 <= self.minimum_confidence <= self.trigger_confidence <= 1:
            raise ValueError("confidence thresholds must satisfy 0 <= minimum <= trigger <= 1")
        if (self.scan_rate <= 0 or self.centroid_move_rate <= 0
                or self.scan_step <= 0 or self.max_correction <= 0):
            raise ValueError("scan rate, step, and maximum correction must be positive")
        if self.settle_sec < 0 or self.tolerance <= 0:
            raise ValueError("settle time must be nonnegative and tolerance positive")
        if self.detection_timeout <= 0 or self.feedback_timeout <= 0:
            raise ValueError("timeouts must be positive")
        if not 0 <= self.initial_scan_angle <= 180:
            raise ValueError("initial_scan_angle_deg must be in [0, 180]")

    def angle_callback(self, msg):
        if math.isfinite(msg.data):
            self.camera_angle = float(msg.data)
            self.camera_sequence += 1

    def _store_observation(self, observation):
        self.observation = observation
        self.observation_stamp = time.monotonic()
        if observation is not None:
            self.last_valid_observation_stamp = self.observation_stamp
        self.detection_sequence += 1

    def direct_detection_callback(self, msg):
        self._store_observation(parse_direct_observation(msg.data, self.minimum_confidence))

    def udp_detection_callback(self, msg):
        self._store_observation(parse_tnt_observation(msg.data, self.minimum_confidence))

    def _command(self, delta, now, rate=None):
        if abs(delta) < 1e-4:
            return True
        # The servo subscription is created after it has connected to and
        # initialized the Arduino. Do not lose the first volatile command
        # while launch is still establishing the ROS connection.
        if self.camera_pub.get_subscription_count() < 1:
            self.status = "waiting_for_servo_subscriber"
            return False
        command = Float32()
        command.data = float(delta)
        self.camera_pub.publish(command)
        self.last_command = float(delta)
        self.awaiting_feedback = True
        self.command_sequence = self.camera_sequence
        self.command_stamp = now
        self.next_move_at = now + abs(delta) / (rate or self.scan_rate)
        self.move_remaining = abs(delta)
        return True

    def _camera_ready(self, now):
        if self.awaiting_feedback and self.camera_sequence != self.command_sequence:
            self.awaiting_feedback = False
        if self.awaiting_feedback:
            if now - self.command_stamp > self.feedback_timeout:
                self.status = "camera_feedback_timeout"
                self.state = "camera_fault"
                self.awaiting_feedback = False
            return False
        return now >= self.next_move_at

    def control_loop(self):
        now = time.monotonic()
        if self.camera_angle is None:
            self.status = "waiting_for_camera_angle"
            self.publish_debug()
            return
        ready = self._camera_ready(now)
        fresh = (self.observation is not None
                 and 0 <= now - self.observation_stamp <= self.detection_timeout)

        if self.state == "camera_fault":
            self.publish_debug()
            return

        if self.camera_pub.get_subscription_count() < 1:
            self.status = "waiting_for_servo_subscriber"
            self.publish_debug()
            return

        if self.state == "waiting_for_camera":
            self.state = "scanning"
            self.status = "scanning"
            # Start from the requested yaw; zero begins at the camera center.
            self._issue_toward(self.initial_scan_angle - self.camera_angle, now)
            self.publish_debug()
            return

        if self.state == "scanning":
            if fresh and self.observation[1] >= self.trigger_confidence:
                self.state = "verifying"
                self.status = "candidate_pausing_for_centroid"
                self.verification_count = 0
                self.last_verification_sequence = self.detection_sequence
                self.previous_estimate = None
                self.current_estimate = self._centroid_angle()
                self.next_move_at = max(self.next_move_at, now + self.settle_sec)
                self.publish_debug()
                return
            if not ready:
                self.publish_debug()
                return
            if self.direction < 0:
                distance = self.camera_angle + 180.0
                if distance <= 0.25:
                    self.direction = 1.0
                    self.publish_debug()
                    return
            else:
                distance = 180.0 - self.camera_angle
                if distance <= 0.25:
                    self.direction = -1.0
                    self.publish_debug()
                    return
            self._command(self.direction * min(self.scan_step, distance), now)
            self.status = "scanning"
            self.publish_debug()
            return

        if self.state == "verifying":
            if not fresh:
                if now - self.last_valid_observation_stamp > self.detection_timeout:
                    self.state = "scanning"
                    self.status = "candidate_lost_resuming_scan"
                    self.previous_estimate = None
                self.publish_debug()
                return
            if not ready or now < self.next_move_at:
                self.status = "settling_for_verification" if not self.awaiting_feedback else "waiting_for_camera_feedback"
                self.publish_debug()
                return
            if self.detection_sequence == self.last_verification_sequence:
                self.status = "waiting_for_new_detection"
                self.publish_debug()
                return
            estimate = self._centroid_angle()
            self.last_verification_sequence = self.detection_sequence
            self.current_estimate = estimate
            self.verification_count += 1
            if self.previous_estimate is not None:
                difference = abs(wrap_degrees(estimate - self.previous_estimate))
                if difference <= self.tolerance:
                    self.state = "locked"
                    self.status = "centroid_stable"
                    self.publish_debug()
                    return
                self.status = "verification_outside_tolerance"
            self.previous_estimate = estimate
            correction = wrap_degrees(estimate - self.camera_angle)
            correction = max(-self.max_correction,
                             min(self.max_correction, correction))
            self._command(correction, now, rate=self.centroid_move_rate)
            self.status = "moving_to_centroid"
            self.publish_debug()
            return

        if self.state == "locked":
            if fresh:
                self.current_estimate = self._centroid_angle()
            else:
                self.status = "locked_waiting_for_detection"
            self.publish_debug()

    def _issue_toward(self, delta, now):
        delta = max(-180.0 - self.camera_angle,
                    min(180.0 - self.camera_angle, delta))
        if abs(delta) <= 0.25:
            self.direction = -1.0
            return
        self._command(delta, now)

    def _centroid_angle(self):
        return bearing_from_detection(self.camera_angle, self.observation[0], self.fov)

    def publish_debug(self):
        now = time.monotonic()
        packet = {
            "version": 3,
            "state": self.state,
            "status": self.status,
            "detection_source": self.source,
            "camera_yaw_deg": self.camera_angle,
            "target_center_x": self.observation[0] if self.observation else None,
            "confidence": self.observation[1] if self.observation else None,
            "centroid_angle_deg": self.current_estimate,
            "previous_centroid_angle_deg": self.previous_estimate,
            "verification_count": self.verification_count,
            "verification_tolerance_deg": self.tolerance,
            "camera_command_deg": self.last_command,
            "observation_age_sec": max(0.0, now - self.observation_stamp),
            "publishes_car_commands": False,
        }
        msg = String()
        msg.data = json.dumps(packet, allow_nan=False)
        self.debug_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = IterativeScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
