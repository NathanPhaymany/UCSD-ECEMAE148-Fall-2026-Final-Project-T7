"""Standalone camera sweep, TNT acquisition, and visual tracking stage."""

import json
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, Float32MultiArray, String

from .detection_utils import parse_direct_observation, parse_tnt_observation
from .scan_confirmation import ScanConfirmation
from .camera_alignment import CameraAlignment
from .tnt_approach import bearing_from_detection, wrap_degrees


class TntScanStageV2(Node):
    """Pan the camera to find TNT, then center and track it without driving."""

    def __init__(self, node_name="tnt_scan_stage_v2", autonomous=True):
        super().__init__(node_name)
        self.publishes_car_commands = False
        self.declare_parameter("detection_source", "udp")
        self.detection_source = str(self.get_parameter("detection_source").value)
        if self.detection_source not in ("udp", "direct"):
            raise ValueError("detection_source must be 'udp' or 'direct'")
        self.declare_parameter(
            "detection_topic",
            "/tnt_detection" if self.detection_source == "udp" else "/tnt/detection",
        )
        self.declare_parameter("camera_angle_topic", "/camera/relative_angle")
        self.declare_parameter("camera_command_topic", "/camera/manual_servo_angle")
        self.declare_parameter("debug_topic", "/tnt_debug/scan_v2")
        self.declare_parameter("camera_fov_deg", 70.0)
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("observation_timeout_sec", 0.5)
        self.declare_parameter("target_lost_timeout_sec", 1.0)
        self.declare_parameter("scan_rate_deg_s", 25.0)
        self.declare_parameter("scan_step_deg", 2.5)
        self.declare_parameter("acquire_frames", 3)
        self.declare_parameter("align_tolerance_deg", 3.0)
        self.declare_parameter("align_resume_tolerance_deg", 5.0)
        self.declare_parameter("tracking_settle_sec", 0.6)
        self.declare_parameter("align_gain", 0.25)
        self.declare_parameter("max_align_step_deg", 2.0)
        self.declare_parameter("track_while_locked", True)
        self.declare_parameter("confirmation_center_tolerance", 0.12)
        self.declare_parameter("confirmation_area_ratio", 2.0)
        self.declare_parameter("bbox_area_window_size", 5)

        self.camera_fov = float(self.get_parameter("camera_fov_deg").value)
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.observation_timeout = float(
            self.get_parameter("observation_timeout_sec").value
        )
        self.target_lost_timeout = float(
            self.get_parameter("target_lost_timeout_sec").value
        )
        self.scan_rate = float(self.get_parameter("scan_rate_deg_s").value)
        self.scan_step = float(self.get_parameter("scan_step_deg").value)
        self.acquire_frames = int(self.get_parameter("acquire_frames").value)
        self.align_tolerance = float(
            self.get_parameter("align_tolerance_deg").value
        )
        self.align_gain = float(self.get_parameter("align_gain").value)
        self.max_align_step = float(
            self.get_parameter("max_align_step_deg").value
        )
        self.track_while_locked = bool(
            self.get_parameter("track_while_locked").value
        )
        self.bbox_area_window_size = int(
            self.get_parameter("bbox_area_window_size").value
        )
        self.declare_parameter("pause_confidence", 0.7)
        self.declare_parameter("settle_sec", 0.3)
        self.declare_parameter("confirmation_timeout_sec", 1.5)
        self.declare_parameter("retry_delay_sec", 0.5)
        self.confirmation = ScanConfirmation(
            pause_confidence=float(self.get_parameter("pause_confidence").value),
            settle_sec=float(self.get_parameter("settle_sec").value),
            timeout_sec=float(self.get_parameter("confirmation_timeout_sec").value),
            retry_delay_sec=float(self.get_parameter("retry_delay_sec").value),
            acquire_frames=self.acquire_frames,
            minimum_confidence=self.minimum_confidence,
            observation_timeout=self.observation_timeout,
            center_tolerance=float(
                self.get_parameter("confirmation_center_tolerance").value
            ),
            area_ratio=float(
                self.get_parameter("confirmation_area_ratio").value
            ),
        )
        self.bbox_area_samples = deque(maxlen=self.bbox_area_window_size)
        self.bbox_area_raw = None
        self.bbox_area_average = None
        self._validate_parameters()
        self.alignment = CameraAlignment(
            gain=self.align_gain,
            max_step=self.max_align_step,
            tolerance=self.align_tolerance,
            resume_tolerance=float(self.get_parameter("align_resume_tolerance_deg").value),
            settle_sec=float(self.get_parameter("tracking_settle_sec").value),
            observation_timeout=self.observation_timeout,
            track_while_locked=self.track_while_locked,
        )

        self.camera_angle = None
        self.camera_angle_sequence = 0
        self.observation = None
        self.observation_stamp = 0.0
        self.detection_sequence = 0
        self.processed_detection_sequence = 0
        self.alignment_detection_sequence = -1
        self.consecutive_detections = 0
        self.last_target_stamp = 0.0
        self.state = "waiting_for_camera"
        self.status = "waiting_for_camera_angle"
        self.scan_direction = -1.0
        self.next_scan_command_at = 0.0
        self.awaiting_camera_feedback = False
        self.command_angle_sequence = 0
        self.last_camera_command_at = 0.0
        self.camera_command = 0.0
        self.target_bearing = None
        self.alignment_error = None
        self.target_center_x = None
        self.target_confidence = None
        self._last_state_log = None

        angle_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.camera_angle_subscription = self.create_subscription(
            Float32,
            str(self.get_parameter("camera_angle_topic").value),
            self.camera_angle_callback,
            angle_qos,
        )
        self.detection_subscription = self.create_subscription(
            String if self.detection_source == "udp" else Float32MultiArray,
            str(self.get_parameter("detection_topic").value),
            self.detection_callback,
            10,
        )
        self.camera_publisher = self.create_publisher(
            Float32,
            str(self.get_parameter("camera_command_topic").value),
            10,
        )
        self.debug_publisher = self.create_publisher(
            String,
            str(self.get_parameter("debug_topic").value),
            10,
        )
        self.timer = self.create_timer(0.05, self.control_loop) if autonomous else None
        self.get_logger().info(
            "V2 camera tracker ready. "
            f"Detection source: {self.detection_source} on "
            f"{self.get_parameter('detection_topic').value}. "
            f"Status is published on {self.get_parameter('debug_topic').value}."
        )

    def _validate_parameters(self):
        numeric_values = (
            self.camera_fov,
            self.minimum_confidence,
            self.observation_timeout,
            self.target_lost_timeout,
            self.scan_rate,
            self.scan_step,
            self.align_tolerance,
            self.align_gain,
            self.max_align_step,
        )
        if not all(math.isfinite(value) for value in numeric_values):
            raise ValueError("scan stage numeric parameters must be finite")
        if not 0.0 < self.camera_fov < 180.0:
            raise ValueError("camera_fov_deg must be between 0 and 180")
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be between 0 and 1")
        if self.observation_timeout <= 0.0:
            raise ValueError("observation_timeout_sec must be positive")
        if self.target_lost_timeout <= self.observation_timeout:
            raise ValueError(
                "target_lost_timeout_sec must exceed observation_timeout_sec"
            )
        if self.scan_rate <= 0.0 or self.scan_step <= 0.0:
            raise ValueError("scan_rate_deg_s and scan_step_deg must be positive")
        if self.acquire_frames < 1:
            raise ValueError("acquire_frames must be at least 1")
        if self.bbox_area_window_size < 1:
            raise ValueError("bbox_area_window_size must be at least 1")
        if self.align_tolerance <= 0.0:
            raise ValueError("align_tolerance_deg must be positive")
        if not 0.0 < self.align_gain <= 1.0:
            raise ValueError("align_gain must be in (0, 1]")
        if self.max_align_step <= 0.0:
            raise ValueError("max_align_step_deg must be positive")

    def camera_angle_callback(self, msg):
        if math.isfinite(msg.data):
            self.camera_angle = float(msg.data)
            self.camera_angle_sequence += 1

    def reset_search(self):
        """Restart acquisition while preserving any outstanding camera ACK wait."""
        self.confirmation.reset(self.detection_sequence)
        self.alignment.reset()
        self.bbox_area_samples.clear()
        self.bbox_area_raw = None
        self.bbox_area_average = None
        self.consecutive_detections = 0
        self.last_target_stamp = 0.0
        self.state = "waiting_for_camera"
        self.status = "waiting_for_camera_angle"
        self.scan_direction = -1.0
        self.target_bearing = None
        self.alignment_error = None
        self.target_center_x = None
        self.target_confidence = None
        self._last_state_log = None

    def detection_callback(self, msg):
        parser = (parse_tnt_observation if self.detection_source == "udp"
                  else parse_direct_observation)
        self.observation = parser(
            msg.data,
            self.minimum_confidence,
        )
        if self.observation is None:
            self.bbox_area_samples.clear()
            self.bbox_area_raw = None
            self.bbox_area_average = None
        else:
            _center_x, _confidence, width, height = self.observation
            self.bbox_area_raw = width * height
            self.bbox_area_samples.append(self.bbox_area_raw)
            self.bbox_area_average = sum(self.bbox_area_samples) / len(
                self.bbox_area_samples
            )
        self.observation_stamp = time.monotonic()
        self.detection_sequence += 1

    def control_loop(self):
        now = time.monotonic()
        if self.camera_angle is None:
            self.status = "waiting_for_camera_angle"
            self.publish_debug()
            return

        self._process_detections(now)
        if self.state == "waiting_for_camera":
            self._set_state("positioning", "moving_camera_to_scan_start")

        if self.state == "aligning":
            self._update_alignment(now)
        else:
            self._update_scan(now)

        self.publish_debug()

    def _process_detections(self, now):
        fresh = (
            self.observation is not None
            and now - self.observation_stamp <= self.observation_timeout
        )

        if self.state == "aligning":
            if fresh:
                self.last_target_stamp = self.observation_stamp
            elif now - self.last_target_stamp > self.target_lost_timeout:
                self.consecutive_detections = 0
                self.confirmation.reset(self.detection_sequence)
                self.processed_detection_sequence = self.detection_sequence
                self._set_state("scanning", "target_lost_resuming_scan")
            return

        camera_ready = (
            not self.awaiting_camera_feedback
            or self.camera_angle_sequence != self.command_angle_sequence
        ) and now >= self.next_scan_command_at
        event = self.confirmation.update(
            now, self.detection_sequence, self.observation_stamp,
            self.observation[1] if fresh else None, camera_ready,
            self.observation if fresh else None,
        )
        self.consecutive_detections = self.confirmation.count
        if event == "paused":
            self._set_state("confirming", "candidate_detected_pausing")
        elif event == "confirmed":
            self.alignment.reset()
            self.alignment_detection_sequence = self.detection_sequence - 1
            self.last_target_stamp = self.observation_stamp
            self._set_state("aligning", "target_confirmed_aligning")
        elif event == "expired":
            self._set_state("scanning", "candidate_not_confirmed_resuming_scan")
        elif self.state == "confirming":
            self.status = (
                "settling_camera" if self.confirmation.ready_at is None
                or now < self.confirmation.ready_at
                else "waiting_for_confirmation"
            )

    def _update_scan(self, now):
        if self.state == "confirming":
            # Stop issuing increments; an already-issued move may still finish.
            return
        if self.awaiting_camera_feedback:
            if self.camera_angle_sequence == self.command_angle_sequence:
                if now - self.last_camera_command_at > 1.0:
                    self.status = "waiting_for_camera_feedback"
                return
            self.awaiting_camera_feedback = False

        if now < self.next_scan_command_at:
            self.status = "scanning"
            return

        if self.state == "positioning":
            remaining = 180.0 - self.camera_angle
            if remaining <= 0.25:
                self.scan_direction = -1.0
                self._set_state("scanning", "scanning_for_tnt")
                self.next_scan_command_at = now
                return
            delta = min(self.scan_step, remaining)
            self._send_camera_delta(delta, now)
            self.status = "positioning_camera"
            return

        # Sweep between the camera's mechanical endpoints. Reverse at each
        # endpoint so later sweeps cover the full field without commanding
        # beyond the servo travel.
        if self.scan_direction < 0.0:
            remaining = self.camera_angle + 180.0
            if remaining <= 0.25:
                self.scan_direction = 1.0
                self.status = "scanning"
                return
            delta = -min(self.scan_step, remaining)
        else:
            remaining = 180.0 - self.camera_angle
            if remaining <= 0.25:
                self.scan_direction = -1.0
                self.status = "scanning"
                return
            delta = min(self.scan_step, remaining)
        self._send_camera_delta(delta, now)
        self.status = "scanning"

    def _update_alignment(self, now):
        camera_ready = (
            not self.awaiting_camera_feedback
            or self.camera_angle_sequence != self.command_angle_sequence
        )
        if camera_ready:
            self.awaiting_camera_feedback = False

        error = None
        if self.observation is not None:
            center_x, confidence, _width, _height = self.observation
            bearing = bearing_from_detection(
                self.camera_angle, center_x, self.camera_fov,
            )
            error = wrap_degrees(bearing - self.camera_angle)
            self.target_bearing = bearing
            self.alignment_error = error
            self.target_center_x = center_x
            self.target_confidence = confidence
        else:
            self.target_bearing = None
            self.alignment_error = None
            self.target_center_x = None
            self.target_confidence = None

        correction, self.status = self.alignment.update(
            now, self.detection_sequence, self.observation_stamp, error,
            camera_ready, self.next_scan_command_at,
        )
        if correction:
            # Do not repeatedly push into the mechanical endpoint.
            correction = max(-180.0 - self.camera_angle,
                             min(180.0 - self.camera_angle, correction))
            if abs(correction) < 1e-4:
                self.alignment.pending = False
                self.status = "camera_limit_reached"
                return
            self._send_camera_delta(correction, now)

    def _send_camera_delta(self, delta, now):
        if abs(delta) < 1e-4:
            return
        command = Float32()
        command.data = float(delta)
        self.camera_publisher.publish(command)
        self.camera_command = float(delta)
        self.awaiting_camera_feedback = True
        self.command_angle_sequence = self.camera_angle_sequence
        self.last_camera_command_at = now
        self.next_scan_command_at = now + abs(delta) / self.scan_rate

    def _set_state(self, state, status):
        self.state = state
        self.status = status
        if state != self._last_state_log:
            self.get_logger().info(f"Scan stage: {status}")
            self._last_state_log = state

    def publish_debug(self):
        packet = {
            "state": self.state,
            "status": self.status,
            "camera_yaw_deg": self.camera_angle,
            "target_center_x": self.target_center_x,
            "target_bearing_deg": self.target_bearing,
            "alignment_error_deg": self.alignment_error,
            "confidence": self.target_confidence,
            "bbox_area_raw": self.bbox_area_raw,
            "bbox_area_average": self.bbox_area_average,
            "bbox_area_window_size": self.bbox_area_window_size,
            "scan_direction": self.scan_direction,
            "camera_command_deg": self.camera_command,
            "detections_to_lock": min(
                self.consecutive_detections,
                self.acquire_frames,
            ),
            "track_while_locked": self.track_while_locked,
            "publishes_car_commands": self.publishes_car_commands,
            "detection_source": self.detection_source,
            "pause_confidence": self.confirmation.pause_confidence,
            "confirmation_count": self.confirmation.count,
            "tracking_settle_sec": self.alignment.settle_sec,
            "max_align_step_deg": self.alignment.max_step,
            "observation_age_sec": max(0.0, time.monotonic() - self.observation_stamp),
        }
        message = String()
        message.data = json.dumps(packet, allow_nan=False)
        self.debug_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TntScanStageV2()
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
