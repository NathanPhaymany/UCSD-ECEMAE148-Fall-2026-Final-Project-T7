"""ROS 2 action server for scanning, locating, and approaching a TNT target."""

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from search_and_destroy_interfaces.action import SearchTnt
from std_msgs.msg import Float32, String

from .tnt_approach import approach_command, bearing_from_detection


class TntSearchActionServer(Node):
    """Coordinate the camera servo, YOLO detections, and car steering."""

    def __init__(self):
        super().__init__("tnt_search_action_server")
        self.declare_parameter("action_name", "/search_tnt")
        self.declare_parameter("detection_topic", "/tnt_detection")
        self.declare_parameter("camera_angle_topic", "/camera/relative_angle")
        self.declare_parameter("camera_command_topic", "/camera/manual_servo_angle")
        self.declare_parameter("movement_request_topic", "/movement/request")
        self.declare_parameter("camera_fov_deg", 70.0)
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("observation_timeout_sec", 0.5)
        self.declare_parameter("scan_step_deg", 3.0)
        self.declare_parameter("control_period_sec", 0.1)
        self.declare_parameter("camera_alignment_tolerance_deg", 1.0)

        self.observation_timeout = float(
            self.get_parameter("observation_timeout_sec").value
        )
        self.scan_step_deg = float(self.get_parameter("scan_step_deg").value)
        self.control_period = float(self.get_parameter("control_period_sec").value)
        self.camera_alignment_tolerance = float(
            self.get_parameter("camera_alignment_tolerance_deg").value
        )
        self.camera_fov_deg = float(self.get_parameter("camera_fov_deg").value)
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        if self.observation_timeout <= 0.0:
            raise ValueError("observation_timeout_sec must be positive")
        if (
            self.scan_step_deg <= 0.0
            or self.control_period <= 0.0
            or not math.isfinite(self.camera_alignment_tolerance)
            or not 0.0 < self.camera_alignment_tolerance <= 180.0
        ):
            raise ValueError(
                "scan_step_deg, control_period_sec, and "
                "camera_alignment_tolerance_deg must be valid"
            )
        if not 0.0 < self.camera_fov_deg < 180.0:
            raise ValueError("camera_fov_deg must be between 0 and 180")
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be between 0 and 1")

        self.camera_publisher = self.create_publisher(
            Float32,
            str(self.get_parameter("camera_command_topic").value),
            10,
        )
        self.movement_publisher = self.create_publisher(
            Twist,
            str(self.get_parameter("movement_request_topic").value),
            10,
        )

        self._state_lock = threading.Lock()
        self._camera_angle = None
        self._camera_angle_stamp = 0.0
        self._detection = None
        self._detection_stamp = 0.0
        self._detection_sequence = 0
        self._goal_active = False

        angle_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.angle_subscription = self.create_subscription(
            Float32,
            str(self.get_parameter("camera_angle_topic").value),
            self.camera_angle_callback,
            angle_qos,
        )
        self.detection_subscription = self.create_subscription(
            String,
            str(self.get_parameter("detection_topic").value),
            self.detection_callback,
            10,
        )

        self.action_server = ActionServer(
            self,
            SearchTnt,
            str(self.get_parameter("action_name").value),
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(
            f"TNT search action ready at "
            f"{self.get_parameter('action_name').value}"
        )

    def camera_angle_callback(self, msg):
        if not math.isfinite(msg.data):
            return
        with self._state_lock:
            self._camera_angle = float(msg.data)
            self._camera_angle_stamp = time.monotonic()

    def detection_callback(self, msg):
        observation = None
        try:
            packet = json.loads(msg.data)
            target = packet.get("target")
            if (
                packet.get("stream_alive") is True
                and packet.get("receiver_status") == "receiving"
                and packet.get("detected") is True
                and isinstance(target, dict)
            ):
                box = target.get("bbox")
                if isinstance(box, dict):
                    center_x = float(target["center_x"])
                    confidence = float(target["confidence"])
                    xmin = float(box["xmin"])
                    ymin = float(box["ymin"])
                    xmax = float(box["xmax"])
                    ymax = float(box["ymax"])
                    values = (center_x, confidence, xmin, ymin, xmax, ymax)
                    if (
                        all(math.isfinite(value) for value in values)
                        and 0.0 <= center_x <= 1.0
                        and self.minimum_confidence <= confidence <= 1.0
                        and 0.0 <= xmin < xmax <= 1.0
                        and 0.0 <= ymin < ymax <= 1.0
                    ):
                        observation = (
                            center_x,
                            confidence,
                            xmax - xmin,
                            ymax - ymin,
                        )
        except (ValueError, TypeError, KeyError, AttributeError):
            # Malformed packets clear the observation and therefore stop motion.
            observation = None

        with self._state_lock:
            self._detection = observation
            self._detection_stamp = time.monotonic()
            self._detection_sequence += 1

    def goal_callback(self, goal):
        values = (
            goal.scan_rate_deg_s,
            goal.approach_speed,
            goal.stop_bbox_area,
            goal.timeout_sec,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning(
                "Rejected TNT search goal with non-finite values"
            )
            return GoalResponse.REJECT
        if not 0.1 <= goal.scan_rate_deg_s <= 90.0:
            self.get_logger().warning("scan_rate_deg_s must be in [0.1, 90]")
            return GoalResponse.REJECT
        if not 0.0 < goal.approach_speed <= 0.1:
            self.get_logger().warning("approach_speed must be in (0, 0.1]")
            return GoalResponse.REJECT
        if not 0.001 <= goal.stop_bbox_area <= 0.95:
            self.get_logger().warning("stop_bbox_area must be in [0.001, 0.95]")
            return GoalResponse.REJECT
        if not 1.0 <= goal.timeout_sec <= 600.0:
            self.get_logger().warning("timeout_sec must be in [1, 600]")
            return GoalResponse.REJECT

        with self._state_lock:
            if self._goal_active:
                return GoalResponse.REJECT
            self._goal_active = True
        return GoalResponse.ACCEPT

    @staticmethod
    def cancel_callback(_goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = SearchTnt.Result()
        deadline = time.monotonic() + float(goal.timeout_sec)
        success = False
        target_acquired = False
        message = "Search timed out before the TNT reached the stopping threshold."
        target_bearing = 0.0
        confidence = 0.0

        self.publish_drive(0.0, 0.0)
        self.get_logger().info("Starting TNT camera search")
        try:
            camera_angle = self.wait_for_camera_angle(goal_handle, deadline)
            if camera_angle is None:
                message = "No recent camera angle received from the servo node."
            else:
                target = self.search_until_found(
                    goal_handle,
                    deadline,
                    float(goal.scan_rate_deg_s),
                )
                target_acquired = target is not None

                while target is not None and time.monotonic() < deadline:
                    if goal_handle.is_cancel_requested:
                        break

                    target_bearing, confidence, bbox_area = target
                    throttle, steering, arrived = approach_command(
                        target_bearing,
                        bbox_area,
                        float(goal.approach_speed),
                        float(goal.stop_bbox_area),
                    )
                    if arrived:
                        success = True
                        message = "TNT reached the configured image-size threshold."
                        break

                    self.publish_drive(throttle, steering)
                    self.publish_feedback(
                        goal_handle,
                        phase="aligning_camera",
                        scan_progress=1.0,
                        target_bearing=target_bearing,
                        confidence=confidence,
                    )
                    camera_angle = self.latest_camera_angle()
                    if camera_angle is None:
                        self.publish_drive(0.0, 0.0)
                        target = self.search_until_found(
                            goal_handle,
                            deadline,
                            float(goal.scan_rate_deg_s),
                        )
                        target_acquired = target is not None or target_acquired
                        continue

                    # The servo command is incremental; aim at the absolute
                    # camera yaw calculated from the target detection.
                    camera_delta = target_bearing - camera_angle
                    if abs(camera_delta) > self.camera_alignment_tolerance:
                        self.publish_camera_delta(camera_delta)

                    aligned = self.wait_for_camera_alignment(
                        goal_handle,
                        deadline,
                        target_bearing,
                        throttle,
                        steering,
                        confidence,
                    )
                    if not aligned:
                        break

                    # Only use detections published after the camera has
                    # reached the previous bearing.
                    sequence, _, _ = self.detection_snapshot()
                    target = self.wait_for_reacquisition(
                        goal_handle,
                        deadline,
                        sequence,
                        target_bearing,
                        throttle,
                        steering,
                        confidence,
                    )

                    if target is None:
                        self.publish_drive(0.0, 0.0)
                        if (
                            goal_handle.is_cancel_requested
                            or time.monotonic() >= deadline
                        ):
                            break
                        self.get_logger().info(
                            "TNT not reacquired after camera alignment; "
                            "restarting camera sweep"
                        )
                        target = self.search_until_found(
                            goal_handle,
                            deadline,
                            float(goal.scan_rate_deg_s),
                        )
                        target_acquired = target is not None or target_acquired

                if (
                    target_acquired
                    and not success
                    and not goal_handle.is_cancel_requested
                ):
                    message = (
                        "TNT was detected, but the approach did not reach its "
                        "stopping threshold before timeout."
                    )
        except Exception as error:
            # Keep a failed action from leaving stale drive commands.
            self.get_logger().error(f"TNT search failed: {error}")
            message = f"TNT search failed: {error}"
        finally:
            self.publish_drive(0.0, 0.0)
            with self._state_lock:
                self._goal_active = False

        result.success = success
        result.message = message
        result.target_bearing_deg = float(target_bearing)
        result.confidence = float(confidence)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(message)
        return result

    def search_for_target(self, goal_handle, deadline, scan_rate_deg_s):
        """Move to the scan start and sweep one full camera revolution."""
        camera_angle = self.wait_for_camera_angle(goal_handle, deadline)
        if camera_angle is None:
            return None

        step_size = min(
            self.scan_step_deg,
            scan_rate_deg_s * self.control_period,
        )
        last_sequence, _, _ = self.detection_snapshot()
        consecutive_detections = 0

        # The servo has a 360-degree camera range mapped to its 0..270-degree
        # travel. Move to the +180-degree endpoint, then sweep to -180 degrees.
        reposition = max(0.0, 180.0 - camera_angle)
        scan_segments = (
            (1.0, reposition, "positioning_camera"),
            (-1.0, 360.0, "scanning"),
        )
        for direction, distance, phase in scan_segments:
            travelled = 0.0
            while travelled < distance and time.monotonic() < deadline:
                if goal_handle.is_cancel_requested:
                    return None
                delta = min(step_size, distance - travelled)
                self.publish_camera_delta(direction * delta)
                sleep_for = min(
                    delta / scan_rate_deg_s,
                    max(0.0, deadline - time.monotonic()),
                )
                time.sleep(sleep_for)
                travelled += delta

                sequence, observation, stamp = self.detection_snapshot()
                if sequence != last_sequence:
                    last_sequence = sequence
                    if (
                        observation is not None
                        and time.monotonic() - stamp <= self.observation_timeout
                    ):
                        consecutive_detections += 1
                    else:
                        consecutive_detections = 0
                elif (
                    observation is None
                    or time.monotonic() - stamp > self.observation_timeout
                ):
                    consecutive_detections = 0

                if consecutive_detections >= 2 and observation is not None:
                    angle = self.latest_camera_angle()
                    if angle is not None:
                        center_x, confidence, width, height = observation
                        bearing = bearing_from_detection(
                            angle,
                            center_x,
                            self.camera_fov_deg,
                        )
                        self.publish_drive(0.0, 0.0)
                        self.get_logger().info(
                            f"TNT detected at {bearing:.1f} deg, "
                            f"confidence {confidence:.2f}"
                        )
                        return bearing, confidence, width * height

                progress = travelled / distance if distance > 0.0 else 1.0
                self.publish_feedback(
                    goal_handle,
                    phase=phase,
                    scan_progress=progress,
                    target_bearing=0.0,
                    confidence=0.0,
                )
        return None

    def search_until_found(self, goal_handle, deadline, scan_rate_deg_s):
        """Repeat full sweeps until a TNT is confirmed or the goal ends."""
        while time.monotonic() < deadline and not goal_handle.is_cancel_requested:
            target = self.search_for_target(
                goal_handle,
                deadline,
                scan_rate_deg_s,
            )
            if target is not None:
                return target
        return None

    def wait_for_camera_angle(self, goal_handle, deadline):
        wait_deadline = min(deadline, time.monotonic() + 3.0)
        while time.monotonic() < wait_deadline:
            if goal_handle.is_cancel_requested:
                return None
            angle = self.latest_camera_angle()
            if angle is not None:
                return angle
            time.sleep(0.05)
        return None

    def wait_for_camera_alignment(
        self,
        goal_handle,
        deadline,
        target_angle,
        throttle,
        steering,
        confidence,
    ):
        """Keep driving until the commanded camera angle is reached."""
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return False

            camera_angle = self.latest_camera_angle()
            if (
                camera_angle is not None
                and abs(target_angle - camera_angle)
                <= self.camera_alignment_tolerance
            ):
                return True

            self.publish_drive(throttle, steering)
            self.publish_feedback(
                goal_handle,
                phase="aligning_camera",
                scan_progress=1.0,
                target_bearing=target_angle,
                confidence=confidence,
            )
            time.sleep(
                min(
                    self.control_period,
                    max(0.0, deadline - time.monotonic()),
                )
            )
        return False

    def wait_for_reacquisition(
        self,
        goal_handle,
        deadline,
        previous_sequence,
        previous_bearing,
        throttle,
        steering,
        confidence,
    ):
        """Wait for two fresh detections after the camera finishes moving."""
        wait_deadline = min(
            deadline,
            time.monotonic() + self.observation_timeout,
        )
        last_sequence = previous_sequence
        consecutive_detections = 0

        while time.monotonic() < wait_deadline:
            if goal_handle.is_cancel_requested:
                return None

            sequence, observation, stamp = self.detection_snapshot()
            if sequence != last_sequence:
                last_sequence = sequence
                if (
                    observation is not None
                    and time.monotonic() - stamp <= self.observation_timeout
                ):
                    consecutive_detections += 1
                else:
                    consecutive_detections = 0

            if consecutive_detections >= 2 and observation is not None:
                camera_angle = self.latest_camera_angle()
                if camera_angle is None:
                    return None
                center_x, confidence, width, height = observation
                target_bearing = bearing_from_detection(
                    camera_angle,
                    center_x,
                    self.camera_fov_deg,
                )
                return target_bearing, confidence, width * height

            self.publish_drive(throttle, steering)
            self.publish_feedback(
                goal_handle,
                phase="approaching",
                scan_progress=1.0,
                target_bearing=previous_bearing,
                confidence=confidence,
            )
            time.sleep(
                min(
                    self.control_period,
                    max(0.0, wait_deadline - time.monotonic()),
                )
            )
        return None

    def latest_camera_angle(self):
        with self._state_lock:
            return self._camera_angle

    def detection_snapshot(self):
        with self._state_lock:
            return (
                self._detection_sequence,
                self._detection,
                self._detection_stamp,
            )

    def publish_camera_delta(self, delta_deg):
        msg = Float32()
        msg.data = float(delta_deg)
        self.camera_publisher.publish(msg)

    def publish_drive(self, throttle, steering):
        msg = Twist()
        msg.linear.x = float(max(-0.1, min(0.1, throttle)))
        msg.angular.z = float(max(-1.0, min(1.0, steering)))
        self.movement_publisher.publish(msg)

    @staticmethod
    def publish_feedback(
        goal_handle,
        phase,
        scan_progress,
        target_bearing,
        confidence,
    ):
        feedback = SearchTnt.Feedback()
        feedback.phase = phase
        feedback.scan_progress = float(max(0.0, min(1.0, scan_progress)))
        feedback.target_bearing_deg = float(target_bearing)
        feedback.confidence = float(confidence)
        goal_handle.publish_feedback(feedback)


def main(args=None):
    rclpy.init(args=args)
    node = TntSearchActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
