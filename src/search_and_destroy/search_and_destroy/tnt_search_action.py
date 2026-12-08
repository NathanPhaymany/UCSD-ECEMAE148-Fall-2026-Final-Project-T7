"""Search/approach action using the same camera controller as the v2 test."""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from search_and_destroy_interfaces.action import SearchTnt
from std_msgs.msg import Bool

from .tnt_approach import approach_command, bearing_from_detection
from .tnt_scan_stage_v2 import TntScanStageV2


class TntSearchActionServer(TntScanStageV2):
    """Own camera and movement commands only while a search goal is active."""

    def __init__(self):
        self._state_lock = threading.RLock()
        self._stopping = threading.Event()
        # No autonomous timer: the action loop advances the tested v2 tracker.
        super().__init__(node_name="tnt_search_action_server", autonomous=False)
        self.publishes_car_commands = True
        if not self.track_while_locked:
            raise ValueError("The driving action requires track_while_locked=true")
        self.declare_parameter("action_name", "/search_tnt")
        self.declare_parameter("movement_request_topic", "/movement/request")
        self.declare_parameter("control_period_sec", 0.05)
        self.declare_parameter("final_approach_speed", 0.02)
        # Keep the existing creep parameter names usable by deployed launches.
        self.declare_parameter("final_approach_timeout_sec", 0.6)
        self.declare_parameter("final_trigger_frames", 3)
        self.declare_parameter("final_trigger_bottom_y", 0.90)
        self.declare_parameter("final_approach_duration_sec",
                               self.get_parameter("final_approach_timeout_sec").value)
        self.declare_parameter("final_approach_alignment_deg", 5.0)
        self.declare_parameter("final_approach_confirm_frames",
                               self.get_parameter("final_trigger_frames").value)
        self.declare_parameter("contact_topic", "")
        self.declare_parameter("emergency_stop_topic", "/emergency_stop")
        self.final_speed = float(self.get_parameter("final_approach_speed").value)
        self.final_duration = float(self.get_parameter("final_approach_duration_sec").value)
        self.final_alignment = float(self.get_parameter("final_approach_alignment_deg").value)
        self.final_frames = int(self.get_parameter("final_approach_confirm_frames").value)
        self.final_bottom = float(self.get_parameter("final_trigger_bottom_y").value)
        for name, value, limit in (
            ("final_approach_speed", self.final_speed, 0.1),
            ("final_approach_duration_sec", self.final_duration, 5.0),
            ("final_approach_alignment_deg", self.final_alignment, 15.0),
        ):
            if not math.isfinite(value) or not 0 < value <= limit:
                raise ValueError(f"{name} must be in (0, {limit}]")
        if self.final_frames < 2:
            raise ValueError("final_approach_confirm_frames must be at least 2")
        if not math.isfinite(self.final_bottom) or not 0 < self.final_bottom <= 1:
            raise ValueError("final_trigger_bottom_y must be in (0, 1]")
        self.control_period = float(self.get_parameter("control_period_sec").value)
        if not math.isfinite(self.control_period) or not 0 < self.control_period <= 0.1:
            raise ValueError("control_period_sec must be in (0, 0.1]")
        self.movement_publisher = self.create_publisher(
            Twist, str(self.get_parameter("movement_request_topic").value), 10,
        )
        self._goal_active = False
        self._emergency_stop = False
        self._contact = False
        self._reset_final_approach()
        self.estop_subscription = self.create_subscription(
            Bool, str(self.get_parameter("emergency_stop_topic").value),
            self.emergency_stop_callback, 10,
        )
        contact_topic = str(self.get_parameter("contact_topic").value)
        self.contact_subscription = self.create_subscription(
            Bool, contact_topic, self.contact_callback, 10,
        ) if contact_topic else None
        self.action_server = ActionServer(
            self, SearchTnt, str(self.get_parameter("action_name").value),
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info("TNT search action ready with v2 camera tracking")

    def camera_angle_callback(self, msg):
        with self._state_lock:
            super().camera_angle_callback(msg)

    def detection_callback(self, msg):
        with self._state_lock:
            super().detection_callback(msg)
            if self.observation is None:
                self._final_count = 0

    def _reset_final_approach(self):
        self._final_started = None
        self._final_count = 0
        self._final_sequence = self.detection_sequence
        self._final_direction = 1.0
        self._final_contact = self._contact
        self._completion_message = ""
        self._goal_estop = False

    def reset_search(self):
        super().reset_search()
        self._reset_final_approach()

    def emergency_stop_callback(self, msg):
        with self._state_lock:
            self._emergency_stop = bool(msg.data)
            if self._emergency_stop:
                if self._goal_active:
                    self._goal_estop = True
                self.publish_drive(0.0, 0.0)
                self.get_logger().warning("Emergency stop asserted")

    def contact_callback(self, msg):
        with self._state_lock:
            self._contact = bool(msg.data)
            if self._goal_active and self._contact and self.state == "FINAL_APPROACH":
                self._final_contact = True
                self.publish_drive(0.0, 0.0)

    def control_loop(self):
        # Never let the inherited target-loss policy restart a latched approach.
        if self.state == "FINAL_APPROACH":
            self.publish_debug()
            return
        super().control_loop()

    def approach_step(self, goal, now):
        """Return phase, throttle, steering, completion, bearing and confidence."""
        if self.state == "FINAL_APPROACH":
            elapsed = now - self._final_started
            complete = self._final_contact or elapsed >= self.final_duration
            if complete:
                self._completion_message = (
                    "Final approach stopped on contact." if self._final_contact
                    else "Final approach duration elapsed; contact was not confirmed."
                )
            self.publish_debug()
            return ("final_approach", 0.0 if complete else
                    self._final_direction * min(self.final_speed, goal.approach_speed),
                    0.0, complete, self.target_bearing, self.target_confidence)

        self.control_loop()
        fresh = (self.observation is not None
                 and 0 <= now - self.observation_stamp <= self.observation_timeout)
        phase = self.state
        throttle = steering = bearing = confidence = 0.0
        ready = (fresh and self.camera_angle is not None
                 and self.state == "aligning" and self.status == "aligned"
                 and self.alignment.centered and not self.alignment.pending
                 and not self.awaiting_camera_feedback)
        if ready:
            center_x, confidence, width, height = self.observation[:4]
            bottom_y = self.observation[4] if len(self.observation) > 4 else None
            near_bottom = bottom_y is not None and bottom_y >= self.final_bottom
            bearing = bearing_from_detection(self.camera_angle, center_x, self.camera_fov)
            area = width * height
            # Camera centering alone does not mean the vehicle is aligned.
            axis_error = min(abs(bearing), 180.0 - abs(bearing))
            qualified = (area >= goal.stop_bbox_area
                         and confidence >= max(self.minimum_confidence,
                                               self.confirmation.pause_confidence)
                         and axis_error <= self.final_alignment)
            if qualified:
                if self.detection_sequence != self._final_sequence:
                    self._final_count += 1
                    self._final_sequence = self.detection_sequence
            else:
                self._final_count = 0
            if self._final_count >= self.final_frames:
                self._final_started = now
                self._final_direction = -1.0 if abs(bearing) > 90.0 else 1.0
                self._final_contact = self._contact
                self.target_bearing = bearing
                self.target_confidence = confidence
                self._set_state("FINAL_APPROACH", "final_approach")
                self.get_logger().info(
                    f"FINAL_APPROACH latched: area={area:.3f}, bearing={bearing:.1f}, "
                    f"speed={min(self.final_speed, goal.approach_speed):.3f}, "
                    f"duration={self.final_duration:.2f}s"
                )
                return self.approach_step(goal, now)
            # The old helper's area stop is intentionally bypassed here. At
            # close range slow the visual approach until aligned, then hold
            # translation while confirming the final-approach trigger.
            throttle, steering, _ = approach_command(
                bearing, 0.0, goal.approach_speed, goal.stop_bbox_area,
            )
            if area >= goal.stop_bbox_area or near_bottom:
                throttle = (0.0 if qualified else
                            math.copysign(min(abs(throttle), self.final_speed), throttle))
            phase = "approaching"
        else:
            self._final_count = 0
            if self.state == "aligning" and not fresh:
                phase = "waiting_for_detection"
            elif self.state == "positioning":
                phase = "positioning_camera"
        return phase, throttle, steering, False, bearing, confidence

    def _send_camera_delta(self, delta, now):
        # Stop an existing approach before starting a camera correction/sweep.
        self.publish_drive(0.0, 0.0)
        super()._send_camera_delta(delta, now)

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
            if self._goal_active or self._stopping.is_set() or self._emergency_stop:
                return GoalResponse.REJECT
            self.reset_search()
            self._goal_active = True
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        with self._state_lock:
            self.publish_drive(0.0, 0.0)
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
        try:
            with self._state_lock:
                self.scan_rate = float(goal.scan_rate_deg_s)
            while (rclpy.ok() and not self._stopping.is_set()
                   and time.monotonic() < deadline):
                if goal_handle.is_cancel_requested:
                    break
                with self._state_lock:
                    if self._emergency_stop or self._goal_estop:
                        message = "TNT search aborted by emergency stop."
                        break
                    now = time.monotonic()
                    (phase, throttle, steering, success,
                     target_bearing, confidence) = self.approach_step(goal, now)
                    target_acquired = target_acquired or self.state in (
                        "aligning", "FINAL_APPROACH",
                    )

                    # Cancellation/deadline may arrive during the tracker step.
                    if (goal_handle.is_cancel_requested or self._stopping.is_set()
                            or self._goal_estop or time.monotonic() >= deadline):
                        throttle = steering = 0.0
                        success = False
                    self.publish_drive(throttle, steering)
                    progress = self.scan_progress()
                    self.publish_feedback(goal_handle, phase, progress,
                                          target_bearing, confidence)
                if success:
                    message = self._completion_message
                    break
                self._stopping.wait(min(self.control_period,
                                        max(0.0, deadline - time.monotonic())))
            if goal_handle.is_cancel_requested:
                success = False
                message = "TNT search canceled."
            elif self._stopping.is_set() or not rclpy.ok():
                success = False
                message = "TNT search stopped during shutdown."
            elif self._emergency_stop or self._goal_estop:
                success = False
                message = "TNT search aborted by emergency stop."
            elif target_acquired and not success:
                message = "TNT was acquired, but approach did not finish before timeout."
        except Exception as error:
            self.get_logger().error(f"TNT search failed: {error}")
            success = False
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

    def scan_progress(self):
        if self.state in ("aligning", "FINAL_APPROACH"):
            return 1.0
        if self.camera_angle is None:
            return 0.0
        if self.state == "positioning" or self.scan_direction > 0:
            return (self.camera_angle + 180.0) / 360.0
        return (180.0 - self.camera_angle) / 360.0

    def stop(self):
        self._stopping.set()
        with self._state_lock:
            self.publish_drive(0.0, 0.0)

    def publish_drive(self, throttle, steering):
        if (self._stopping.is_set() or getattr(self, "_emergency_stop", False)
                or getattr(self, "_goal_estop", False)):
            throttle = steering = 0.0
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
        node.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
