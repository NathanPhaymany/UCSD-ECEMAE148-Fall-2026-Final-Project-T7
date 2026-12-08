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
        self.declare_parameter("final_trigger_bottom_y", 0.90)
        self.declare_parameter("final_trigger_frames", 3)
        self.declare_parameter("final_approach_speed", 0.04)
        self.declare_parameter("final_approach_timeout_sec", 0.6)
        self.control_period = float(self.get_parameter("control_period_sec").value)
        self.final_trigger_bottom_y = float(
            self.get_parameter("final_trigger_bottom_y").value
        )
        self.final_trigger_frames = int(
            self.get_parameter("final_trigger_frames").value
        )
        self.final_approach_speed = float(
            self.get_parameter("final_approach_speed").value
        )
        self.final_approach_timeout = float(
            self.get_parameter("final_approach_timeout_sec").value
        )
        if not math.isfinite(self.control_period) or not 0 < self.control_period <= 0.1:
            raise ValueError("control_period_sec must be in (0, 0.1]")
        if not 0.0 < self.final_trigger_bottom_y <= 1.0:
            raise ValueError("final_trigger_bottom_y must be in (0, 1]")
        if self.final_trigger_frames < 1:
            raise ValueError("final_trigger_frames must be at least 1")
        if (not math.isfinite(self.final_approach_speed)
                or not 0.0 < self.final_approach_speed <= 0.05):
            raise ValueError("final_approach_speed must be in (0, 0.05]")
        if (not math.isfinite(self.final_approach_timeout)
                or not 0.0 < self.final_approach_timeout <= 1.0):
            raise ValueError("final_approach_timeout_sec must be in (0, 1]")
        self.movement_publisher = self.create_publisher(
            Twist, str(self.get_parameter("movement_request_topic").value), 10,
        )
        self._goal_active = False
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
            if self._goal_active or self._stopping.is_set():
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
        final_started_at = None
        final_detection_count = 0
        final_last_sequence = -1
        self.publish_drive(0.0, 0.0)
        try:
            with self._state_lock:
                self.reset_search()
                self.scan_rate = float(goal.scan_rate_deg_s)
            while (rclpy.ok() and not self._stopping.is_set()
                   and time.monotonic() < deadline):
                if goal_handle.is_cancel_requested:
                    break
                with self._state_lock:
                    now = time.monotonic()
                    if final_started_at is None:
                        self.control_loop()
                    target_acquired = target_acquired or self.state == "aligning"
                    fresh = (self.observation is not None
                             and 0 <= now - self.observation_stamp <= self.observation_timeout)
                    phase = self.state
                    throttle = steering = 0.0
                    if final_started_at is not None:
                        phase = "final_approach"
                        if fresh and self.camera_angle is not None:
                            center_x, confidence, *_box_data = self.observation
                            target_bearing = bearing_from_detection(
                                self.camera_angle, center_x, self.camera_fov,
                            )
                        # Keep the last measured bearing for a short bounded
                        # creep after the target drops below the image.
                        throttle, steering, _ = approach_command(
                            target_bearing, 0.0, self.final_approach_speed, 1.0,
                        )
                        if now - final_started_at >= self.final_approach_timeout:
                            success = True
                            throttle = steering = 0.0
                    # No driving during acquisition, camera corrections, their
                    # settling windows, missing ACKs, or absent/stale detections.
                    elif (fresh and self.camera_angle is not None
                            and self.state == "aligning" and self.status == "aligned"
                            and self.alignment.centered and not self.alignment.pending
                            and not self.awaiting_camera_feedback):
                        center_x, confidence, width, height = self.observation[:4]
                        bottom_y = (
                            self.observation[4] if len(self.observation) > 4 else None
                        )
                        target_bearing = bearing_from_detection(
                            self.camera_angle, center_x, self.camera_fov,
                        )
                        if self.detection_sequence != final_last_sequence:
                            final_last_sequence = self.detection_sequence
                            if (bottom_y is not None
                                    and bottom_y >= self.final_trigger_bottom_y):
                                final_detection_count += 1
                            else:
                                final_detection_count = 0
                        if (final_detection_count >= self.final_trigger_frames
                                or width * height >= float(goal.stop_bbox_area)):
                            final_started_at = now
                            phase = "final_approach"
                            self.get_logger().info(
                                "Starting bounded final creep from near-bottom TNT box"
                            )
                            throttle, steering, _ = approach_command(
                                target_bearing, 0.0,
                                self.final_approach_speed, 1.0,
                            )
                        else:
                            throttle, steering, _ = approach_command(
                                target_bearing, width * height,
                                float(goal.approach_speed), float(goal.stop_bbox_area),
                            )
                            phase = "approaching"
                    elif self.state == "aligning" and not fresh:
                        phase = "waiting_for_detection"
                    if self.state == "positioning":
                        phase = "positioning_camera"

                    # Cancellation/deadline may arrive during the tracker step.
                    if (goal_handle.is_cancel_requested or self._stopping.is_set()
                            or now >= deadline):
                        throttle = steering = 0.0
                        success = False
                    self.publish_drive(throttle, steering)
                    progress = self.scan_progress()
                    self.publish_feedback(goal_handle, phase, progress,
                                          target_bearing, confidence)
                if success:
                    message = (
                        "Completed bounded final creep; physical contact was "
                        "not independently confirmed."
                    )
                    break
                self._stopping.wait(min(self.control_period,
                                        max(0.0, deadline - time.monotonic())))
            if goal_handle.is_cancel_requested:
                success = False
                message = "TNT search canceled."
            elif self._stopping.is_set() or not rclpy.ok():
                success = False
                message = "TNT search stopped during shutdown."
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
        if self.state == "aligning":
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
