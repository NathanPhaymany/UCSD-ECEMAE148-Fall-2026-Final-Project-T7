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
        self.declare_parameter('steering_scale', 1.0)
        self.steering_scale = float(self.get_parameter('steering_scale').value)
        if not math.isfinite(self.steering_scale) or not 0.0 < self.steering_scale <= 1.0:
            raise ValueError('steering_scale must be finite and in (0, 1]')
        self.declare_parameter('area_steering_enabled', True)
        self.declare_parameter('steering_far_area', 0.0)
        self.declare_parameter('far_steering_limit', 0.25)
        self.declare_parameter('near_steering_limit', 0.6)
        self.area_steering_enabled = self.get_parameter('area_steering_enabled').value
        self.steering_far_area = float(self.get_parameter('steering_far_area').value)
        self.far_steering_limit = float(self.get_parameter('far_steering_limit').value)
        self.near_steering_limit = float(self.get_parameter('near_steering_limit').value)
        settings = (self.steering_far_area, self.far_steering_limit, self.near_steering_limit)
        if not all(math.isfinite(value) for value in settings):
            raise ValueError('area steering settings must be finite')
        if not 0.0 <= self.steering_far_area < 0.95:
            raise ValueError('steering_far_area must be in [0, 0.95)')
        if not 0.0 < self.far_steering_limit <= self.near_steering_limit <= 1.0:
            raise ValueError('require 0 < far_steering_limit <= near_steering_limit <= 1')
        self.control_period = float(self.get_parameter("control_period_sec").value)
        if not math.isfinite(self.control_period) or not 0 < self.control_period <= 0.1:
            raise ValueError("control_period_sec must be in (0, 0.1]")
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
            getattr(goal, "ram_throttle", 0.0),
            getattr(goal, "ram_duration_sec", 0.0),
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning(
                "Rejected TNT search goal with non-finite values"
            )
            return GoalResponse.REJECT
        if not 0.1 <= goal.scan_rate_deg_s <= 90.0:
            self.get_logger().warning("scan_rate_deg_s must be in [0.1, 90]")
            return GoalResponse.REJECT
        if not 0.0 < goal.approach_speed <= 0.5:
            self.get_logger().warning("approach_speed must be in (0, 0.5]")
            return GoalResponse.REJECT
        if not 0.001 <= goal.stop_bbox_area <= 0.95:
            self.get_logger().warning("stop_bbox_area must be in [0.001, 0.95]")
            return GoalResponse.REJECT
        if self.area_steering_enabled and self.steering_far_area >= goal.stop_bbox_area:
            self.get_logger().warning('steering_far_area must be below goal stop_bbox_area')
            return GoalResponse.REJECT
        if not 1.0 <= goal.timeout_sec <= 600.0:
            self.get_logger().warning("timeout_sec must be in [1, 600]")
            return GoalResponse.REJECT
        ram_throttle = float(getattr(goal, "ram_throttle", 0.0))
        ram_duration = float(getattr(goal, "ram_duration_sec", 0.0))
        if not 0.0 <= ram_throttle <= 0.5:
            self.get_logger().warning("ram_throttle must be in [0, 0.5]")
            return GoalResponse.REJECT
        if not 0.0 <= ram_duration <= goal.timeout_sec:
            self.get_logger().warning(
                "ram_duration_sec must be in [0, timeout_sec]"
            )
            return GoalResponse.REJECT
        if (ram_throttle == 0.0) != (ram_duration == 0.0):
            self.get_logger().warning(
                "ram_throttle and ram_duration_sec must both be zero or positive"
            )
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
        ram_started_at = None
        ram_direction = 1.0
        ram_throttle = float(getattr(goal, "ram_throttle", 0.0))
        ram_duration = float(getattr(goal, "ram_duration_sec", 0.0))
        target_acquired = False
        message = "Search timed out before the TNT reached the stopping threshold."
        target_bearing = 0.0
        confidence = 0.0
        self.publish_drive(0.0, 0.0)
        try:
            with self._state_lock:
                self.reset_search()
                self.scan_rate = float(goal.scan_rate_deg_s)
                far_area = None
                if self.area_steering_enabled:
                    far_area = self.steering_far_area
                    if far_area == 0.0:
                        far_area = 0.25 * goal.stop_bbox_area
                    self.get_logger().info(
                        f'Area steering: far_area={far_area:.4f}, '
                        f'near_area={goal.stop_bbox_area:.4f}, '
                        f'limits={self.far_steering_limit:.2f}..{self.near_steering_limit:.2f}'
                    )
            while (rclpy.ok() and not self._stopping.is_set()
                   and time.monotonic() < deadline):
                if goal_handle.is_cancel_requested:
                    break
                if ram_started_at is not None:
                    now = time.monotonic()
                    if now - ram_started_at >= ram_duration:
                        success = True
                        message = "TNT reached and ram completed."
                        self.publish_drive(0.0, 0.0)
                        break
                    self.publish_drive(ram_direction * ram_throttle, 0.0)
                    self.publish_feedback(
                        goal_handle, "ramming", 1.0, target_bearing, confidence,
                    )
                    self._stopping.wait(min(
                        self.control_period,
                        ram_duration - (now - ram_started_at),
                        max(0.0, deadline - now),
                    ))
                    continue
                with self._state_lock:
                    self.control_loop()
                    now = time.monotonic()
                    target_acquired = target_acquired or self.state == "aligning"
                    fresh = (self.observation is not None
                             and 0 <= now - self.observation_stamp <= self.observation_timeout)
                    phase = self.state
                    throttle = steering = 0.0
                    # No driving during acquisition, camera corrections, their
                    # settling windows, missing ACKs, or absent/stale detections.
                    if (fresh and self.camera_angle is not None
                            and self.state == "aligning" and self.status == "aligned"
                            and self.alignment.centered and not self.alignment.pending
                            and not self.awaiting_camera_feedback):
                        center_x, confidence, width, height = self.observation
                        target_bearing = bearing_from_detection(
                            self.camera_angle, center_x, self.camera_fov,
                        )
                        throttle, steering, arrived = approach_command(
                            target_bearing, width * height,
                            float(goal.approach_speed), float(goal.stop_bbox_area),
                            steering_far_area=far_area,
                            far_steering_limit=self.far_steering_limit,
                            near_steering_limit=self.near_steering_limit,
                        )
                        phase = "approaching"
                        if arrived and ram_duration > 0.0:
                            ram_started_at = now
                            ram_direction = (
                                -1.0 if abs(target_bearing) > 90.0 else 1.0
                            )
                            throttle = ram_direction * ram_throttle
                            phase = "ramming"
                        else:
                            success = arrived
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
                    message = "TNT reached the configured image-size threshold."
                    break
                wait_duration = min(
                    self.control_period,
                    max(0.0, deadline - time.monotonic()),
                )
                if ram_started_at is not None:
                    wait_duration = min(
                        wait_duration,
                        max(0.0, ram_duration - (time.monotonic() - ram_started_at)),
                    )
                self._stopping.wait(wait_duration)
            if goal_handle.is_cancel_requested:
                success = False
                message = "TNT search canceled."
            elif self._stopping.is_set() or not rclpy.ok():
                success = False
                message = "TNT search stopped during shutdown."
            elif ram_started_at is not None and not success:
                message = "TNT reached, but the ram did not finish before timeout."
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
        limit = self.scan_limit
        if self.state == "positioning" or self.scan_direction > 0:
            return max(0.0, min(1.0, (self.camera_angle + limit) / (2.0 * limit)))
        return max(0.0, min(1.0, (limit - self.camera_angle) / (2.0 * limit)))

    def stop(self):
        self._stopping.set()
        with self._state_lock:
            self.publish_drive(0.0, 0.0)

    def publish_drive(self, throttle, steering):
        msg = Twist()
        msg.linear.x = float(max(-0.5, min(0.5, throttle)))
        msg.angular.z = float(self.steering_scale * max(-1.0, min(1.0, steering)))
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
