"""Safety-limited adapter from search requests to the UCSD car controller."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class Movement(Node):
    """Clamp search commands and stop the car if the action goes quiet."""

    def __init__(self):
        super().__init__("movement")
        self.declare_parameter("request_topic", "/movement/request")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("max_throttle", 0.1)
        self.declare_parameter("max_steering", 1.0)
        self.declare_parameter("command_timeout_sec", 0.5)
        self.declare_parameter("emergency_stop_topic", "/emergency_stop")
        self.emergency_stop = False

        self.max_throttle = float(self.get_parameter("max_throttle").value)
        self.max_steering = float(self.get_parameter("max_steering").value)
        self.command_timeout = float(
            self.get_parameter("command_timeout_sec").value
        )
        if not 0.0 < self.max_throttle <= 1.0:
            raise ValueError("max_throttle must be in (0, 1]")
        if not 0.0 < self.max_steering <= 1.0:
            raise ValueError("max_steering must be in (0, 1]")
        if self.command_timeout <= 0.0:
            raise ValueError("command_timeout_sec must be positive")

        self.publisher = self.create_publisher(
            Twist,
            str(self.get_parameter("cmd_vel_topic").value),
            10,
        )
        self.subscription = self.create_subscription(
            Twist,
            str(self.get_parameter("request_topic").value),
            self.movement_callback,
            10,
        )
        self.last_command = 0.0
        self.estop_subscription = self.create_subscription(
            Bool, str(self.get_parameter("emergency_stop_topic").value),
            self.emergency_stop_callback, 10,
        )
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(
            f"Movement adapter forwards to "
            f"{self.get_parameter('cmd_vel_topic').value}"
        )

    def movement_callback(self, msg):
        if self.emergency_stop:
            self.stop()
            return
        throttle = float(msg.linear.x)
        steering = float(msg.angular.z)
        if not all(math.isfinite(value) for value in (throttle, steering)):
            self.stop()
            self.get_logger().warning("Discarded non-finite movement request")
            return

        self.last_command = time.monotonic()
        self.publish(
            max(-self.max_throttle, min(self.max_throttle, throttle)),
            max(-self.max_steering, min(self.max_steering, steering)),
        )

    def emergency_stop_callback(self, msg):
        """Inhibit motion while asserted; require a new request after release."""
        self.emergency_stop = bool(msg.data)
        self.last_command = 0.0
        if self.emergency_stop:
            self.stop()

    def watchdog(self):
        if time.monotonic() - self.last_command > self.command_timeout:
            self.stop()

    def publish(self, throttle, steering):
        command = Twist()
        command.linear.x = float(throttle)
        command.angular.z = float(steering)
        self.publisher.publish(command)

    def stop(self):
        self.publish(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = Movement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
