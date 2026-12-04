"""Exercise one camera endpoint reposition and full sweep without driving."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32


class CameraScanTest(Node):
    def __init__(self):
        super().__init__("camera_scan_test")
        self.declare_parameter("scan_rate_deg_s", 30.0)
        self.declare_parameter("step_deg", 3.0)
        self.declare_parameter("camera_angle_topic", "/camera/relative_angle")
        self.declare_parameter("camera_command_topic", "/camera/manual_servo_angle")

        self.scan_rate = float(self.get_parameter("scan_rate_deg_s").value)
        self.step_deg = float(self.get_parameter("step_deg").value)
        if not math.isfinite(self.scan_rate) or self.scan_rate <= 0.0:
            raise ValueError("scan_rate_deg_s must be positive and finite")
        if not math.isfinite(self.step_deg) or self.step_deg <= 0.0:
            raise ValueError("step_deg must be positive and finite")

        self.camera_angle = None
        self.angle_sequence = 0
        angle_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.angle_subscription = self.create_subscription(
            Float32,
            str(self.get_parameter("camera_angle_topic").value),
            self.angle_callback,
            angle_qos,
        )
        self.command_publisher = self.create_publisher(
            Float32,
            str(self.get_parameter("camera_command_topic").value),
            10,
        )

    def angle_callback(self, msg):
        if math.isfinite(msg.data):
            self.camera_angle = float(msg.data)
            self.angle_sequence += 1

    def run_scan(self):
        wait_until = time.monotonic() + 3.0
        while self.camera_angle is None and time.monotonic() < wait_until:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.camera_angle is None:
            raise RuntimeError(
                "No /camera/relative_angle received. Start servo_turn and "
                "check its camera Arduino serial port."
            )

        starting_angle = self.camera_angle
        reposition = max(0.0, 180.0 - starting_angle)
        segments = (
            (1.0, reposition, "move to +180 degree endpoint"),
            (-1.0, 360.0, "sweep 360 degrees to -180 degrees"),
        )
        self.get_logger().info(
            f"Starting camera scan at {starting_angle:.1f} degrees; "
            "car commands are not published by this test."
        )

        for direction, distance, description in segments:
            travelled = 0.0
            while travelled < distance:
                delta = min(self.step_deg, distance - travelled)
                before_sequence = self.angle_sequence
                started = time.monotonic()
                command = Float32()
                command.data = direction * delta
                self.command_publisher.publish(command)

                response_deadline = started + 2.0
                while (
                    self.angle_sequence == before_sequence
                    and time.monotonic() < response_deadline
                ):
                    rclpy.spin_once(self, timeout_sec=0.05)
                if self.angle_sequence == before_sequence:
                    raise RuntimeError(
                        "Camera servo did not publish a new angle after a "
                        "command. Check the Arduino connection and ACK protocol."
                    )

                travelled += delta
                expected_period = delta / self.scan_rate
                remaining = expected_period - (time.monotonic() - started)
                if remaining > 0.0:
                    rclpy.spin_once(self, timeout_sec=remaining)

                if int(travelled) % 30 < delta or travelled >= distance:
                    self.get_logger().info(
                        f"{description}: {travelled:.0f}/{distance:.0f} deg; "
                        f"camera yaw {self.camera_angle:.1f} deg"
                    )

        self.get_logger().info("Camera scan test completed")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraScanTest()
        node.run_scan()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
