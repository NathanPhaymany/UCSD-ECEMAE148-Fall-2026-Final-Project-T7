
import serial
import time
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Float32


class ServoTurnNode(Node):

    def __init__(self):
        super().__init__('servo_turn_node')

        self.declare_parameter(
            'serial_port',
            '/dev/serial/by-id/'
            'usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00'
        )
        port = self.get_parameter('serial_port').value

        # Servo limits and initial position
        self.min_angle = 0.0
        self.max_angle = 270.0
        self.center_angle = 135.0
        self.current_angle = self.center_angle
        self.gear_ratio = -4.0 / 3.0

        # Publisher for camera angle relative to car
        self.angle_pub = self.create_publisher(
            Float32,
            '/camera/relative_angle',
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        # Arduino serial connection
        self.arduino = serial.Serial(
            port,
            115200,
            timeout=1,
            write_timeout=1,
            exclusive=True
        )

        try:
            time.sleep(2)
            self.arduino.reset_input_buffer()

            # Verify Arduino connection
            self.arduino.write(b'PING\n')

            if self.arduino.readline().strip() != b'PONG':
                raise RuntimeError('Arduino not responding')

            # Center servo at startup
            self.send_angle(self.center_angle)

        except Exception:
            self.arduino.close()
            raise

        # Subscribe to incremental servo angle commands
        self.subscription = self.create_subscription(
            Float32,
            '/camera/manual_servo_angle',
            self.servo_callback,
            10
        )

        self.get_logger().info('Servo node ready')

    def servo_callback(self, msg):
        delta = float(msg.data)

        if not math.isfinite(delta):
            self.get_logger().warn('Invalid angle change')
            return

        new_angle = self.current_angle + (delta/self.gear_ratio)

        # Enforce mechanical limits
        new_angle = max(
            self.min_angle,
            min(self.max_angle, new_angle)
        )

        try:
            self.send_angle(new_angle)

        except Exception as error:
            self.get_logger().error(str(error))

    def send_angle(self, angle):
        angle = round(angle, 2)

        # Send absolute servo angle to Arduino
        self.arduino.write(f'{angle:.2f}\n'.encode())

        response = self.arduino.readline().decode().strip()

        if response != f'ACK:{angle:.2f}':
            raise RuntimeError(
                f'Unexpected Arduino response: {response}'
            )

        # Update stored servo angle
        self.current_angle = angle

        # Publish relative camera angle
        self.publish_camera_angle()

    def publish_camera_angle(self):

        camera_angle = (
            self.current_angle - self.center_angle
        ) * self.gear_ratio

        msg = Float32()
        msg.data = float(camera_angle)

        self.angle_pub.publish(msg)

        self.get_logger().info(
            f'Servo: {self.current_angle:.2f} degrees | '
            f'Camera: {camera_angle:.2f} degrees'
        )


def main():
    rclpy.init()
    node = None

    try:
        node = ServoTurnNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.arduino.close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
