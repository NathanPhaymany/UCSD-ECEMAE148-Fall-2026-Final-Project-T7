#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class LaneErrorMonitor(Node):

    def __init__(self):
        super().__init__('lane_error_monitor')

        self.sub = self.create_subscription(
            Float32,
            '/error',
            self.error_callback,
            10
        )

        self.get_logger().info(
            'Lane Error Monitor started!'
        )

    def error_callback(self, msg):
        error = msg.data

        self.get_logger().info(
            f'Lane Error: {error:.4f}'
        )

        if abs(error) > 0.8:
            self.get_logger().warn(
                'WARNING: Large lane error detected!'
            )


def main(args=None):
    rclpy.init(args=args)

    node = LaneErrorMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
