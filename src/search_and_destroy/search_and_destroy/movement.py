
import math # import math library, using it complete mathematical calculations
import time # allows us to trach elapsed time

import rclpy # imports ros2 python client library.Allows our python program to communicate with other ROS2 nodes 
from rclpy.node import Node # imports the Node class, which provides the functionality necessary to create ROS2 publishers, subscribers, 
from geometry_msgs.msg import Twist # imports the ROS2 Twist message type, which contains linear and angluar velocity fields


# creates a class called movement that inherits from the Ros2 Node class(ex. create_pub, and create_sub)
class Movement(Node):

    # Defines constructor,initializes the ros2, publisher and subscriber, runs automatically when an instance of Movement class is created
    def __init__(self):

	#calls the parent class's contstructor to initialize the ROS2 node and assigns it the name movement
        super().__init__('movement')

	# creates the publisher
	# Twist: specifies type of message being  published
	# '/movement/cmd_vel_test: specifies the topic that messages are published to
	# 10 : specifies the msg history queue depth 
        self.publisher = self.create_publisher(
            Twist,
            '/movement/cmd_vel_test',
            10
        )

	# creates the subscriber
	# Twist: specefies the expected incmoning msg type
	# /movement/request : Specifies which topic to listen to
	# self.movement_callback : Specifies the fucntion that runs whenever a msg is received
	# 10 : Specifies the msg hsitory queue depth 
        self.subscription = self.create_subscription(
            Twist,
            '/movement/request',
            self.movement_callback,
            10
        )

	# stores the current time as the initial timestamp for the last received command
        self.last_command = time.monotonic()

	#creates a ROS2 timer that calls the watchdog() function every 0.1 seconds approximately 10 times per second
        self.create_timer(0.1, self.watchdog)
	
	# prints informational message to the ROS2 terminal to confirm that the node has initialized
        self.get_logger().info('Movement node started')

    # move function that accepts the throttle and steering 
    def move(self, throttle, steering):

	# creates a new instance of the Twistt message type. Its numerical fields initially default to zero.
        cmd = Twist()

	# Assigns the requested throttle value to the linear X field, converting it to a floating-point number
        cmd.linear.x = float(throttle)

	# Assigns the requested steering value to the angular Z field
        cmd.angular.z = float(steering)

	# publishes the completed message to the topic defined earlier
        self.publisher.publish(cmd)

    # calls move and set all params 0
    def stop(self):
        self.move(0.0, 0.0)

    # Defines the function that automatically executes the whenever the subscriber receives a new msg
    # msg contains the incoming Twist message	 
    def movement_callback(self, msg):

	#extracs linear x val and angular z val from incoming message
        throttle = msg.linear.x
        steering = msg.angular.z

	# checks if both throottle and steering are valid numbers
	# if not car stops
        if not all(math.isfinite(v) for v in (throttle, steering)):
            self.stop()
            return

	# clamping: limits the values
        throttle = max(-0.1, min(0.1, throttle))
        steering = max(-1.0, min(1.0, steering))

	# updates the timestamp to record when the latest command was received
        self.last_command = time.monotonic()
        self.move(throttle, steering)

    # Defines the function that our timer automatically calls every 0.1 seconds
    def watchdog(self):
        if time.monotonic() - self.last_command > 0.5:
            self.stop()


def main(args=None):
    rclpy.init(args=args)
    node = Movement()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

