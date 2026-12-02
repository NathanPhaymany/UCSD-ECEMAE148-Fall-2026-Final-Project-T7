import math  # Import mathematical functions
import time  # Import time functions for tracking elapsed time

import rclpy  # Import ROS2 Python library
from rclpy.node import Node  # Import ROS2 Node class
from std_msgs.msg import Float32MultiArray #allows us to send an array of floatinf point nums
from geometry_msgs.msg import Twist  # Import movement message type


# Create a class that inherits from the ROS2 Node class
class TNTApproach(Node):

    # Constructor that runs when an instance is created
    def __init__(self):

        # Initialize the parent Node class and name the node
        super().__init__('tnt_approach')

        # Create a publisher to send movement requests
        self.publisher = self.create_publisher(
            Twist,                  # Message type
            '/movement/request',    # Topic to publish to
            10                      # Message queue depth
        )

        # Create a subscriber to receive detection information
        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/tnt_observation',       # Topic to subscribe to
            self.detection_callback,  # Function called upon receiving a message
            10                        # Message queue depth
        )
	# controller variables
        self.kp = 1.0 / 60.0 # proportional gain that determines how aggressivley the car steers in response to angular error
        self.throttle = 0.1 # max requested throttle
        self.camera_fov = 70.0 # estimated horizontal FOV of the camera in degrees 
        self.stop_distance = 0.5 # distance threshold in m for requesting a stop
        self.last_detection = None # stores the time of last valid detection, Initially None because no detection has occurred

        # Call the watchdog function every 0.1 seconds
        self.create_timer(0.1, self.watchdog)

        # Print a message confirming node initialization
        self.get_logger().info('TNT approach node started')

    # new crreated Twist() msg has all its fields initialized to zero
    def stop(self):
        self.publisher.publish(Twist())

    # Callback function that runs when a message is received
    def detection_callback(self, msg):
	# checks msg length, if its not exactly 4 vals in array stop car
        if len(msg.data) != 4:
            self.stop()
            return
	# sequence unpacking
	#camera_angle = msg.data[0]
	#center_x = msg.data[1]
	#...
        camera_angle, center_x, confidence, distance = msg.data

        # Check if all received values are finite numbers
        if not all(math.isfinite(v) for v in msg.data):
            self.stop()
            return
	# all valid horizontal cords need to be between 0 and 1 
        if not 0.0 <= center_x <= 1.0:
            self.stop()
            return
	# reject low confidence detecttions, and accept valid ones
        if not 0.5 <= confidence <= 1.0:	
            self.stop()
            return
	# cehck if obj in predefined topping distance if o.5 meters
	# cehck if obj in predefined topping distance of 0 meters
        if distance <= self.stop_distance:
            self.stop()
            return

        # Store the time of the latest valid detection
        self.last_detection = time.monotonic()

	# converts the object's horizontal position within the image into an angular offset
	# relative to the direction the camera is facing
        image_angle = -math.degrees(
            math.atan(
                (2.0 * center_x - 1.0)
                * math.tan(math.radians(self.camera_fov / 2.0))
            )
        )

	# calculates total angle 
	# camera_angle : tells us where the camera is pointing relative to the car
	# image_angle : tells us where the object is located relative to the camera
        target_angle = camera_angle + image_angle
	
	# gives angle between -180 and 180
        target_angle = (target_angle + 180.0) % 360.0 - 180.0
	
	# controls the steering proportional to the angular error
        steering = self.kp * target_angle

        # Clamp steering between -1 and 1
        steering = max(-1.0, min(1.0, steering))
	
	# reduce the throttle during turns
        throttle = self.throttle * (1.0 - 0.5 * abs(steering))
	
	# prevent forward movement for tnt behind the car
        if abs(target_angle) >= 90.0:
            throttle = 0.0

        # Create an instance of the Twist message
        cmd = Twist()

        # Assign throttle and steering to the message fields
        cmd.linear.x = float(throttle)
        cmd.angular.z = float(steering)

        # Publish the movement request
        self.publisher.publish(cmd)

    # Function that checks whether detection messages are still arriving
    def watchdog(self):
	
	# cehcks wether node has received its first valid detection
        if self.last_detection is None:
            self.stop()
            return

        # Request a stop if no valid message has arrived for 0.5 seconds
        if time.monotonic() - self.last_detection > 0.5:
            self.stop()


# Define the main entry point
def main(args=None):

    # Initialize ROS2 communication
    rclpy.init(args=args)

    # Create an instance of the TNTApproach class
    node = TNTApproach()

    try:
        # Keep the node running to process callbacks
        rclpy.spin(node)

    # Handle Ctrl+C interruption
    except KeyboardInterrupt:
        pass

    finally:
        # Release the node's resources
        node.destroy_node()

        # Shut down ROS2 if it is still running
        if rclpy.ok():
            rclpy.shutdown()


# Run main only when the file is executed directly
if __name__ == '__main__':
    main()
