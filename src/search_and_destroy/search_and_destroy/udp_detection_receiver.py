"""Bridge the Pi detector's UDP JSON to /tnt_detection (std_msgs/String).

Run directly inside the host-networked ROS2 container, without editing setup.py:
    source /opt/ros/jazzy/setup.bash
    python3 udp_detection_receiver.py

Stop the temporary UDP listener first: only one receiver may use port 5005.
This node publishes detection data only. It never commands the servo or car.
"""

import json
import math
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def validate_packet(packet, now):
    """Reject malformed or old packets before exposing them to ROS2 subscribers."""
    if not isinstance(packet, dict) or type(packet.get('version')) is not int or packet['version'] != 1:
        raise ValueError('Expected message version 1')
    session = packet.get('session_id')
    if not isinstance(session, str) or not 1 <= len(session) <= 128:
        raise ValueError('Invalid session ID')
    if type(packet.get('sequence')) is not int or packet['sequence'] < 0:
        raise ValueError('Invalid sequence number')
    sent = packet.get('sent_time_unix')
    if type(sent) not in (int, float) or not math.isfinite(sent):
        raise ValueError('Invalid send time')
    # The Pi host and Docker share a system clock. This is send age, not capture age.
    if not -0.1 <= now - sent <= 1.0:
        raise ValueError('Packet is stale or timestamp is in the future')
    if type(packet.get('detected')) is not bool:
        raise ValueError('Invalid detected flag')
    target = packet.get('target')
    if not packet['detected']:
        if target is not None:
            raise ValueError('No-detection message must have a null target')
        return
    if not isinstance(target, dict) or not isinstance(target.get('label'), str):
        raise ValueError('Invalid target')
    box = target.get('bbox')
    if not isinstance(box, dict):
        raise ValueError('Missing bounding box')
    values = [target.get(key) for key in ('confidence', 'center_x', 'center_y')]
    values += [box.get(key) for key in ('xmin', 'ymin', 'xmax', 'ymax')]
    if not all(type(value) in (int, float) and math.isfinite(value)
               and 0.0 <= value <= 1.0 for value in values):
        raise ValueError('Target values must be finite numbers between 0 and 1')
    if box['xmin'] >= box['xmax'] or box['ymin'] >= box['ymax']:
        raise ValueError('Invalid bounding box bounds')
    if (abs(target['center_x'] - (box['xmin'] + box['xmax']) / 2) > 0.0001
            or abs(target['center_y'] - (box['ymin'] + box['ymax']) / 2) > 0.0001):
        raise ValueError('Center does not match bounding box')


class UdpDetectionReceiver(Node):
    """Receive UDP without blocking ROS2, and report loss of the input stream."""

    def __init__(self):
        super().__init__('udp_detection_receiver')
        self.declare_parameter('udp_port', 5005)
        port = self.get_parameter('udp_port').value
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('udp_port must be an integer from 1 to 65535')
        self.publisher = self.create_publisher(String, '/tnt_detection', 1)
        self.last_received = None
        self.session = None
        self.sequence = -1
        self.retired_sessions = set()
        self.last_warning = float('-inf')
        self.last_status = float('-inf')
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(('127.0.0.1', port))
            self.socket.setblocking(False)
        except Exception:
            self.socket.close()
            raise
        self.create_timer(0.05, self.poll_udp)
        self.get_logger().info(
            f'Listening on 127.0.0.1:{port}; publishing JSON on /tnt_detection')

    def publish_packet(self, packet, stream_alive, status):
        """Wrap detection data and receiver status in a ROS2 String message."""
        payload = dict(packet)
        payload['stream_alive'] = stream_alive
        payload['receiver_status'] = status
        msg = String()
        msg.data = json.dumps(payload, allow_nan=False, separators=(',', ':'))
        self.publisher.publish(msg)

    def warn_limited(self, text, now):
        """Avoid flooding the terminal if malformed packets keep arriving."""
        if now - self.last_warning >= 5.0:
            self.get_logger().warn(text)
            self.last_warning = now

    def poll_udp(self):
        """Publish the newest valid datagram in a batch, or a stream-loss status."""
        now = time.monotonic()
        newest = None
        # A bounded loop keeps ROS responsive even during a burst of packets.
        for _ in range(128):
            try:
                data, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError as error:
                self.warn_limited(f'UDP receive failed: {error}', now)
                break
            try:
                packet = json.loads(data)
                validate_packet(packet, time.time())
                # Ensure even unexpected extra fields contain JSON-safe numbers.
                json.dumps(packet, allow_nan=False)
            except (ValueError, TypeError, UnicodeError, RecursionError) as error:
                self.warn_limited(f'Ignoring invalid UDP packet: {error}', now)
                continue
            session = packet['session_id']
            if session in self.retired_sessions:
                continue
            if session != self.session:
                if self.session is not None:
                    self.retired_sessions.add(self.session)
                self.session, self.sequence = session, -1
            if packet['sequence'] <= self.sequence:
                continue
            self.sequence = packet['sequence']
            self.last_received = now
            newest = packet

        if newest is not None:
            self.publish_packet(newest, True, 'receiving')
        elif self.last_received is None or now - self.last_received > 1.0:
            # Repeat once a second so a subscriber joining later sees the status.
            if now - self.last_status >= 1.0:
                status = 'waiting' if self.last_received is None else 'timeout'
                self.publish_packet({
                    'version': 1, 'session_id': self.session,
                    'sequence': self.sequence if self.session is not None else None,
                    'sent_time_unix': None, 'detected': False, 'target': None,
                }, False, status)
                self.last_status = now

    def destroy_node(self):
        """Release the UDP port when the receiver stops."""
        self.socket.close()
        return super().destroy_node()


def main(args=None):
    """Start the ROS2 node and clean up when Ctrl+C is pressed."""
    rclpy.init(args=args)
    node = None
    try:
        node = UdpDetectionReceiver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
