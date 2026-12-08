"""Run the OAK-D YOLO model and publish normalized TNT boxes."""

from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class TntDetectionNode(Node):
    """DepthAI detector publishing ``[cx, confidence, width, height]``."""

    def __init__(self):
        super().__init__("tnt_detection")
        self.declare_parameter("model_path", "")
        self.declare_parameter("detection_topic", "/tnt/detection")
        self.declare_parameter("target_class_id", 0)
        self.declare_parameter("minimum_confidence", 0.5)
        self.declare_parameter("poll_period_sec", 0.02)

        model_path = Path(str(self.get_parameter("model_path").value)).expanduser()
        if not model_path.is_file():
            raise FileNotFoundError(
                f"YOLO model archive does not exist: {model_path}. "
                "Set the model_path parameter to the DepthAI .tar.xz archive."
            )

        try:
            import depthai as dai
        except ImportError as error:
            raise RuntimeError(
                "DepthAI is required by tnt_detection; install it with "
                "'python3 -m pip install depthai'."
            ) from error

        self.target_class_id = int(self.get_parameter("target_class_id").value)
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be between 0 and 1")

        topic = str(self.get_parameter("detection_topic").value)
        self.publisher = self.create_publisher(Float32MultiArray, topic, 10)

        archive = dai.NNArchive(str(model_path))
        self.pipeline = dai.Pipeline()
        camera = self.pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_A
        )
        detector = self.pipeline.create(dai.node.DetectionNetwork).build(
            camera, archive
        )
        self.detections_queue = detector.out.createOutputQueue(
            maxSize=4,
            blocking=False,
        )
        self.pipeline.start()

        poll_period = float(self.get_parameter("poll_period_sec").value)
        if poll_period <= 0.0:
            self.pipeline.stop()
            raise ValueError("poll_period_sec must be positive")
        self.timer = self.create_timer(poll_period, self.poll_detections)
        self.get_logger().info(
            f"YOLO TNT detector running with {model_path} on {topic}"
        )

    def poll_detections(self):
        """Publish the most confident qualifying box from the latest packet."""
        packet = None
        while True:
            candidate = self.detections_queue.tryGet()
            if candidate is None:
                break
            packet = candidate

        if packet is None:
            return

        valid = [
            detection
            for detection in packet.detections
            if detection.confidence >= self.minimum_confidence
            and (
                self.target_class_id < 0
                or int(detection.label) == self.target_class_id
            )
        ]
        msg = Float32MultiArray()
        if valid:
            best = max(valid, key=lambda detection: detection.confidence)
            msg.data = [
                float((best.xmin + best.xmax) / 2.0),
                float(best.confidence),
                float(max(0.0, best.xmax - best.xmin)),
                float(max(0.0, best.ymax - best.ymin)),
                float(max(0.0, min(1.0, best.ymax))),
            ]
        # An empty array explicitly clears the previous detection.
        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, "pipeline"):
            self.pipeline.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TntDetectionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
