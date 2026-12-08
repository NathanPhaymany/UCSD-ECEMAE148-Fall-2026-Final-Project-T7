"""Run the OAK-D YOLO model and publish normalized TNT boxes."""

import json
from pathlib import Path
import tarfile
import tempfile

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


def load_model_archive(dai, model_path):
    """Load an NN Archive file or package an extracted model directory."""
    if model_path.is_file():
        return dai.NNArchive(str(model_path)), None
    if not model_path.is_dir():
        raise FileNotFoundError(f"YOLO model path does not exist: {model_path}")

    config_path = model_path / "config.json"
    if not config_path.is_file():
        raise FileNotFoundError(
            f"Extracted model directory is missing {config_path.name}: {model_path}"
        )

    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
        relative_model_path = Path(config["model"]["metadata"]["path"])
    except (OSError, json.JSONDecodeError, KeyError, TypeError) as error:
        raise ValueError(f"Invalid model config {config_path}: {error}") from error

    if relative_model_path.is_absolute() or ".." in relative_model_path.parts:
        raise ValueError(
            f"Invalid model path in {config_path}: {relative_model_path}"
        )
    executable_path = model_path / relative_model_path
    if not executable_path.is_file():
        raise FileNotFoundError(
            f"Model executable named in config.json was not found: {executable_path}"
        )

    temporary_archive = tempfile.TemporaryDirectory(prefix="tnt-model-")
    archive_path = Path(temporary_archive.name) / "model.tar.xz"
    with tarfile.open(archive_path, mode="w:xz") as archive:
        archive.add(config_path, arcname="config.json")
        archive.add(executable_path, arcname=relative_model_path.as_posix())
        buildinfo_path = model_path / "buildinfo.json"
        if buildinfo_path.is_file():
            archive.add(buildinfo_path, arcname="buildinfo.json")

    try:
        return dai.NNArchive(str(archive_path)), temporary_archive
    except Exception:
        temporary_archive.cleanup()
        raise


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

        archive, self._temporary_model_archive = load_model_archive(
            dai,
            model_path,
        )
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
            ]
        # An empty array explicitly clears the previous detection.
        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, "pipeline"):
            self.pipeline.stop()
        if self._temporary_model_archive is not None:
            self._temporary_model_archive.cleanup()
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
