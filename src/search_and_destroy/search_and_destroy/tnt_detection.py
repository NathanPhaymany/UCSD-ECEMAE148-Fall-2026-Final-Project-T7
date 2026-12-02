import argparse
import time
from pathlib import Path

import depthai as dai


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--archive",
        default="/home/projects/oak_ai_test/tnt-test.tar.xz"
    )
    parser.add_argument("--display", action="store_true")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()

    model_path = Path(args.archive)

    if not model_path.is_file():
        raise FileNotFoundError(model_path)

    archive = dai.NNArchive(str(model_path))

    print("DepthAI:", dai.__version__)
    print("Model:", archive.getModelType())
    print("Input size:", archive.getInputSize())

    if args.check:
        print("Offline model check passed.")
        return

    if args.display:
        import cv2

    try:
        with dai.Pipeline() as pipeline:

            camera = pipeline.create(
                dai.node.Camera
            ).build(dai.CameraBoardSocket.CAM_A)

            detector = pipeline.create(
                dai.node.DetectionNetwork
            ).build(camera, archive)

            detections_queue = detector.out.createOutputQueue(
                maxSize=4, blocking=True
            )

            if args.display:
                frame_queue = (
                    detector.passthrough.createOutputQueue(
                        maxSize=4, blocking=True
                    )
                )

            pipeline.start()
            print("TNT detection running.")

            start = time.monotonic()
            frames = 0

            while pipeline.isRunning():

                result = detections_queue.get()
                detections = [
                    d for d in result.detections
                    if d.confidence >= 0.5
                ]

                frames += 1
                elapsed = time.monotonic() - start

                if elapsed >= 2.0:
                    print(
                        f"FPS: {frames / elapsed:.1f} | "
                        f"TNT detections: {len(detections)}",
                        flush=True
                    )
                    frames = 0
                    start = time.monotonic()

                if args.display:
                    packet = frame_queue.get()

                    if packet.getSequenceNum() != result.getSequenceNum():
                        continue

                    frame = packet.getCvFrame()
                    height, width = frame.shape[:2]

                    for d in detections:
                        x1 = int(d.xmin * width)
                        y1 = int(d.ymin * height)
                        x2 = int(d.xmax * width)
                        y2 = int(d.ymax * height)

                        cv2.rectangle(
                            frame, (x1, y1), (x2, y2),
                            (0, 255, 0), 2
                        )

                        cv2.putText(
                            frame,
                            f"Minecraft TNT {d.confidence:.0%}",
                            (x1, max(20, y1 - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 2
                        )

                    cv2.imshow("TNT Detection", frame)

                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break

    except KeyboardInterrupt:
        print("Detection stopped.")

    finally:
        if args.display:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
