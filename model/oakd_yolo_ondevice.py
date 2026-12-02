#!/usr/bin/env python3
"""
Run YOLO on the OAK-D Lite itself (its built-in Myriad X chip), not on your laptop.

    OAK-D Lite: camera -> YOLO neural network -> detections --(USB)--> this script -> window

The laptop only draws the boxes. The model must first be converted from .pt to an
RVC2 model. Use either the NN Archive (.tar.xz) or a raw .superblob with config.json.

1) Convert your weights (one time, needs a Luxonis Hub account):
     - Go to https://hub.luxonis.com and open "Quick Conversion"
     - Choose YOLO, choose RVC2 (the OAK-D Lite platform), upload your best.pt
     - Pick an input size (e.g. 416 x 416), submit, then download the NN Archive

2) Install (needs DepthAI v3):
     pip install -U depthai opencv-python

3) Run:
     python3 oakd_yolo_ondevice.py --model path/to/your_model.tar.xz
   Or, for an extracted/raw superblob bundle:
     python3 oakd_yolo_ondevice.py --model path/to/model/weights.superblob
     (config.json must be beside weights.superblob)

Press q in the window to quit.
"""

import argparse
import contextlib
import json
import sys
import tarfile
import tempfile
import time
from pathlib import Path

import cv2
import depthai as dai

WINDOW_NAME = "OAK-D Lite YOLO (on-device)"
FONT = cv2.FONT_HERSHEY_SIMPLEX
ARCHIVE_SUFFIXES = (".tar.xz", ".tar", ".zip")


# --------------------------------------------------------------------------- #
# Arguments / model loading
# --------------------------------------------------------------------------- #
def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Run a converted YOLO model on the OAK-D Lite.")
    p.add_argument("-m", "--model", required=True,
                   help="Path to an RVC2 NN Archive (.tar.xz/.tar), a raw .superblob with its "
                        "companion config.json, a model bundle directory, or a Luxonis Hub "
                        "model identifier")
    p.add_argument("--conf", type=float, default=0.25,
                   help="Minimum confidence to show a detection. Default: 0.25")
    p.add_argument("--fps", type=float, default=None,
                   help="Cap the camera/NN frame rate. Default: device default")
    p.add_argument("--max-exposure-ms", type=float, default=8.0,
                   help="Cap on auto-exposure time in ms (less motion blur, darker image). "
                        "0 = camera default. Default: 8")
    p.add_argument("--preview-width", type=int, default=800,
                   help="Width of the preview window in pixels. Default: 800")
    p.add_argument("--print-detections", action="store_true",
                   help="Print each frame's detections to the terminal")
    args = p.parse_args()
    if not 0 <= args.conf <= 1:
        p.error("--conf must be between 0 and 1")
    return args


def _pack_model_bundle(model_path: Path, archive_path: Path) -> None:
    """Build a temporary NN Archive from an extracted bundle or raw superblob + config."""
    bundle_dir = model_path if model_path.is_dir() else model_path.parent
    config_path = bundle_dir / "config.json"
    if not config_path.is_file():
        sys.exit(
            f"Couldn't find {config_path}. A raw .superblob needs its companion config.json "
            "so DepthAI can configure the YOLO parser and input preprocessing. Pass the "
            "original NN Archive (.tar.xz), or keep config.json beside the superblob."
        )

    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
        relative_model_path = Path(config["model"]["metadata"]["path"])
    except (OSError, json.JSONDecodeError, KeyError, TypeError) as e:
        sys.exit(f"Couldn't read a valid model path from {config_path}: {e}")

    # NN Archive paths are relative to the archive root. Keep the path from the
    # config even when the user selected the raw executable directly.
    if relative_model_path.is_absolute() or ".." in relative_model_path.parts:
        sys.exit(f"Invalid model path in {config_path}: {relative_model_path}")

    executable_path = (bundle_dir / relative_model_path if model_path.is_dir()
                       else model_path)
    if not executable_path.is_file():
        sys.exit(f"Model executable not found: {executable_path}")

    with tarfile.open(archive_path, mode="w:xz") as archive:
        archive.add(config_path, arcname="config.json")
        archive.add(executable_path, arcname=relative_model_path.as_posix())
        buildinfo_path = bundle_dir / "buildinfo.json"
        if buildinfo_path.is_file():
            archive.add(buildinfo_path, arcname="buildinfo.json")


@contextlib.contextmanager
def load_model(spec: str):
    """Load an NN Archive, package a local superblob bundle, or yield a Hub ID."""
    path = Path(spec).expanduser()
    if path.is_dir():
        with tempfile.TemporaryDirectory(prefix="oakd-yolo-model-") as temp_dir:
            archive_path = Path(temp_dir) / "model.tar.xz"
            _pack_model_bundle(path, archive_path)
            yield dai.NNArchive(str(archive_path))
        return

    if path.is_file():
        if "rvc4" in path.name.lower():
            sys.exit("This model looks like it was converted for RVC4. The OAK-D Lite "
                     "is an RVC2 device, so convert the model again and choose RVC2.")
        if path.suffix.lower() == ".superblob":
            with tempfile.TemporaryDirectory(prefix="oakd-yolo-model-") as temp_dir:
                archive_path = Path(temp_dir) / "model.tar.xz"
                _pack_model_bundle(path, archive_path)
                yield dai.NNArchive(str(archive_path))
            return
        if path.name.lower().endswith(ARCHIVE_SUFFIXES):
            yield dai.NNArchive(str(path))
            return
        sys.exit(f"Unsupported local model file: {path}\n"
                 "Pass an NN Archive (.tar.xz/.tar) or a .superblob with config.json beside it.")

    if spec.lower().endswith(ARCHIVE_SUFFIXES) or "/" in spec or "\\" in spec:
        sys.exit(f"Model file not found: {path}")
    yield spec        # a Luxonis Hub model identifier (private models need DEPTHAI_HUB_API_KEY)


def apply_exposure_limit(control, max_exposure_ms: float) -> None:
    """Cap auto-exposure time so motion doesn't smear. Skipped if 0 or unsupported."""
    if max_exposure_ms <= 0:
        return
    try:
        control.setAutoExposureLimit(int(max_exposure_ms * 1000))
    except (AttributeError, RuntimeError) as e:
        print(f"Note: couldn't set the exposure limit ({e}); using camera default.",
              file=sys.stderr)


def report_usb_speed(device) -> None:
    """Print the USB link speed; USB 2.0 is slow for streaming video."""
    try:
        speed = device.getUsbSpeed().name
    except Exception:
        return
    print(f"USB speed: {speed}")
    if speed in ("LOW", "FULL", "HIGH"):
        print("Warning: the camera is on USB 2.0, so expect low FPS. "
              "Use a USB 3 cable and port.", file=sys.stderr)


def get_label_map(detection_node) -> list:
    """Class names stored inside the NN Archive (empty list if unavailable)."""
    try:
        classes = detection_node.getClasses()
        return list(classes) if classes else []
    except Exception:
        return []


# --------------------------------------------------------------------------- #
# Drawing
# --------------------------------------------------------------------------- #
def draw_text(img, text, org, scale=0.7, color=(255, 255, 255), thickness=2):
    """Text with a dark outline so it's readable on any background."""
    cv2.putText(img, text, org, FONT, scale, (0, 0, 0), thickness + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, FONT, scale, color, thickness, cv2.LINE_AA)


def class_name(det, label_map: list) -> str:
    name = getattr(det, "labelName", "") or ""
    if name:
        return name
    if 0 <= det.label < len(label_map):
        return str(label_map[det.label])
    return str(det.label)


def class_color(label: int):
    return ((37 * label + 60) % 200 + 55, (91 * label + 30) % 200 + 55,
            (53 * label + 120) % 200 + 55)


def draw_detections(img, detections, label_map: list) -> None:
    """Draw boxes on img. Detection coordinates are normalised (0-1) to the image size."""
    h, w = img.shape[:2]
    for d in detections:
        x1 = int(max(0.0, min(1.0, d.xmin)) * w)
        y1 = int(max(0.0, min(1.0, d.ymin)) * h)
        x2 = int(max(0.0, min(1.0, d.xmax)) * w)
        y2 = int(max(0.0, min(1.0, d.ymax)) * h)
        color = class_color(int(d.label))
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        draw_text(img, f"{class_name(d, label_map)} {d.confidence:.0%}",
                  (x1 + 4, max(y1 - 8, 18)), scale=0.6, color=color, thickness=2)


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def run_pipeline(args: argparse.Namespace, model) -> None:
    with dai.Pipeline() as pipeline:
        camera = pipeline.create(dai.node.Camera).build()    # OAK-D Lite colour camera
        apply_exposure_limit(camera.initialControl, args.max_exposure_ms)

        # The neural network runs on the camera's own chip. build() sizes the camera
        # output to match the model's input automatically.
        build_kwargs = {"fps": args.fps} if args.fps else {}
        detection = pipeline.create(dai.node.DetectionNetwork).build(
            camera, model, **build_kwargs)
        detection.setConfidenceThreshold(args.conf)
        label_map = get_label_map(detection)

        # passthrough = the exact frame the network saw; out = the detections for it.
        frames_q = detection.passthrough.createOutputQueue(maxSize=4, blocking=True)
        dets_q = detection.out.createOutputQueue(maxSize=4, blocking=True)

        pipeline.start()
        try:
            report_usb_speed(pipeline.getDefaultDevice())
        except Exception:
            pass
        if label_map:
            print(f"Classes: {label_map}")

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        print("Running on the OAK-D Lite. Press q in the preview window to quit.")

        fps = 0.0
        last_time = None

        while pipeline.isRunning():
            frame = frames_q.get().getCvFrame()
            detections = dets_q.get().detections

            # Scale up for viewing, then draw.
            h, w = frame.shape[:2]
            pw = args.preview_width
            preview = cv2.resize(frame, (pw, int(h * pw / w)),
                                 interpolation=cv2.INTER_LINEAR)
            draw_detections(preview, detections, label_map)

            now = time.monotonic()
            if last_time is not None:
                inst = 1.0 / max(now - last_time, 1e-6)
                fps = inst if fps == 0.0 else 0.9 * fps + 0.1 * inst
            last_time = now

            draw_text(preview,
                      f"{len(detections)} detection(s) | {fps:.1f} fps | on OAK-D Lite",
                      (15, 35), scale=0.75)
            draw_text(preview, "[q] quit", (15, preview.shape[0] - 15),
                      scale=0.55, thickness=1)
            cv2.imshow(WINDOW_NAME, preview)

            if args.print_detections and detections:
                print(", ".join(f"{class_name(d, label_map)} {d.confidence:.2f}"
                                for d in detections))

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break

    cv2.destroyAllWindows()


def run(args: argparse.Namespace) -> None:
    major = int(str(dai.__version__).split(".")[0])
    if major < 3:
        sys.exit(f"This script needs DepthAI v3 (you have {dai.__version__}).\n"
                 "Upgrade with: pip install -U depthai")
    print(f"DepthAI {dai.__version__}")

    with load_model(args.model) as model:
        run_pipeline(args, model)


def main() -> None:
    args = parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        cv2.destroyAllWindows()
        print("\nInterrupted.")
    except RuntimeError as e:
        cv2.destroyAllWindows()
        sys.exit(
            f"DepthAI error: {e}\n"
            "Check that the OAK-D Lite is plugged in (a USB 3 port/cable is best) and "
            "that the model was converted for RVC2."
        )


if __name__ == "__main__":
    main()
