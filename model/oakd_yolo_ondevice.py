#!/usr/bin/env python3
"""
Run YOLO on the OAK-D Lite itself (its built-in Myriad X chip), not on your laptop.

OAK-D Lite: camera -> YOLO neural network -> detections --(USB)--> terminal output

The model must first be converted from .pt to an RVC2 model. Use either the NN
Archive (.tar.xz) or a raw .superblob with config.json.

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

Detection status, box coordinates, and confidence are printed to the terminal.
Press Ctrl+C to quit.
"""

import argparse
import contextlib
import json
import sys
import tarfile
import tempfile
from pathlib import Path

import depthai as dai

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
# Detection reporting
# --------------------------------------------------------------------------- #
def class_name(det, label_map: list) -> str:
    name = getattr(det, "labelName", "") or ""
    if name:
        return name
    if 0 <= det.label < len(label_map):
        return str(label_map[det.label])
    return str(det.label)


def report_detections(detections, label_map: list, frame_width: int,
                      frame_height: int) -> None:
    """Print TNT status and pixel box coordinates for the current frame."""
    tnt_detections = [d for d in detections
                      if "tnt" in class_name(d, label_map).casefold()]
    if not tnt_detections:
        print("No TNT detected")
        return

    for d in tnt_detections:
        x1 = int(max(0.0, min(1.0, d.xmin)) * frame_width)
        y1 = int(max(0.0, min(1.0, d.ymin)) * frame_height)
        x2 = int(max(0.0, min(1.0, d.xmax)) * frame_width)
        y2 = int(max(0.0, min(1.0, d.ymax)) * frame_height)
        print(f"TNT detected | box=(x1={x1}, y1={y1}, x2={x2}, y2={y2}) px | "
              f"confidence={d.confidence:.3f}")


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

        print("Running on the OAK-D Lite. Press Ctrl+C to quit.")

        while pipeline.isRunning():
            frame = frames_q.get().getCvFrame()
            detections = dets_q.get().detections
            h, w = frame.shape[:2]
            report_detections(detections, label_map, w, h)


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
        print("\nInterrupted.")
    except RuntimeError as e:
        sys.exit(
            f"DepthAI error: {e}\n"
            "Check that the OAK-D Lite is plugged in (a USB 3 port/cable is best) and "
            "that the model was converted for RVC2."
        )


if __name__ == "__main__":
    main()
