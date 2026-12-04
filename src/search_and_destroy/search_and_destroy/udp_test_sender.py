"""Send synthetic version 1 detection packets without a camera or ROS."""

import argparse
import json
import socket
import time
import uuid


def create_packet(sequence, session_id, detected, center_x, box_width, box_height, confidence):
    target = None
    if detected:
        center_y = 0.5
        target = {
            "label": "minecraft_tnt",
            "confidence": confidence,
            "center_x": center_x,
            "center_y": center_y,
            "bbox": {
                "xmin": center_x - box_width / 2.0,
                "ymin": center_y - box_height / 2.0,
                "xmax": center_x + box_width / 2.0,
                "ymax": center_y + box_height / 2.0,
            },
        }
    return {
        "version": 1,
        "session_id": session_id,
        "sequence": sequence,
        "sent_time_unix": time.time(),
        "detected": detected,
        "target": target,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Send fake TNT detections to udp_detection_receiver"
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--duration-sec", type=float, default=5.0)
    parser.add_argument("--center-x", type=float, default=0.65)
    parser.add_argument("--box-width", type=float, default=0.2)
    parser.add_argument("--box-height", type=float, default=0.3)
    parser.add_argument("--confidence", type=float, default=0.95)
    parser.add_argument("--no-detection", action="store_true")
    args = parser.parse_args()

    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.rate_hz <= 0.0 or args.duration_sec <= 0.0:
        parser.error("--rate-hz and --duration-sec must be positive")
    if not 0.0 <= args.confidence <= 1.0:
        parser.error("--confidence must be between 0 and 1")
    if not 0.0 < args.box_width <= 1.0 or not 0.0 < args.box_height <= 1.0:
        parser.error("box dimensions must be in (0, 1]")
    if not args.box_width / 2 <= args.center_x <= 1 - args.box_width / 2:
        parser.error("box width and center_x must fit inside the image")
    if not args.box_height <= 1.0:
        parser.error("box_height must be at most 1")

    session_id = uuid.uuid4().hex
    sequence = 0
    deadline = time.monotonic() + args.duration_sec
    detected = not args.no_detection
    interval = 1.0 / args.rate_hz

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
        while time.monotonic() < deadline:
            packet = create_packet(
                sequence,
                session_id,
                detected,
                args.center_x,
                args.box_width,
                args.box_height,
                args.confidence,
            )
            encoded = json.dumps(
                packet,
                allow_nan=False,
                separators=(",", ":"),
            ).encode("utf-8")
            udp_socket.sendto(encoded, (args.host, args.port))
            sequence += 1
            time.sleep(interval)

    state = "detection" if detected else "no-detection"
    print(
        f"Sent {sequence} {state} test packets to "
        f"{args.host}:{args.port}"
    )


if __name__ == "__main__":
    main()
