"""Helpers for interpreting the UDP receiver's published JSON packets."""

import json
import math


def parse_direct_detection(data, minimum_confidence=0.5):
    """Parse [center_x, confidence, width, height, bottom_y].

    Four-element messages from older detector nodes remain usable; their
    bottom_y is None, so they cannot trigger the final-creep handoff.
    """
    try:
        if len(data) not in (4, 5):
            return None
        center_x, confidence, width, height = map(float, data[:4])
        bottom_y = float(data[4]) if len(data) == 5 else None
        values = (center_x, confidence, width, height)
        if (
            all(math.isfinite(value) for value in values)
            and 0.0 <= center_x <= 1.0
            and minimum_confidence <= confidence <= 1.0
            and 0.0 < width <= 1.0
            and 0.0 < height <= 1.0
            and (bottom_y is None or (
                math.isfinite(bottom_y) and 0.0 <= bottom_y <= 1.0))
        ):
            return center_x, confidence, width, height, bottom_y
    except (ValueError, TypeError, OverflowError):
        pass
    return None


def parse_direct_observation(data, minimum_confidence=0.5):
    """Backward-compatible four-field direct observation parser."""
    parsed = parse_direct_detection(data, minimum_confidence)
    return parsed[:4] if parsed is not None else None


def parse_tnt_detection(message_data, minimum_confidence=0.5):
    """Parse UDP TNT JSON to ``(center_x, confidence, width, height, bottom_y)``.

    ``message_data`` is the JSON string published by
    :mod:`udp_detection_receiver`. Missing, stale, malformed, or low-confidence
    observations are treated as no target.
    """
    try:
        packet = json.loads(message_data)
        target = packet.get("target")
        if (
            packet.get("stream_alive") is not True
            or packet.get("receiver_status") != "receiving"
            or packet.get("detected") is not True
            or not isinstance(target, dict)
        ):
            return None

        box = target.get("bbox")
        if not isinstance(box, dict):
            return None

        center_x = float(target["center_x"])
        confidence = float(target["confidence"])
        xmin = float(box["xmin"])
        ymin = float(box["ymin"])
        xmax = float(box["xmax"])
        ymax = float(box["ymax"])
        values = (center_x, confidence, xmin, ymin, xmax, ymax)
        if not all(math.isfinite(value) for value in values):
            return None
        if not 0.0 <= center_x <= 1.0:
            return None
        if not minimum_confidence <= confidence <= 1.0:
            return None
        if not 0.0 <= xmin < xmax <= 1.0:
            return None
        if not 0.0 <= ymin < ymax <= 1.0:
            return None

        return center_x, confidence, xmax - xmin, ymax - ymin, ymax
    except (ValueError, TypeError, KeyError, AttributeError):
        return None


def parse_tnt_observation(message_data, minimum_confidence=0.5):
    """Backward-compatible four-field UDP observation parser."""
    parsed = parse_tnt_detection(message_data, minimum_confidence)
    return parsed[:4] if parsed is not None else None
