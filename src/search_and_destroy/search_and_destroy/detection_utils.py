"""Helpers for interpreting the UDP receiver's published JSON packets."""

import json
import math


def parse_direct_observation(data, minimum_confidence=0.5):
    """Parse the direct detector's [center, confidence, width, height] array."""
    try:
        if len(data) != 4:
            return None
        center_x, confidence, width, height = map(float, data)
        if (
            all(math.isfinite(value) for value in
                (center_x, confidence, width, height))
            and 0.0 <= center_x <= 1.0
            and minimum_confidence <= confidence <= 1.0
            and 0.0 < width <= 1.0
            and 0.0 < height <= 1.0
        ):
            return center_x, confidence, width, height
    except (ValueError, TypeError, OverflowError):
        pass
    return None


def parse_tnt_observation(message_data, minimum_confidence=0.5):
    """Return ``(center_x, confidence, width, height)`` or ``None``.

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

        return center_x, confidence, xmax - xmin, ymax - ymin
    except (ValueError, TypeError, KeyError, AttributeError):
        return None
