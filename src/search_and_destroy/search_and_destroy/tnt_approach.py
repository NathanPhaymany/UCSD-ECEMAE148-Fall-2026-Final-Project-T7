"""Camera-to-car bearing and visual approach calculations."""

import math


def wrap_degrees(angle_deg):
    """Return an angle in the half-open interval [-180, 180)."""
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


def bearing_from_detection(camera_angle_deg, center_x, horizontal_fov_deg):
    """Convert a normalized image x coordinate to a car-relative bearing.

    ``camera_angle_deg`` is the camera yaw published by the servo node.
    ``center_x`` is the normalized center of the TNT bounding box (0 to 1).
    The negative sign follows the image convention used by the existing
    approach controller: pixels to the right produce a negative bearing.
    """
    values = (camera_angle_deg, center_x, horizontal_fov_deg)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("bearing inputs must be finite")
    if not 0.0 <= center_x <= 1.0:
        raise ValueError("center_x must be between 0 and 1")
    if not 0.0 < horizontal_fov_deg < 180.0:
        raise ValueError("horizontal_fov_deg must be between 0 and 180")

    image_angle = -math.degrees(
        math.atan(
            (2.0 * center_x - 1.0)
            * math.tan(math.radians(horizontal_fov_deg / 2.0))
        )
    )
    return wrap_degrees(camera_angle_deg + image_angle)


def approach_command(
    target_bearing_deg,
    bbox_area,
    approach_speed,
    stop_bbox_area,
    steering_gain=1.0 / 60.0,
):
    """Return ``(throttle, steering, arrived)`` for a visual approach.

    Bounding-box area is used as a distance proxy because this model publishes
    2-D detections and does not provide stereo depth.
    """
    values = (
        target_bearing_deg,
        bbox_area,
        approach_speed,
        stop_bbox_area,
        steering_gain,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("approach inputs must be finite")
    if approach_speed < 0.0 or stop_bbox_area <= 0.0:
        raise ValueError("speed must be nonnegative and stop area positive")

    if bbox_area >= stop_bbox_area:
        return 0.0, 0.0, True

    bearing = wrap_degrees(target_bearing_deg)
    reverse = abs(bearing) > 90.0
    # When backing toward a target behind the car, steering is based on the
    # target's offset from the reverse-facing axis (180 or -180 degrees).
    steering_error = bearing
    if reverse:
        steering_error -= math.copysign(180.0, bearing)

    steering = max(-1.0, min(1.0, steering_gain * steering_error))
    throttle = approach_speed * (1.0 - 0.5 * abs(steering))
    if reverse:
        throttle = -throttle
    return float(throttle), float(steering), False
