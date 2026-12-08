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


def area_steering_scale(bbox_area, near_area, far_area, far_limit, near_limit):
    """Blend steering limits using range relative to the near-area distance.

    For the same target and camera, range is proportional to 1 / sqrt(area).
    Absolute distance calibration cancels out of this interpolation.
    """
    values = (bbox_area, near_area, far_area, far_limit, near_limit)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('area steering settings must be finite')
    if not 0.0 <= bbox_area <= 1.0 or not 0.0 < far_area < near_area <= 1.0:
        raise ValueError('require area in [0, 1] and 0 < far_area < near_area <= 1')
    if not 0.0 < far_limit <= near_limit <= 1.0:
        raise ValueError('require 0 < far steering limit <= near limit <= 1')
    if bbox_area <= far_area:
        return far_limit
    if bbox_area >= near_area:
        return near_limit

    far_range = math.sqrt(near_area / far_area)
    current_range = math.sqrt(near_area / bbox_area)
    progress = (far_range - current_range) / (far_range - 1.0)
    # Smoothstep avoids an abrupt slope change at either calibrated area.
    blend = progress * progress * (3.0 - 2.0 * progress)
    return far_limit + (near_limit - far_limit) * blend


def approach_command(
    target_bearing_deg,
    bbox_area,
    approach_speed,
    stop_bbox_area,
    steering_gain=1.0 / 60.0,
    steering_far_area=None,
    far_steering_limit=0.25,
    near_steering_limit=0.6,
):
    """Return ``(throttle, steering, arrived)`` for a visual approach.

    Bounding-box area is used as a distance proxy because this model publishes
    2-D detections and does not provide stereo depth. Supplying steering_far_area
    scales steering between far and near limits as the target approaches.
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

    steering = -max(-1.0, min(1.0, steering_gain * steering_error))
    throttle = approach_speed * (1.0 - 0.5 * abs(steering))
    if steering_far_area is not None:
        # Preserve the original bearing-based throttle reduction when softening turns.
        steering *= area_steering_scale(
            bbox_area, stop_bbox_area, steering_far_area,
            far_steering_limit, near_steering_limit,
        )
    if reverse:
        throttle = -throttle
    return float(throttle), float(steering), False
