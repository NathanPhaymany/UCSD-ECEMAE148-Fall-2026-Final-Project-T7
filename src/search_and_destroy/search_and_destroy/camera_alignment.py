"""Conservative camera corrections with a receive-time settling barrier."""

import math


class CameraAlignment:
    """Issue one small correction, then wait for feedback and a later image.

    Receive timestamps cannot establish capture freshness. The extra settling
    time is configurable to accommodate detector delay, not a latency guarantee.
    """

    def __init__(self, gain=0.25, max_step=2.0, tolerance=3.0,
                 resume_tolerance=5.0, settle_sec=0.6, observation_timeout=0.5,
                 track_while_locked=True):
        values = (gain, max_step, tolerance, resume_tolerance,
                  settle_sec, observation_timeout)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("alignment settings must be finite")
        if not 0 < gain <= 1 or max_step <= 0 or tolerance <= 0:
            raise ValueError("require gain in (0, 1] and positive step/tolerance")
        if resume_tolerance < tolerance or settle_sec < 0 or observation_timeout <= 0:
            raise ValueError("require resume >= tolerance, settle >= 0, timeout > 0")
        self.gain = gain
        self.max_step = max_step
        self.tolerance = tolerance
        self.resume_tolerance = resume_tolerance
        self.settle_sec = settle_sec
        self.observation_timeout = observation_timeout
        self.track_while_locked = track_while_locked
        self.reset()

    def reset(self):
        """Forget the previous lock when beginning a newly acquired target."""
        self.pending = False
        self.ready_at = None
        self.last_sequence = -1
        self.centered = False

    def update(self, now, sequence, stamp, error, camera_ready, motion_until):
        """Return (camera delta, status); caller must send each nonzero delta."""
        if not camera_ready:
            return 0.0, "waiting_for_camera_feedback"
        if now < motion_until:
            return 0.0, "waiting_for_camera_motion_interval"
        if self.pending:
            if self.ready_at is None:
                self.ready_at = now + self.settle_sec
            if now < self.ready_at:
                return 0.0, "settling_after_correction"
            if stamp < self.ready_at:
                return 0.0, "waiting_for_post_settle_detection"

        if (error is None or not math.isfinite(error)
                or not 0 <= now - stamp <= self.observation_timeout):
            return 0.0, "holding_camera_waiting_for_detection"
        if self.centered and not self.track_while_locked:
            return 0.0, "holding_aligned"
        if sequence == self.last_sequence:
            return 0.0, ("aligned" if self.centered
                         else "waiting_for_new_detection")

        self.last_sequence = sequence
        self.pending = False
        self.ready_at = None
        # Wider restart threshold prevents jitter around the centered boundary.
        if abs(error) <= self.tolerance or (
                self.centered and abs(error) <= self.resume_tolerance):
            self.centered = True
            return 0.0, "aligned" if self.track_while_locked else "holding_aligned"

        self.centered = False
        correction = max(-self.max_step, min(self.max_step, self.gain * error))
        self.pending = True
        return correction, "centering_target"
