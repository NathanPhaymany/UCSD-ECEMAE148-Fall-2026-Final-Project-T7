"""Time-bounded pause and confirmation policy, independent of ROS."""

import math


class ScanConfirmation:
    """Confirm fresh updates after the camera has acknowledged and settled."""

    def __init__(self, pause_confidence=0.7, settle_sec=0.3, timeout_sec=1.5,
                 retry_delay_sec=0.5, acquire_frames=3, minimum_confidence=0.5,
                 observation_timeout=0.5):
        values = (pause_confidence, settle_sec, timeout_sec, retry_delay_sec,
                  minimum_confidence, observation_timeout)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("confirmation settings must be finite")
        if not 0 <= minimum_confidence <= pause_confidence <= 1:
            raise ValueError("require 0 <= minimum_confidence <= pause_confidence <= 1")
        if settle_sec < 0 or timeout_sec <= settle_sec or retry_delay_sec < 0:
            raise ValueError("require timeout > settle >= 0 and retry delay >= 0")
        if acquire_frames < 1 or observation_timeout <= 0:
            raise ValueError("frame count and observation timeout must be positive")
        self.pause_confidence = pause_confidence
        self.settle_sec = settle_sec
        self.timeout_sec = timeout_sec
        self.retry_delay_sec = retry_delay_sec
        self.acquire_frames = acquire_frames
        self.minimum_confidence = minimum_confidence
        self.observation_timeout = observation_timeout
        self.reset()

    def reset(self, sequence=-1):
        """Start a new search without carrying an old candidate or frame count."""
        self.active = False
        self.count = 0
        self.ready_at = None
        self.deadline = 0.0
        self.retry_at = 0.0
        self.last_sequence = sequence

    def update(self, now, sequence, stamp, confidence, camera_ready):
        """Return paused, confirmed, expired, or None for the current update.

        Stamps are local receive times, not image capture times. The settling
        delay reduces motion overlap but cannot prove inference queues drained.
        """
        is_new = sequence != self.last_sequence
        self.last_sequence = sequence
        valid = (confidence is not None
                 and self.minimum_confidence <= confidence <= 1
                 and 0 <= now - stamp <= self.observation_timeout)
        if not self.active:
            if (is_new and valid and confidence >= self.pause_confidence
                    and now >= self.retry_at):
                self.active = True
                self.count = 0
                self.ready_at = None
                self.deadline = now + self.timeout_sec
                return "paused"
            return None

        if now >= self.deadline:
            self.active = False
            self.count = 0
            self.retry_at = now + self.retry_delay_sec
            return "expired"
        if not camera_ready:
            self.ready_at = None
            self.count = 0
            return None
        if self.ready_at is None:
            self.ready_at = now + self.settle_sec
        if not valid:
            self.count = 0
        if now < self.ready_at or not is_new or stamp < self.ready_at:
            return None
        if valid:
            self.count += 1
        if self.count >= self.acquire_frames:
            self.active = False
            return "confirmed"
        return None
