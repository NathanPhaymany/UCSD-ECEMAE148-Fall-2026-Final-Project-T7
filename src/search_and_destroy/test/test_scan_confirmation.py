"""Deterministic confirmation tests; no camera, ROS, or motor needed."""

import unittest

from search_and_destroy.scan_confirmation import ScanConfirmation


class TestScanConfirmation(unittest.TestCase):
    def setUp(self):
        self.gate = ScanConfirmation()

    def update(self, now, sequence, confidence=0.8, ready=True, stamp=None):
        return self.gate.update(
            now, sequence, now if stamp is None else stamp, confidence, ready)

    def test_only_strong_fresh_detection_pauses(self):
        self.assertIsNone(self.update(0, 1, 0.6))
        self.assertIsNone(self.update(1, 2, stamp=0))
        self.assertEqual(self.update(1.1, 3), "paused")

    def test_wait_for_ack_settle_and_three_distinct_updates(self):
        self.assertEqual(self.update(0, 1), "paused")
        self.update(0.1, 2, ready=False)
        self.update(0.2, 3)  # Settles at 0.5.
        self.update(0.4, 4)
        self.assertEqual(self.gate.count, 0)
        self.update(0.6, 5, 0.5)
        self.update(0.65, 5, 0.5, stamp=0.6)  # Reused frame does not count.
        self.assertEqual(self.gate.count, 1)
        self.update(0.7, 6, 0.6)
        self.assertEqual(self.update(0.8, 7, 0.6), "confirmed")

    def test_pre_settle_observation_does_not_count(self):
        self.update(0, 1)
        self.update(0.1, 2)
        self.update(0.5, 3, stamp=0.3)
        self.assertEqual(self.gate.count, 0)

    def test_missing_or_low_confidence_breaks_consecutive_count(self):
        self.update(0, 1)
        self.update(0.1, 2)
        self.update(0.5, 3)
        self.update(0.6, 4, None)
        self.assertEqual(self.gate.count, 0)
        self.update(0.7, 5)
        self.update(0.8, 6, 0.4)
        self.assertEqual(self.gate.count, 0)

    def test_stale_input_resets_count_and_eventually_expires(self):
        self.update(0, 1)
        self.update(0.1, 2)
        self.update(0.5, 3)
        self.update(1.1, 3, stamp=0.5)
        self.assertEqual(self.gate.count, 0)
        self.assertEqual(self.update(1.5, 3, stamp=0.5), "expired")

    def test_no_camera_ack_expires_and_retry_requires_new_frame(self):
        self.update(0, 1)
        self.assertEqual(self.update(1.5, 2, ready=False), "expired")
        self.assertIsNone(self.update(1.6, 3))
        self.assertIsNone(self.update(2.1, 3))
        self.assertEqual(self.update(2.2, 4), "paused")

    def test_bad_settings_rejected(self):
        for settings in ({"pause_confidence": 0.4}, {"settle_sec": 2.0},
                         {"timeout_sec": float("nan")}, {"acquire_frames": 0}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                ScanConfirmation(**settings)


if __name__ == "__main__":
    unittest.main()
