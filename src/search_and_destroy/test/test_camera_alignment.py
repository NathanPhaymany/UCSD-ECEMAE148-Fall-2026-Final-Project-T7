"""Exercise tracking with delayed observations and intermittent feedback."""

import unittest

from search_and_destroy.camera_alignment import CameraAlignment


class TestCameraAlignment(unittest.TestCase):
    def test_logged_error_is_capped_and_reused_frame_cannot_repeat_move(self):
        controller = CameraAlignment()
        self.assertEqual(controller.update(0, 1, 0, 10.5, True, 0)[0], 2)
        self.assertEqual(controller.update(0.1, 2, 0.1, 10.5, False, 0.14)[0], 0)
        self.assertEqual(controller.update(0.15, 3, 0.15, 10.5, True, 0.14)[1],
                         "settling_after_correction")
        # A detection received during settling cannot drive even after the wait.
        self.assertEqual(controller.update(0.8, 4, 0.7, 10.5, True, 0.14)[1],
                         "waiting_for_post_settle_detection")
        self.assertEqual(controller.update(0.9, 5, 0.9, 5, True, 0.14)[0], 1.25)

    def test_feedback_delay_starts_settle_after_feedback(self):
        controller = CameraAlignment()
        controller.update(0, 1, 0, -20, True, 0)
        self.assertEqual(controller.update(2, 2, 2, -20, False, 0.2)[1],
                         "waiting_for_camera_feedback")
        self.assertEqual(controller.update(3, 3, 3, -20, True, 0.2)[1],
                         "settling_after_correction")
        self.assertEqual(controller.update(3.5, 4, 3.5, -20, True, 0.2)[0], 0)
        self.assertEqual(controller.update(3.7, 5, 3.7, -20, True, 0.2)[0], -2)

    def test_centered_jitter_holds_until_restart_threshold(self):
        controller = CameraAlignment()
        self.assertEqual(controller.update(0, 1, 0, 2.9, True, 0)[1], "aligned")
        for sequence, error in enumerate((3.1, -3.2, 4.9, -5), 2):
            self.assertEqual(controller.update(sequence, sequence, sequence,
                                               error, True, 0), (0, "aligned"))
        self.assertGreater(controller.update(7, 7, 7, 5.1, True, 0)[0], 0)

    def test_stale_and_missing_observations_never_move(self):
        controller = CameraAlignment()
        self.assertEqual(controller.update(1, 1, 0, 20, True, 0)[0], 0)
        self.assertEqual(controller.update(1, 2, 1, None, True, 0)[0], 0)

    def test_hold_once_aligned_survives_missing_frame_until_reset(self):
        controller = CameraAlignment(track_while_locked=False)
        controller.update(0, 1, 0, 0, True, 0)
        controller.update(0.1, 2, 0.1, None, True, 0)
        self.assertEqual(controller.update(0.2, 3, 0.2, 20, True, 0)[1],
                         "holding_aligned")
        controller.reset()
        self.assertEqual(controller.update(0.3, 4, 0.3, 20, True, 0)[0], 2)

    def test_stationary_target_with_delayed_three_hz_observations_converges(self):
        controller = CameraAlignment()
        yaw = 0.0
        history = [(0, yaw)]
        sequence = 0
        stamp = 0
        error = 20
        motion_until = 0
        recent_yaws = []
        for tick in range(1201):
            now = tick * 0.05
            if tick % 6 == 0:
                sequence += 1
                stamp = now
                # Controlled 0.8-second capture-to-receive delay.
                past_yaw = next((angle for at, angle in reversed(history)
                                 if at <= now - 0.8), 0)
                error = 20 - past_yaw
            delta, _ = controller.update(now, sequence, stamp, error, True, motion_until)
            if delta:
                self.assertLessEqual(abs(delta), 2)
                yaw += delta
                motion_until = now + abs(delta) / 15
                history.append((now, yaw))
            if now >= 40:
                recent_yaws.append(yaw)
        self.assertLessEqual(abs(yaw - 20), 3)
        self.assertLess(max(recent_yaws) - min(recent_yaws), 0.01)

    def test_invalid_settings_rejected(self):
        for settings in ({"settle_sec": -1}, {"gain": 0},
                         {"resume_tolerance": 2}, {"max_step": float("nan")}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                CameraAlignment(**settings)


if __name__ == "__main__":
    unittest.main()
