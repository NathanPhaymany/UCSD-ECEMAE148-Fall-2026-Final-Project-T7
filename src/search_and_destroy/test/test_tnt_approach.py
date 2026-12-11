"""Check distance-shaped steering across target sizes and travel directions."""

import math
import unittest

from search_and_destroy.tnt_approach import approach_command, area_steering_scale


class TestAreaSteering(unittest.TestCase):
    def test_far_and_near_limits_and_monotonic_blend(self):
        areas = (0.001, 0.02, 0.03, 0.06, 0.09, 0.119, 0.12, 0.3)
        scales = [area_steering_scale(area, 0.12, 0.02, 0.25, 0.6) for area in areas]
        self.assertEqual(scales[:2], [0.25, 0.25])
        self.assertEqual(scales[-2:], [0.6, 0.6])
        self.assertEqual(scales, sorted(scales))
        self.assertTrue(all(0.25 <= scale <= 0.6 for scale in scales))

    def test_blend_uses_inverse_square_distance(self):
        # The far area implies twice the near distance. At 1.5 times the near
        # distance, the smooth blend is halfway between the steering limits.
        scale = area_steering_scale(0.12 / 1.5 ** 2, 0.12, 0.03, 0.2, 0.6)
        self.assertAlmostEqual(scale, 0.4)

    def test_scale_is_smooth_at_both_boundaries(self):
        for boundary in (0.02, 0.12):
            left = area_steering_scale(boundary - 1e-6, 0.12, 0.02, 0.25, 0.6)
            right = area_steering_scale(boundary + 1e-6, 0.12, 0.02, 0.25, 0.6)
            self.assertAlmostEqual(left, right, places=7)

    def test_distant_turn_is_softened_without_increasing_throttle(self):
        original = approach_command(60, 0.02, 0.2, 0.12)
        shaped = approach_command(60, 0.02, 0.2, 0.12, steering_far_area=0.02)
        self.assertEqual(shaped[0], original[0])
        self.assertEqual(original[1], 1.0)
        self.assertEqual(shaped[1], 0.25)
        self.assertFalse(shaped[2])

    def test_scales_small_corrections_and_preserves_sign_and_reverse(self):
        for bearing in (-120, -60, -10, 0, 10, 60, 120, 180):
            with self.subTest(bearing=bearing):
                original = approach_command(bearing, 0.02, 0.2, 0.12)
                shaped = approach_command(bearing, 0.02, 0.2, 0.12,
                                          steering_far_area=0.02)
                self.assertEqual(shaped[0], original[0])
                self.assertAlmostEqual(shaped[1], 0.25 * original[1])
                if abs(bearing) > 90:
                    self.assertLess(shaped[0], 0)

    def test_close_threshold_still_stops(self):
        for area in (0.12, 0.2):
            self.assertEqual(approach_command(60, area, 0.2, 0.12,
                                             steering_far_area=0.02), (0, 0, True))

    def test_invalid_scale_settings_rejected(self):
        for args in ((-0.1, 0.12, 0.02, 0.25, 0.6),
                     (0.02, 0.12, 0.12, 0.25, 0.6),
                     (0.02, 0.12, 0.02, 0.8, 0.6),
                     (0.02, 0.12, 0.02, 0.25, 1.1),
                     (math.nan, 0.12, 0.02, 0.25, 0.6)):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    area_steering_scale(*args)


if __name__ == '__main__':
    unittest.main()
