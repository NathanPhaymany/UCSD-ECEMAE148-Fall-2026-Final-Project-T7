"""Validate both v2 input formats without ROS or camera hardware."""

import json
import unittest

from search_and_destroy.detection_utils import (
    parse_direct_detection, parse_direct_observation,
    parse_tnt_detection, parse_tnt_observation,
)


class TestDetectionInputs(unittest.TestCase):
    def test_sources_produce_same_observation(self):
        direct = parse_direct_observation([0.5, 0.8, 0.5, 0.5])
        packet = {
            "stream_alive": True, "receiver_status": "receiving",
            "detected": True,
            "target": {"center_x": 0.5, "confidence": 0.8,
                       "bbox": {"xmin": 0.25, "xmax": 0.75,
                                "ymin": 0.25, "ymax": 0.75}},
        }
        self.assertEqual(direct, (0.5, 0.8, 0.5, 0.5))
        self.assertEqual(direct, parse_tnt_observation(json.dumps(packet)))

    def test_empty_malformed_and_invalid_direct_inputs_clear_target(self):
        cases = ([], None, [0.5], [0.5, 0.8, 0.2, 0.3, 1, 0],
                 [float("nan"), 0.8, 0.2, 0.3],
                 [0.5, float("inf"), 0.2, 0.3],
                 [1.1, 0.8, 0.2, 0.3], [0.5, 0.49, 0.2, 0.3],
                 [0.5, 0.8, 0, 0.3], [0.5, 0.8, 0.2, -0.1],
                 [0.5, 0.8, 1.1, 0.3], [0.5, "bad", 0.2, 0.3])
        for data in cases:
            with self.subTest(data=data):
                self.assertIsNone(parse_direct_observation(data))

    def test_creep_five_field_format_and_legacy_four_fields(self):
        self.assertEqual(parse_direct_detection([0.5, 0.8, 0.2, 0.3]),
                         (0.5, 0.8, 0.2, 0.3, None))
        self.assertEqual(parse_direct_detection([0.5, 0.8, 0.2, 0.3, 0.95]),
                         (0.5, 0.8, 0.2, 0.3, 0.95))
        self.assertEqual(parse_direct_observation([0.5, 0.8, 0.2, 0.3, 0.95]),
                         (0.5, 0.8, 0.2, 0.3))
        for bottom in (float("nan"), float("inf"), -0.1, 1.1):
            self.assertIsNone(parse_direct_detection([0.5, 0.8, 0.2, 0.3, bottom]))

    def test_udp_creep_parser_preserves_bottom_coordinate(self):
        packet = {
            "stream_alive": True, "receiver_status": "receiving", "detected": True,
            "target": {"center_x": 0.5, "confidence": 0.8,
                       "bbox": {"xmin": 0.25, "xmax": 0.75,
                                "ymin": 0.5, "ymax": 0.95}},
        }
        self.assertEqual(parse_tnt_detection(json.dumps(packet))[4], 0.95)

    def test_direct_confidence_threshold_is_inclusive(self):
        self.assertIsNotNone(parse_direct_observation([0.5, 0.7, 0.2, 0.3], 0.7))
        self.assertIsNone(parse_direct_observation([0.5, 0.69, 0.2, 0.3], 0.7))


if __name__ == "__main__":
    unittest.main()
