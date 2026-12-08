"""Check reference calibration and stale-input handling without ROS hardware."""

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.params = dict(self.overrides)
        self.messages = []

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_subscription(self, *args):
        return args

    def create_timer(self, *args):
        return args

    def get_logger(self):
        return SimpleNamespace(info=self.messages.append)


def load_monitor():
    modules = {}
    for name, attributes in (
        ('rclpy', {}), ('rclpy.node', {'Node': FakeNode}),
        ('std_msgs.msg', {'Float32MultiArray': SimpleNamespace, 'String': SimpleNamespace}),
    ):
        modules[name] = ModuleType(name)
        modules[name].__dict__.update(attributes)
    path = (Path(__file__).resolve().parents[1]
            / 'search_and_destroy' / 'tnt_distance_monitor.py')
    spec = importlib.util.spec_from_file_location('search_and_destroy.monitor_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


MONITOR = load_monitor()


class TestDistanceMonitor(unittest.TestCase):
    def setUp(self):
        FakeNode.overrides = {'detection_source': 'direct'}
        self.clock = patch.object(MONITOR.time, 'monotonic', return_value=10.0)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)

    def calibrated_node(self):
        FakeNode.overrides.update(reference_bbox_area=0.08, reference_distance_m=1.0)
        return MONITOR.TntDistanceMonitor()

    def test_reference_area_and_inverse_square_scaling(self):
        for area, distance in ((0.08, 1.0), (0.32, 0.5), (0.02, 2.0)):
            with self.subTest(area=area):
                self.assertAlmostEqual(MONITOR.estimate_distance_m(area, 0.08, 1.0), distance)

    def test_direct_detection_reports_calibrated_distance(self):
        node = self.calibrated_node()
        node.detection_callback(SimpleNamespace(data=[0.5, 0.9, 0.4, 0.2]))
        node.report()
        self.assertIn('bbox_area=0.08000', node.messages[-1])
        self.assertIn('estimated_distance=1.00 m', node.messages[-1])

    def test_udp_detection_uses_same_calibration(self):
        FakeNode.overrides['detection_source'] = 'udp'
        node = self.calibrated_node()
        packet = {
            'stream_alive': True, 'receiver_status': 'receiving', 'detected': True,
            'target': {'center_x': 0.5, 'confidence': 0.9,
                       'bbox': {'xmin': 0.3, 'xmax': 0.7, 'ymin': 0.4, 'ymax': 0.6}},
        }
        node.detection_callback(SimpleNamespace(data=json.dumps(packet)))
        node.report()
        self.assertIn('estimated_distance=1.00 m', node.messages[-1])

    def test_uncalibrated_mode_still_reports_area(self):
        node = MONITOR.TntDistanceMonitor()
        node.detection_callback(SimpleNamespace(data=[0.5, 0.9, 0.4, 0.2]))
        node.report()
        self.assertIn('bbox_area=0.08000', node.messages[-1])
        self.assertIn('estimated_distance=uncalibrated', node.messages[-1])

    def test_missing_and_stale_detections_suppress_estimates(self):
        node = self.calibrated_node()
        node.report()
        self.assertIn('Waiting', node.messages[-1])
        node.detection_callback(SimpleNamespace(data=[0.5, 0.9, 0.4, 0.2]))
        self.now.return_value = 10.6
        node.report()
        self.assertIn('stale', node.messages[-1])
        self.assertNotIn('estimated_distance=', node.messages[-1])
        node.detection_callback(SimpleNamespace(data=[]))
        node.report()
        self.assertIn('No valid TNT', node.messages[-1])

    def test_invalid_or_incomplete_calibration_is_rejected(self):
        for area, distance in ((0.08, 0.0), (0.0, 1.0), (-0.1, 1.0),
                               (1.1, 1.0), (0.08, float('nan')), (0.08, float('inf'))):
            with self.subTest(area=area, distance=distance):
                FakeNode.overrides.update(reference_bbox_area=area,
                                          reference_distance_m=distance)
                with self.assertRaises(ValueError):
                    MONITOR.TntDistanceMonitor()


if __name__ == '__main__':
    unittest.main()
