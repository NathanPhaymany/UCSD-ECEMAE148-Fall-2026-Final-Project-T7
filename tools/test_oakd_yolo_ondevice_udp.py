"""Hardware-free checks: python -m unittest discover -s tools -p test_oakd_yolo_ondevice_udp.py"""
import importlib.util
import json
from pathlib import Path
import socket
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    "ondevice_udp_test_subject", Path(__file__).with_name("oakd_yolo_ondevice.py"))
detector = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"depthai": Mock()}):
    spec.loader.exec_module(detector)


def box(confidence=0.9, **overrides):
    fields = dict(xmin=0.6, ymin=0.2, xmax=0.8, ymax=0.6,
                  confidence=confidence, label=0, labelName="Minecraft TNT")
    fields.update(overrides)
    return SimpleNamespace(**fields)


class UdpTests(unittest.TestCase):
    def test_selects_strongest_tnt_and_normalized_center(self):
        packet = detector.make_detection_packet(
            [box(0.6), box(0.95, xmin=0.2, xmax=0.4),
             box(0.99, labelName="person")], [], 7, "session")
        self.assertTrue(packet["detected"])
        self.assertEqual(packet["sequence"], 7)
        self.assertAlmostEqual(packet["target"]["center_x"], 0.3)
        self.assertEqual(packet["target"]["confidence"], 0.95)

    def test_invalid_boxes_are_not_targets(self):
        packet = detector.make_detection_packet(
            [box(xmin=float("nan")), box(xmin=0.9, xmax=0.1),
             box(confidence=float("inf"))], [], 0, "session")
        self.assertFalse(packet["detected"])
        self.assertIsNone(packet["target"])
        json.dumps(packet, allow_nan=False)

    def test_label_map_fallback_and_clipping(self):
        packet = detector.make_detection_packet(
            [box(labelName="", xmin=-0.1)], ["TNT"], 0, "session")
        self.assertEqual(packet["target"]["bbox"]["xmin"], 0.0)

    def test_real_udp_delivery_and_loss_message(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2)
            sender = detector.UdpDetectionSender("127.0.0.1", receiver.getsockname()[1])
            try:
                sender.send([box()], [])
                first = json.loads(receiver.recvfrom(4096)[0])
                sender.send([], [])
                second = json.loads(receiver.recvfrom(4096)[0])
            finally:
                sender.close()
        self.assertTrue(first["detected"])
        self.assertFalse(second["detected"])
        self.assertIsNone(second["target"])
        self.assertEqual(second["sequence"], first["sequence"] + 1)
        self.assertEqual(first["session_id"], second["session_id"])

    def test_send_error_does_not_stop_detection(self):
        sender = detector.UdpDetectionSender("127.0.0.1", 5005)
        sender.close()
        sender.socket = Mock()
        sender.socket.sendto.side_effect = BlockingIOError("buffer full")
        with patch("sys.stderr"):
            sender.send([], [])
        self.assertEqual(sender.sequence, 1)

    def test_udp_is_opt_in(self):
        with patch.object(sys, "argv", ["detector", "--model", "weights.superblob"]):
            args = detector.parse_args()
        self.assertIsNone(args.udp_host)
        self.assertEqual(args.udp_port, 5005)


if __name__ == "__main__":
    unittest.main()
