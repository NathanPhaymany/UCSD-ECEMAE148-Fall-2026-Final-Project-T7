"""Run the real action/tracker with fake ROS transport and a deterministic clock."""

import copy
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
        self.publishers = {}
        self.timers = []

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_publisher(self, kind, topic, qos):
        publisher = SimpleNamespace(messages=[])
        publisher.publish = lambda msg: publisher.messages.append(copy.deepcopy(msg))
        self.publishers[topic] = publisher
        return publisher

    def create_subscription(self, *args):
        return args

    def create_timer(self, *args):
        self.timers.append(args)
        return args

    def get_logger(self):
        return SimpleNamespace(info=lambda msg: None, warning=lambda msg: None,
                               error=lambda msg: None)


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


def load_action():
    modules = {}
    def module(name, **attrs):
        value = ModuleType(name)
        value.__dict__.update(attrs)
        modules[name] = value
    module("rclpy", ok=lambda: True)
    module("rclpy.node", Node=FakeNode)
    module("rclpy.qos", DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1),
           QoSProfile=lambda **kwargs: kwargs)
    module("rclpy.action", ActionServer=lambda *args, **kwargs: kwargs,
           CancelResponse=SimpleNamespace(ACCEPT=True),
           GoalResponse=SimpleNamespace(ACCEPT=True, REJECT=False))
    module("rclpy.callback_groups", ReentrantCallbackGroup=lambda: None)
    module("rclpy.executors", MultiThreadedExecutor=lambda **kwargs: None)
    module("std_msgs.msg", Float32=SimpleNamespace, Float32MultiArray=SimpleNamespace,
           String=SimpleNamespace)
    module("geometry_msgs.msg", Twist=Twist)
    module("search_and_destroy_interfaces.action", SearchTnt=SimpleNamespace(
        Result=SimpleNamespace, Feedback=SimpleNamespace))
    root = Path(__file__).resolve().parents[1] / "search_and_destroy"
    with patch.dict(sys.modules, modules):
        for name in ("tnt_scan_stage_v2", "tnt_search_action"):
            full_name = "search_and_destroy." + name
            spec = importlib.util.spec_from_file_location(full_name, root / (name + ".py"))
            loaded = importlib.util.module_from_spec(spec)
            sys.modules[full_name] = loaded
            spec.loader.exec_module(loaded)
        return loaded


ACTION = load_action()


class Goal:
    def __init__(self, **overrides):
        values = dict(scan_rate_deg_s=15.0, approach_speed=0.02,
                      stop_bbox_area=0.12, timeout_sec=4.0)
        values.update(overrides)
        self.request = SimpleNamespace(**values)
        self.is_cancel_requested = False
        self.feedback = []
        self.terminal = None

    def publish_feedback(self, msg):
        self.feedback.append(msg)

    def succeed(self):
        self.terminal = "succeeded"

    def canceled(self):
        self.terminal = "canceled"

    def abort(self):
        self.terminal = "aborted"


class TestTrackedAction(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.clock = patch.object(ACTION.time, "monotonic", lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        FakeNode.overrides = {"detection_source": "direct"}
        self.node = ACTION.TntSearchActionServer()
        self.goal = Goal()
        self.stopped = False
        self.node._stopping = SimpleNamespace(
            is_set=lambda: self.stopped,
            set=lambda: setattr(self, "stopped", True), wait=self.tick,
        )
        self.camera_seen = 0
        self.drives = []
        self.node.movement_publisher.publish = lambda msg: self.drives.append(
            (self.now, msg.linear.x, msg.angular.z, self.node.status))
        self.node.camera_angle_callback(SimpleNamespace(data=0.0))
        self.input = lambda now: [0.5, 0.98, 0.2, 0.3]
        self.after_tick = lambda: None

    def tick(self, duration):
        self.now += duration
        commands = self.node.camera_publisher.messages
        if len(commands) > self.camera_seen:
            delta = sum(msg.data for msg in commands[self.camera_seen:])
            self.camera_seen = len(commands)
            self.node.camera_angle_callback(SimpleNamespace(data=self.node.camera_angle + delta))
        data = self.input(self.now)
        if data is not None:
            if self.node.detection_source == "udp":
                target = None
                if data:
                    center, confidence, width, height = data
                    target = {"center_x": center, "confidence": confidence,
                              "bbox": {"xmin": center - width / 2,
                                       "xmax": center + width / 2,
                                       "ymin": 0.5 - height / 2,
                                       "ymax": 0.5 + height / 2}}
                data = json.dumps({"stream_alive": True,
                                   "receiver_status": "receiving",
                                   "detected": target is not None, "target": target})
            self.node.detection_callback(SimpleNamespace(data=data))
        self.after_tick()

    def execute(self):
        self.assertTrue(self.node.goal_callback(self.goal.request))
        result = self.node.execute_callback(self.goal)
        self.assertFalse(self.node._goal_active)
        self.assertEqual(self.drives[-1][1:3], (0, 0))
        return result

    def test_idle_has_no_autonomous_timer_or_camera_commands(self):
        self.assertEqual(self.node.timers, [])
        self.assertEqual(self.node.camera_publisher.messages, [])

    def test_standalone_still_has_timer(self):
        standalone = ACTION.TntScanStageV2()
        self.assertEqual(len(standalone.timers), 1)
        self.assertFalse(standalone.publishes_car_commands)

    def test_udp_uses_the_same_confirm_align_approach_sequence(self):
        FakeNode.overrides = {"detection_source": "udp"}
        self.node = ACTION.TntSearchActionServer()
        self.node._stopping = SimpleNamespace(
            is_set=lambda: False, wait=self.tick,
        )
        self.node.movement_publisher.publish = lambda msg: self.drives.append(
            (self.now, msg.linear.x, msg.angular.z, self.node.status))
        self.node.camera_angle_callback(SimpleNamespace(data=0.0))
        self.input = lambda now: [0.5, 0.98, 0.5 if now > 1.5 else 0.2, 0.3]
        self.assertTrue(self.execute().success)
        self.assertTrue(any(speed > 0 for _, speed, _, _ in self.drives))

    def test_missing_camera_angle_never_moves(self):
        self.node.camera_angle = None
        self.execute()
        self.assertTrue(all(speed == 0 for _, speed, _, _ in self.drives))
        self.assertEqual(self.node.camera_publisher.messages, [])

    def test_target_behind_preserves_reverse_approach(self):
        self.node.camera_angle_callback(SimpleNamespace(data=150.0))
        self.execute()
        self.assertTrue(any(speed < 0 for _, speed, _, _ in self.drives))

    def test_confirm_align_approach_and_arrive(self):
        self.input = lambda now: [0.5, 0.98, 0.5 if now > 1.5 else 0.2, 0.3]
        self.assertTrue(self.execute().success)
        self.assertEqual(self.goal.terminal, "succeeded")
        self.assertTrue(any(throttle > 0 for _, throttle, _, _ in self.drives))
        self.assertTrue(all(status == "aligned" for _, throttle, _, status in self.drives if throttle))
        phases = {feedback.phase for feedback in self.goal.feedback}
        self.assertIn("confirming", phases)
        self.assertIn("approaching", phases)

    def test_camera_correction_stops_driving_until_settled(self):
        self.input = lambda now: [0.2 if 1 < now < 2 else 0.5, 0.98, 0.2, 0.3]
        self.execute()
        correcting = [(t, speed) for t, speed, _, status in self.drives
                      if status in ("centering_target", "settling_after_correction",
                                    "waiting_for_post_settle_detection")]
        self.assertTrue(correcting)
        self.assertTrue(all(speed == 0 for _, speed in correcting))
        self.assertTrue(any(t > 2 and speed > 0 for t, speed, _, _ in self.drives))

    def test_explicit_target_loss_stops_then_reacquires(self):
        self.input = lambda now: [] if 1 < now < 2.5 else [0.5, 0.98, 0.2, 0.3]
        self.execute()
        self.assertTrue(all(speed == 0 for t, speed, _, _ in self.drives if 1.1 < t < 2.5))
        self.assertTrue(any(t > 3 and speed > 0 for t, speed, _, _ in self.drives))

    def test_stopped_detection_stream_stops_and_rescans(self):
        self.input = lambda now: None if now > 1 else [0.5, 0.98, 0.2, 0.3]
        self.execute()
        self.assertTrue(all(speed == 0 for t, speed, _, _ in self.drives if t > 1.6))
        self.assertEqual(self.node.state, "scanning")

    def test_missing_camera_ack_never_drives(self):
        self.tick = lambda duration: None
        def no_ack(duration):
            self.now += duration
            self.node.detection_callback(SimpleNamespace(data=[0.5, 0.98, 0.2, 0.3]))
        self.node._stopping.wait = no_ack
        self.execute()
        self.assertTrue(all(speed == 0 for _, speed, _, _ in self.drives))

    def test_cancellation_stops_and_next_goal_reconfirms(self):
        self.after_tick = lambda: setattr(self.goal, "is_cancel_requested", self.now > 1)
        self.execute()
        self.assertEqual(self.goal.terminal, "canceled")
        self.goal = Goal(timeout_sec=1)
        self.after_tick = lambda: None
        self.input = lambda now: None
        before = len(self.drives)
        self.execute()
        self.assertTrue(all(speed == 0 for _, speed, _, _ in self.drives[before:]))

    def test_timeout_stops(self):
        self.goal = Goal(timeout_sec=1)
        self.assertFalse(self.execute().success)
        self.assertEqual(self.goal.terminal, "aborted")

    def test_exception_stops(self):
        self.node.control_loop = lambda: (_ for _ in ()).throw(RuntimeError("test fault"))
        self.assertFalse(self.execute().success)
        self.assertEqual(self.goal.terminal, "aborted")

    def test_shutdown_stops(self):
        self.after_tick = lambda: self.node.stop() if self.now > 1 else None
        self.assertFalse(self.execute().success)
        self.assertEqual(self.goal.terminal, "aborted")

    def test_invalid_and_concurrent_goals_rejected(self):
        self.assertFalse(self.node.goal_callback(Goal(approach_speed=0.5001).request))
        self.assertTrue(self.node.goal_callback(self.goal.request))
        self.assertFalse(self.node.goal_callback(self.goal.request))

    def test_area_shaping_is_used_in_the_action_loop(self):
        self.node.camera_angle_callback(SimpleNamespace(data=30.0))
        self.node.steering_far_area = 0.02
        self.input = lambda now: [0.5, 0.98, 0.2, 0.1] if now < 2 else [0.5, 0.98, 0.4, 0.2]
        self.execute()
        far = [abs(s) for t, v, s, _ in self.drives if t < 2 and v]
        near = [abs(s) for t, v, s, _ in self.drives if t >= 2 and v]
        self.assertTrue(far)
        self.assertTrue(near)
        self.assertLess(max(far), min(near))
        self.assertLessEqual(max(far), 0.25)
        self.assertLessEqual(max(near), 0.6)

    def test_explicit_far_area_must_be_below_goal_stop_area(self):
        self.node.steering_far_area = 0.12
        self.assertFalse(self.node.goal_callback(self.goal.request))

    def test_area_shaping_can_be_disabled_for_original_turns(self):
        self.node.area_steering_enabled = False
        self.node.camera_angle_callback(SimpleNamespace(data=60.0))
        self.execute()
        self.assertTrue(any(v and abs(s) > 0.6 for _, v, s, _ in self.drives))

    def test_invalid_area_steering_parameters_rejected(self):
        for values in ({'far_steering_limit': 0.8, 'near_steering_limit': 0.6},
                       {'far_steering_limit': float('nan')},
                       {'steering_far_area': -0.1}):
            with self.subTest(values=values):
                FakeNode.overrides = values
                with self.assertRaises(ValueError):
                    ACTION.TntSearchActionServer()

    def test_accepts_requested_speed_and_cap(self):
        for speed in (0.2, 0.5):
            with self.subTest(speed=speed):
                node = ACTION.TntSearchActionServer()
                self.assertTrue(node.goal_callback(Goal(approach_speed=speed).request))

    def test_action_publisher_clamps_both_directions_at_new_cap(self):
        self.node.publish_drive(1.0, 2.0)
        self.assertEqual(self.drives[-1][1:3], (0.5, 1.0))
        self.node.publish_drive(-1.0, -2.0)
        self.assertEqual(self.drives[-1][1:3], (-0.5, -1.0))

    def test_steering_scale_reduces_entire_curve_and_keeps_throttle(self):
        self.node.steering_scale = 0.8
        for steering in (-1.0, -0.5, -0.1, 0.0, 0.1, 0.5, 1.0):
            with self.subTest(steering=steering):
                self.node.publish_drive(0.2, steering)
                self.assertEqual(self.drives[-1][1], 0.2)
                self.assertAlmostEqual(self.drives[-1][2], 0.8 * steering)

    def test_invalid_steering_scale_rejected(self):
        for scale in (-0.1, 0.0, 1.1, float('nan'), float('inf')):
            with self.subTest(scale=scale):
                FakeNode.overrides = {'steering_scale': scale}
                with self.assertRaises(ValueError):
                    ACTION.TntSearchActionServer()

    def test_movement_adapter_passes_new_cap_and_clamps_excess(self):
        modules = {}
        for name, attributes in (
            ("rclpy", {}), ("rclpy.node", {"Node": FakeNode}),
            ("geometry_msgs.msg", {"Twist": Twist}),
        ):
            modules[name] = ModuleType(name)
            modules[name].__dict__.update(attributes)
        path = Path(__file__).resolve().parents[1] / "search_and_destroy" / "movement.py"
        spec = importlib.util.spec_from_file_location("movement_cap_test", path)
        movement = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(movement)
        node = movement.Movement()
        for requested, expected in ((0.2, 0.2), (0.5, 0.5), (0.8, 0.5), (-0.8, -0.5)):
            with self.subTest(requested=requested):
                command = Twist()
                command.linear.x = requested
                node.movement_callback(command)
                self.assertEqual(node.publisher.messages[-1].linear.x, expected)


if __name__ == "__main__":
    unittest.main()
