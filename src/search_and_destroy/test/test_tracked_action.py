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
           String=SimpleNamespace, Bool=SimpleNamespace)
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


def load_movement():
    modules = {}
    for name, attrs in (
        ("rclpy", {}), ("rclpy.node", {"Node": FakeNode}),
        ("std_msgs.msg", {"Bool": SimpleNamespace}),
        ("geometry_msgs.msg", {"Twist": Twist}),
    ):
        modules[name] = ModuleType(name)
        modules[name].__dict__.update(attrs)
    path = Path(__file__).resolve().parents[1] / "search_and_destroy" / "movement.py"
    spec = importlib.util.spec_from_file_location("movement_under_test", path)
    loaded = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(loaded)
    return loaded


MOVEMENT = load_movement()


class TestMovementSafety(unittest.TestCase):
    def setUp(self):
        FakeNode.overrides = {}
        self.node = MOVEMENT.Movement()
        self.clock = patch.object(MOVEMENT.time, "monotonic", return_value=10.0)
        self.mock_clock = self.clock.start()
        self.addCleanup(self.clock.stop)

    def command(self, speed=0.02, steering=0.0):
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = steering
        self.node.movement_callback(msg)
        return self.node.publisher.messages[-1]

    def test_final_command_passes_through_and_watchdog_stops(self):
        self.assertEqual(self.command().linear.x, 0.02)
        self.mock_clock.return_value = 10.6
        self.node.watchdog()
        self.assertEqual(self.node.publisher.messages[-1].linear.x, 0.0)

    def test_emergency_stop_inhibits_commands_until_release(self):
        self.command()
        self.node.emergency_stop_callback(SimpleNamespace(data=True))
        self.assertEqual(self.node.publisher.messages[-1].linear.x, 0.0)
        self.assertEqual(self.command().linear.x, 0.0)
        self.node.emergency_stop_callback(SimpleNamespace(data=False))
        self.assertEqual(self.node.publisher.messages[-1].linear.x, 0.0)
        self.assertEqual(self.command().linear.x, 0.02)

    def test_clamps_and_nonfinite_requests_still_stop(self):
        self.assertEqual(self.command(1.0, 2.0).linear.x, 0.1)
        self.assertEqual(self.node.publisher.messages[-1].angular.z, 1.0)
        self.assertEqual(self.command(float("nan")).linear.x, 0.0)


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
                    center, confidence, width, height = data[:4]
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
        self.assertTrue(all(status in ("aligned", "final_approach")
                            for _, throttle, _, status in self.drives if throttle))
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

    def close_target(self, now):
        return [0.5, 0.98, 0.5 if now > 1.5 else 0.2, 0.3]

    def test_final_approach_survives_empty_or_stopped_detections(self):
        for lost in ([], None):
            with self.subTest(lost=lost):
                self.setUp()
                entered = []
                def observe():
                    if self.node.state == "FINAL_APPROACH" and not entered:
                        entered.append((self.now, len(self.node.camera_publisher.messages)))
                self.after_tick = observe
                self.input = lambda now: (lost if self.node.state == "FINAL_APPROACH"
                                          else self.close_target(now))
                result = self.execute()
                self.assertTrue(result.success)
                self.assertIn("contact was not confirmed", result.message)
                self.assertEqual(self.node.state, "FINAL_APPROACH")
                self.assertTrue(entered)
                start, camera_count = entered[0]
                commands = [(t, v, s) for t, v, s, _ in self.drives if t >= start]
                self.assertTrue(any(v > 0 for _, v, _ in commands))
                self.assertTrue(all(s == 0 and 0 <= v <= 0.02 for _, v, s in commands))
                self.assertGreaterEqual(self.now - self.node._final_started,
                                        self.node.final_duration)
                self.assertLessEqual(self.now - self.node._final_started,
                                     self.node.final_duration + 0.051)
                self.assertEqual(len(self.node.camera_publisher.messages), camera_count)
                self.assertIn("final_approach", {f.phase for f in self.goal.feedback})

    def test_single_close_frame_does_not_latch_or_complete(self):
        self.input = lambda now: ([0.5, 0.98, 0.5, 0.3] if 1.5 < now < 1.56
                                  else [0.5, 0.98, 0.2, 0.3])
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)

    def test_close_detections_lost_before_latch_stop_and_resume_search(self):
        self.input = lambda now: ([0.5, 0.98, 0.2, 0.3] if now <= 1.5 else
                                  [0.5, 0.98, 0.5, 0.3] if now < 1.59 else [])
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)
        self.assertTrue(all(v == 0 for t, v, _, _ in self.drives if t > 1.7))
        self.assertEqual(self.node.state, "scanning")

    def test_estop_between_goal_acceptance_and_execution_is_preserved(self):
        self.assertTrue(self.node.goal_callback(self.goal.request))
        self.node.emergency_stop_callback(SimpleNamespace(data=True))
        self.assertFalse(self.node.goal_callback(self.goal.request))
        self.node.emergency_stop_callback(SimpleNamespace(data=False))
        self.assertFalse(self.node.execute_callback(self.goal).success)
        self.assertEqual(self.goal.terminal, "aborted")
        self.assertTrue(all(v == 0 for _, v, _, _ in self.drives))

    def test_one_close_frame_is_not_counted_again_without_new_messages(self):
        self.input = lambda now: ([0.5, 0.98, 0.2, 0.3] if now <= 1.5 else
                                  [0.5, 0.98, 0.5, 0.3] if now < 1.56 else None)
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)

    def test_low_confidence_close_detections_do_not_latch(self):
        self.input = lambda now: ([0.5, 0.6, 0.5, 0.3] if now > 1.5
                                  else self.close_target(now))
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)

    def test_close_box_requires_vehicle_alignment_not_just_camera_centering(self):
        self.node.camera_angle_callback(SimpleNamespace(data=45.0))
        self.input = self.close_target
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)

    def test_reverse_final_approach_keeps_direction_and_zero_steering(self):
        self.node.camera_angle_callback(SimpleNamespace(data=180.0))
        self.input = self.close_target
        self.assertTrue(self.execute().success)
        final = [(v, s) for t, v, s, _ in self.drives
                 if t >= self.node._final_started and v]
        self.assertTrue(final)
        self.assertTrue(all(v < 0 and s == 0 for v, s in final))

    def test_final_speed_never_exceeds_goal_limit(self):
        self.goal = Goal(approach_speed=0.01)
        self.input = self.close_target
        self.assertTrue(self.execute().success)
        self.assertTrue(all(abs(v) <= 0.01 for _, v, _, _ in self.drives))

    def test_five_field_creep_detection_enters_final_approach(self):
        self.input = lambda now: self.close_target(now) + [0.95]
        self.assertTrue(self.execute().success)
        self.assertIsNotNone(self.node._final_started)

    def test_bottom_edge_slows_but_does_not_replace_area_trigger(self):
        self.goal = Goal(approach_speed=0.08)
        self.input = lambda now: [0.5, 0.98, 0.2, 0.3, 0.95]
        self.assertFalse(self.execute().success)
        self.assertIsNone(self.node._final_started)
        self.assertTrue(any(v > 0 for _, v, _, _ in self.drives))
        self.assertTrue(all(abs(v) <= 0.02 for _, v, _, _ in self.drives))

    def test_existing_creep_parameter_names_and_duration_override(self):
        FakeNode.overrides = {"final_approach_timeout_sec": 0.4,
                              "final_trigger_frames": 4}
        node = ACTION.TntSearchActionServer()
        self.assertEqual(node.final_duration, 0.4)
        self.assertEqual(node.final_frames, 4)
        FakeNode.overrides["final_approach_duration_sec"] = 0.5
        node = ACTION.TntSearchActionServer()
        self.assertEqual(node.final_duration, 0.5)

    def test_final_approach_contact_pulse_is_latched(self):
        self.input = self.close_target
        def contact():
            if self.node.state == "FINAL_APPROACH":
                self.node.contact_callback(SimpleNamespace(data=True))
                self.node.contact_callback(SimpleNamespace(data=False))
        self.after_tick = contact
        result = self.execute()
        self.assertTrue(result.success)
        self.assertIn("on contact", result.message)
        self.assertLess(self.now - self.node._final_started, self.node.final_duration)

    def test_final_approach_cancel_shutdown_and_estop_stop(self):
        for event in ("cancel", "shutdown", "estop"):
            with self.subTest(event=event):
                self.setUp()
                self.input = self.close_target
                event_at = []
                def interrupt():
                    if self.node.state != "FINAL_APPROACH" or event_at:
                        return
                    event_at.append(len(self.drives))
                    if event == "cancel":
                        self.goal.is_cancel_requested = True
                        self.node.cancel_callback(self.goal)
                    elif event == "shutdown":
                        self.node.stop()
                    else:
                        self.node.emergency_stop_callback(SimpleNamespace(data=True))
                        self.node.emergency_stop_callback(SimpleNamespace(data=False))
                self.after_tick = interrupt
                result = self.execute()
                self.assertFalse(result.success)
                self.assertEqual(self.goal.terminal,
                                 "canceled" if event == "cancel" else "aborted")
                self.assertTrue(event_at)
                self.assertTrue(all(v == s == 0 for _, v, s, _
                                    in self.drives[event_at[0]:]))
                if event == "estop":
                    self.assertIn("emergency stop", result.message)

    def test_overall_timeout_wins_during_final_approach(self):
        self.goal = Goal(timeout_sec=2.0)
        self.input = self.close_target
        self.assertFalse(self.execute().success)
        self.assertIsNotNone(self.node._final_started)
        self.assertEqual(self.goal.terminal, "aborted")
        self.assertLess(self.now - self.node._final_started, self.node.final_duration)

    def test_new_goal_resets_latch_and_requires_new_confirmation(self):
        self.input = self.close_target
        self.assertTrue(self.execute().success)
        self.goal = Goal(timeout_sec=1.0)
        self.input = lambda now: None
        before = len(self.drives)
        self.assertTrue(self.node.goal_callback(self.goal.request))
        self.assertIsNone(self.node._final_started)
        self.assertEqual(self.node._final_count, 0)
        self.assertFalse(self.node.execute_callback(self.goal).success)
        self.assertTrue(all(v == 0 for _, v, _, _ in self.drives[before:]))

    def test_invalid_final_parameters_rejected(self):
        for name, value in (("final_approach_speed", float("nan")),
                            ("final_approach_duration_sec", 0.0),
                            ("final_approach_duration_sec", 6.0),
                            ("final_approach_alignment_deg", 90.0),
                            ("final_approach_confirm_frames", 1)):
            with self.subTest(name=name, value=value):
                FakeNode.overrides = {name: value}
                with self.assertRaises(ValueError):
                    ACTION.TntSearchActionServer()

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
        self.assertFalse(self.node.goal_callback(Goal(approach_speed=0.5).request))
        self.assertTrue(self.node.goal_callback(self.goal.request))
        self.assertFalse(self.node.goal_callback(self.goal.request))


if __name__ == "__main__":
    unittest.main()
