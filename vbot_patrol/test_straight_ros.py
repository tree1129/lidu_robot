"""No ROS installation or device required. Exercise bridge checks and stop validation."""

import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from straight_ros import StraightPort


def fake_twist():
    return SimpleNamespace(
        linear=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
    )


class PortTests(unittest.TestCase):
    def setUp(self):
        self.p = StraightPort.__new__(StraightPort)
        self.p.wrote = False
        self.p.message = fake_twist
        self.p.io = Mock()
        self.p.writer = None
        self.node = self.p.io.node
        self.node.count_publishers.side_effect = lambda topic: int(
            topic == "/vel_cmd" and self.p.writer is not None
        )
        self.node.get_subscriptions_info_by_topic.return_value = [
            SimpleNamespace(
                node_name="aorta_ros2_bridge", topic_type="geometry_msgs/msg/Twist"
            )
        ]
        self.vel = {
            "safety_allowed": "true",
            "data_session_connected": "true",
            "activation": "armed",
            "owner_held": "false",
            "matched_writers": "0",
            "published": "0",
            "DEADMAN_STOP": "0",
        }
        self.joy = dict(self.vel)
        self.p.frames = {
            "bridge": (
                time.time(),
                {"locomotion.vel_cmd": self.vel, "locomotion.joy": self.joy},
            )
        }

    def test_bridge_refuses_competing_and_stale(self):
        self.assertFalse(self.p.bridge_check(False))
        for route in (self.vel, self.joy):
            for key, value in (
                ("matched_writers", "1"),
                ("safety_allowed", "false"),
                ("owner_held", "true"),
                ("data_session_connected", "false"),
            ):
                with patch.dict(route, {key: value}):
                    self.assertTrue(self.p.bridge_check(False))
        with patch.object(
            self.node, "get_subscriptions_info_by_topic", return_value=[]
        ):
            self.assertTrue(self.p.bridge_check(False))
        self.p.frames.clear()
        self.assertTrue(self.p.bridge_check(False))

    def test_active_needs_confirmed_input(self):
        self.p.writer = Mock()
        self.p.writer.get_subscription_count.return_value = 1
        self.p.wrote = True
        self.p.first_send = time.monotonic() - 1.0
        self.p.baseline = self.p.rejects(self.vel)
        self.p.before = 0
        self.assertTrue(self.p.bridge_check(True))
        self.vel.update(
            owner_held="true",
            matched_writers="1",
            published="11",
            last_command_age_ms="24",
        )
        self.assertFalse(self.p.bridge_check(True))
        for k, v in (
            ("published", "0"),
            ("DEADMAN_STOP", "1"),
            ("last_command_age_ms", "-1"),
            ("last_command_age_ms", "251"),
        ):
            with patch.dict(self.vel, {k: v}):
                self.assertTrue(self.p.bridge_check(True))

    def test_velocity_and_stop_frames(self):
        self.p.writer = writer = Mock()
        for velocity in [
            (-0.01, 0.0, 0.0),
            (0.125, 0.0, 0.0),
            (0.1, 0.05, 0.0),
            (0.1, 0.0, 0.2),
            (0.0, float("nan"), 0.0),
        ]:
            with self.assertRaises(ValueError):
                self.p.send(velocity)
        writer.publish.assert_not_called()
        self.p.send((0.11, -0.023, 0.1))
        sent = writer.publish.call_args.args[0]
        self.assertEqual(
            (sent.linear.x, sent.linear.y, sent.angular.z), (0.11, -0.023, 0.1)
        )
        self.assertEqual(
            (sent.linear.z, sent.angular.x, sent.angular.y), (0.0, 0.0, 0.0)
        )
        self.p.posture = lambda: "站立"

        def parked(stamp):
            return dict(stamp=stamp, x=0.11, y=-0.01, yaw=0.01, speed=0.01, turn=0.01)

        self.p.io.status.side_effect = [
            parked(x) for x in (99.0, 100.0, 100.1, 100.1, 100.2, 100.3)
        ]
        with patch("straight_ros.time") as tm:
            tm.monotonic.side_effect = [1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 4.0]
            tm.time.return_value = 100.0
            self.assertEqual(self.p.finish()["stamp"], 100.3)
        self.assertEqual(writer.publish.call_count, 7)
        for call in writer.publish.call_args_list[1:]:
            self.assertEqual(call.args[0], fake_twist())
        self.node.destroy_publisher.assert_called_once_with(writer)
        self.assertFalse(self.p.wrote)
        self.assertIsNone(self.p.writer)

    def test_stationary_unknown_after_failed_zero(self):
        self.p.writer = writer = Mock()
        self.p.wrote = True
        writer.publish.side_effect = RuntimeError("simulated disconnect")
        self.p.posture = lambda: "站立"
        self.p.io.status.side_effect = [
            dict(stamp=x, x=0.0, y=0.0, yaw=0.0, speed=0.0, turn=0.0)
            for x in (101.0, 102.0, 103.0)
        ]
        with patch("straight_ros.time") as tm:
            tm.time.return_value = 100.0
            tm.monotonic.side_effect = [1.0, 1.1, 1.2, 1.3, 4.0]
            self.assertIsNone(self.p.finish())
        self.assertEqual(writer.publish.call_count, 3)
        self.node.destroy_publisher.assert_called_once_with(writer)
