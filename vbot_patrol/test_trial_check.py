#!/usr/bin/env python3
"""Offline testing without ROS or hardware."""

import io
import json
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import Mock, patch

import trial_check as tc


class TestTrialCheck(unittest.TestCase):
    def setUp(self):
        self.ts = 100.0
        self.clock = patch("trial_check.time")
        tm = self.clock.start()
        self.addCleanup(self.clock.stop)
        tm.monotonic.side_effect = lambda: self.ts
        tm.sleep.side_effect = self.advance
        self.cfg = {
            "map": "V2",
            "odom_seq": 4,
            "speed": 0.38,
            "start": {"x": 1.0, "y": 0.0, "yaw": 0.0, "radius": 0.25},
        }
        self.io = Mock()
        self.io.node.get_service_names_and_types.return_value = [
            (name, [kind]) for name, kind in tc.SERVICES.items()
        ]
        self.io.node.count_publishers.side_effect = lambda t: int(t == "/voice/event")
        self.state = {
            "version": "V1.6.0-17",
            "map": "V2",
            "seq": 4,
            "mode": 3,
            "loc": 3,
            "odom": 2,
            "map_status": 4,
            "battery": 71.0,
            "charging": False,
            "fault": False,
            "speed": 0.01,
            "turn": 0.005,
            "x": 1.0,
            "y": 0.0,
            "yaw": 0.0,
            "lidar": 9500,
        }
        self.io.status.side_effect = lambda: dict(self.state, stamp=self.ts)
        self.io.jpeg.side_effect = self.frame
        self.model = Mock()
        self.model.detect.return_value = [{"usable": True}]
        self.watch = Mock()
        self.blocked = Mock(return_value=False)
        self.result = {}

    def advance(self, t):
        self.ts += t

    def frame(self):
        self.advance(0.12)
        return SimpleNamespace(ts=self.ts, jpeg=b"test_image", size=(1280, 720))

    def preflight(self):
        tc.check(self.io, self.cfg, self.watch, self.blocked, self.model, self.result)

    def test_pass(self):
        self.preflight()
        self.assertEqual(len(self.result["frames"]), 3)
        self.assertNotIn("test_image", json.dumps(self.result))
        self.assertEqual(self.result["start_error_m"], 0.0)
        self.assertEqual(self.model.detect.call_count, 3)
        self.io.node.create_client.assert_not_called()
        self.io.node.create_publisher.assert_not_called()

    def test_fail_before_jpeg(self):
        for field, value in [
            ("x", 1.5),
            ("yaw", 1.0),
            ("seq", 5),
            ("loc", 5),
            ("fault", True),
            ("speed", 0.18),
            ("map", "old"),
        ]:
            with (
                self.subTest(field=field),
                patch.dict(self.state, {field: value}),
                self.assertRaises(RuntimeError),
            ):
                self.preflight()
        self.blocked.return_value = True
        with self.assertRaisesRegex(RuntimeError, "近障"):
            self.preflight()
        self.io.jpeg.assert_not_called()

    def test_service_or_joy(self):
        self.io.node.count_publishers.side_effect = lambda t: int(t != "/vel_cmd")
        with self.assertRaisesRegex(RuntimeError, "joy"):
            self.preflight()
        self.io.node.get_service_names_and_types.return_value = []
        with self.assertRaisesRegex(RuntimeError, "服务"):
            self.preflight()
        self.io.jpeg.assert_not_called()

    def test_lost_during_jpeg(self):
        def lost(_):
            self.state["loc"] = 0
            return [{"usable": True}]

        self.model.detect.side_effect = lost
        with self.assertRaisesRegex(RuntimeError, "定位"):
            self.preflight()
        self.io.jpeg.assert_called_once()

    def test_stale_or_slow(self):
        self.io.jpeg.side_effect = None
        self.io.jpeg.return_value = self.frame()
        with self.assertRaisesRegex(RuntimeError, "时间戳"):
            self.preflight()
        self.model.detect.side_effect = lambda _: (
            self.advance(2.2) or [{"usable": True}]
        )
        with self.assertRaisesRegex(RuntimeError, "2 秒"):
            self.preflight()

    def test_bad_path_before_ros(self):
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tc.main(["/no-such-project-folder-4358"]), 1)
        self.assertFalse(json.loads(out.getvalue())["ok"])


if __name__ == "__main__":
    unittest.main()
