"""Fail-closed tests against the saved field files. Never creates a ROS client."""

import copy
import json
import math
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from route import load
from trial_five import fuse
from trial_monitor import TrialMonitor
from trial_route import load_trial, matches

folder = Path(__file__).parent / "saved_tracks/V2_20261225_1014/forward"


@unittest.skipUnless(folder.is_dir(), "未附现场记录")
class TrialFive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_trial(folder)
        cls.trace = json.loads((folder / "path_review.json").read_text())
        cls.fix = json.loads((folder / "P3_localized.json").read_text())

    def setUp(self):
        self.io = Mock()
        self.blocker = Mock(return_value=False)
        self.data = copy.deepcopy(self.fix["samples"][-1]["s"])
        self.data.update(
            x=self.cfg["start"]["x"],
            y=self.cfg["start"]["y"],
            yaw=0.0,
            speed=0.0,
            turn=0.0,
        )
        self.io.status.side_effect = lambda: dict(self.data)
        with patch("trial_monitor.TrialGuard"):
            self.m = TrialMonitor(self.io, self.cfg, self.blocker)

    def test_preserve_old_points(self):
        t = fuse(self.trace, self.fix)
        self.assertEqual(len(t["steps"]), 47)
        old = {p["id"]: p for p in self.trace["steps"]}
        new = {p["id"]: p for p in t["steps"]}
        self.assertEqual(new["P3"]["stamp"], self.fix["point"]["stamp"])
        self.assertNotIn("P5", old)
        for k, j in [("P3", "P4"), ("P4", "P5"), ("END", "END")]:
            for field in ["stamp", "x", "y", "yaw"]:
                self.assertEqual(old[k][field], new[j][field])
        with self.assertRaises(ValueError):
            load(folder / "trial_review.json")

    def test_wrong_segment_or_unsettled(self):
        for changes in [
            dict(loc=0),
            dict(seq=0),
            dict(x=-47),
            dict(speed=0.09),
            dict(map="X"),
            dict(stamp=0),
        ]:
            fix = copy.deepcopy(self.fix)
            fix["samples"][1]["s"].update(changes)
            with self.assertRaises(ValueError):
                fuse(self.trace, fix)
        self.assertFalse(matches(True, 1))
        self.assertFalse(matches(dict(x=0.5), dict(x=0.50005)))
        self.assertTrue(matches(dict(x=0.5), dict(x=0.50000000001)))

    def test_localization_lost(self):
        self.m.read(None)
        for changes in [
            dict(loc=0),
            dict(loc=5),
            dict(seq=5),
            dict(y=0.8),
            dict(version="new"),
            dict(speed=0.5),
            dict(stamp=self.data["stamp"] + 1),
        ]:
            with patch.dict(self.data, changes):
                with self.assertRaises(RuntimeError):
                    self.m.read(0)
        self.blocker.return_value = True
        with self.assertRaisesRegex(RuntimeError, "近障"):
            self.m.read(0)

    def test_stationary_but_out_of_path(self):
        self.data["y"] += 0.65
        with self.assertRaisesRegex(RuntimeError, "偏离"):
            self.m.read(0)

    def test_start_gate_before_first_goal(self):
        old = load_trial(folder, historical=True)
        self.assertEqual(old["start"]["radius"], 0.28)
        self.assertIs(self.cfg["steps"][0], self.cfg["start"])
        self.assertEqual(self.cfg["start"]["radius"], 0.50)
        self.assertEqual(self.cfg["recorded_start"], old["start"])
        self.assertEqual([self.cfg["start"][k] for k in ("x","y","yaw")], [-0.06564676727887292, -0.14181764620996123, -7.322043488725905])
        self.assertEqual(self.cfg["steps"][1:], old["steps"][1:])
        # Geometry of the 10:28 scan. Tracking here is simulated, never asserted on hardware.
        self.data.update(x=0.1614, y=-0.271, yaw=math.radians(2.9932))
        with patch("trial_monitor.graph"):
            self.m.before_goal(0)
            with patch.dict(self.data, loc=0), self.assertRaisesRegex(RuntimeError, "定位"):
                self.m.before_goal(0)
            self.m.previous = None
            self.data.update(x=self.cfg["start"]["x"] + .4999, y=self.cfg["start"]["y"])
            self.m.before_goal(0)
            self.data.update(x=self.cfg["start"]["x"] + .5001)
            with self.assertRaisesRegex(RuntimeError, "不在起点"):
                self.m.before_goal(0)
            self.m.previous = None
            self.data.update(x=-0.137, y=-0.46)
            with self.assertRaisesRegex(RuntimeError, "偏离"):
                self.m.before_goal(0)

    def test_stopped_after_command(self):
        target = self.cfg["steps"][1]
        self.data.update(x=target["x"], y=target["y"], yaw=math.radians(target["yaw"]))
        with patch("trial_monitor.verify_stop", return_value=dict(self.data)):
            self.m.confirm(0, Mock())
        with patch(
            "trial_monitor.verify_stop", side_effect=RuntimeError("停车确认超时")
        ):
            with self.assertRaisesRegex(RuntimeError, "停车确认超时"):
                self.m.confirm(0, Mock())
        with patch(
            "trial_monitor.verify_stop", return_value=dict(self.data, yaw=math.pi)
        ):
            with self.assertRaisesRegex(RuntimeError, "取消签到"):
                self.m.confirm(0, Mock())

    @patch("trial_monitor.graph")
    def test_recheck_departure(self, graph):
        self.m.before_goal(0)
        graph.assert_called_once()
        self.data["yaw"] = math.pi
        with self.assertRaises(RuntimeError):
            self.m.before_goal(0)
