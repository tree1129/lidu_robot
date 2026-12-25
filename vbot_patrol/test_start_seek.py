"""Offline regression checks. No network or ROS calls."""
import copy
from importlib.util import find_spec
import json
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import saved_track

HAS_LIBS = all(find_spec(x) is not None for x in ("numpy", "scipy", "PIL"))
if HAS_LIBS:
    import start_seek as seek


class WebTests(unittest.TestCase):
    def test_online_only(self):
        self.assertNotIn(b"/find-start", saved_track.page(saved_track.get_data()))
        page = saved_track.page(saved_track.get_data(historical=False), "test")
        self.assertEqual(page.count(b"/find-start"), 1)
        self.assertIn(b"if(returning||!token||request", page)
        self.assertNotIn(b"/launch", page)

    def test_not_a_preflight(self):
        for value in ({"ok": True, "navigation": False}, {"ok": False, "navigation": True}, {}):
            result = SimpleNamespace(returncode=0, stdout=json.dumps(value))
            with patch("saved_track.subprocess.run", return_value=result) as run:
                self.assertFalse(saved_track.find_start()["matched"])
                self.assertTrue(run.call_args.args[0][-1].endswith("start_seek.py"))


@unittest.skipUnless(HAS_LIBS, "requires lidar environment")
class StartTests(unittest.TestCase):
    def setUp(self):
        self.ref, self.marker = seek.reference()
        self.s = seek.cloud("seek_1108A")[1][0]["state"]
        self.s["stamp"] -= 1
        self.d = dict(online=True, ip=seek.IP, age=.3, tracking=True, interrupted=False,
                      system_ok=True, imu=True, posture="站立", stable=True,
                      log="fixed", segment=1, s=self.s)

    def test_field_capture(self):
        pose, stamp = seek.compare(seek.DATA, "seek_1108", self.s, self.ref)
        self.assertAlmostEqual(math.dist(pose[:2], self.marker[:2]), .672, delta=.02)
        self.assertAlmostEqual(abs(pose[2]-self.marker[2]), 5.1, delta=.5)
        self.assertGreater(stamp, self.s["stamp"])

    def test_reject_changed_or_stale(self):
        seek.validate(self.d)
        for values in (dict(x=self.s["x"]+.25), dict(yaw=self.s["yaw"]+.1), dict(loc=3),
                       dict(seq=5), dict(speed=.3), dict(x=math.nan), dict(map="other")):
            changed = copy.deepcopy(self.d)
            changed["s"].update(values, stamp=self.s["stamp"]+.2)
            with self.assertRaises(ValueError):
                seek.validate(changed, self.d)
        for values in (dict(age=3), dict(interrupted=True), dict(stable=False), dict(online=False)):
            with self.assertRaises(ValueError):
                seek.validate(dict(self.d, **values))
        with self.assertRaises(ValueError):
            seek.validate(self.d, self.d)

    def test_ambiguous_cloud(self):
        import numpy as np
        with patch("start_seek.solve", return_value=[(.78,np.zeros(3)),(.77,np.ones(3))]):
            with self.assertRaisesRegex(ValueError, "唯一匹配"):
                seek.compare(seek.DATA, "seek_1108", self.s, self.ref)

    def test_tracked_snapshot_is_still_only_a_snapshot(self):
        self.s["loc"] = 3
        with patch("start_seek.read_monitor", return_value=self.d), patch("start_seek.receive") as capture:
            result = seek.snapshot()
            capture.assert_not_called()
            self.assertEqual(result["loc"], 3)
            self.assertFalse(result["navigation"])
            self.assertFalse(result["ok"])
