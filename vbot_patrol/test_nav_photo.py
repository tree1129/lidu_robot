"""Offline camera/arrival tests. No ROS, camera, actuator, or TTS is used."""
from collections import deque
import importlib.util
import math
from pathlib import Path
import queue
import sys
import tempfile
import threading
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from announcements import LINES
from field import Mission
from navigation import Navigator
from route import LOOK
from saved_track import selected
from trial_replay import leg


def load_app():
    spec = importlib.util.spec_from_file_location("photo_app", Path(__file__).with_name("app.py"))
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {"sensors": Mock()}):
        spec.loader.exec_module(module)
    return module


app = load_app()


class NavigationPhoto(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = selected("forward")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(tmp.cleanup)
        self.m = Mission(self.cfg, Path(tmp.name) / "offline")
        self.m.begin = 0.0

    def state(self, p, t):
        return dict(map=self.cfg["map"], seq=self.cfg["odom_seq"], loc=3, mode=3,
                    odom=2, map_status=4, stamp=t, x=p["x"], y=p["y"],
                    yaw=math.radians(p["yaw"]), speed=0., turn=0., lidar=1000,
                    fault=False, charging=False, battery=55)

    def test_all_arrivals_with_five_checkpoints_and_finish(self):
        # Walk the archived 47 targets with synthetic frames and empty detections
        # at checkpoints and END. LOOK still requires three independently usable frames.
        nav = Navigator(self.cfg)
        t = 0.
        for a, b in zip(self.cfg["steps"], self.cfg["steps"][1:]):
            self.assertEqual(nav.advance(self.state(a, t), t), "go")
            for x, y, yaw, speed, turn in leg(a, b):
                t += .2
                s = dict(self.state(b, t), x=x, y=y, yaw=yaw, speed=speed, turn=turn)
                self.assertEqual(nav.advance(s, t), "wait")
            key = b["id"]
            frames = deque(maxlen=8)
            for _ in range(45):
                t += .2
                pose = self.state(b, t)
                scene = Obj(ts=t, jpeg=key.encode())
                frames.append((t, t, scene.jpeg, pose))
                hits = ([dict(usable=True, score=0., category="正常环境")]
                        if key in LOOK else [])
                app.observe(self.m, nav, t, (t, scene, hits, pose), None)
                since = nav.since
                if nav.advance(pose, t) == "arrived":
                    if key in LOOK:
                        self.assertGreaterEqual(len(nav.photos), 3)
                    app.save_arrival_view(self.m, b, since, min(nav.samples), pose, t, frames)
                    break
            else:
                self.fail("No arrival for " + key)
        self.assertEqual([v["id"] for v in self.m.views],
                         [p["id"] for p in self.cfg["steps"] if p["id"] in LINES])
        self.assertEqual(len(self.m.views), 12)
        for v in self.m.views:
            self.assertEqual((self.m.folder / v["photo"]).read_bytes(), v["id"].encode())

    def test_reject_wrong_frame_and_debounce(self):
        p = self.cfg["finish"]
        s = self.state(p, 5)
        frames = deque([(4.9, 4.9, b"old-dwell", s), (5, 4.8, b"old-ts", s)])
        for change in [dict(x=0.), dict(loc=0), dict(seq=100), dict(speed=.2),
                       dict(map="unknown"), dict(yaw=0.), dict(stamp=3.4)]:
            frames.append((5, 5, b"invalid", dict(s, **change)))
        def commit():
            app.save_arrival_view(self.m, p, 5, 5, s, 5.1, frames)
        commit()
        self.assertFalse(self.m.views)
        self.assertIn("未保存照片", self.m.runner.log[-1]["msg"])
        frames.append((5, 5, b"correct", s))
        commit()
        frames.append((5.1, 5.1, b"duplicate", s))
        commit()
        self.assertEqual(len(self.m.views), 1)
        self.assertEqual((self.m.folder / "view-END.jpg").read_bytes(), b"correct")

    def test_worker_caches_before_inference(self):
        s = self.state(self.cfg["finish"], 100)
        io = Obj(status=lambda: s, jpeg=lambda: Obj(ts=100., jpeg=b"frame"))
        results, stop, frames = queue.Queue(), threading.Event(), deque(maxlen=8)
        def detect(jpeg):
            stop.set()
            self.assertEqual(frames[-1][2], jpeg)
            return []
        with patch.object(app, "clock", return_value=100.):
            app.camera(io, Obj(detect=detect), results, stop, frames)
        self.assertEqual(results.get_nowait()[2], [])

    def test_no_usable_frames_does_not_release_observation(self):
        target = next(p for p in self.cfg["steps"] if p["id"] == "FIRE")
        nav = Navigator(self.cfg)
        nav.index = nav.steps.index(target)
        nav.phase = "next"
        self.assertEqual(nav.advance(self.state(target, 0), 0), "go")
        for i in range(1, 41):
            t = i / 5
            s = self.state(target, t)
            app.observe(self.m, nav, t, (t, Obj(ts=t, jpeg=b"photo"), [], s), None)
            self.assertEqual(nav.advance(s, t), "wait")
        self.assertFalse(nav.photos)
        self.assertFalse(self.m.views)


if __name__ == "__main__":
    unittest.main()
