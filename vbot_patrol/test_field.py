import json
import unittest
import tempfile
from pathlib import Path
from field import Mission, validate, ROOT
from route import check_motion
from patrol import KINDS


class FieldTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "run"
        self.cfg = dict(
            json.loads((ROOT / "demo/route.json").read_text()),
            start=dict(x=0, y=0, radius=0.8),
            threshold=0.75,
            speed=0.6,
        )
        self.m = Mission(self.cfg, self.path)

    def see(self, t, x=0, i=0, score=0.9):
        return self.m.observe(t, KINDS[i], score, x, 4, b"jpeg-fixture", t, "机身估计")

    def test_track_and_photo(self):
        self.see(0, score=0.4)
        self.see(1)
        self.see(1)
        self.assertIsNone(self.see(2))
        first = self.see(3)
        self.assertEqual(first["id"], "E001")
        self.assertIsNone(self.see(4))
        self.assertEqual((self.path / "E001.jpg").read_bytes(), b"jpeg-fixture")
        for t in range(5, 8):
            self.see(t, 10)
        self.assertEqual(len(self.m.notices), 2)
        self.m.ack(31.1, "E001", True)
        self.assertEqual(self.m.runner.report()["events"][0]["status"], "延迟")

    def test_alert_failure(self):
        for t in range(3):
            self.see(t)
        self.m.ack(4, "E001", False)
        self.m.close("任务中止", 6)
        report = json.loads((self.path / "report.json").read_text())
        self.assertIsNone(report["events"][0]["sent"])
        self.assertEqual(report["notices"][0]["voice"], "播报失败")
        self.assertEqual(report["state"], "任务中止")

    def test_track_gap(self):
        for t in (0, 1, 20, 21):
            self.see(t)
        self.assertEqual(self.m.notices, [])

    def test_all_five(self):
        for index, p in enumerate(self.cfg["points"]):
            t = index * 40
            self.m.pose(t, p["x"], p["y"])
            for n in range(3):
                self.see(t + n, i=index)
            self.m.ack(t + 5, self.m.notices[-1]["id"], True)
        self.m.pose(201, 300, 80)
        self.m.pose(202, 0, 0)
        status = json.loads((self.path / "status.json").read_text())
        self.assertEqual(len(status["hits"]), 5)
        self.assertEqual(status["state"], "已到终点")
        self.assertEqual([x["status"] for x in status["events"]], ["按时"] * 5)
        self.assertEqual(status["time"], 201)

    def test_deadline(self):
        self.m.pose(1800, 0, 55)
        self.assertEqual(self.m.stop, "已到时限")
        self.assertFalse(self.m.runner.hits)

    def test_config(self):
        for bad in (
            dict(speed=2),
            dict(threshold=0),
            dict(start=self.cfg["points"][0]),
        ):
            with self.assertRaises(ValueError):
                validate(dict(self.cfg, **bad))

    def test_guards(self):
        check_motion(self.cfg, [(0.1, 0.2)], 0.2, True, True, (0, 0))
        for speed, permit, ready, age, xy in [
            (0.8, True, True, 0, (0, 0)),
            (0.2, False, True, 0, (0, 0)),
            (0.2, True, False, 0, (0, 0)),
            (0.2, True, True, 0.4, (0, 0)),
            (0.2, True, True, 0, (2, 0)),
        ]:
            with self.assertRaises(RuntimeError):
                check_motion(self.cfg, [(age, 0.2)], speed, permit, ready, xy)


class SurveyTests(unittest.TestCase):
    def test_wrap(self):
        from route import estimate
        import math

        p = estimate([(1, 2, math.radians(x)) for x in [179, -179] * 4])
        self.assertEqual(abs(p["yaw"]), 180)

    def test_motion(self):
        from route import estimate

        with self.assertRaises(ValueError):
            estimate([(1, 2, 0)] * 6 + [(2, 2, 0)])
