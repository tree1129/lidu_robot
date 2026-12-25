import json
from pathlib import Path
import unittest
from patrol import Patrol, evaluate, KINDS


folder = Path(__file__).with_name("demo")


class TestPatrol(unittest.TestCase):
    def setUp(self):
        self.p = Patrol(json.loads((folder / "route.json").read_text()))
        self.event = dict(t=0, type="detected", id="E", category=KINDS[0], x=0, y=0)

    def test_complete(self):
        r = evaluate(folder / "route.json", folder / "events.jsonl")
        self.assertEqual((r["state"], len(r["hits"])), ("已到终点", 5))
        self.assertEqual(
            [e["status"] for e in r["events"]], ["按时", "按时", "延迟", "按时", "按时"]
        )
        self.assertEqual([e["observations"] for e in r["events"]], [3] * 5)

    def test_order(self):
        for i in [2, 0, 0, 1, 3, 4]:
            self.p.feed(dict(type="pose", t=1, **self.p.points[i]))
        self.assertEqual(len(self.p.hits), 2)

    def test_boundary(self):
        self.p.feed(self.event)
        self.p.feed(dict(type="alert_sent", id="E", t=30))
        self.assertEqual(self.p.report()["events"][0]["status"], "按时")

    def test_first_seen(self):
        self.p.feed(self.event)
        self.p.feed(dict(self.event, t=29))
        self.p.feed(dict(type="alert_sent", id="E", t=31))
        self.assertEqual(self.p.report()["events"][0]["status"], "延迟")

    def test_time_limit(self):
        self.p.feed(self.event)
        self.p.feed(dict(type="pose", t=1801, **self.p.points[0]))
        self.assertEqual(self.p.report()["events"][0]["status"], "未告警")
        self.assertEqual(self.p.hits, [])

    def test_rollback(self):
        self.p.feed(dict(self.event, t=2))
        with self.assertRaises(ValueError):
            self.p.feed(self.event)
