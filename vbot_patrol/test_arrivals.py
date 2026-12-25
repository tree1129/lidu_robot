"""Offline exercise of the passive path, including mixed movement, reconnect and evidence."""

import json
import math
from pathlib import Path
import tempfile
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from arrival_link import ArrivalLink
import arrival_watch as aw
from saved_track import selected, PATH, remote_command
from trial_replay import leg


class Arrivals(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = selected("forward")
        cls.route = cls.cfg["steps"]
        cls.wanted = [p["id"] for p in cls.route if p["id"] in aw.LINES]

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.g = aw.Gate(self.cfg)
        self.done = []
        self.t = 0

    def pose(self, k="P2", **change):
        x, y = self.g.points[k]
        s = dict(
            x=x,
            y=y,
            map=self.cfg["map"],
            mode=3,
            map_status=4,
            loc=3,
            odom=2,
            stamp=self.t,
            speed=0.74,
            yaw=1.9,
            seq=0,
            version="V1.6.0-17",
            charging=False,
            fault=False,
            lidar=9600,
            keyframes=125,
        )
        return dict(s, **change)

    def feed(self, s):
        k = self.g.feed(s, self.t, self.done)
        if k:
            self.done.append(k)
        self.t += 0.2

    def test_navigated_waypoints_and_return_do_not_retrigger(self):
        for a, b in zip(self.route, self.route[1:]):
            for x, y, yaw, v, _ in leg(a, b):
                self.feed(self.pose(x=x, y=y, yaw=yaw, speed=v))
        self.assertEqual(self.done, self.wanted)
        for k in self.wanted[::-1]:
            for _ in range(10):
                self.feed(self.pose(k))
        self.assertEqual(self.done, self.wanted)

    def test_manual_out_of_order_passes_not_stops(self):
        for k in ("FIRE", "P5", "P1", "P3", "END"):
            x, y = self.g.points[k]
            for i in range(-10, 11):
                self.feed(self.pose(k, x=x + i * 0.19, speed=0.95))
        self.assertEqual(self.done, ["FIRE", "P5", "P1", "P3", "END"])

    def test_survey_and_p3_synthetic_tracking(self):
        # The Mac log is sampled at 0.6-0.8 s. Interpolate XY to the measured
        # 5 Hz onboard rate. No hardware, map recording is not real localization.
        src = PATH / "forward"
        samples = [
            json.loads(r)["s"]
            for r in (src / "mapping_poses.jsonl").read_text().splitlines()
        ]

        def play(rows):
            for a, b in zip(rows, rows[1:]):
                ticks = round((b["stamp"] - a["stamp"]) / 0.2)
                for i in range(ticks):
                    self.feed(
                        self.pose(
                            **{
                                axis: a[axis] + (b[axis] - a[axis]) * i / ticks
                                for axis in ("x", "y")
                            }
                        )
                    )

        play(samples)
        self.assertEqual(self.done, [k for k in self.wanted if k != "P3"])
        play(
            [
                r["s"]
                for r in json.loads((src / "P3_localized.json").read_text())["samples"]
            ]
        )
        self.assertEqual(self.done[-1], "P3")
        self.assertEqual(len(self.done), 12)

    def test_invalid_data_cannot_trigger(self):
        for changes in [
            dict(loc=0),
            dict(mode=1),
            dict(mode=2),
            dict(map="small"),
            dict(keyframes=5),
            dict(stamp=-9),
            dict(x=math.nan),
            dict(odom=0),
            dict(fault=True),
            dict(charging=True),
            dict(lidar=0),
            dict(map_status=1),
            dict(version="wrong"),
        ]:
            for _ in range(8):
                self.feed(self.pose(**changes))
            self.assertFalse(self.g.info["ready"])
        for i in range(20):
            self.feed(self.pose(seq=i))
        for i in range(20):
            self.feed(self.pose("P2" if i % 2 else "P3"))
        self.assertFalse(self.done)

    def test_repeated_frame_and_loss_in_radius(self):
        for _ in range(4):
            self.feed(self.pose())
        for _ in range(5):
            self.assertIsNone(self.g.feed(self.pose(stamp=self.t - 0.2), self.t, []))
        self.feed(self.pose(loc=0))
        for _ in range(4):
            self.feed(self.pose())
        self.assertFalse(self.done)
        for _ in range(9):
            self.feed(self.pose())
        self.assertEqual(self.done, ["P2"])

    def test_resume_after_disconnect_and_new_round(self):
        book = aw.Book(self.root)
        self.assertTrue(book.claim("P2", self.pose()))
        restarted = aw.Book(self.root)
        self.assertFalse(restarted.claim("P2", self.pose()))
        self.assertEqual(restarted.events["P2"]["voice"], aw.UNKNOWN)
        new = aw.Book(self.root, True)
        self.assertFalse(new.events)
        self.assertTrue(new.claim("P2", self.pose()))
        self.assertTrue((book.folder / "events.json").is_file())

    def test_effects_and_transport(self):
        book = aw.Book(self.root / "robot")
        link = ArrivalLink(self.root / "mac")

        def transfer(kind, obj):
            link.receive(("ARRIVAL " + kind + " " + json.dumps(obj) + "\n").encode())

        def publish():
            transfer("state", dict(round=book.name, events=list(book.events.values())))

        publish()
        spoken = []

        class FakeVoice:
            def __init__(self, node):
                pass

            def speak(self, text, accepted, cancel):
                spoken.append(text)
                accepted()
                return "播放完成"

        fake = b"\xff\xd8EXAMPLE\xff\xd9"
        io = SimpleNamespace(
            node=None,
            status=lambda: self.pose(stamp=time.time()),
            jpeg=lambda: SimpleNamespace(ts=time.time(), jpeg=fake),
        )
        with (
            patch.object(aw, "DeviceVoice", FakeVoice),
            patch.object(aw, "send", transfer),
        ):
            actions = aw.Actions(io, self.g)
            try:
                for k in self.wanted:
                    io.status = lambda k=k: self.pose(k, stamp=time.time())
                    p = io.status()
                    if book.claim(k, p):
                        actions.enqueue(k, p)
                    self.assertFalse(book.claim(k, p))
                    deadline = time.monotonic() + 1
                    while time.monotonic() < deadline:
                        aw.collect(book, actions)
                        if (
                            book.events[k]["voice"] == "播放完成"
                            and book.events[k]["photo"] == "已保存"
                        ):
                            break
                        time.sleep(0.01)
                    publish()
                    event = link.status()["events"][-1]
                    self.assertEqual(event["voice"], "播放完成")
                    self.assertEqual(event["photo"], "已保存")
                    self.assertEqual(link.evidence(event["url"]), fake)
            finally:
                actions.close()
        self.assertEqual(len(spoken), 12)
        self.assertIsNone(link.evidence("/evidence/../current.json"))

    def test_fresh_frame_and_zone_only(self):
        now = time.time()
        s = self.pose(stamp=now)
        io = SimpleNamespace(
            status=lambda: s,
            jpeg=lambda: SimpleNamespace(ts=now - 2, jpeg=b"\xff\xd8x\xff\xd9"),
        )
        with self.assertRaises(RuntimeError):
            aw.capture(io, self.g, "P2", s, Event())
        with self.assertRaises(RuntimeError):
            aw.capture(io, self.g, "P1", s, Event())

    def test_no_motion_entry(self):
        for action in ("arrival-resume", "arrival-new", "arrival-probe"):
            cmd = remote_command(action)
            self.assertIn("arrival_watch.py", cmd)
            self.assertIn(".arrival-lock", cmd)
            for forbidden in (
                "trial-run",
                "app.py ",
                "vel_cmd",
                "set_slam",
                "actuator",
                "SAFE",
                "GO",
            ):
                self.assertNotIn(forbidden, cmd)
        self.assertIn(".arrival-lock", remote_command("launch"))


if __name__ == "__main__":
    unittest.main()
