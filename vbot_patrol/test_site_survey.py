import tempfile
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch

from site_survey import IP, Store, options_for


class SiteTests(TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.store = Store("field", Path(t.name), [])
        self.ts = 0

    def receive(self, n=6, segment=5, **kw):
        for _ in range(n):
            self.ts += 0.65
            s = dict(
                x=0.0,
                y=0.0,
                yaw=0.0,
                speed=0.02,
                turn=0.01,
                stamp=self.ts,
                map="field",
                mode=3,
                loc=3,
                odom=2,
                map_status=4,
                seq=1,
                charging=False,
                fault=False,
                lidar=9600,
                keyframes=1,
            )
            s.update(kw)
            r = dict(
                ip=IP,
                s=s,
                log="site",
                online=True,
                age=0.02,
                tracking=True,
                posture="站立",
                system_ok=True,
                imu=True,
                segment=segment,
                distance=0.0,
            )
            with patch("site_survey.read_monitor", return_value=r):
                self.store.refresh()
        return self.store.state()

    def test_loc_guard(self):
        for kw in (
            dict(loc=0),
            dict(loc=5),
            dict(mode=2, map_status=1),
            dict(map="old"),
            dict(speed=0.3),
        ):
            self.assertFalse(self.receive(**kw)["ready"])
            with self.assertRaises(ValueError):
                self.store.change("/capture", dict(id="S", version=0))

    def test_resume_undo_and_freshness(self):
        self.assertTrue(self.receive()["ready"])
        self.store.change("/capture", dict(id="S", version=0))
        self.assertFalse(self.store.state()["ready"])
        with self.assertRaises(ValueError):
            self.store.change("/capture", dict(id="S", version=0))
        self.assertEqual(self.receive(x=1.0)["next"]["id"], "R1")
        self.store.change("/capture", dict(id="R1", version=1))
        resumed = Store("field", self.store.folder, [])
        self.assertEqual(resumed.state()["next"]["id"], "P1")
        resumed.change("/undo", dict(version=2))
        self.assertEqual(resumed.state()["next"]["id"], "R1")

    def test_bad_position_and_seq(self):
        self.receive(5)
        self.assertFalse(self.receive(1, seq=2)["ready"])
        self.receive(5)
        self.assertFalse(self.receive(1, x=1)["ready"])

    def test_p3(self):
        pts = [dict(id=i) for i in ("S", "R1", "P1", "P2")]
        self.assertEqual([k["id"] for k in options_for(pts)], ["BIN1", "P3", "V"])

    def draft(self):
        self.store = Store(
            "V2",
            self.store.folder / "draft",
            [],
            dict(log="site", segment=5, seq=1, stamp=0),
        )

    def test_draft_isolation(self):
        self.draft()
        self.assertFalse(self.receive()["ready"])
        build = dict(map="", mode=2, loc=0, map_status=1)
        for kw in (
            dict(seq=3),
            dict(segment=4),
            dict(odom=1),
            dict(speed=0.3),
            dict(map="old"),
            dict(map_status=2),
        ):
            self.assertFalse(self.receive(**{**build, **kw})["ready"])
        self.assertTrue(self.receive(**build)["ready"])
        self.assertFalse(self.receive(1, seq=2, **build)["ready"])
        with self.assertRaises(ValueError):
            self.store.change("/capture", dict(id="S", version=0))

    def test_mapping_stops(self):
        self.draft()
        build = dict(map="", mode=2, loc=0, map_status=1)
        self.assertTrue(self.receive(**build)["mapping"])
        self.store.change("/capture", dict(id="S", version=0))
        self.assertEqual(self.store.doc["source"], "mapping-draft")
        self.receive(**build)
        with self.assertRaises(ValueError):
            self.store.change("/capture", dict(id="P1", version=1))
        self.receive(x=30.0, **build)
        self.store.change("/capture", dict(id="P3", version=1))
        self.assertFalse(self.store.doc["points"][-1]["verified"])
        self.assertEqual(len(self.store.doc["history"][-1]["samples"]), 6)
        with self.assertRaises(ValueError):
            Store("V2", self.store.folder, [])
        self.store.change("/undo", dict(version=2))
        self.assertEqual(len(self.store.doc["points"]), 1)
