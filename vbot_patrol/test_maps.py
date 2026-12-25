from pathlib import Path
from unittest import TestCase
from unittest.mock import patch
from tempfile import TemporaryDirectory
import math
import numpy as np
from PIL import Image
import grids as g


class Maps(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.frames = g.sample()
        cls.data, cls.origin, cls.route = g.replay(cls.frames)

    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        p = patch.object(g, "MAPS", Path(temp.name))
        p.start()
        self.addCleanup(p.stop)
        self.meta = g.store(self.data, 0.1, self.origin, "sample", "合成演练")
        pts = [
            dict(x=x, y=y, radius=0.8, id=str(i))
            for i, (x, y) in enumerate(
                [(3, 3), (3, 15), (13, 15), (16, 11), (16, 3), (27, 3), (30, 16)]
            )
        ]
        self.site = dict(
            name="test",
            start=pts[0],
            points=pts[1:6],
            finish=pts[6],
            speed=0.6,
            threshold=0.75,
        )
        self.req = dict(id=self.meta["id"], site=self.site, zones=[], clearance=0.45)

    def test_laser_grid(self):
        self.assertEqual(len(self.frames), 166)
        self.assertLess(math.dist(self.route[-1][:2], (3, 3)), 0.2)
        self.assertEqual(set(np.unique(self.data)), {0, 205, 254})
        self.assertEqual(self.data[g.pixel(self.meta, (3, 3))[::-1]], 254)

    def test_rotation(self):
        for a in [-1.7, 0, math.pi / 2]:
            m = dict(self.meta, origin=[-13.3, 14.8, a])
            for x, y in ((0, 0), (22, 65), (111, 78)):
                self.assertEqual(g.pixel(m, g.world(m, x, y)), (x, y))

    def test_replay_no_data(self):
        with self.assertRaises(ValueError):
            g.replay([])
        with self.assertRaises(ValueError):
            g.replay([dict(r, ranges=[None] * 10) for r in self.frames[:4]])

    def test_freeze_and_export(self):
        r = g.freeze(self.req)
        self.assertAlmostEqual(r["meters"], 61, delta=1)
        self.assertEqual(len(r["lengths"]), 6)

    def test_detour(self):
        straight = g.plan(self.req)
        a, b = g.pixel(self.meta, (2.4, 9)), g.pixel(self.meta, (3.6, 7))
        req = dict(self.req, zones=[(a, b)])
        result = g.freeze(req)
        self.assertGreater(result["meters"], straight["meters"])
        version = g.mapdir(self.req["id"]) / result["site"]["revision"]
        with Image.open(version / "navigation.pgm") as im:
            self.assertEqual(im.getpixel(a), 0)
        self.assertEqual(self.data[a[::-1]], 254)
        self.assertFalse(
            any(a[0] <= x <= b[0] and a[1] <= y <= b[1] for x, y in result["path"])
        )

    def test_blocked(self):
        with self.assertRaisesRegex(ValueError, "第 1 段"):
            g.plan(dict(self.req, zones=[[[0, 67], [self.meta["w"] - 1, 75]]]))

    def test_single(self):
        p = g.plan(dict(self.req, single=self.site["points"][0]))
        self.assertEqual(p["lengths"], [12.0])
