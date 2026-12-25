import unittest, tempfile
from pathlib import Path
from urllib.request import urlopen
from urllib.error import HTTPError
from field import Mission, save
from route import STOPS, guard, plan, load
from navigation import Navigator
from map_align import fit, pixel_to_xy, align
import dashboard


def example():
    ids = [k for k, _ in STOPS]
    ids.insert(6, "P3")
    return plan(
        "offline",
        [dict(id=k, x=i * 2.0, y=0.0, yaw=0.0, radius=0.28) for i, k in enumerate(ids)],
    )


def state(t=0, x=0.0, **kw):
    s = dict(
        x=x,
        y=0.0,
        yaw=0.0,
        seq=2,
        stamp=t,
        charging=False,
        mode=3,
        loc=3,
        odom=2,
        map_status=4,
        speed=0.0,
        turn=0.0,
        fault=False,
        battery=85,
        lidar=9600,
        map="offline",
    )
    s.update(kw)
    return s


class Tests(unittest.TestCase):
    def test_route(self):
        cfg = example()
        n = Navigator(cfg)
        with tempfile.TemporaryDirectory() as tmp:
            m = Mission(cfg, Path(tmp) / "out")
            t = x = 0.0
            stops = []
            while n.phase != "done" and t < 400:
                p = n.target
                if n.phase == "moving":
                    x = min(p["x"], x + 0.1)
                op = n.advance(state(t, x), t)
                if n.since is not None:
                    n.photos.add(t)
                if op == "arrived":
                    stops.append(p["id"])
                m.pose(
                    t,
                    x,
                    0.0,
                    op == "arrived"
                    and (
                        p["id"].startswith("P")
                        and p["id"] != "PASS"
                        or p["id"] == "END"
                    ),
                )
                t += 0.5
            self.assertEqual(stops, [p["id"] for p in cfg["steps"][1:]])
            self.assertEqual(len(m.runner.hits), 5)
            self.assertEqual(m.stop, "已到终点")

    def test_stable(self):
        n = Navigator(example())
        n.advance(state(), 0)
        for i in range(5):
            n.advance(state(i + 1, (i + 1) * 0.4), i + 1)
        for i in range(10):
            n.advance(state(5, 2), 6 + i)
        self.assertEqual(n.index, 0)
        n.advance(state(16, 2), 16)
        self.assertEqual(n.advance(state(17, 2), 17), "arrived")

    def test_near_stop_and_resume(self):
        n = Navigator(example())
        self.assertEqual(n.advance(state(), 0), "go")
        self.assertEqual(n.advance(state(1), 1, True), "stop")
        self.assertEqual(n.advance(state(2), 2), "wait")
        self.assertEqual(n.advance(state(4), 4), "go")
        self.assertEqual(n.advance(state(5), 5, True), "stop")
        with self.assertRaises(RuntimeError):
            n.advance(state(31), 31, True)

    def test_safety(self):
        for bad in [
            dict(speed=0.45),
            dict(fault=True),
            dict(lidar=0),
            dict(mode=1),
            dict(loc=5),
            dict(map_status=3),
            dict(battery=10),
            dict(charging=True),
            dict(map="other"),
            dict(yaw=1.5),
        ]:
            with self.assertRaises(RuntimeError):
                guard(state(**bad), example(), True)
        for bad in [dict(seq=3), dict(x=1), dict(stamp=-1)]:
            n = Navigator(example())
            n.advance(state(), 0)
            with self.assertRaises(RuntimeError):
                n.advance(state(**bad), 0.1)
        with self.assertRaises(RuntimeError):
            Navigator(example()).advance(state(), 1800)

    def test_pass_through(self):
        cfg = example()
        with tempfile.TemporaryDirectory() as tmp:
            m = Mission(cfg, Path(tmp) / "out")
            m.pose(1, 4, 0)
            self.assertFalse(m.runner.hits)
            m.pose(2, 4, 0, True)
            self.assertEqual(m.runner.hits, [2])

    def test_map(self):
        pairs = [[[x, y], [3 - y, 4 + x]] for x, y in [(0, 0), (5, 0), (0, 10), (2, 7)]]
        r = align(dict(pairs=pairs, points=[dict(id="P1", x=1, y=1, yaw=45)]))
        self.assertAlmostEqual(r["reference"][0]["yaw"], 135)
        self.assertAlmostEqual(r["reference"][0]["x"], 2)
        self.assertAlmostEqual(r["holdout_m"], 0)
        self.assertEqual(pixel_to_xy(0, 0, 4, 1, [0, 0, 0]), [0.5, 3.5])
        with tempfile.TemporaryDirectory() as t:
            p = Path(t) / "route"
            save(p, r)
            with self.assertRaises(ValueError):
                load(p)
        pairs[-1][1][0] += 1
        with self.assertRaises(ValueError):
            fit(pairs)
        with self.assertRaises(ValueError):
            fit([[[i, 0], [i, 1]] for i in range(4)])

    def test_mirror(self):
        with tempfile.TemporaryDirectory() as t:
            root = dashboard.ROOT
            try:
                dashboard.ROOT = Path(t)
                m = Mission(example(), Path(t) / "2026-01")
                m.pose(0.1, 0, 0)
                m.snapshot(0.2, b"fixture")
                m.close("结束", 2)
                srv = dashboard.serve(m.folder, 0)
                port = srv.server_port
                try:
                    with self.assertRaises(HTTPError):
                        urlopen(f"http://127.0.0.1:{port}/../field.py")
                    dashboard.mirror(port)
                    for f in [
                        "latest.jpg",
                        "route.json",
                        "report.html",
                        "events.jsonl",
                        "status.json",
                    ]:
                        self.assertEqual(
                            (m.folder / f).read_bytes(),
                            (Path(t) / "archive" / m.folder.name / f).read_bytes(),
                        )
                finally:
                    srv.shutdown()
                    srv.server_close()
            finally:
                dashboard.ROOT = root
