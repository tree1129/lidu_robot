import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from route import load
from trial_trace import build, error, review, sparse, turn


def data():
    positions = [
        (0, 0),
        (1, 0),
        (2, 0),
        (3, 0),
        (3, -1),
        (3, -2),
        (3, -3),
        (3, -4),
        (4, -4),
        (5, -4),
        (6, -4),
        (7, -4),
        (8, -4),
        (9, -4),
    ]
    keypoints = {0: "S", 2: "P3", 6: "BIN2", 8: "PASS", 13: "END"}
    rows = []
    points = []
    for i, (x, y) in enumerate(positions):
        stamp = i + 1
        s = dict(
            stamp=stamp,
            x=x,
            y=y,
            yaw=math.pi / 2,
            seq=4,
            mode=2,
            map_status=1,
            odom=2,
            map="",
            speed=0.4,
            keyframes=stamp,
            lidar=9600,
            charging=False,
            fault=False,
        )
        rows.append(
            dict(
                s=s,
                distance=i,
                ip="local",
                segment=5,
                tracking=True,
                posture="站立",
                system_ok=True,
                imu=True,
                interrupted=False,
            )
        )
        if i in keypoints:
            points.append(
                dict(
                    id=keypoints[i],
                    label=keypoints[i],
                    stamp=stamp,
                    x=x,
                    y=y,
                    yaw=90,
                    distance=i,
                )
            )
    doc = dict(
        map="test",
        source="mapping-draft",
        ip="local",
        binding=dict(seq=4, segment=5),
        points=points,
    )
    return doc, rows


class ReviewTests(unittest.TestCase):
    def test_derived_and_measured(self):
        d, r = data()
        result = review(d, r)
        marks = result["steps"]
        self.assertEqual(
            [p["id"] for p in marks if p["origin"] == "survey"],
            [p["id"] for p in d["points"]],
        )
        self.assertEqual(result["missing"], ["R2", "P5"])
        self.assertFalse(any(p["verified"] or "radius" in p for p in marks))
        self.assertTrue(any(p["label"] == "绕障出口候选" for p in marks))
        self.assertEqual(result["r2_candidate"]["turn_deg"], -90)
        self.assertEqual(result["r2_candidate"]["yaw"], 90)
        for item in result["segments"]:
            self.assertLessEqual(item["max_error_m"], item["tolerance_m"])
            self.assertLessEqual(item["max_step_m"], 6)

    def test_reject_mixed_or_disordered_data(self):
        for mutate in [
            lambda d, r: r[0].update(segment=4),
            lambda d, r: r[3]["s"].update(seq=2),
            lambda d, r: r[4]["s"].update(stamp=2),
            lambda d, r: r[0].update(tracking=False),
            lambda d, r: d["points"][0].update(x=float("nan")),
            lambda d, r: d["points"][0].update(stamp=5948),
        ]:
            d, r = data()
            mutate(d, r)
            with self.assertRaises(ValueError):
                review(d, r)

    def test_not_a_route(self):
        d, r = data()
        with TemporaryDirectory() as t:
            root = Path(t)
            src = root / "maps" / "test"
            src.mkdir(parents=True)
            (src / "mapping_poses.jsonl").write_text(
                "".join(json.dumps(v) + "\n" for v in r)
            )
            marks = root / "surveys" / "test_mapping"
            marks.mkdir(parents=True)
            (marks / "points.partial").write_text(json.dumps(d))
            p, result = build("test", root)
            self.assertFalse(result["verified"])
            self.assertEqual(result, json.loads(p.read_text()))
            with self.assertRaises(ValueError):
                load(p)
            with self.assertRaises(ValueError):
                build("../test", root)

    def test_geometry(self):
        a, b, c = (dict(x=x, y=y) for x, y in [(0, 0), (1, 0), (1, 1)])
        self.assertEqual(turn(a, b, c), 90)
        self.assertEqual(error(c, a, b), 1)
        self.assertEqual(error(c, a, a), math.sqrt(2))
        self.assertEqual(error(dict(x=2, y=0), a, b), 1)
        with self.assertRaises(ValueError):
            sparse([a, dict(x=10, y=0)], 0.16)


if __name__ == "__main__":
    unittest.main()
