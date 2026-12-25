#!/usr/bin/env python3
from math import radians
from unittest import TestCase

from return_check import analyze, nearest, segments


def sample(t, x=0.5, y=0.2, yaw=-179, loc=3, seq=4, name="V2"):
    s = {
        "x": x,
        "y": y,
        "yaw": radians(yaw),
        "stamp": t,
        "speed": 0.3,
        "mode": 3,
        "loc": loc,
        "seq": seq,
        "map": name,
        "map_status": 4,
        "lidar": 9600,
        "odom": 2,
    }
    return {
        "s": s,
        "tracking": True,
        "interrupted": False,
        "imu": True,
        "received": t + 0.1,
        "odom_stamp": t,
        "lidar_stamp": t,
        "segment": 6,
    }


class ReturnTests(TestCase):
    def analyze(self, *rows):
        return analyze(
            rows,
            "V2",
            4,
            6,
            10,
            [(0.0, 0.0, 1.0, 0.0, 1.0)],
            [
                {"x": 0, "y": 0, "yaw": 179, "id": "S"},
                {"x": 1.0, "y": 0.0, "yaw": 0.0, "id": "P1"},
            ],
            15.0,
        )

    def test_real_distance_to_segment_and_heading(self):
        self.assertAlmostEqual(
            nearest(sample(10, x=1.3, y=0.4)["s"], [(0.0, 0.0, 1.0, 0.0, 1.0)]), 0.5
        )
        r = self.analyze(
            sample(9.0),
            sample(10.0),
            sample(11.0, x=1.0, y=0.0),
            sample(12.0, x=0.0, y=0.05),
        )
        self.assertEqual(r["samples"], 3)
        self.assertEqual(r["distance_to_track_m"]["max"], 0.2)
        self.assertEqual(r["waypoint_nearest"]["P1"]["distance_m"], 0.0)
        self.assertEqual(r["current_from_start"]["distance_m"], 0.05)
        self.assertEqual(r["current_from_start"]["delta_deg"], 2.0)
        self.assertTrue(r["stale"])

    def test_gap_and_lost(self):
        r = self.analyze(
            sample(10.0),
            sample(11.0, x=0, y=0, loc=5),
            sample(12.0, loc=0),
            sample(14.0),
        )
        self.assertEqual(len(r["lost_intervals"]), 1)
        self.assertEqual(r["lost_intervals"][0]["samples"], 2)
        self.assertEqual(r["valid"], 2)
        self.assertEqual(r["gaps"][0]["seconds"], 2.0)
        self.assertGreater(r["waypoint_nearest"]["S"]["distance_m"], 0.5)
        self.assertFalse(r["stale"])

    def test_duplicate_reverse_and_wrong_map(self):
        r = self.analyze(
            sample(10.0),
            sample(11.0),
            sample(11.0),
            sample(10.7),
            sample(12.0, seq=9),
            sample(13.0, name="old"),
        )
        self.assertEqual(r["duplicates"], 1)
        self.assertEqual(r["backwards"], 1)
        self.assertEqual(r["valid"], 2)
        self.assertIsNone(r["current_from_start"])

    def test_no_tracking(self):
        r = self.analyze(sample(10.0, loc=0), dict(sample(11.0), tracking=False))
        self.assertEqual(r["valid"], 0)
        self.assertEqual(r["waypoint_nearest"], {})
        self.assertIsNone(r["distance_to_track_m"])
        self.assertRaises(ValueError, self.analyze, sample(8))

    def test_no_path_across_gaps(self):
        rows = [sample(t, x=x) for t, x in [(10, 0), (11, 0.1), (13, 0.2), (14, 2.5)]]
        for row in rows:
            row["s"]["mode"] = 2
        parts = list(segments(rows, {"segment": 6, "seq": 4}))
        self.assertEqual(len(parts), 1)
        self.assertAlmostEqual(parts[0][-1], 0.01)
