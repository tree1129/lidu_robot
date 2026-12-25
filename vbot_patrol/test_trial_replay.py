#!/usr/bin/env python3
"""Tests use only in-memory records and temporary Mission storage."""

import json
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from trial_replay import DT, SPEED, TURN, leg, main, replay
from trial_route import build_trial


def fixture():
    ids = [
        "S",
        "R1",
        "P1",
        "P2",
        "BIN1",
        "BIKE",
        "FIRE",
        "ROAD",
        "PASS",
        "P3",
        "BIN2",
        "GREEN",
        "P4",
        "END",
    ]
    ids.insert(ids.index("BIN2"), "V-T001")
    steps = [
        {
            "id": key,
            "x": i,
            "y": 0,
            "yaw": 0,
            "stamp": i + 1,
            "distance": i,
            "origin": "trajectory" if key.startswith("V-") else "survey",
        }
        for i, key in enumerate(ids)
    ]
    return build_trial(
        {
            "source": "trial-trace-review",
            "verified": False,
            "map": "Lidu_V2_demo",
            "binding": {"seq": 1},
            "missing": ["R2", "P5"],
            "steps": steps,
            "r2_candidate": steps[ids.index("V-T001")],
        }
    )


def five_fixture():
    cfg = fixture()
    ids = [
        "S",
        "R1",
        "P1",
        "P2",
        "BIN1",
        "BIKE",
        "V-T001",
        "P3",
        "FIRE",
        "ROAD",
        "PASS",
        "P4",
        "V-T002",
        "BIN2",
        "GREEN",
        "P5",
        "END",
    ]
    steps = [
        {"id": k, "x": i, "y": 0, "yaw": 0, "radius": 0.22} for i, k in enumerate(ids)
    ]
    cfg.update(
        trial="lidu-5",
        missing=[],
        name="虚拟五点试跑",
        start=steps[0],
        finish=steps[-1],
        steps=steps,
        points=[p for p in steps if p["id"] in ("P1", "P2", "P3", "P4", "P5")],
        turn_candidate="V-T002",
    )
    return cfg


class TrialReplayTests(unittest.TestCase):
    def test_five_point_directory(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "test-data"
            with (
                patch("trial_replay.ROOT", root),
                patch("trial_route.load_trial", return_value=five_fixture()) as load,
                patch("builtins.print") as output,
                patch(
                    "field.Mission.voice_update",
                    side_effect=AssertionError("不允许模拟语音回执"),
                ),
            ):
                main(["--data", str(source)])
            load.assert_called_once_with(source)
            self.assertNotIn("未采集", output.call_args.args[0])
            folder = root / "verification"
            self.assertFalse((folder / "trial_replay.json").exists())
            r = json.loads((folder / "trial_replay_5.json").read_text())
        self.assertEqual(r["trial"], "lidu-5")
        self.assertEqual(r["missing"], [])
        self.assertEqual(len(r["checkins"]), 5)
        self.assertEqual(len(r["observations"]), 6)
        self.assertEqual(
            [p["id"] for p in r["triggered"]],
            [
                "P1",
                "P2",
                "BIN1",
                "BIKE",
                "P3",
                "FIRE",
                "ROAD",
                "P4",
                "BIN2",
                "GREEN",
                "P5",
                "END",
            ],
        )
        self.assertEqual(r["finish"], r["triggered"][-1]["queued"])
        self.assertEqual(r["playback_receipts"], 0)
        self.assertFalse(r["hardware_used"])

    def test_five_rejects_misplaced_p3_and_missing_p5(self):
        cfg = five_fixture()
        ids = [p["id"] for p in cfg["steps"]]
        i, j = ids.index("P3"), ids.index("FIRE")
        steps = cfg["steps"].copy()
        steps[i], steps[j] = steps[j], steps[i]
        for bad in (
            {"missing": ["P5"]},
            {"steps": steps},
            {"points": cfg["points"][:-1]},
            {"steps": [p for p in cfg["steps"] if p["id"] != "P5"]},
        ):
            with self.assertRaises(ValueError):
                replay(dict(cfg, **bad))

    def test_trigger_only(self):
        cfg = fixture()
        with patch(
            "field.Mission.voice_update",
            side_effect=AssertionError("不允许模拟语音回执"),
        ):
            r = replay(cfg)
        self.assertEqual(r["source"], "simulation-only")
        self.assertFalse(r["hardware_used"])
        self.assertEqual(r["playback_receipts"], 0)
        self.assertEqual(len(r["observations"]), 6)
        self.assertTrue(
            all(
                p["dwell_s"] >= 6 and p["virtual_frames"] >= 3
                for p in r["observations"]
            )
        )
        self.assertEqual(len(r["checkins"]), 4)
        self.assertEqual(len(r["triggered"]), 11)
        self.assertNotIn("P5", r["arrivals"])
        self.assertEqual(r["triggered"][-1]["id"], "END")
        self.assertEqual(r["triggered"][-1]["queued"], r["finish"])
        self.assertTrue(
            all(set(a) == {"id", "speech", "queued"} for a in r["triggered"])
        )

    def test_refuse_invalid_trial(self):
        for bad in ({"trial": "contest"}, {"missing": []}, {"steps": []}):
            with self.assertRaises(ValueError):
                replay(dict(fixture(), **bad))

    def test_speed_and_short_yaw(self):
        for a, b in [(179, -179), (-179, 179), (90, -90), (35, 35)]:
            frames = list(leg({"x": 0, "y": 0, "yaw": a}, {"x": 0.4, "y": 0, "yaw": b}))
            last = math.radians(a)
            rotation = 0.0
            for _, _, yaw, speed, turn in frames:
                diff = math.remainder(yaw - last, math.tau)
                self.assertLessEqual(abs(diff), DT * TURN + 1e-8)
                self.assertLessEqual(speed, SPEED + 1e-8)
                self.assertLessEqual(abs(turn), TURN + 1e-8)
                last = yaw
                rotation += abs(diff)
            self.assertAlmostEqual(
                math.degrees(rotation), abs(math.remainder(b - a, 360))
            )
            self.assertEqual(frames[-1][3:], (0, 0))


if __name__ == "__main__":
    unittest.main()
