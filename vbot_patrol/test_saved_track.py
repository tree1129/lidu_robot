import json
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import saved_track as s


class SavedTest(unittest.TestCase):
    def test_shot(self):
        data = s.get_data()
        self.assertEqual(
            (
                data["raw_count"],
                len(data["steps"]),
                len(data["back"]),
                data["return_count"],
            ),
            (2210, 47, 290, 3474),
        )
        self.assertEqual(
            [
                k["id"]
                for k in data["steps"]
                if k["id"].startswith("P") and k["id"] != "PASS"
            ],
            ["P1", "P2", "P3", "P4", "P5"],
        )
        self.assertEqual(data["forward"][0], [-0.169, 0.026])
        self.assertLess(data["back"][0][0], -75)
        self.assertEqual(s.page(data), (s.PATH / "index.html").read_bytes())
        self.assertIn(b"#return", s.page(data))
        self.assertIn(b"const token='';", s.page(data))

    def test_deny_return(self):
        for action in ["back", "reverse", "return", "manual", "", None]:
            with self.assertRaises(ValueError):
                s.selected(action)
            with self.assertRaises(ValueError):
                s.command(action, False)
        with self.assertRaises(ValueError):
            s.command("launch", True)
        with (
            patch("sys.stdin.isatty", return_value=False),
            patch("subprocess.call") as call,
        ):
            with self.assertRaises(ValueError):
                s.interactive("launch")
            call.assert_not_called()

    def test_stops_before_confirmation(self):
        with (
            patch("sys.stdin.isatty", return_value=True),
            patch("sys.stdout.isatty", return_value=True),
            patch("builtins.input", return_value=""),
            patch("builtins.print"),
            patch("subprocess.call") as call,
        ):
            self.assertEqual(s.interactive("launch"), 0)
            call.assert_not_called()

    def test_fixed_path(self):
        self.assertIn('app.py trial-run "$route"', s.remote_command("launch"))
        for op in ("check", "verify"):
            cmd = s.remote_command(op)
            for unwanted in [
                "app.py trial-run",
                "GO",
                "SAFE",
                "VERIFIED",
                "return.jsonl",
            ]:
                self.assertNotIn(unwanted, cmd)
            self.assertIn(s.PIN, cmd)
            self.assertIn(s.APP_PIN, cmd)
            self.assertIn(s.ARCHIVE + "/forward", cmd)

    def test_tamper_and_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            shutil.copytree(s.PATH / "forward", d / "forward")
            f = d / "forward" / "P3_localized.json"
            f.write_bytes(b"{}")
            with self.assertRaises(ValueError):
                s.load_forward(d)
            f.unlink()
            (d / "forward" / "trial_review.json").unlink()
            with self.assertRaises(OSError):
                s.load_forward(d)

    def test_read_only(self):
        raw = dict(
            read_only=True,
            start_radius_m=0.50,
            start_reference=[-0.06564676727887292, -0.14181764620996123, -7.322043488725905],
            expected_map=s.NAME,
            steps=47,
            map=s.NAME,
            seq=4,
            ok=True,
            blocked=False,
            stationary_samples=6,
            frames=[{}, {}, {}],
            state=[3, 3, 2, 4],
        )
        for change, valid in [
            ({}, True),
            ({"state": [3, 0, 2, 4]}, False),
            ({"map": "invalid"}, False),
            ({"steps": 46}, False),
            ({"blocked": True}, False),
            ({"seq": 5}, False),
            ({"start_radius_m": 0.28}, False),
            ({"start_reference": [-0.169,0.026,0.07]}, False),
        ]:
            with (
                patch("saved_track.selected", return_value=s.load_forward()),
                patch(
                    "saved_track.subprocess.run",
                    return_value=SimpleNamespace(
                        returncode=0, stdout=json.dumps(dict(raw, **change))
                    ),
                ) as run,
            ):
                self.assertEqual(s.inspect()["ok"], valid)
                self.assertIn("trial_check.py", run.call_args[0][0][-1])

class SiteStartTest(unittest.TestCase):
    def test_site_is_fixed_and_scan_required(self):
        import trial_start
        prior = s.load_forward(historical=True)
        current = s.load_forward()
        self.assertEqual(current["steps"][1:], prior["steps"][1:])
        self.assertEqual(current["recorded_start"], prior["start"])
        with tempfile.TemporaryDirectory() as temp:
            choice = Path(temp) / trial_start.SITE.name
            shutil.copyfile(trial_start.SITE, choice)
            with patch.object(trial_start, "SITE", choice):
                choice.with_suffix(".npz").write_bytes(b"invalid")
                with self.assertRaisesRegex(ValueError, "点云"):
                    s.load_forward()
                choice.write_text("{}")
                with self.assertRaisesRegex(ValueError, "记录"):
                    s.load_forward()
