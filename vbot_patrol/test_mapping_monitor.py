"""Synthetic SLAM sequence checks. No connection or mode changes."""

import base64
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from mapping_monitor import ROOT, Record, clock


class MappingTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.rec = Record(Path(temp.name))
        self.ts = 100.0

    def read(self, mode=1, code=0, n=3, **kw):
        for _ in range(n):
            self.ts += 0.62
            s = dict(
                version="V1.6.0-17",
                mode=mode,
                map_status=code,
                odom=2,
                seq=0,
                loc=0,
                map="",
                stamp=self.ts,
                speed=0.01,
                turn=0.01,
                lidar=9600,
                battery=88,
                charging=False,
                fault=False,
                x=0.1,
                y=0.5,
                yaw=0.2,
                keyframes=0,
            )
            s.update(kw)
            d = dict(
                s=s,
                odom_stamp=self.ts,
                lidar_stamp=self.ts - 0.1,
                service=True,
                system_ok=True,
                posture="站立",
                imu=True,
            )
            self.rec.accept(d, clock())
        return self.rec.state()

    def test_mapping_and_save(self):
        self.assertEqual(self.read()["phase"], "起点待确认")
        self.assertFalse(self.read(2, 1, n=1)["tracking"])
        self.assertEqual(self.read(2, 1)["phase"], "正在建图")
        self.assertEqual(self.read(2, 3)["phase"], "正在保存")
        self.assertEqual(self.read(3, 4, loc=2, map="site")["phase"], "等待定位")
        self.assertEqual(self.read(3, 4, loc=3, map="site")["phase"], "已定位")
        self.assertTrue(self.rec.path.exists())
        self.assertEqual(
            json.loads(self.rec.path.read_text().splitlines()[-1])["s"]["map"], "site"
        )

    def test_initial_reset_is_not_a_lost_session(self):
        self.read(1, 0, seq=0)
        self.assertFalse(self.read(2, 0, seq=1, n=1, odom=5)["tracking"])
        self.assertEqual(self.read(2, 1, seq=2, keyframes=1)["phase"], "正在建图")
        self.assertEqual(self.read(2, 1, seq=3, keyframes=9)["phase"], "建图中断")

    def test_stale_and_interrupt(self):
        self.read(2, 1)
        with patch("mapping_monitor.clock", return_value=clock() + 4):
            self.assertFalse(self.rec.state()["online"])
            self.assertEqual(self.rec.state()["s"], {})
        self.assertEqual(self.read(1, 0, seq=1)["phase"], "建图中断")
        self.assertEqual(self.read(2, 1, seq=1)["phase"], "正在建图")
        self.assertEqual(self.read(2, 1, seq=2)["phase"], "建图中断")
        self.assertEqual(self.read(2, 5, seq=2)["phase"], "保存失败")
        self.assertFalse(self.read(2, 1, odom=4)["tracking"])

    def test_grid_cleared_on_mode_change(self):
        self.read(2, 1)
        d = dict(self.rec.data)
        d.update(
            png=base64.b64encode(b"\x89PNG\r\n\x1a\nfixture").decode(),
            grid_meta="png;resolution=0.05",
            grid_stamp=self.ts,
            frame="map",
        )
        self.rec.accept(d, clock())
        self.assertGreater(self.rec.state()["grid"], 0)
        self.assertEqual(self.read(1, 0)["grid"], 0)

    def test_read_only(self):
        code = (ROOT / "mapping_feed.py").read_text()
        for keyword in (
            "create_publisher(",
            "call_async(",
            "create_client(",
            "/vel_cmd",
            "from app import",
            "SetSlamMode.Request",
        ):
            self.assertNotIn(keyword, code)
        self.assertNotIn(
            "method:'POST'", (ROOT / "lidu_sim" / "mapping.html").read_text()
        )
