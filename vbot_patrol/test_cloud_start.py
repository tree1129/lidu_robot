"""Offline tests for live display. No robot commands or network connections."""
import base64
from importlib.util import find_spec
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

LIBS = all(find_spec(n) is not None for n in ("numpy", "scipy", "PIL"))
if LIBS:
    import numpy as np
    import cloud_start as app


@unittest.skipUnless(LIBS, "needs local analysis libraries")
class TestCloud(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.marker = [-.137,-.275,-3.9]
        self.matcher = Mock()
        self.matcher.update.return_value = (self.marker, "lidar", .72, True)
        self.stream = app.Stream(self.matcher, self.dir/"local.json")
        with np.load(app.DATA/"line_seek_1108A.npz",allow_pickle=False) as f:
            meta = json.loads(str(f["meta"]))[0]
            self.s = {**meta["state"],"scan_time":meta["lidar_stamp"],"scan_age":.24}
            self.raw = np.rint(f["f00"]*1000).astype("<i2").tobytes()

    def packet(self, **changes):
        return app.enc(dict(self.s, **changes))+b" "+base64.b64encode(self.raw)

    def test_projection_and_save_separate(self):
        self.stream.accept(self.packet(), time.monotonic())
        row = self.stream.state()
        self.assertTrue(row["live"] and row["stable"])
        self.assertGreater(len(row["points"]),100)
        self.assertGreater(len(row["upper"]),200)
        file, content = self.stream.csv()
        self.assertEqual(content.count(b"\n"),len(self.raw)//6+1)
        self.assertTrue(file.startswith("base_link_"))
        out = self.stream.save(dict(seq=row["seq"],marker=self.marker))
        self.assertTrue(out["ok"])
        self.assertFalse(out["navigation"])
        self.assertEqual(app.confirmed(self.stream.path),self.marker)
        d = app.read(self.stream.path)
        self.assertEqual(d["loc_status"],0)
        self.assertTrue(d["reference_only"])
        with np.load(self.dir/d["scan_file"],allow_pickle=False) as z:
            self.assertEqual(z["xyz_mm"].tobytes(),self.raw)

    def test_review_body_only_until_tracking(self):
        stream = app.Stream(self.matcher, self.dir/"ro.json", review_seq=0)
        for i,loc in enumerate((0,5,3,0)):
            ts = self.s["scan_time"] + .2*i
            stream.accept(self.packet(seq=0, loc=loc, stamp=ts, scan_time=ts),time.monotonic())
            f = stream.state()
            self.assertTrue(f["live"] and f["sample"])
            self.assertFalse(f["stable"])
            self.assertEqual(f["pose"] is None, loc != 3)
            with self.assertRaises(ValueError):
                stream.save(dict(seq=f["seq"],marker=self.marker))
        self.assertEqual(self.matcher.update.call_count, 1)
        for bad in (dict(seq=4),dict(seq=0,map="other"),dict(seq=0,scan_age=3)):
            with self.assertRaises(ValueError):
                stream.accept(self.packet(**bad),time.monotonic())
        self.assertFalse(stream.path.exists())

    def test_expiry_and_wrong_map(self):
        self.stream.accept(self.packet(), time.monotonic())
        with patch.object(time, "monotonic", return_value=time.monotonic()+2):
            self.assertFalse(self.stream.state()["live"])
            self.assertIsNone(self.stream.csv())
            with self.assertRaises(ValueError):
                self.stream.save(dict(seq=1,marker=self.marker))
        for bad in ({"map":"different"},{"seq":5},{"scan_age":2},{"x":math.nan}):
            with self.assertRaises(ValueError):
                app.decode(self.packet(**bad))

    def test_no_invalid_saves(self):
        self.stream.accept(self.packet(), time.monotonic())
        for req in (dict(seq=1,marker=[1,2,math.nan]),dict(seq=True,marker=self.marker),
                    dict(seq=1,marker=[45,20,0]),dict(seq=2,marker=self.marker),
                    dict(seq=1,marker=self.marker,launch=True)):
            with self.assertRaises(ValueError):
                self.stream.save(req)
        self.assertEqual(list(self.dir.iterdir()),[])

    def test_odom_stale_or_unstable_cannot_select(self):
        for i,mode in enumerate(("odom","none","slam","lidar")):
            self.matcher.update.return_value = self.marker, mode, .8, mode!="lidar"
            self.stream.accept(self.packet(scan_time=self.s["scan_time"]+.05*i),time.monotonic())
            self.assertFalse(self.stream.state()["stable"])
            with self.assertRaises(ValueError):
                self.stream.save(dict(seq=self.stream.count,marker=self.marker))

    def test_read_only_collector(self):
        src = (app.ROOT/"cloud_feed.py").read_text()
        for bad in ("create_publisher", "create_client", "send_goal", "set_slam_mode", "vel_cmd", "trial-run"):
            self.assertNotIn(bad,src)

    def test_clean_view_reversible_and_landmarks_retained(self):
        from scipy.spatial import cKDTree
        d = app.config()
        clean = app.read(app.DATA / "V2_clean_display_site_1133.json")
        self.assertEqual(app.sha(app.MAP/"grid.png"),clean["original_sha256"])
        masks = d["layers"]
        self.assertEqual(clean["route"], d["steps"])
        self.assertEqual(clean["hidden_indices"],masks)
        self.assertEqual(clean["navigation"],False)
        hidden = set(masks["corridor"]+masks["speckle"])
        self.assertGreater(len(masks["corridor"]),0)
        self.assertEqual(len(hidden)+len(clean["visible_cells"]),len(d["grid"]))
        self.assertEqual(clean["visible_cells"],[p for i,p in enumerate(d["grid"]) if i not in hidden])
        tree = cKDTree([p[1:] for p in d["steps"] if p[0] in
                        ("R1","ROAD","PASS","FIRE","GREEN","BIN1","BIN2","BIKE")])
        self.assertGreaterEqual(float(tree.query(np.array(d["grid"])[list(hidden)])[0].min()),.749)

    def test_real_scan_alignment_and_tracking_loss(self):
        from cloud_estimate import Matcher
        m = Matcher()
        with np.load(app.DATA/"line_seek_1108A.npz",allow_pickle=False) as f:
            rows = json.loads(str(f["meta"]))
            for j,row in enumerate(rows):
                s = dict(row["state"], scan_time=row["lidar_stamp"], scan_age=.15)
                packed = np.rint(f["f%02d"%j]*1000).astype("<i2").tobytes()
                meta,p,q,*_ = app.decode(app.enc(s)+b" "+base64.b64encode(packed))
                pose,source,score,stable = m.update(meta,p,q)
            self.assertEqual(source,"lidar")
            self.assertTrue(stable)
            self.assertAlmostEqual(math.dist(pose[:2],self.marker[:2]),.55,delta=.08)
            self.assertFalse(m.update(meta,p, q[:5])[3])
            self.assertIsNone(m.update(dict(meta,loc=5),p,q)[0])
            self.assertEqual(m.update(dict(meta,loc=3),p,q)[1],"slam")
