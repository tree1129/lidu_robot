import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from readiness import main
from route import STOPS


class ReadinessTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.route = Path(temp.name) / "route.json"
        self.status = Path(temp.name) / "status.json"
        keys = [i for i, _ in STOPS]
        keys.insert(5, "P3")
        self.doc = dict(
            map="mock",
            source="vbot-survey",
            steps=[dict(id=k, x=i, y=0, radius=0.2, yaw=0) for i, k in enumerate(keys)],
        )
        self.route.write_text(json.dumps(self.doc))
        self.state = dict(
            version="V1.6.0-17",
            stamp=1,
            map="mock",
            mode=3,
            loc=3,
            odom=2,
            map_status=4,
            turn=0,
            x=0,
            y=0,
            yaw=0,
            speed=0,
            lidar=9600,
            seq=2,
            charging=False,
            fault=False,
            battery=85,
            blocked=False,
        )

    def check(self, code, status=None):
        argv = [str(self.route)]
        if status is not None:
            self.status.write_text(
                status if isinstance(status, str) else json.dumps(status)
            )
            argv.extend(["--status", str(self.status)])
        before = self.route.read_bytes()
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(main(argv), code, out.getvalue())
        self.assertEqual(self.route.read_bytes(), before)
        return out.getvalue()

    def test_simulation_and_reference(self):
        for source in ("reference-only", "simulation-only", "unknown"):
            self.route.write_text(json.dumps(dict(self.doc, source=source)))
            self.assertIn("阻塞项", self.check(1, self.state))
        self.route.write_text(json.dumps(dict(self.doc, map="LIDO_SIM_ONLY")))
        output = self.check(1, dict(self.state, loc=0))
        self.assertIn("P3", output)
        self.assertIn("定位未就绪", output)

    def test_incomplete_route(self):
        self.doc["steps"].pop(5)
        self.route.write_text(json.dumps(self.doc))
        self.assertIn("顺序", self.check(1, self.state))
        for text in ("[]", "{", "null", '{"source":"vbot-survey"}'):
            self.route.write_text(text)
            self.assertIn("阻塞项", self.check(1))

    def test_snapshot_formats(self):
        self.assertIn("未提供设备状态", self.check(2))
        for data in (
            self.state,
            dict(telemetry=self.state),
            [self.state],
            dict(state=self.state),
        ):
            self.assertIn("采样时刻", self.check(0, data))
        old = dict(self.state, blocked=True)
        self.check(0, [old, self.state])
        lines = "\n".join(json.dumps(dict(state=s)) for s in [self.state, old])
        self.assertIn("净空", self.check(1, lines))

    def test_snapshot_rejections(self):
        for key, value in dict(
            version="other",
            x=1.0,
            yaw=3.1,
            turn=0.4,
            speed=1.0,
            map="other",
            loc=0,
            fault=True,
            battery=1,
            charging=True,
            lidar=0,
            stamp=None,
        ).items():
            with self.subTest(key=key):
                self.check(1, dict(self.state, **{key: value}))
        for data in (
            "bad",
            [],
            {},
            dict(self.state, yaw=float("nan")),
            dict(self.state, fault=0),
        ):
            self.check(1, data)
