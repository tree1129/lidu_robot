import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from mapping_pauses import extract, pauses


RUN = dict(
    seq=4,
    segment=5,
    stamp=50,
    suggested_map_name="test",
    session="survey-log/test",
)


def sample(i, **changed):
    s = dict(
        stamp=50 + i * 0.6,
        x=1.0,
        y=2.0,
        yaw=math.radians(179 * (-1) ** i),
        seq=4,
        mode=2,
        map_status=1,
        odom=2,
        map="",
        loc=0,
        speed=0.01,
        turn=0.02,
        fault=False,
        charging=False,
        lidar=9600,
    )
    s.update(changed)
    return json.dumps(
        dict(
            s=s,
            segment=5,
            tracking=True,
            interrupted=False,
            system_ok=True,
            imu=True,
            posture="站立",
            distance=0.2,
        )
    )


class PauseTests(TestCase):
    def test_continuous(self):
        rows = [sample(i) for i in range(-10, 20)]
        stops = pauses(rows, RUN)
        self.assertEqual(len(stops), 1)
        self.assertEqual(stops[0]["count"], 20)
        self.assertEqual(len(stops[0]["samples"]), 6)
        self.assertEqual(abs(stops[0]["yaw"]), 180)
        self.assertEqual(stops[0]["first_line"], 11)

    def test_breaks(self):
        rows = [sample(i) for i in range(11)]
        for invalid in (
            sample(5, speed=0.09),
            sample(5, turn=-0.13),
            sample(5, seq=3),
            sample(5, mode=3),
            sample(5, map_status=2),
            sample(5, odom=0),
            sample(5, x=1.4),
            sample(5, yaw=0.1),
            sample(5, stamp=80),
            json.dumps(dict(json.loads(sample(5)), segment=3)),
            json.dumps(dict(json.loads(sample(5)), tracking=False)),
            '{"s":',
        ):
            rows[5] = invalid
            self.assertEqual(pauses(rows, RUN), [])

    def test_snapshot(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root / RUN["session"]
            folder.mkdir(parents=True)
            path = folder / "poses.jsonl"
            rows = [sample(i) for i in range(13)]
            rows[6] = sample(6, speed=1)
            path.write_text("\n".join(rows) + '\n{"s":')
            folder = root / "maps" / "test"
            folder.mkdir(parents=True)
            (folder / "mapping_session.json").write_text(json.dumps(RUN))
            out, stops = extract("test", root)
            self.assertEqual(out, root / "surveys" / "test_mapping" / "pauses.json")
            self.assertEqual(json.loads(out.read_text())["pauses"], stops)
            self.assertEqual([p["count"] for p in stops], [6, 6])
            self.assertTrue(path.read_text().endswith('{"s":'))
            with self.assertRaises(ValueError):
                extract("../test", root)
