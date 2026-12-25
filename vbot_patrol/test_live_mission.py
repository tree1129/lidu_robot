import json
import tempfile
import time
import unittest
from pathlib import Path

from live_mission import parse_status


def _fixture():
    return dict(
        state="记录中",
        updated=100,
        config=dict(
            field=True, map="hall", steps=[dict(id="P1", x=5, y=2, radius=0.3)]
        ),
        telemetry=dict(
            stamp=99.8, map="hall", x=5, y=2, yaw=0, target="P1", phase="next"
        ),
        hits=[1],
        events=[dict(id="E001")],
        poses=[[1, 5, 2]],
    )


class LiveMissionTests(unittest.TestCase):
    def test_real_recorder_with_fixture(self):
        from field import Mission
        from route import STOPS, plan

        ids = [i for i, _ in STOPS]
        ids.insert(5, "P3")
        cfg = plan(
            "hall",
            [dict(id=i, x=k, y=2, radius=0.3, yaw=0) for k, i in enumerate(ids)],
        )
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "sample"
            m = Mission(cfg, folder)
            m.telemetry = dict(_fixture()["telemetry"], stamp=time.time(), x=2)
            m.pose(1, 2, 2, True, arrival="P1")
            data = json.loads((folder / "status.json").read_text())
        self.assertTrue(data["config"]["field"])
        self.assertNotIn("source", data["config"])
        result = parse_status(data, data["updated"])
        self.assertEqual(result["mission"]["steps"][2], dict(id="P1", x=2, y=2))
        self.assertEqual(result["mission"]["hits"], 1)
        self.assertEqual(result["mission"]["alerts"], 0)
        self.assertEqual(result["voice"]["id"], "P1")
        self.assertEqual(result["voice"]["voice"], "待播报")

    def test_preview_without_mapped_route(self):
        s = dict(stamp=99.6, x=0, y=0, yaw=0, loc=0, mode=1, map="", projection="正常")
        d = dict(state="静态预览", updated=100, telemetry=s, windows=[{}])
        self.assertEqual(parse_status(d, 100), dict(s=s, mission=None, voice=None))

    def test_voice_latest_transition(self):
        d = _fixture()
        voice = dict(id="P1", speech="已签到", voice="播放完成", queued=1, ended=5)
        alarm = dict(id="E001", speech="请绕行", voice="待播报", queued=3)
        d.update(announcements=[voice], notices=[dict(alarm, region=[1, 2])])
        self.assertEqual(parse_status(d, 100)["voice"], voice)
        d["notices"][0].update(accepted=6, voice="接口已受理")
        result = parse_status(d, 100)
        self.assertEqual(result["voice"], dict(alarm, accepted=6, voice="接口已受理"))
        self.assertEqual(result["mission"]["alerts"], 1)

    def test_bound_trajectory_and_preserve_input(self):
        d = _fixture()
        d["poses"] = [[i / 10, i, 2] for i in range(10001)]
        output = parse_status(d, 100)
        pts = output["mission"]["poses"]
        self.assertEqual(len(pts), 500)
        self.assertEqual([pts[0], pts[-1]], [d["poses"][0], d["poses"][-1]])
        self.assertEqual(pts, sorted(pts))
        pts[0][1] = 1234
        self.assertEqual(d["poses"][0][1], 0)
        self.assertEqual(len(d["poses"]), 10001)
        self.assertEqual(output["mission"]["steps"], [dict(id="P1", x=5, y=2)])

    def test_reject_stale_disconnected_and_synthetic(self):
        for part, fields in (
            ("", dict(state="已到终点")),
            ("", dict(demo=True)),
            ("", dict(updated=96)),
            ("", dict(updated=102)),
            ("", dict(connected=False)),
            ("", dict(telemetry={})),
            ("", dict(poses=[[2, 2, 2], [1, 1, 1]])),
            ("config", dict(field=False)),
            ("config", dict(simulation=True)),
            ("config", dict(source="reference-only")),
            ("config", dict(map="wrong")),
            ("config", dict(steps=[{}])),
            ("telemetry", dict(map="LIDO_SIM_ONLY")),
            ("telemetry", dict(stamp=96.9)),
            ("telemetry", dict(stamp=True)),
            ("telemetry", dict(yaw=float("nan"))),
        ):
            with self.subTest(part=part, fields=fields):
                d = _fixture()
                (d[part] if part else d).update(fields)
                with self.assertRaises(ValueError):
                    parse_status(d, 100)
