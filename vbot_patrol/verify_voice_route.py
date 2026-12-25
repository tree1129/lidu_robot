"""Replay the synthetic yellow route through Navigator and Mission. No ROS, no audio."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from announcements import LINES
from field import Mission, save
from navigation import Navigator
from route import PIDS, load

ROOT = Path(__file__).resolve().parent


def replay():
    sim = ROOT / "lidu_sim"
    source = sim / "simulation_route.json"
    cfg = json.loads(source.read_text())
    if cfg.get("source") != "simulation-only" or cfg.get("map") != "LIDO_SIM_ONLY":
        raise ValueError("只允许离线黄色模拟段")
    try:
        load(source)
    except ValueError:
        pass
    else:
        raise AssertionError("实地加载器未拒绝模拟路线")
    nav = Navigator(cfg)
    with TemporaryDirectory() as tmp:
        m = Mission(cfg, Path(tmp) / "synthetic")
        with (sim / "simulation_poses.jsonl").open() as f:
            for count, line in enumerate(f, 1):
                pos = json.loads(line)
                p = nav.target
                t, x, y = pos["t"], pos["x"], pos["y"]
                angle = cfg["start"]["yaw"] if count == 1 else p["yaw"]
                # Synthetic speed/heading and camera timestamps test the arrival logic only.
                s = dict(
                    x=x,
                    y=y,
                    stamp=t,
                    seq=1,
                    yaw=math.radians(angle),
                    speed=0.0 if t >= p["at"] or count == 1 else 0.24,
                    turn=0.0,
                    version="mock",
                    map=cfg["map"],
                    loc=3,
                    mode=3,
                    odom=2,
                    map_status=4,
                    charging=False,
                    fault=False,
                    battery=80,
                    lidar=8000,
                )
                op = nav.advance(s, t)
                if nav.since is not None:
                    nav.photos.add(t)
                arrival = p["id"] if op == "arrived" else None
                stationary = arrival in PIDS + ["END"]
                if stationary != pos["stationary"]:
                    raise AssertionError((t, arrival, "签到与原始轨迹不一致"))
                if count % 10 == 0 or arrival:
                    m.pose(t, x, y, stationary, arrival=arrival)
        expected = [p["id"] for p in cfg["steps"] if p["id"] in LINES]
        actual = [a["id"] for a in m.announcements]
        if (
            nav.phase != "done"
            or m.notices
            or m.runner.finish is None
            or len(m.runner.hits) != 5
            or actual != expected
            or len(actual) != 12
        ):
            raise AssertionError(actual)
        out = dict(
            source="simulation-only",
            note="仅验证触发，不调用扬声器。时间不含等待语音播放。",
            samples=count,
            checkins=m.runner.hits,
            finish=m.runner.finish,
            triggered=[
                {k: r[k] for k in ("id", "queued", "speech")} for r in m.announcements
            ],
            alarms=len(m.notices),
            real_loader_rejected=True,
        )
    return out


if __name__ == "__main__":
    result = replay()
    save(ROOT / "verification" / "模拟触发记录.json", result)
    print(
        result["samples"],
        "帧，签到",
        len(result["checkins"]),
        "到点播报",
        len(result["triggered"]),
        "告警",
        result["alarms"],
    )
    for item in result["triggered"]:
        print(item["queued"], item["id"], item["speech"])
