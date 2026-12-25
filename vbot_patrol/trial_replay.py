#!/usr/bin/env python3
"""Simulate a four- or five-checkpoint trial. No hardware, imagery or voice I/O."""

import argparse
import json
import math
import re
from pathlib import Path
from tempfile import TemporaryDirectory

from announcements import LINES
from field import ROOT, Mission, save
from navigation import Navigator
from route import LOOK, PIDS, xy

DT = 0.2
SPEED = 0.18
TURN = 0.45
RAMP = 0.5
ANCHORS = {
    "lidu-4": [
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
    ],
    "lidu-5": [
        "S",
        "R1",
        "P1",
        "P2",
        "BIN1",
        "BIKE",
        "P3",
        "FIRE",
        "ROAD",
        "PASS",
        "P4",
        "BIN2",
        "GREEN",
        "P5",
        "END",
    ],
}


def leg(a, b):
    """Synthetic target-to-target poses; yaw is smooth and takes the short arc."""
    length = math.dist(xy(a), xy(b))
    if length < SPEED * RAMP:
        raise ValueError("不支持重合或间距过短的试跑点")
    delta = math.remainder(math.radians(b["yaw"] - a["yaw"]), math.tau)
    ticks = math.ceil(max(length / SPEED + RAMP, 1.5 * abs(delta) / TURN) / DT)
    duration = ticks * DT
    vmax = length / (duration - RAMP)
    for i in range(1, ticks + 1):
        t = i * DT
        u = t / duration
        if t < RAMP:
            speed = vmax * t / RAMP
            dist = speed * t / 2
        elif duration - t < RAMP:
            speed = vmax * (duration - t) / RAMP
            dist = length - speed * (duration - t) / 2
        else:
            speed = vmax
            dist = vmax * (t - RAMP / 2)
        x = a["x"] + (b["x"] - a["x"]) * dist / length
        y = a["y"] + (b["y"] - a["y"]) * dist / length
        yaw = math.radians(a["yaw"]) + delta * u * u * (3 - 2 * u)
        yield (
            x,
            y,
            math.remainder(yaw, math.tau),
            speed,
            6 * delta * u * (1 - u) / duration,
        )


def replay(cfg):
    trial = cfg.get("trial")
    if trial not in ANCHORS:
        raise ValueError("仅回放四点或五点试跑")
    expected = ANCHORS[trial]
    checkpoints = [k for k in expected if k in PIDS]
    missing = [k for k in PIDS if k not in checkpoints]
    steps = cfg["steps"]
    ids = [p["id"] for p in steps]
    if (
        cfg.get("missing") != missing
        or [p["id"] for p in cfg["points"]] != checkpoints
        or [k for k in ids if not k.startswith("V-")] != expected
        or ids[0] != "S"
        or ids[-1] != "END"
        or len(set(ids)) != len(ids)
    ):
        raise ValueError("试跑采点不完整或顺序错误")
    legs = [(steps[i - 1], steps[i]) for i in range(1, len(steps))]
    nav = Navigator(cfg)
    arrivals = []
    observations = []
    tick = 0
    with TemporaryDirectory() as tmp:
        m = Mission(cfg, Path(tmp) / "virtual")

        def feed(pose):
            nonlocal tick
            x, y, yaw, speed, turn = pose
            t = round(tick * DT, 6)
            target = nav.target["id"]
            s = {
                "x": x,
                "y": y,
                "yaw": yaw,
                "speed": speed,
                "turn": turn,
                "stamp": t,
                "seq": 1,
                "version": "mock",
                "map": cfg["map"],
                "loc": 3,
                "mode": 3,
                "odom": 2,
                "map_status": 4,
                "charging": False,
                "fault": False,
                "battery": 80,
                "lidar": 8000,
            }
            since = nav.since
            action = nav.advance(s, t)
            # A timestamp token exercises dwell logic without creating image files.
            if nav.since is not None and target in LOOK and tick % 3 == 0:
                nav.photos.add(t)
            arrived = action == "arrived"
            if arrived:
                arrivals.append(target)
                if target in LOOK:
                    if since is None or t - since < 6 or len(nav.photos) < 3:
                        raise AssertionError("观察停留不完整")
                    observations.append(
                        {
                            "id": target,
                            "dwell_s": round(t - since, 2),
                            "virtual_frames": len(nav.photos),
                        }
                    )
            if tick % 25 == 0 or arrived:
                stationary = arrived and (target in PIDS or target == "END")
                m.pose(t, x, y, stationary, arrival=target if arrived else None)
            tick += 1
            return action

        for a, b in legs:
            if feed((*xy(a), math.radians(a["yaw"]), 0, 0)) != "go":
                raise AssertionError("模拟导航未进入前往目标状态")
            for pose in leg(a, b):
                if feed(pose) != "wait":
                    raise AssertionError("模拟途中提前到达或中断")
            for _ in range(45):
                if feed((*xy(b), math.radians(b["yaw"]), 0, 0)) == "arrived":
                    break
            else:
                raise AssertionError("模拟到达超时 " + b["id"])
        if (
            nav.phase != "done"
            or m.runner.finish is None
            or m.stop
            or arrivals != ids[1:]
            or len(m.runner.hits) != len(checkpoints)
            or m.notices
            or len(observations) != 6
            or [a["id"] for a in m.announcements] != [k for k in ids if k in LINES]
            or any(a["voice"] != "待播报" for a in m.announcements)
            or len(m.announcements) != len(checkpoints) + len(LOOK) + 1
        ):
            raise AssertionError("试跑到点记录不符")
        return {
            "source": "simulation-only",
            "trial": cfg["trial"],
            "map": cfg["map"],
            "missing": missing,
            "speed_limit_m_s": SPEED,
            "turn_limit_rad_s": TURN,
            "note": "仅核对软件触发。采用合成位姿和虚拟帧时间，不含语音播放、动态障碍、现场定位或实地导航耗时。无相机、扬声器或执行机构调用，未完成赛事签到。",
            "simulated_duration_s": m.runner.finish,
            "finish": m.runner.finish,
            "simulated_distance_m": round(
                sum(math.dist(xy(a), xy(b)) for a, b in legs), 3
            ),
            "step_count": len(steps),
            "samples": tick,
            "arrivals": arrivals,
            "checkins": m.runner.hits,
            "observations": observations,
            "triggered": [
                {k: a[k] for k in ("id", "queued", "speech")} for a in m.announcements
            ],
            "playback_receipts": 0,
            "hardware_used": False,
        }


def main(argv=None):
    from trial_route import build_trial, load_trial

    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--map", help="原四点试跑的地图名")
    group.add_argument("--data", type=Path, help="包含采点和实测轨迹的试跑数据目录")
    args = parser.parse_args(argv)
    if args.data is not None:
        cfg = load_trial(args.data)
    else:
        name = args.map
        if not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
            raise ValueError("地图名无效")
        source = ROOT / "surveys" / (name + "_return") / "path_review.json"
        data = json.loads(source.read_text())
        if data["map"] != name or data["source"] != "trial-trace-review":
            raise ValueError("需要对应地图的现场复核草稿")
        cfg = build_trial(data)
    result = replay(cfg)
    five = result["trial"] == "lidu-5"
    filename = "trial_replay_5.json" if five else "trial_replay.json"
    save(ROOT / "verification" / filename, result)
    print(
        f"{'五' if five else '四'}点离线试跑 {result['step_count']} 点，"
        f"模拟时长 {result['finish']:.1f} 秒，签到 {len(result['checkins'])}，"
        f"观察 {len(result['observations'])}，触发播报 {len(result['triggered'])}，"
        "实际播放 0。" + ("" if five else "P5 未采集。")
    )


if __name__ == "__main__":
    main()
